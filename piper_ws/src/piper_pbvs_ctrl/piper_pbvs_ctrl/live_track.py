"""Unified 50 Hz real-robot PBVS tracker for four-color board and ArUco targets.

Combines:
- The validated dynamic Alignment core (tracking.py + dynamic.py + alignment.py)
  with velocity feedforward, reversal prediction, and exposure-time FK
- An optional 4800bd8-style decoupled camera-frame proportional controller
  for gentle initial validation
- Graceful HOLD & automatic re-acquisition on target loss/occlusion (never
  crashes or triggers emergency stop on transient vision dropouts)
- Support for both TCP (pin-tip) alignment and camera-center alignment
- Compatible with camera_vision/vision.py (/vision/target_pose_camera and
  optional /vision/quality) for both four-color board and ArUco ID 582
"""
from __future__ import annotations

import argparse
from collections import deque
from dataclasses import dataclass
import json
import os
from pathlib import Path
import time
from typing import Optional, Tuple

import numpy as np
from scipy.spatial.transform import Rotation

from .alignment import Alignment
from .handeye_loader import load_flange_from_camera, make_transform
from .kinematics import JOINT_LOWER, JOINT_NAMES, JOINT_UPPER, PiperKinematics


SPEED_PROFILES = {
    'slow': dict(
        kp_pos=4.5,
        kp_rot=2.2,
        lead_s=0.015,
        max_lin_vel=0.08,
        max_ang_vel=0.35,
        max_lin_acc=0.8,
        max_ang_acc=2.5,
        ff_gain=0.8,
        max_target_vel_est=0.10,
        joint_scale=0.22,
        joint_vel_cap=0.65,
    ),
    'dynamic': dict(
        kp_pos=6.5,
        kp_rot=3.0,
        lead_s=0.022,
        max_lin_vel=0.22,
        max_ang_vel=0.70,
        max_lin_acc=1.6,
        max_ang_acc=4.5,
        ff_gain=1.0,
        max_target_vel_est=0.135,
        joint_scale=0.45,
        joint_vel_cap=1.35,
    ),
}


def default_calib_path() -> str:
    candidates = [
        Path(__file__).resolve().parents[4] / 'handeye_ws' / 'calibrations' / 'piper_d435_eih.calib',
        Path.home() / '.ros2' / 'easy_handeye2' / 'calibrations' / 'piper_d435_eih.calib',
    ]
    for path in candidates:
        if path.is_file():
            return str(path)
    return str(candidates[-1])


def _rate_limit(target: np.ndarray, prev: np.ndarray, max_delta: float) -> np.ndarray:
    diff = target - prev
    norm = float(np.linalg.norm(diff))
    if norm > max_delta and norm > 1e-9:
        return prev + diff * (max_delta / norm)
    return target


def _smooth_gain(err_norm: float, k_near: float, k_far: float, switch_val: float) -> float:
    alpha = float(np.tanh(err_norm / max(switch_val, 1e-6)))
    return k_near + (k_far - k_near) * alpha


class JointHistoryBuffer:
    """Short timestamped joint history for exposure-time FK interpolation."""

    def __init__(self, max_len: int = 256, max_extrapolation_s: float = 0.25) -> None:
        self._buf: deque[Tuple[float, np.ndarray]] = deque(maxlen=max_len)
        self._max_extrap = float(max_extrapolation_s)

    def add(self, stamp_s: float, q: np.ndarray) -> None:
        q_arr = np.asarray(q, dtype=np.float64).reshape(6).copy()
        if not np.isfinite(q_arr).all() or not np.isfinite(stamp_s):
            return
        if self._buf and stamp_s <= self._buf[-1][0]:
            # Overwrite if identical or handle slight ROS clock jitter gracefully
            if abs(stamp_s - self._buf[-1][0]) < 1e-6:
                self._buf[-1] = (stamp_s, q_arr)
            return
        self._buf.append((float(stamp_s), q_arr))

    def latest(self) -> Optional[Tuple[float, np.ndarray]]:
        return self._buf[-1] if self._buf else None

    def at(self, stamp_s: float) -> Optional[np.ndarray]:
        if not self._buf:
            return None
        if stamp_s >= self._buf[-1][0]:
            if stamp_s - self._buf[-1][0] <= self._max_extrap:
                return self._buf[-1][1].copy()
            return self._buf[-1][1].copy()
        if stamp_s <= self._buf[0][0]:
            return self._buf[0][1].copy()
        for i in range(len(self._buf) - 1, 0, -1):
            t0, q0 = self._buf[i - 1]
            t1, q1 = self._buf[i]
            if t0 <= stamp_s <= t1 and t1 > t0:
                alpha = (stamp_s - t0) / (t1 - t0)
                return q0 + alpha * (q1 - q0)
        return self._buf[-1][1].copy()


@dataclass
class LiveTrackerConfig:
    controller: str = 'smooth'       # 'smooth' (continuous q_ref+FF), 'dynamic' (Alignment), or 'decoupled'
    speed_profile: str = 'slow'      # 'slow' or 'dynamic'
    align_mode: str = 'tcp'          # 'tcp' (pin tip) or 'camera' (optical center)
    standoff_m: float = 0.29
    tcp_m: Tuple[float, float, float] = (0.0, 0.0, 0.1358)
    tcp_rpy: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    kinematic_model: str = 'pre_1_6_3'
    hz: float = 100.0
    obs_timeout_s: float = 0.22
    joint_timeout_s: float = 0.25
    min_depth_m: float = 0.10
    max_depth_m: float = 1.25
    max_depth_pnp_diff_mm: Optional[float] = 40.0  # Soft sanity gate when using /vision/quality
    pos_deadband_m: float = 0.0025
    rot_deadband_deg: float = 1.0
    align_pos_tol_m: float = 0.005
    align_rot_tol_deg: float = 3.0
    max_lead_rad: float = 0.12
    joint_margin_rad: float = 0.04


@dataclass
class TrackerStepResult:
    state: str                       # IDLE, ACQUIRING, TRACKING, ALIGNED, HOLD
    q_cmd: Optional[np.ndarray]
    pos_err_mm: Optional[float]
    rot_err_deg: Optional[float]
    reason: str = ''


class LivePBVSTracker:
    """Pure-Python stateful tracker core (no ROS I/O) for easy testing and reuse."""

    def __init__(self, t_flange_cam: np.ndarray, cfg: LiveTrackerConfig | None = None) -> None:
        self.cfg = cfg or LiveTrackerConfig()
        if self.cfg.controller not in ('smooth', 'dynamic', 'decoupled'):
            raise ValueError(f'Unknown controller: {self.cfg.controller}')
        if self.cfg.speed_profile not in SPEED_PROFILES:
            raise ValueError(f'Unknown speed profile: {self.cfg.speed_profile}')
        if self.cfg.align_mode not in ('tcp', 'camera'):
            raise ValueError(f'Unknown align mode: {self.cfg.align_mode}')

        self.profile = dict(SPEED_PROFILES[self.cfg.speed_profile])
        self.t_fc = np.array(t_flange_cam, dtype=np.float64)
        if self.cfg.align_mode == 'camera':
            t_tool = self.t_fc.copy()
        else:
            t_tool = make_transform(self.cfg.tcp_m, self.cfg.tcp_rpy)
        # Fixed tool origin expressed in camera optical frame (zero for camera align)
        self._p_cam_tool = (np.linalg.inv(self.t_fc) @ t_tool)[:3, 3]

        self.kin = PiperKinematics(
            t_flange_tool=t_tool,
            limit_margin_rad=self.cfg.joint_margin_rad,
            max_joint_vel_scale=self.profile['joint_scale'],
            kinematic_model=self.cfg.kinematic_model,
        )
        self.joint_buf = JointHistoryBuffer()

        # Alignment core for 'dynamic' mode
        align_settings = {
            'standoff_m': self.cfg.standoff_m,
            'image_age': self.cfg.obs_timeout_s,
            'pbvs': {
                k: self.profile[k]
                for k in (
                    'kp_pos', 'kp_rot', 'lead_s', 'max_lin_vel', 'max_ang_vel',
                    'max_lin_acc', 'max_ang_acc', 'ff_gain', 'max_target_vel_est',
                )
            },
        }
        self.alignment = Alignment(self.kin, self.t_fc, align_settings)

        # State for 'decoupled' mode & shared hold/reacquire state
        self._last_joint_mono: Optional[float] = None
        self._last_obs_mono: Optional[float] = None
        self._last_obs_stamp: Optional[float] = None
        self._last_goal_base: Optional[np.ndarray] = None
        self._q_ref: Optional[np.ndarray] = None

        # Decoupled / smooth filter state
        self._pos_cam_filt: Optional[np.ndarray] = None
        self._rot_cam_filt: Optional[np.ndarray] = None
        self._goal_pos_filt: Optional[np.ndarray] = None
        self._goal_rot_filt: Optional[Rotation] = None
        self._target_vel_filt = np.zeros(3, dtype=np.float64)
        self._prev_obs_wall: Optional[float] = None
        self._prev_v = np.zeros(3, dtype=np.float64)
        self._prev_w = np.zeros(3, dtype=np.float64)
        self._prev_dq = np.zeros(6, dtype=np.float64)

    def reset_tracking(self) -> None:
        self.alignment.reset()
        self._pos_cam_filt = None
        self._rot_cam_filt = None
        self._goal_pos_filt = None
        self._goal_rot_filt = None
        self._target_vel_filt[:] = 0.0
        self._prev_obs_wall = None
        self._prev_v[:] = 0.0
        self._prev_w[:] = 0.0
        self._prev_dq[:] = 0.0
        self._last_goal_base = None

    def on_joint_state(self, stamp_s: float, q: np.ndarray, now_mono: float) -> None:
        q_arr = np.asarray(q, dtype=np.float64).reshape(6)
        if not np.isfinite(q_arr).all():
            return
        self.joint_buf.add(stamp_s, q_arr)
        self._last_joint_mono = float(now_mono)

    def on_target_pose(
        self,
        stamp_s: float,
        pos_xyz: np.ndarray,
        quat_xyzw: np.ndarray,
        now_mono: float,
    ) -> bool:
        """Ingest T_camera_board in camera_color_optical_frame (+Z into board)."""
        p = np.asarray(pos_xyz, dtype=np.float64).reshape(3)
        q_xyzw = np.asarray(quat_xyzw, dtype=np.float64).reshape(4)
        if not (np.isfinite(p).all() and np.isfinite(q_xyzw).all()):
            return False
        q_norm = float(np.linalg.norm(q_xyzw))
        if abs(q_norm - 1.0) > 1e-2 or not (self.cfg.min_depth_m <= p[2] <= self.cfg.max_depth_m):
            return False
        q_xyzw = q_xyzw / q_norm
        rot = Rotation.from_quat(q_xyzw)
        t_cb = np.eye(4, dtype=np.float64)
        t_cb[:3, :3] = rot.as_matrix()
        t_cb[:3, 3] = p
        if t_cb[2, 2] < 0.35:
            return False

        if self._last_obs_stamp is not None and stamp_s <= self._last_obs_stamp:
            return False

        # Compute exposure-time joint angles for dynamic mode
        q_at_obs = self.joint_buf.at(stamp_s)
        if q_at_obs is None:
            return False

        if self.cfg.controller == 'dynamic':
            try:
                self._last_goal_base = self.alignment.update_visual_observation(
                    q_at_obs, t_cb, float(stamp_s)
                )
            except ValueError:
                return False
        elif self.cfg.controller == 'smooth':
            # Base-frame exposure-time FK with smooth EMA pose + target velocity feedforward
            board_base = self.kin.forward_kinematics(q_at_obs).t_base_flange @ self.t_fc @ t_cb
            r_b = Rotation.from_matrix(board_base[:3, :3])
            goal_p = board_base[:3, 3] - r_b.apply([0.0, 0.0, self.cfg.standoff_m])
            goal_r = r_b * self.alignment.board_tool

            stale = self._last_obs_mono is None or (now_mono - self._last_obs_mono) > 0.35
            if self._goal_pos_filt is None or stale:
                self._goal_pos_filt = goal_p.copy()
                self._goal_rot_filt = goal_r
                self._target_vel_filt[:] = 0.0
            else:
                jump_m = float(np.linalg.norm(goal_p - self._goal_pos_filt))
                if jump_m > 0.14:
                    return False
                dt_obs = float(stamp_s - self._prev_obs_wall) if self._prev_obs_wall is not None else 0.0
                prev_pos = self._goal_pos_filt.copy()
                self._goal_pos_filt = 0.55 * self._goal_pos_filt + 0.45 * goal_p
                rot_delta = (self._goal_rot_filt.inv() * goal_r).as_rotvec()
                if float(np.rad2deg(np.linalg.norm(rot_delta))) <= 25.0:
                    self._goal_rot_filt = self._goal_rot_filt * Rotation.from_rotvec(0.28 * rot_delta)
                if 0.005 < dt_obs < 0.25:
                    raw_vel = (self._goal_pos_filt - prev_pos) / dt_obs
                    v_norm = float(np.linalg.norm(raw_vel))
                    max_v = self.profile['max_target_vel_est']
                    if v_norm > max_v:
                        raw_vel = raw_vel * (max_v / v_norm)
                    if v_norm < 0.006:
                        raw_vel[:] = 0.0
                    self._target_vel_filt = 0.72 * self._target_vel_filt + 0.28 * raw_vel
            self._prev_obs_wall = float(stamp_s)
            goal = np.eye(4, dtype=np.float64)
            goal[:3, 3] = self._goal_pos_filt
            goal[:3, :3] = self._goal_rot_filt.as_matrix()
            self._last_goal_base = goal
        else:
            # Time-constant EMA camera-frame filtering (frame-rate independent: smooth at 60 Hz!)
            rotvec = rot.as_rotvec()
            stale = self._last_obs_mono is None or (now_mono - self._last_obs_mono) > 0.35
            if self._pos_cam_filt is None or stale:
                self._pos_cam_filt = p.copy()
                self._rot_cam_filt = rotvec.copy()
            else:
                if float(np.linalg.norm(p - self._pos_cam_filt)) > 0.10:
                    return False
                dt_obs = float(np.clip(now_mono - self._last_obs_mono, 0.005, 0.15))
                alpha_pos = 1.0 - float(np.exp(-dt_obs / 0.055))   # ~55 ms smooth pos filter
                alpha_rot = 1.0 - float(np.exp(-dt_obs / 0.140))   # ~140 ms smooth rot filter
                self._pos_cam_filt = (1.0 - alpha_pos) * self._pos_cam_filt + alpha_pos * p
                if float(np.rad2deg(np.linalg.norm(rotvec - self._rot_cam_filt))) <= 18.0:
                    self._rot_cam_filt = (1.0 - alpha_rot) * self._rot_cam_filt + alpha_rot * rotvec
            # Also track geometric goal in base frame for error reporting
            board_base = self.kin.forward_kinematics(q_at_obs).t_base_flange @ self.t_fc @ t_cb
            goal = np.eye(4, dtype=np.float64)
            r_b = Rotation.from_matrix(board_base[:3, :3])
            goal[:3, 3] = board_base[:3, 3] - r_b.apply([0.0, 0.0, self.cfg.standoff_m])
            goal[:3, :3] = (r_b * self.alignment.board_tool).as_matrix()
            self._last_goal_base = goal

        self._last_obs_mono = float(now_mono)
        self._last_obs_stamp = float(stamp_s)
        return True

    def step(self, now_wall: float, now_mono: float, dt: float) -> TrackerStepResult:
        """Compute one 50 Hz control step. Never raises on vision loss or near-boundary poses."""
        dt = float(np.clip(dt, 1e-3, 0.1))
        latest = self.joint_buf.latest()
        if (
            latest is None
            or self._last_joint_mono is None
            or (now_mono - self._last_joint_mono) > self.cfg.joint_timeout_s
        ):
            self._q_ref = None
            return TrackerStepResult('IDLE', None, None, None, 'waiting_for_joints')

        q_meas = latest[1]
        if self._q_ref is None:
            self._q_ref = q_meas.copy()

        # Check target freshness -> smooth deceleration into HOLD on occlusion/dropout
        obs_fresh = (
            self._last_obs_mono is not None
            and (now_mono - self._last_obs_mono) <= self.cfg.obs_timeout_s
        )
        if not obs_fresh:
            had_obs = self._last_obs_mono is not None
            if had_obs and self.cfg.controller in ('decoupled', 'smooth'):
                # Smoothly ramp residual velocity to zero so the arm glides to a stop
                v_cmd = _rate_limit(np.zeros(3), self._prev_v, self.profile['max_lin_acc'] * dt)
                w_cmd = _rate_limit(np.zeros(3), self._prev_w, self.profile['max_ang_acc'] * dt)
                self._prev_v, self._prev_w = v_cmd, w_cmd
                if float(np.linalg.norm(v_cmd)) > 2e-3 or float(np.linalg.norm(w_cmd)) > 5e-3:
                    dq, _ = self.kin.solve_joint_velocity(q_meas, np.concatenate([v_cmd, w_cmd]))
                    alpha = float(np.clip(dt / 0.03, 0.2, 0.6))
                    dq_filt = (1.0 - alpha) * self._prev_dq + alpha * dq
                    self._prev_dq = dq_filt
                    lo = np.minimum(self.kin.safe_lower, np.maximum(JOINT_LOWER, q_meas))
                    hi = np.maximum(self.kin.safe_upper, np.minimum(JOINT_UPPER, q_meas))
                    q_next = np.clip(self._q_ref + dq_filt * dt,
                                     q_meas - self.cfg.max_lead_rad, q_meas + self.cfg.max_lead_rad)
                    q_next = np.clip(q_next, lo, hi)
                    self._q_ref = q_next.copy()
                    return TrackerStepResult('HOLD', q_next, None, None, 'target_lost_decel')
            if had_obs:
                self.reset_tracking()
            self._q_ref = q_meas.copy()
            return TrackerStepResult(
                'HOLD' if had_obs else 'IDLE',
                None,
                None,
                None,
                'target_lost_hold' if had_obs else 'waiting_for_target',
            )

        if self.cfg.controller == 'smooth':
            return self._step_smooth(q_meas, dt)
        if self.cfg.controller == 'dynamic':
            return self._step_dynamic(q_meas, now_wall, dt)
        return self._step_decoupled(q_meas, dt)

    def _step_smooth(self, q_meas: np.ndarray, dt: float) -> TrackerStepResult:
        """Silky-smooth continuous q_ref PBVS with EMA velocity feedforward (60-100 Hz)."""
        if self._goal_pos_filt is None or self._goal_rot_filt is None:
            return TrackerStepResult('ACQUIRING', None, None, None, 'waiting_filter')

        fk = self.kin.forward_kinematics(q_meas)
        tcp = fk.t_base_tool
        e_pos = self._goal_pos_filt - tcp[:3, 3]
        e_rot = (self._goal_rot_filt * Rotation.from_matrix(tcp[:3, :3]).inv()).as_rotvec()

        pos_norm = float(np.linalg.norm(e_pos))
        rot_norm = float(np.linalg.norm(e_rot))
        rot_deg = float(np.rad2deg(rot_norm))
        aligned = pos_norm <= self.cfg.align_pos_tol_m and rot_deg <= self.cfg.align_rot_tol_deg

        # Gentle deadband only when target is nearly still
        target_speed = float(np.linalg.norm(self._target_vel_filt))
        if target_speed < 0.01:
            pos_db = self.cfg.pos_deadband_m
            rot_db = np.deg2rad(self.cfg.rot_deadband_deg)
            if pos_norm < pos_db:
                e_pos = np.zeros(3)
            elif pos_norm < pos_db * 2.5:
                e_pos = e_pos * ((pos_norm - pos_db) / (pos_db * 1.5))
            if rot_norm < rot_db:
                e_rot = np.zeros(3)
            elif rot_norm < rot_db * 2.5:
                e_rot = e_rot * ((rot_norm - rot_db) / (rot_db * 1.5))

        kp_far = 3.2 if self.cfg.speed_profile == 'dynamic' else 2.2
        kp_near = 1.8 if self.cfg.speed_profile == 'dynamic' else 1.3
        kr_far = 1.8 if self.cfg.speed_profile == 'dynamic' else 1.1
        kr_near = 1.0 if self.cfg.speed_profile == 'dynamic' else 0.65

        kp_p = _smooth_gain(pos_norm, kp_near, kp_far, 0.03)
        kp_r = _smooth_gain(rot_norm, kr_near, kr_far, np.deg2rad(8.0))
        v_ff = self.profile['ff_gain'] * 0.75 * self._target_vel_filt
        v_des = kp_p * e_pos + v_ff
        w_des = kp_r * e_rot

        max_v = self.profile['max_lin_vel']
        max_w = self.profile['max_ang_vel']
        v_n = float(np.linalg.norm(v_des))
        if v_n > max_v:
            v_des *= max_v / v_n
        w_n = float(np.linalg.norm(w_des))
        if w_n > max_w:
            w_des *= max_w / w_n

        v_cmd = _rate_limit(v_des, self._prev_v, self.profile['max_lin_acc'] * dt)
        w_cmd = _rate_limit(w_des, self._prev_w, self.profile['max_ang_acc'] * dt)
        self._prev_v, self._prev_w = v_cmd, w_cmd

        twist = np.concatenate([v_cmd, w_cmd])
        dq, _ = self.kin.solve_joint_velocity(q_meas, twist)
        # Smooth joint-velocity filter + continuous q_ref integration (prevents firmware micro-braking)
        alpha = float(np.clip(dt / 0.035, 0.15, 0.65))
        dq_filt = (1.0 - alpha) * self._prev_dq + alpha * dq
        self._prev_dq = dq_filt

        lo = np.minimum(self.kin.safe_lower, np.maximum(JOINT_LOWER, q_meas))
        hi = np.maximum(self.kin.safe_upper, np.minimum(JOINT_UPPER, q_meas))
        q_next = self._q_ref + dq_filt * dt
        q_next = np.clip(q_next, q_meas - self.cfg.max_lead_rad, q_meas + self.cfg.max_lead_rad)
        q_next = np.clip(q_next, lo, hi)
        self._q_ref = q_next.copy()

        return TrackerStepResult(
            'ALIGNED' if aligned else 'TRACKING',
            q_next,
            round(pos_norm * 1000.0, 2),
            round(rot_deg, 2),
            'ok',
        )

    def _step_dynamic(self, q_meas: np.ndarray, now_wall: float, dt: float) -> TrackerStepResult:
        if self.alignment.motion is None or self.alignment.target is None:
            self._q_ref = q_meas.copy()
            return TrackerStepResult('ACQUIRING', None, None, None, 'building_motion_estimate')

        fk = self.kin.forward_kinematics(q_meas)
        tcp = fk.t_base_tool
        pos, _, _, goal_r = self.alignment.motion
        goal_p = pos - goal_r.apply([0.0, 0.0, self.cfg.standoff_m])
        e_pos = goal_p - tcp[:3, 3]
        e_rot = (goal_r * self.alignment.board_tool * Rotation.from_matrix(tcp[:3, :3]).inv()).as_rotvec()
        pos_err_m = float(np.linalg.norm(e_pos))
        rot_err_deg = float(np.rad2deg(np.linalg.norm(e_rot)))

        # Keep measured FK and allow inward recovery if currently inside the soft margin
        lo = np.minimum(self.kin.safe_lower, np.maximum(JOINT_LOWER, q_meas))
        hi = np.maximum(self.kin.safe_upper, np.minimum(JOINT_UPPER, q_meas))

        # Apply small stationary deadband to suppress micro-jitter when aligned & target is still
        target_speed = float(np.linalg.norm(self.alignment.motion[1]))
        if (
            target_speed < 0.008
            and pos_err_m < self.cfg.pos_deadband_m
            and rot_err_deg < self.cfg.rot_deadband_deg
        ):
            self.alignment.prev *= 0.5
            self.alignment.twist *= 0.5
            self._q_ref = q_meas.copy()
            return TrackerStepResult(
                'ALIGNED',
                q_meas.copy(),
                round(pos_err_m * 1000.0, 2),
                round(rot_err_deg, 2),
                'aligned_deadband',
            )

        # Clamp observation age used by feedforward to guard against slight clock skew
        obs_stamp = self.alignment.target[0]
        effective_wall = float(np.clip(now_wall, obs_stamp, obs_stamp + self.cfg.obs_timeout_s))
        try:
            q_next = self.alignment._bounded_command(q_meas, effective_wall, dt, lo, hi)
        except ValueError as exc:
            self.alignment.reset()
            self._q_ref = q_meas.copy()
            return TrackerStepResult('HOLD', None, round(pos_err_m * 1000.0, 2), round(rot_err_deg, 2), str(exc))

        q_next = np.clip(q_next, q_meas - self.cfg.max_lead_rad, q_meas + self.cfg.max_lead_rad)
        q_next = np.clip(q_next, lo, hi)
        self._q_ref = q_next.copy()

        aligned = pos_err_m <= self.cfg.align_pos_tol_m and rot_err_deg <= self.cfg.align_rot_tol_deg
        return TrackerStepResult(
            'ALIGNED' if aligned else 'TRACKING',
            q_next,
            round(pos_err_m * 1000.0, 2),
            round(rot_err_deg, 2),
            'ok',
        )

    def _solve_smooth_ik(self, q_meas: np.ndarray, fk, twist: np.ndarray, dt: float) -> np.ndarray:
        """Translation-prioritized bounded IK so J3/J5 wrist limits never block Z motion."""
        from scipy.optimize import lsq_linear

        # Prioritize XYZ translation (1.0) strongly over orientation (0.11) so wrist saturation
        # automatically reallocates downward/upward motion to J2/J3 without stalling.
        weights = np.array([1.0, 1.0, 1.0, 0.11, 0.11, 0.11], dtype=np.float64)
        jac = fk.jacobian_tool
        damping = 0.012
        matrix = np.vstack((weights[:, None] * jac, damping * np.eye(6)))
        rhs = np.r_[weights * twist, np.zeros(6)]

        cap = np.minimum(self.kin.max_joint_vel, self.profile['joint_vel_cap'])
        # Soft joint-limit velocity bounds (approach boundary smoothly over 0.16 s)
        lo_lim = (self.kin.safe_lower - q_meas) / 0.16
        hi_lim = (self.kin.safe_upper - q_meas) / 0.16
        # Allow inward recovery if already slightly past safe_lower/safe_upper
        lo_bound = np.maximum(-cap, np.minimum(0.0, lo_lim))
        hi_bound = np.minimum(cap, np.maximum(0.0, hi_lim))
        # Responsive yet smooth joint-acceleration cap (lets J3 keep up with vertical motion)
        max_ddq = 6.5 * dt
        prev = np.clip(self._prev_dq, lo_bound, hi_bound)
        lb = np.maximum(lo_bound, prev - max_ddq)
        ub = np.minimum(hi_bound, prev + max_ddq)
        # Ensure valid lb <= ub even under tiny numerical drift
        ub = np.maximum(ub, lb + 1e-6)

        res = lsq_linear(matrix, rhs, bounds=(lb, ub), method='bvls')
        if res.success and np.isfinite(res.x).all():
            return res.x
        dq, _ = self.kin.solve_joint_velocity(q_meas, twist)
        return dq

    def _step_decoupled(self, q_meas: np.ndarray, dt: float) -> TrackerStepResult:
        """Silky lever-free decoupled camera-frame PBVS (immune to PnP tilt drift & wrist lock).

        Works for both align_mode='camera' and align_mode='tcp' without multiplying
        standoff by noisy target rotation R_board, keeping the target locked in view.
        """
        if self._pos_cam_filt is None or self._rot_cam_filt is None:
            return TrackerStepResult('ACQUIRING', None, None, None, 'waiting_filter')

        fk = self.kin.forward_kinematics(q_meas)
        r_bc = (fk.t_base_flange @ self.t_fc)[:3, :3]

        # Desired target center in camera frame: standoff_m ahead of the tool (camera or TCP)
        e_pos_cam = np.array(
            [
                self._pos_cam_filt[0] - self._p_cam_tool[0],
                self._pos_cam_filt[1] - self._p_cam_tool[1],
                self._pos_cam_filt[2] - self._p_cam_tool[2] - self.cfg.standoff_m,
            ],
            dtype=np.float64,
        )
        e_rot_cam = self._rot_cam_filt.copy()
        e_pos_base = r_bc @ e_pos_cam
        e_rot_base = r_bc @ e_rot_cam

        pos_norm = float(np.linalg.norm(e_pos_base))
        rot_norm = float(np.linalg.norm(e_rot_base))
        rot_deg = float(np.rad2deg(rot_norm))

        pos_db = max(self.cfg.pos_deadband_m, 0.004)
        rot_db = np.deg2rad(max(self.cfg.rot_deadband_deg, 2.5))
        aligned = pos_norm <= self.cfg.align_pos_tol_m and rot_deg <= self.cfg.align_rot_tol_deg

        if pos_norm < pos_db:
            e_pos_base = np.zeros(3)
        elif pos_norm < pos_db * 2.5:
            e_pos_base = e_pos_base * ((pos_norm - pos_db) / (pos_db * 1.5))

        if rot_norm < rot_db:
            e_rot_base = np.zeros(3)
        elif rot_norm < rot_db * 2.5:
            e_rot_base = e_rot_base * ((rot_norm - rot_db) / (rot_db * 1.5))

        # Smooth, purely proportional camera-frame gains (zero velocity-FF positive feedback -> zero rocking!).
        # Gently stronger on lateral XY (especially downward +Y_cam) while keeping optical depth Z calm.
        kp_xy_near = 1.40 if self.cfg.speed_profile == 'dynamic' else 0.90
        kp_xy_far = 2.55 if self.cfg.speed_profile == 'dynamic' else 1.50
        kp_z_near = 1.20 if self.cfg.speed_profile == 'dynamic' else 0.85
        kp_z_far = 1.95 if self.cfg.speed_profile == 'dynamic' else 1.35
        kr_near = 0.45 if self.cfg.speed_profile == 'dynamic' else 0.35
        kr_far = 0.80 if self.cfg.speed_profile == 'dynamic' else 0.60

        e_cam_scaled = r_bc.T @ e_pos_base
        xy_norm = float(np.linalg.norm(e_cam_scaled[:2]))
        az = abs(float(e_cam_scaled[2]))
        kp_xy = _smooth_gain(xy_norm, kp_xy_near, kp_xy_far, 0.028)
        kp_z = _smooth_gain(az, kp_z_near, kp_z_far, 0.035)
        kp_r = _smooth_gain(rot_norm, kr_near, kr_far, np.deg2rad(8.0))
        # Extra purely-proportional boost when target approaches bottom FOV (+Y_cam)
        kp_y = kp_xy * (1.18 if (self.cfg.speed_profile == 'dynamic' and e_cam_scaled[1] > 0.020) else 1.0)
        v_cam_des = np.array([kp_xy * e_cam_scaled[0], kp_y * e_cam_scaled[1], kp_z * e_cam_scaled[2]], dtype=np.float64)
        v_des = r_bc @ v_cam_des
        w_des = kp_r * e_rot_base

        max_v = min(self.profile['max_lin_vel'], 0.22)
        max_w = min(self.profile['max_ang_vel'], 0.50)
        v_n = float(np.linalg.norm(v_des))
        if v_n > max_v:
            v_des *= max_v / v_n
        w_n = float(np.linalg.norm(w_des))
        if w_n > max_w:
            w_des *= max_w / w_n

        # Smooth acceleration limits (snappy enough for vertical follow, no buzzing)
        v_cmd = _rate_limit(v_des, self._prev_v, 1.10 * dt)
        w_cmd = _rate_limit(w_des, self._prev_w, 2.00 * dt)
        self._prev_v, self._prev_w = v_cmd, w_cmd

        twist = np.concatenate([v_cmd, w_cmd])
        dq = self._solve_smooth_ik(q_meas, fk, twist, dt)
        alpha = 1.0 - float(np.exp(-dt / 0.040))   # ~40 ms smooth joint-velocity filter
        dq_filt = (1.0 - alpha) * self._prev_dq + alpha * dq
        self._prev_dq = dq_filt

        lo = np.minimum(self.kin.safe_lower, np.maximum(JOINT_LOWER, q_meas))
        hi = np.maximum(self.kin.safe_upper, np.minimum(JOINT_UPPER, q_meas))
        q_next = self._q_ref + dq_filt * dt
        q_next = np.clip(q_next, q_meas - self.cfg.max_lead_rad, q_meas + self.cfg.max_lead_rad)
        q_next = np.clip(q_next, lo, hi)
        self._q_ref = q_next.copy()

        return TrackerStepResult(
            'ALIGNED' if aligned else 'TRACKING',
            q_next,
            round(pos_norm * 1000.0, 2),
            round(rot_deg, 2),
            'ok',
        )


def run_tracker_node(args: argparse.Namespace, ros_args: list[str]) -> None:
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from rclpy.node import Node
    from sensor_msgs.msg import JointState
    from std_msgs.msg import String

    t_fc, desc = load_flange_from_camera(args.calib)
    if desc == 'parameter_fallback':
        raise RuntimeError(f'Hand-eye calibration file not found: {args.calib}')

    cfg = LiveTrackerConfig(
        controller=args.controller,
        speed_profile=args.speed_profile,
        align_mode=args.align,
        standoff_m=args.standoff,
        tcp_m=(0.0, 0.0, args.tcp_z),
        kinematic_model=args.kinematic_model,
        hz=args.hz,
        obs_timeout_s=args.obs_timeout,
        max_depth_pnp_diff_mm=None if args.max_depth_diff_mm <= 0 else args.max_depth_diff_mm,
    )

    rclpy.init(args=ros_args)

    class LivePBVSNode(Node):
        def __init__(self) -> None:
            super().__init__('piper_live_pbvs_tracker')
            self.tracker = LivePBVSTracker(t_fc, cfg)
            self._last_tick = time.monotonic()
            self._last_log = 0.0
            self._cmd_count = 0

            self.create_subscription(JointState, args.state_topic, self._on_joint, 10)
            if args.vision_source == 'quality':
                self.create_subscription(String, args.quality_topic, self._on_quality, 10)
            else:
                self.create_subscription(PoseStamped, args.pose_topic, self._on_pose, 10)

            self._pub_cmd = self.create_publisher(JointState, args.cmd_topic, 10)
            self._pub_status = self.create_publisher(String, '/pbvs/live/status', 10)
            self.create_timer(1.0 / cfg.hz, self._on_timer)
            self.get_logger().info(
                f'LivePBVS started: calib={desc}, controller={cfg.controller}, '
                f'profile={cfg.speed_profile}, align={cfg.align_mode}, '
                f'standoff={cfg.standoff_m:.3f}m, model={cfg.kinematic_model}, '
                f'source={args.vision_source}'
            )

        def _on_joint(self, msg: JointState) -> None:
            if len(msg.position) < 6:
                return
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
            if stamp <= 0.0:
                stamp = time.time()
            self.tracker.on_joint_state(stamp, np.array(msg.position[:6]), time.monotonic())

        def _on_pose(self, msg: PoseStamped) -> None:
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
            if stamp <= 0.0:
                stamp = time.time()
            p = [msg.pose.position.x, msg.pose.position.y, msg.pose.position.z]
            q = [
                msg.pose.orientation.x,
                msg.pose.orientation.y,
                msg.pose.orientation.z,
                msg.pose.orientation.w,
            ]
            self.tracker.on_target_pose(stamp, np.array(p), np.array(q), time.monotonic())

        def _on_quality(self, msg: String) -> None:
            try:
                data = json.loads(msg.data)
            except ValueError:
                return
            if data.get('status') != 'valid' or data.get('state') != 'TRACKING':
                return
            if cfg.max_depth_pnp_diff_mm is not None and data.get('depth_status') == 'valid':
                diff = data.get('depth_minus_pnp_mm')
                if diff is not None and abs(float(diff)) > cfg.max_depth_pnp_diff_mm:
                    return
            stamp = float(data.get('stamp') or time.time())
            p = [float(data['x_m']), float(data['y_m']), float(data['z_m'])]
            q = [float(data['qx']), float(data['qy']), float(data['qz']), float(data['qw'])]
            self.tracker.on_target_pose(stamp, np.array(p), np.array(q), time.monotonic())

        def _on_timer(self) -> None:
            now_mono = time.monotonic()
            now_wall = self.get_clock().now().nanoseconds / 1e9
            dt = now_mono - self._last_tick
            self._last_tick = now_mono

            res = self.tracker.step(now_wall, now_mono, dt)
            if res.q_cmd is not None and not args.dry_run:
                cmd = JointState()
                cmd.header.stamp = self.get_clock().now().to_msg()
                cmd.name = list(JOINT_NAMES)
                cmd.position = [float(v) for v in res.q_cmd]
                self._pub_cmd.publish(cmd)
                self._cmd_count += 1

            status = {
                'state': res.state,
                'pos_err_mm': res.pos_err_mm,
                'rot_err_deg': res.rot_err_deg,
                'reason': res.reason,
                'cmd_count': self._cmd_count,
                'loop_hz': round(1.0 / max(dt, 1e-4), 1),
            }
            self._pub_status.publish(String(data=json.dumps(status)))

            if now_mono - self._last_log >= 1.0:
                self.get_logger().info(
                    f'[{res.state}] err={res.pos_err_mm}mm / {res.rot_err_deg}deg '
                    f'cmds={self._cmd_count} ({res.reason})'
                )
                self._last_log = now_mono

    node = LivePBVSNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description='Unified 50 Hz PBVS tracker for four-color board and ArUco'
    )
    parser.add_argument('--calib', default=default_calib_path(), help='Hand-eye .calib file')
    parser.add_argument('--controller', choices=['smooth', 'dynamic', 'decoupled'], default='smooth')
    parser.add_argument('--speed-profile', choices=sorted(SPEED_PROFILES), default='slow')
    parser.add_argument('--align', choices=['tcp', 'camera'], default='tcp')
    parser.add_argument('--standoff', type=float, default=0.29, help='Hover standoff distance in m (default: 0.29)')
    parser.add_argument('--tcp-z', type=float, default=0.1358, help='TCP Z offset along flange +Z in m')
    parser.add_argument('--kinematic-model', choices=['pre_1_6_3', 'current'], default='pre_1_6_3')
    parser.add_argument('--hz', type=float, default=100.0)
    parser.add_argument('--obs-timeout', type=float, default=0.22)
    parser.add_argument('--vision-source', choices=['pose', 'quality'], default='pose')
    parser.add_argument('--max-depth-diff-mm', type=float, default=40.0,
                        help='Soft depth-vs-PnP outlier gate in quality mode (<=0 disables)')
    parser.add_argument('--pose-topic', default='/vision/target_pose_camera')
    parser.add_argument('--quality-topic', default='/vision/quality')
    parser.add_argument('--state-topic', default='/pbvs/live/measured_joints')
    parser.add_argument('--cmd-topic', default='/pbvs/live/joint_cmd')
    parser.add_argument('--dry-run', action='store_true', help='Compute commands without publishing')
    return parser


def main(argv: Optional[list[str]] = None) -> None:
    parser = build_arg_parser()
    args, ros_args = parser.parse_known_args(argv)
    if os.environ.get('ROS_DOMAIN_ID') is None:
        os.environ['ROS_DOMAIN_ID'] = '76'
    run_tracker_node(args, ros_args)


if __name__ == '__main__':
    main()
