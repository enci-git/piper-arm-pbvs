"""Piecewise adaptive Position-Based Visual Servoing (PBVS) controller for pin-in-hole alignment.

Features aligned with thesis requirements:
- Eye-in-Hand coordinate transformation: T_base_hole = T_base_flange @ T_flange_camera @ T_camera_hole
- Piecewise adaptive Cartesian gain scheduling (fast coarse approach + smooth overshoot-free fine alignment)
- Low-pass filtered target velocity feedforward for 0.1 m/s moving target tracking
- Velocity & acceleration smoothing to prevent overshoot and oscillation
- Target-loss prediction and <= 2s re-acquisition state machine
"""
from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
from typing import Optional

import numpy as np
from scipy.spatial.transform import Rotation

from .kinematics import PiperKinematics


class ServoState(str, Enum):
    IDLE = 'IDLE'
    TRACKING = 'TRACKING'
    ALIGNED = 'ALIGNED'
    PREDICTING = 'PREDICTING'
    REACQUIRING = 'REACQUIRING'


@dataclass
class PBVSConfig:
    # Piecewise adaptive linear gains (1/s)
    kp_pos_far: float = 3.5
    kp_pos_near: float = 2.4
    pos_switch_m: float = 0.025      # 25 mm transition radius

    # Piecewise adaptive angular gains (1/s)
    kp_rot_far: float = 3.2
    kp_rot_near: float = 2.2
    rot_switch_rad: float = np.deg2rad(6.0)

    # Cartesian velocity limits
    max_lin_vel: float = 0.30        # m/s (supports 0.1 m/s target tracking with margin)
    max_ang_vel: float = 1.2         # rad/s
    max_lin_acc: float = 1.8         # m/s^2
    max_ang_acc: float = 5.0         # rad/s^2

    # Target velocity feedforward
    ff_gain: float = 1.0
    ff_lpf_alpha: float = 0.35       # smoothing factor for target velocity estimate
    max_target_vel_est: float = 0.25 # m/s sanity clamp

    # Alignment convergence thresholds (tighter than thesis 5 mm / 5 deg spec)
    align_pos_tol_m: float = 0.003   # 3 mm
    align_rot_tol_rad: float = np.deg2rad(2.0)

    # Target loss & re-acquisition (< 2 s recovery)
    predict_timeout_s: float = 0.35
    reacquire_timeout_s: float = 2.0
    reacquire_retreat_vel: float = 0.0   # Hold position safely on target loss instead of backing into joint limits

    # Desired tool pose offset relative to hole frame (e.g. stand-off along -Z before insertion)
    hole_to_desired_tool_xyz: tuple = (0.0, 0.0, 0.0)
    hole_to_desired_tool_rpy: tuple = (0.0, 0.0, 0.0)


@dataclass
class PBVSStepOutput:
    state: ServoState
    q_cmd: np.ndarray
    dq_cmd: np.ndarray
    twist_base: np.ndarray
    pos_err_m: float
    rot_err_deg: float
    min_singular_value: float
    t_base_target: Optional[np.ndarray]


def _smooth_gain(err_norm: float, k_near: float, k_far: float, switch_val: float) -> float:
    """Smoothly interpolate gain between near and far regimes without discontinuity."""
    if switch_val <= 1e-6:
        return k_far
    alpha = float(np.tanh(err_norm / switch_val))
    return k_near + (k_far - k_near) * alpha


def _rate_limit(target: np.ndarray, prev: np.ndarray, max_delta: float) -> np.ndarray:
    diff = target - prev
    norm = float(np.linalg.norm(diff))
    if norm > max_delta and norm > 1e-9:
        return prev + diff * (max_delta / norm)
    return target


class PBVSController:
    """Position-Based Visual Servoing controller with Eye-in-Hand kinematics."""

    def __init__(
        self,
        kinematics: PiperKinematics,
        t_flange_camera: np.ndarray,
        config: PBVSConfig | None = None,
    ) -> None:
        self.kin = kinematics
        self.t_flange_camera = np.array(t_flange_camera, dtype=np.float64)
        self.cfg = config if config is not None else PBVSConfig()

        self.t_hole_desired_tool = np.eye(4, dtype=np.float64)
        self.t_hole_desired_tool[:3, :3] = Rotation.from_euler('xyz', self.cfg.hole_to_desired_tool_rpy).as_matrix()
        self.t_hole_desired_tool[:3, 3] = self.cfg.hole_to_desired_tool_xyz

        self.reset()

    def reset(self) -> None:
        self.state = ServoState.IDLE
        self._last_obs_time: Optional[float] = None
        self._last_target_base: Optional[np.ndarray] = None
        self._target_vel_est = np.zeros(3, dtype=np.float64)
        self._prev_v = np.zeros(3, dtype=np.float64)
        self._prev_w = np.zeros(3, dtype=np.float64)

    def update_visual_observation(self, q_current: np.ndarray, t_camera_hole: np.ndarray, now_s: float) -> np.ndarray:
        """Transform hole pose from camera frame into base_link and update target velocity estimate."""
        kin_res = self.kin.forward_kinematics(q_current)
        t_base_hole = kin_res.t_base_flange @ self.t_flange_camera @ t_camera_hole
        t_base_target = t_base_hole @ self.t_hole_desired_tool

        if self._last_target_base is not None and self._last_obs_time is not None:
            dt_obs = now_s - self._last_obs_time
            if 0.005 < dt_obs < 0.5:
                raw_vel = (t_base_target[:3, 3] - self._last_target_base[:3, 3]) / dt_obs
                vel_norm = float(np.linalg.norm(raw_vel))
                if vel_norm > self.cfg.max_target_vel_est:
                    raw_vel = raw_vel * (self.cfg.max_target_vel_est / vel_norm)
                a = self.cfg.ff_lpf_alpha
                self._target_vel_est = (1.0 - a) * self._target_vel_est + a * raw_vel
            elif dt_obs >= 0.5:
                self._target_vel_est[:] = 0.0

        self._last_target_base = t_base_target
        self._last_obs_time = now_s
        return t_base_target

    def compute_step(self, q_current: np.ndarray, now_s: float, dt: float) -> PBVSStepOutput:
        """Compute one closed-loop control step at frequency 1/dt."""
        q_current = np.asarray(q_current, dtype=np.float64).reshape(6)
        dt = float(np.clip(dt, 1e-3, 0.2))
        kin_res = self.kin.forward_kinematics(q_current)
        t_tool = kin_res.t_base_tool

        if self._last_target_base is None or self._last_obs_time is None:
            self.state = ServoState.IDLE
            self._prev_v[:] = 0.0
            self._prev_w[:] = 0.0
            return PBVSStepOutput(
                state=self.state,
                q_cmd=self.kin.clamp_joints(q_current),
                dq_cmd=np.zeros(6),
                twist_base=np.zeros(6),
                pos_err_m=float('nan'),
                rot_err_deg=float('nan'),
                min_singular_value=0.0,
                t_base_target=None,
            )

        age = max(0.0, now_s - self._last_obs_time)

        # Target-loss state machine
        if age <= 0.15:
            t_target = self._last_target_base.copy()
            # Compensate small inter-frame latency with target velocity estimate
            t_target[:3, 3] += self._target_vel_est * min(age, 0.05)
            v_ff = self.cfg.ff_gain * self._target_vel_est
            self.state = ServoState.TRACKING
        elif age <= self.cfg.predict_timeout_s:
            # Short dropout: damped velocity prediction
            decay = float(np.exp(-3.0 * (age - 0.15)))
            t_target = self._last_target_base.copy()
            t_target[:3, 3] += self._target_vel_est * min(age, 0.25)
            v_ff = self.cfg.ff_gain * decay * self._target_vel_est
            self.state = ServoState.PREDICTING
        else:
            # Prolonged dropout: gently retreat along camera -Z to widen FoV for re-acquisition
            self.state = ServoState.REACQUIRING
            cam_z_base = (kin_res.t_base_flange @ self.t_flange_camera)[:3, 2]
            if age <= self.cfg.reacquire_timeout_s:
                v_des = -self.cfg.reacquire_retreat_vel * cam_z_base
            else:
                v_des = np.zeros(3)
            w_des = np.zeros(3)
            v_cmd = _rate_limit(v_des, self._prev_v, self.cfg.max_lin_acc * dt)
            w_cmd = _rate_limit(w_des, self._prev_w, self.cfg.max_ang_acc * dt)
            self._prev_v, self._prev_w = v_cmd, w_cmd
            twist = np.concatenate([v_cmd, w_cmd])
            dq, s_min = self.kin.solve_joint_velocity(q_current, twist)
            q_cmd = self.kin.clamp_joints(q_current + dq * dt)
            return PBVSStepOutput(
                state=self.state,
                q_cmd=q_cmd,
                dq_cmd=dq,
                twist_base=twist,
                pos_err_m=float('nan'),
                rot_err_deg=float('nan'),
                min_singular_value=s_min,
                t_base_target=self._last_target_base,
            )

        # 3D Cartesian pose error in base_link
        e_pos = t_target[:3, 3] - t_tool[:3, 3]
        r_err = t_target[:3, :3] @ t_tool[:3, :3].T
        e_rot = Rotation.from_matrix(r_err).as_rotvec()

        pos_err_norm = float(np.linalg.norm(e_pos))
        rot_err_norm = float(np.linalg.norm(e_rot))

        if (
            self.state == ServoState.TRACKING
            and pos_err_norm <= self.cfg.align_pos_tol_m
            and rot_err_norm <= self.cfg.align_rot_tol_rad
        ):
            self.state = ServoState.ALIGNED

        # Smooth deadband near aligned pose to eliminate micro-jitter from vision noise
        pos_deadband = 0.002  # 2 mm
        rot_deadband = np.deg2rad(0.8)
        if pos_err_norm < pos_deadband:
            e_pos = np.zeros(3)
        elif pos_err_norm < pos_deadband * 2.5:
            scale = (pos_err_norm - pos_deadband) / (pos_deadband * 1.5)
            e_pos = e_pos * scale
        if rot_err_norm < rot_deadband:
            e_rot = np.zeros(3)
        elif rot_err_norm < rot_deadband * 2.5:
            scale = (rot_err_norm - rot_deadband) / (rot_deadband * 1.5)
            e_rot = e_rot * scale

        # Piecewise adaptive PBVS control law
        kp_p = _smooth_gain(pos_err_norm, self.cfg.kp_pos_near, self.cfg.kp_pos_far, self.cfg.pos_switch_m)
        kp_r = _smooth_gain(rot_err_norm, self.cfg.kp_rot_near, self.cfg.kp_rot_far, self.cfg.rot_switch_rad)

        v_des = kp_p * e_pos + v_ff
        w_des = kp_r * e_rot

        # Saturate Cartesian velocity preserving direction
        v_norm = float(np.linalg.norm(v_des))
        if v_norm > self.cfg.max_lin_vel:
            v_des = v_des * (self.cfg.max_lin_vel / v_norm)
        w_norm = float(np.linalg.norm(w_des))
        if w_norm > self.cfg.max_ang_vel:
            w_des = w_des * (self.cfg.max_ang_vel / w_norm)

        # Acceleration smoothing to eliminate overshoot / jerk
        v_cmd = _rate_limit(v_des, self._prev_v, self.cfg.max_lin_acc * dt)
        w_cmd = _rate_limit(w_des, self._prev_w, self.cfg.max_ang_acc * dt)
        self._prev_v, self._prev_w = v_cmd, w_cmd

        twist = np.concatenate([v_cmd, w_cmd])
        dq, s_min = self.kin.solve_joint_velocity(q_current, twist)
        q_cmd = self.kin.clamp_joints(q_current + dq * dt)

        return PBVSStepOutput(
            state=self.state,
            q_cmd=q_cmd,
            dq_cmd=dq,
            twist_base=twist,
            pos_err_m=pos_err_norm,
            rot_err_deg=float(np.rad2deg(rot_err_norm)),
            min_singular_value=s_min,
            t_base_target=t_target,
        )
