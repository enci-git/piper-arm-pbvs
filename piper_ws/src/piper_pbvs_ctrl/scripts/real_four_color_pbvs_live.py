#!/usr/bin/env python3
"""Real-robot 50 Hz decoupled PBVS controller for the 4-color target board.

Subscribes to /vision/target_pose_camera (where +Z points into the board,
matching camera_color_optical_frame when aligned) and /joint_states_single.
Uses decoupled camera-frame control + outlier rejection to prevent planar PnP
angle-lever drift.
"""
import argparse
import json
from pathlib import Path
import time

import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from scipy.spatial.transform import Rotation

from piper_pbvs_ctrl.handeye_loader import load_flange_from_camera
from piper_pbvs_ctrl.kinematics import JOINT_NAMES, PiperKinematics


def _default_calib_path() -> str:
    repo_root = Path(__file__).resolve().parents[4]
    candidate = repo_root / 'handeye_ws' / 'calibrations' / 'piper_d435_eih.calib'
    if candidate.exists():
        return str(candidate)
    return str(Path.home() / '.ros2' / 'easy_handeye2' / 'calibrations' / 'piper_d435_eih.calib')


def _rate_limit(target: np.ndarray, prev: np.ndarray, max_delta: float) -> np.ndarray:
    diff = target - prev
    norm = float(np.linalg.norm(diff))
    if norm > max_delta and norm > 1e-9:
        return prev + diff * (max_delta / norm)
    return target


def _smooth_gain(err_norm: float, k_near: float, k_far: float, switch_val: float) -> float:
    alpha = float(np.tanh(err_norm / max(switch_val, 1e-6)))
    return k_near + (k_far - k_near) * alpha


class FourColorLivePBVS(Node):
    def __init__(self, calib_path: str, standoff_m: float):
        super().__init__('four_color_live_pbvs')
        self.t_fc, desc = load_flange_from_camera(calib_path)
        self.get_logger().info(f'Loaded calibration: {desc}')

        self.kin = PiperKinematics(t_flange_tool=self.t_fc.copy(), max_joint_vel_scale=0.40)

        self.standoff_m = standoff_m
        self.kp_pos_far = 1.60
        self.kp_pos_near = 1.00
        self.kp_rot_far = 0.65
        self.kp_rot_near = 0.40
        self.max_lin_vel = 0.12      # m/s
        self.max_ang_vel = 0.35      # rad/s
        self.max_lin_acc = 0.70      # m/s^2
        self.max_ang_acc = 1.80      # rad/s^2
        self.pos_deadband_m = 0.005  # 5 mm
        self.rot_deadband_rad = np.deg2rad(3.0)
        self.obs_timeout_s = 0.20

        self._q = None
        self._q_ref = None
        self._last_obs_t = None
        self._pos_cam_filt = None
        self._rot_cam_filt = None
        self._prev_v = np.zeros(3)
        self._prev_w = np.zeros(3)
        self._prev_dq = np.zeros(6)
        self._last_t = time.monotonic()

        self.create_subscription(JointState, '/joint_states_single', self._on_joint, 10)
        self.create_subscription(PoseStamped, '/vision/target_pose_camera', self._on_pose, 10)
        self._pub_cmd = self.create_publisher(JointState, '/joint_states', 10)
        self._pub_status = self.create_publisher(String, '/pbvs/status', 10)
        self.create_timer(1.0 / 50.0, self._on_timer)
        self.get_logger().info(
            f'FourColorLivePBVS started (50Hz, decoupled, standoff={standoff_m*100:.0f}cm)'
        )

    def _on_joint(self, msg: JointState):
        if len(msg.position) >= 6:
            self._q = np.array(msg.position[:6], dtype=np.float64)

    def _on_pose(self, msg: PoseStamped):
        p = np.array([msg.pose.position.x, msg.pose.position.y, msg.pose.position.z], dtype=np.float64)
        o = msg.pose.orientation
        rotvec = Rotation.from_quat([o.x, o.y, o.z, o.w]).as_rotvec()
        now = time.monotonic()

        if not (0.12 <= p[2] <= 1.20):
            return

        if self._pos_cam_filt is None or (self._last_obs_t is not None and now - self._last_obs_t > 0.5):
            self._pos_cam_filt = p
            self._rot_cam_filt = rotvec
        else:
            if np.linalg.norm(p - self._pos_cam_filt) > 0.08:
                return
            rot_jump_deg = float(np.rad2deg(np.linalg.norm(rotvec - self._rot_cam_filt)))
            self._pos_cam_filt = 0.65 * self._pos_cam_filt + 0.35 * p
            if rot_jump_deg <= 15.0:
                self._rot_cam_filt = 0.85 * self._rot_cam_filt + 0.15 * rotvec

        self._last_obs_t = now

    def _on_timer(self):
        now = time.monotonic()
        dt = float(np.clip(now - self._last_t, 1e-3, 0.1))
        self._last_t = now
        if self._q is None:
            return

        state = 'IDLE'
        pos_err_mm = None
        rot_err_deg = None
        s_min = 0.0

        if self._last_obs_t is not None and (now - self._last_obs_t) <= self.obs_timeout_s:
            e_pos_cam = np.array([
                self._pos_cam_filt[0],
                self._pos_cam_filt[1],
                self._pos_cam_filt[2] - self.standoff_m,
            ], dtype=np.float64)
            e_rot_cam = self._rot_cam_filt.copy()

            pos_norm = float(np.linalg.norm(e_pos_cam))
            rot_norm = float(np.linalg.norm(e_rot_cam))
            pos_err_mm = round(pos_norm * 1000.0, 2)
            rot_err_deg = round(float(np.rad2deg(rot_norm)), 2)

            if pos_norm <= self.pos_deadband_m and rot_norm <= self.rot_deadband_rad:
                state = 'ALIGNED'
            else:
                state = 'TRACKING'

            if pos_norm < self.pos_deadband_m:
                e_pos_cam[:] = 0.0
            elif pos_norm < self.pos_deadband_m * 2.5:
                e_pos_cam *= (pos_norm - self.pos_deadband_m) / (self.pos_deadband_m * 1.5)

            if rot_norm < self.rot_deadband_rad:
                e_rot_cam[:] = 0.0
            elif rot_norm < self.rot_deadband_rad * 2.5:
                e_rot_cam *= (rot_norm - self.rot_deadband_rad) / (self.rot_deadband_rad * 1.5)

            kp_p = _smooth_gain(pos_norm, self.kp_pos_near, self.kp_pos_far, 0.025)
            kp_r = _smooth_gain(rot_norm, self.kp_rot_near, self.kp_rot_far, np.deg2rad(8.0))
            v_cam = kp_p * e_pos_cam
            w_cam = kp_r * e_rot_cam

            v_norm = float(np.linalg.norm(v_cam))
            if v_norm > self.max_lin_vel:
                v_cam *= self.max_lin_vel / v_norm
            w_norm = float(np.linalg.norm(w_cam))
            if w_norm > self.max_ang_vel:
                w_cam *= self.max_ang_vel / w_norm

            r_bc = self.kin.forward_kinematics(self._q).t_base_tool[:3, :3]
            v_des = r_bc @ v_cam
            w_des = r_bc @ w_cam
        else:
            if self._last_obs_t is not None:
                state = 'HOLD'
            v_des = np.zeros(3)
            w_des = np.zeros(3)

        v_cmd = _rate_limit(v_des, self._prev_v, self.max_lin_acc * dt)
        w_cmd = _rate_limit(w_des, self._prev_w, self.max_ang_acc * dt)
        self._prev_v, self._prev_w = v_cmd, w_cmd

        if self._q_ref is None:
            self._q_ref = self._q.copy()

        if state in ('TRACKING', 'ALIGNED') or np.linalg.norm(v_cmd) > 1e-4 or np.linalg.norm(w_cmd) > 1e-4:
            twist = np.concatenate([v_cmd, w_cmd])
            dq, s_min = self.kin.solve_joint_velocity(self._q, twist)
            dq_filt = 0.40 * self._prev_dq + 0.60 * dq
            self._prev_dq = dq_filt
            q_next = self._q_ref + dq_filt * dt
            q_next = np.clip(q_next, self._q - 0.12, self._q + 0.12)
            self._q_ref = self.kin.clamp_joints(q_next)
            cmd = JointState()
            cmd.header.stamp = self.get_clock().now().to_msg()
            cmd.name = JOINT_NAMES + ['gripper']
            cmd.position = [float(x) for x in self._q_ref] + [0.0]
            self._pub_cmd.publish(cmd)
        else:
            self._prev_dq[:] = 0.0
            self._q_ref = self._q.copy()

        s = String()
        s.data = json.dumps({
            'state': state,
            'pos_err_mm': pos_err_mm,
            'rot_err_deg': rot_err_deg,
            'sigma_min': round(float(s_min), 4),
            'loop_hz': round(1.0 / dt, 1),
        })
        self._pub_status.publish(s)


def main():
    parser = argparse.ArgumentParser(description='Real-robot four-color board PBVS controller')
    parser.add_argument('--calib', default=_default_calib_path(), help='Path to easy_handeye2 .calib file')
    parser.add_argument('--standoff-cm', type=float, default=30.0, help='Desired standoff in cm (default: 30)')
    args, ros_args = parser.parse_known_args()

    rclpy.init(args=ros_args)
    node = FourColorLivePBVS(args.calib, args.standoff_cm / 100.0)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
