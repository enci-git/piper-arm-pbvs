#!/usr/bin/env python3
"""Real-robot 50 Hz decoupled ArUco PBVS controller + live annotated viewer.

Validated on AgileX PiPER + Intel RealSense D435:
- Locks onto DICT_ARUCO_ORIGINAL ID 582 (50 mm) with subpixel corner refinement
- Decoupled camera-frame position/rotation control (prevents PnP angle-lever drift)
- Smooth piecewise near-field gain + bounded reference trajectory integrator (q_ref)
- Zero blind prediction: holds position immediately on marker loss
- Publishes /aruco/annotated_image (~30 Hz) and /pbvs/status (50 Hz)
"""
import argparse
import json
from pathlib import Path
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import String
from cv_bridge import CvBridge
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


class ArucoLivePBVS(Node):
    def __init__(self, calib_path: str, target_id: int, marker_size_m: float, standoff_m: float):
        super().__init__('aruco_live_pbvs')
        self.t_fc, desc = load_flange_from_camera(calib_path)
        self.get_logger().info(f'Loaded calibration: {desc}')

        self.kin = PiperKinematics(t_flange_tool=self.t_fc.copy(), max_joint_vel_scale=0.45)
        self.bridge = CvBridge()

        self.target_id = target_id
        self.marker_size_m = marker_size_m
        self.standoff_m = standoff_m

        if hasattr(cv2.aruco, 'getPredefinedDictionary'):
            self.aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_ARUCO_ORIGINAL)
        else:
            self.aruco_dict = cv2.aruco.Dictionary_get(cv2.aruco.DICT_ARUCO_ORIGINAL)

        if hasattr(cv2.aruco, 'ArucoDetector'):
            self.aruco_params = cv2.aruco.DetectorParameters()
            self.aruco_params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
            self.detector = cv2.aruco.ArucoDetector(self.aruco_dict, self.aruco_params)
        else:
            self.aruco_params = cv2.aruco.DetectorParameters_create()
            self.aruco_params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
            self.detector = None

        half = self.marker_size_m / 2.0
        self.obj_pts = np.array([
            [-half,  half, 0.0],
            [ half,  half, 0.0],
            [ half, -half, 0.0],
            [-half, -half, 0.0],
        ], dtype=np.float64)

        # Marker facing camera straight-on: +X right, +Y up (-cam Y), +Z toward camera (-cam Z)
        self.r_des_cm = np.diag([1.0, -1.0, -1.0])

        self.kp_pos_far = 1.85
        self.kp_pos_near = 1.15
        self.kp_rot_far = 0.85
        self.kp_rot_near = 0.50
        self.max_lin_vel = 0.15       # m/s
        self.max_ang_vel = 0.50       # rad/s
        self.max_lin_acc = 0.90       # m/s^2
        self.max_ang_acc = 2.50       # rad/s^2
        self.pos_deadband_m = 0.004   # 4 mm
        self.rot_deadband_rad = np.deg2rad(2.5)
        self.obs_timeout_s = 0.20

        self.K = None
        self.D = None
        self._q = None
        self._q_ref = None
        self._last_obs_t = None
        self._pos_cam_filt = None
        self._rot_cam_filt = None
        self._prev_v = np.zeros(3)
        self._prev_w = np.zeros(3)
        self._prev_dq = np.zeros(6)
        self._last_t = time.monotonic()
        self._last_status_str = 'IDLE'

        self.create_subscription(CameraInfo, '/camera/camera/color/camera_info', self._on_info, 10)
        self.create_subscription(Image, '/camera/camera/color/image_raw', self._on_image, 10)
        self.create_subscription(JointState, '/joint_states_single', self._on_joint, 10)
        self._pub_cmd = self.create_publisher(JointState, '/joint_states', 10)
        self._pub_status = self.create_publisher(String, '/pbvs/status', 10)
        self._pub_ann = self.create_publisher(Image, '/aruco/annotated_image', 10)
        self.create_timer(1.0 / 50.0, self._on_timer)
        self.get_logger().info(
            f'ArucoLivePBVS started (50Hz, ID={target_id}, '
            f'size={marker_size_m*1000:.0f}mm, standoff={standoff_m*100:.0f}cm)'
        )

    def _on_info(self, msg: CameraInfo):
        if self.K is None:
            self.K = np.array(msg.k, dtype=np.float64).reshape(3, 3)
            self.D = np.array(msg.d, dtype=np.float64)

    def _on_joint(self, msg: JointState):
        if len(msg.position) >= 6:
            self._q = np.array(msg.position[:6], dtype=np.float64)

    def _on_image(self, msg: Image):
        img = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        if self.K is None:
            self._pub_ann.publish(self.bridge.cv2_to_imgmsg(img, 'bgr8'))
            return

        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        if self.detector is not None:
            corners, ids, _ = self.detector.detectMarkers(gray)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(gray, self.aruco_dict, parameters=self.aruco_params)

        found = False
        if ids is not None:
            cv2.aruco.drawDetectedMarkers(img, corners, ids)
            for c, mid in zip(corners, ids.flatten()):
                if int(mid) != self.target_id:
                    continue
                img_pts = c.reshape(4, 2).astype(np.float64)
                flag = cv2.SOLVEPNP_IPPE_SQUARE if hasattr(cv2, 'SOLVEPNP_IPPE_SQUARE') else cv2.SOLVEPNP_ITERATIVE
                ok, rvec, tvec = cv2.solvePnP(self.obj_pts, img_pts, self.K, self.D, flags=flag)
                if not ok or tvec[2, 0] <= 0.08 or tvec[2, 0] > 1.2:
                    continue
                r_cm, _ = cv2.Rodrigues(rvec)
                r_err = r_cm @ self.r_des_cm.T
                rotvec = Rotation.from_matrix(r_err).as_rotvec()
                p = tvec.ravel().astype(np.float64)
                now = time.monotonic()

                if self._pos_cam_filt is None or (self._last_obs_t is not None and now - self._last_obs_t > 0.5):
                    self._pos_cam_filt = p
                    self._rot_cam_filt = rotvec
                else:
                    if np.linalg.norm(p - self._pos_cam_filt) <= 0.10:
                        self._pos_cam_filt = 0.68 * self._pos_cam_filt + 0.32 * p
                        if float(np.rad2deg(np.linalg.norm(rotvec - self._rot_cam_filt))) <= 20.0:
                            self._rot_cam_filt = 0.80 * self._rot_cam_filt + 0.20 * rotvec
                self._last_obs_t = now
                found = True

                cv2.drawFrameAxes(img, self.K, self.D, rvec, tvec, 0.03)
                cv2.putText(
                    img, f'ID {self.target_id} XYZ(cm): {p[0]*100:+.1f}, {p[1]*100:+.1f}, {p[2]*100:.1f}',
                    (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 0), 2,
                )
                break

        if not found:
            cv2.putText(
                img, f'Searching ArUco ID {self.target_id} ({self.marker_size_m*1000:.0f}mm)...',
                (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 200, 255), 2,
            )

        h, w = img.shape[:2]
        cv2.drawMarker(img, (w // 2, h // 2), (255, 255, 0), cv2.MARKER_CROSS, 20, 1)
        cv2.putText(img, self._last_status_str, (10, 56), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 0), 2)
        self._pub_ann.publish(self.bridge.cv2_to_imgmsg(img, 'bgr8'))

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
            self._last_status_str = f'{state} err: {pos_err_mm:.1f}mm / {rot_err_deg:.1f}deg'
        else:
            if self._last_obs_t is not None:
                state = 'HOLD'
            v_des = np.zeros(3)
            w_des = np.zeros(3)
            self._last_status_str = state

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
    parser = argparse.ArgumentParser(description='Real-robot ArUco PBVS controller')
    parser.add_argument('--calib', default=_default_calib_path(), help='Path to easy_handeye2 .calib file')
    parser.add_argument('--id', type=int, default=582, help='ArUco marker ID (default: 582)')
    parser.add_argument('--size-mm', type=float, default=50.0, help='Marker side length in mm (default: 50)')
    parser.add_argument('--standoff-cm', type=float, default=20.0, help='Desired standoff in cm (default: 20)')
    args, ros_args = parser.parse_known_args()

    rclpy.init(args=ros_args)
    node = ArucoLivePBVS(args.calib, args.id, args.size_mm / 1000.0, args.standoff_cm / 100.0)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
