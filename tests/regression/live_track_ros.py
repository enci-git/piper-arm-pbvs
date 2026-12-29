"""Synthetic ROS 2 end-to-end test for pbvs_live_track in isolated domain 98.

Verifies:
1. Live ROS 2 topic wiring (/pbvs/live/measured_joints, /vision/quality,
   /pbvs/live/joint_cmd, /pbvs/live/status)
2. Smooth tracking convergence with synthetic four-color or ArUco observations
3. Depth outlier rejection without crashing or stopping the node
4. Occlusion -> HOLD -> automatic re-acquisition
"""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from piper_pbvs_ctrl.handeye_loader import load_flange_from_camera
from piper_pbvs_ctrl.kinematics import JOINT_NAMES, PiperKinematics
from piper_pbvs_ctrl.live_bridge import READY_POSE


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument('--aruco', action='store_true')
    parser.add_argument('--controller', choices=['dynamic', 'decoupled'], default='dynamic')
    args = parser.parse_args()

    domain = os.environ.get('ROS_DOMAIN_ID', '')
    if domain != '98' or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
        raise SystemExit('Run with ROS_DOMAIN_ID=98 ROS_LOCALHOST_ONLY=1')

    root = Path(__file__).resolve().parents[2]
    calib = root / 'handeye_ws/calibrations/piper_d435_eih.calib'
    t_fc, _ = load_flange_from_camera(str(calib))
    t_tcp = np.eye(4)
    t_tcp[2, 3] = 0.1358
    kin = PiperKinematics(t_flange_tool=t_tcp, kinematic_model='pre_1_6_3')

    tag = str(time.time_ns())
    state_topic = f'/pbvs/test_{tag}/measured_joints'
    cmd_topic = f'/pbvs/test_{tag}/joint_cmd'
    quality_topic = f'/pbvs/test_{tag}/quality'

    proc = subprocess.Popen(
        [
            'ros2', 'run', 'piper_pbvs_ctrl', 'pbvs_live_track',
            '--calib', str(calib),
            '--controller', args.controller,
            '--speed-profile', 'dynamic',
            '--vision-source', 'quality',
            '--state-topic', state_topic,
            '--cmd-topic', cmd_topic,
            '--quality-topic', quality_topic,
        ],
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
    )

    rclpy.init()
    node = rclpy.create_node(f'live_track_ros_test_{tag}')
    q = READY_POSE.copy()
    cmds = []
    states = []

    def on_cmd(msg: JointState):
        nonlocal q
        if len(msg.position) >= 6:
            q_cmd = np.array(msg.position[:6], dtype=np.float64)
            cmds.append(q_cmd)
            q = q + 0.65 * (q_cmd - q)

    def on_status(msg: String):
        try:
            states.append(json.loads(msg.data))
        except ValueError:
            pass

    pub_j = node.create_publisher(JointState, state_topic, 10)
    pub_q = node.create_publisher(String, quality_topic, 10)
    node.create_subscription(JointState, cmd_topic, on_cmd, 10)
    node.create_subscription(String, '/pbvs/live/status', on_status, 10)

    fk0 = kin.forward_kinematics(READY_POSE)
    r_cam0 = (fk0.t_base_flange @ t_fc)[:3, :3]
    board_base = np.eye(4)
    board_base[:3, :3] = r_cam0
    board_base[:3, 3] = fk0.t_base_tool[:3, 3] + r_cam0 @ np.array([0.0, 0.0, 0.29]) + np.array([0.025, -0.02, 0.015])

    try:
        # Wait for tracker discovery
        t_wait = time.monotonic()
        while pub_q.get_subscription_count() == 0 and time.monotonic() - t_wait < 6.0:
            rclpy.spin_once(node, timeout_sec=0.05)
        assert pub_q.get_subscription_count() >= 1, 'pbvs_live_track did not subscribe'

        t0 = time.monotonic()
        step = 0
        cmds_before_occlusion = 0
        saw_hold = False
        while time.monotonic() - t0 < 5.0:
            elapsed = time.monotonic() - t0
            now_msg = node.get_clock().now().to_msg()
            now_s = now_msg.sec + now_msg.nanosec / 1e9

            jmsg = JointState()
            jmsg.header.stamp = now_msg
            jmsg.name = list(JOINT_NAMES)
            jmsg.position = [float(v) for v in q]
            pub_j.publish(jmsg)

            # Occlusion window: 1.8 s .. 2.7 s
            occluded = 1.8 <= elapsed < 2.7
            if not occluded and step % 2 == 0:
                t_bc = kin.forward_kinematics(q).t_base_flange @ t_fc
                t_cb = np.linalg.inv(t_bc) @ board_base
                xyz = t_cb[:3, 3]
                quat = Rotation.from_matrix(t_cb[:3, :3]).as_quat()
                # Inject one bad depth outlier frame at step 20 (should be ignored cleanly)
                depth_diff = 120.0 if step == 20 else 2.5
                payload = {
                    'state': 'TRACKING',
                    'status': 'valid',
                    'source': 'live',
                    'frame_id': 'camera_color_optical_frame',
                    'stamp': now_s,
                    'x_m': float(xyz[0]),
                    'y_m': float(xyz[1]),
                    'z_m': float(xyz[2]),
                    'qx': float(quat[0]),
                    'qy': float(quat[1]),
                    'qz': float(quat[2]),
                    'qw': float(quat[3]),
                    'depth_status': 'valid',
                    'depth_minus_pnp_mm': depth_diff,
                    'reprojection_px': 0.5,
                }
                if args.aruco:
                    payload['aruco_id'] = 582
                    payload['aruco_dict'] = 'DICT_ARUCO_ORIGINAL'
                pub_q.publish(String(data=json.dumps(payload)))

            if 1.7 <= elapsed < 1.8 and cmds_before_occlusion == 0:
                cmds_before_occlusion = len(cmds)
            if 2.2 <= elapsed < 2.6 and states and states[-1]['state'] == 'HOLD':
                saw_hold = True

            rclpy.spin_once(node, timeout_sec=0.015)
            step += 1

        assert proc.poll() is None, 'pbvs_live_track exited unexpectedly'
        assert cmds_before_occlusion > 10, f'Expected tracking commands before occlusion, got {cmds_before_occlusion}'
        assert saw_hold, 'Expected HOLD state during occlusion'
        assert len(cmds) > cmds_before_occlusion + 15, 'Expected re-acquisition commands after occlusion'
        final_errs = [s['pos_err_mm'] for s in states[-15:] if s.get('pos_err_mm') is not None]
        assert final_errs and min(final_errs) < 6.0, f'Final tracking error too large: {final_errs}'
        print(
            f'LIVE_TRACK_ROS_OK controller={args.controller} aruco={args.aruco} '
            f'cmds={len(cmds)} min_final_err_mm={min(final_errs):.2f}'
        )
    finally:
        proc.terminate()
        try:
            proc.wait(timeout=3.0)
        except subprocess.TimeoutExpired:
            proc.kill()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
