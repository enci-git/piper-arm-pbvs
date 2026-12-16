"""Lightweight closed-loop kinematics & virtual pin-hole simulator for PiPER PBVS testing."""
from __future__ import annotations

import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState

from .handeye_loader import make_transform
from .kinematics import JOINT_NAMES, PiperKinematics


class PiperSimPlantNode(Node):
    def __init__(self) -> None:
        super().__init__('piper_sim_plant_node')

        self.declare_parameter('initial_joints', [0.0, 1.45, -1.35, 0.0, 0.78, 0.0])
        self.declare_parameter('handeye_xyz_m', [0.0, -0.05, 0.04])
        self.declare_parameter('handeye_rpy_rad', [0.0, 0.0, 0.0])
        self.declare_parameter('tool_offset_xyz_m', [0.0, 0.0, 0.1358])
        self.declare_parameter('tool_offset_rpy_rad', [0.0, 0.0, 0.0])
        self.declare_parameter('target_offset_xyz_m', [0.04, -0.03, 0.02])
        self.declare_parameter('target_offset_rpy_deg', [10.0, -10.0, 8.0])
        self.declare_parameter('target_velocity_m_s', [0.0, 0.0, 0.0])
        self.declare_parameter('noise_pos_std_m', 0.0005)
        self.declare_parameter('noise_rot_std_deg', 0.2)
        self.declare_parameter('dropout_start_s', -1.0)
        self.declare_parameter('dropout_duration_s', 0.0)
        self.declare_parameter('camera_fps', 30.0)

        self._q = np.array(self.get_parameter('initial_joints').value, dtype=np.float64)
        self._q_target = self._q.copy()

        self._t_flange_cam = make_transform(
            list(self.get_parameter('handeye_xyz_m').value),
            list(self.get_parameter('handeye_rpy_rad').value),
        )
        t_flange_tool = make_transform(
            list(self.get_parameter('tool_offset_xyz_m').value),
            list(self.get_parameter('tool_offset_rpy_rad').value),
        )
        self._kin = PiperKinematics(t_flange_tool=t_flange_tool)

        # Place virtual hole relative to initial tool pose so it is guaranteed reachable
        init_tool = self._kin.forward_kinematics(self._q).t_base_tool
        offset_xyz = np.array(self.get_parameter('target_offset_xyz_m').value, dtype=np.float64)
        offset_rpy = np.deg2rad(self.get_parameter('target_offset_rpy_deg').value)
        t_offset = make_transform(offset_xyz, offset_rpy)
        self._hole_init = init_tool @ t_offset

        self._target_vel = np.array(self.get_parameter('target_velocity_m_s').value, dtype=np.float64)
        self._noise_p = float(self.get_parameter('noise_pos_std_m').value)
        self._noise_r = np.deg2rad(float(self.get_parameter('noise_rot_std_deg').value))
        self._dropout_start = float(self.get_parameter('dropout_start_s').value)
        self._dropout_dur = float(self.get_parameter('dropout_duration_s').value)
        self._rng = np.random.default_rng(42)
        self._t0 = time.monotonic()

        self.create_subscription(JointState, '/pbvs/plant/reference', self._on_cmd, 10)
        self._joint_pub = self.create_publisher(JointState, '/pbvs/plant/measured', 10)
        self._hole_pub = self.create_publisher(PoseStamped, '/hole_pose_in_camera', 10)

        self.create_timer(0.01, self._on_sim_step)  # 100 Hz plant
        fps = float(self.get_parameter('camera_fps').value)
        self.create_timer(1.0 / max(fps, 1.0), self._on_camera_tick)
        self.get_logger().info('PiperSimPlantNode started (100 Hz plant)')

    def _on_cmd(self, msg: JointState) -> None:
        if len(msg.position) >= 6:
            self._q_target = self._kin.clamp_joints(np.array(msg.position[:6], dtype=np.float64))

    def _on_sim_step(self) -> None:
        # First-order actuator dynamics (tau = 0.03 s)
        alpha = 0.01 / (0.03 + 0.01)
        self._q = self._kin.clamp_joints(self._q + alpha * (self._q_target - self._q))

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = JOINT_NAMES + ['joint7']
        msg.position = [float(x) for x in self._q] + [0.0]
        self._joint_pub.publish(msg)

    def _on_camera_tick(self) -> None:
        elapsed = time.monotonic() - self._t0
        if self._dropout_start >= 0.0 and self._dropout_start <= elapsed < (self._dropout_start + self._dropout_dur):
            return

        t_base_hole = self._hole_init.copy()
        t_base_hole[:3, 3] += self._target_vel * elapsed

        t_base_flange = self._kin.forward_kinematics(self._q).t_base_flange
        t_base_cam = t_base_flange @ self._t_flange_cam
        t_cam_hole = np.linalg.inv(t_base_cam) @ t_base_hole

        # Add realistic vision measurement noise
        noisy_p = t_cam_hole[:3, 3] + self._rng.normal(0.0, self._noise_p, size=3)
        noisy_r = t_cam_hole[:3, :3] @ Rotation.from_rotvec(self._rng.normal(0.0, self._noise_r, size=3)).as_matrix()
        q = Rotation.from_matrix(noisy_r).as_quat()

        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'camera_color_optical_frame'
        msg.pose.position.x = float(noisy_p[0])
        msg.pose.position.y = float(noisy_p[1])
        msg.pose.position.z = float(noisy_p[2])
        msg.pose.orientation.x = float(q[0])
        msg.pose.orientation.y = float(q[1])
        msg.pose.orientation.z = float(q[2])
        msg.pose.orientation.w = float(q[3])
        self._hole_pub.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PiperSimPlantNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
