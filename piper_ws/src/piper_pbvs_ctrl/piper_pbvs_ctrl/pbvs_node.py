"""ROS 2 Position-Based Visual Servoing (PBVS) node for AgileX PiPER."""
from __future__ import annotations

import json
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from rclpy.node import Node
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from tf2_ros import StaticTransformBroadcaster

from .handeye_loader import load_flange_from_camera, make_transform
from .kinematics import JOINT_NAMES, PiperKinematics
from .pbvs_controller import PBVSConfig, PBVSController


def _pose_msg_to_matrix(pose) -> np.ndarray:
    t = np.eye(4, dtype=np.float64)
    t[:3, :3] = Rotation.from_quat([
        pose.orientation.x,
        pose.orientation.y,
        pose.orientation.z,
        pose.orientation.w,
    ]).as_matrix()
    t[:3, 3] = [pose.position.x, pose.position.y, pose.position.z]
    return t


def _matrix_to_transform_stamped(mat: np.ndarray, parent: str, child: str, stamp) -> TransformStamped:
    msg = TransformStamped()
    msg.header.stamp = stamp
    msg.header.frame_id = parent
    msg.child_frame_id = child
    msg.transform.translation.x = float(mat[0, 3])
    msg.transform.translation.y = float(mat[1, 3])
    msg.transform.translation.z = float(mat[2, 3])
    q = Rotation.from_matrix(mat[:3, :3]).as_quat()
    msg.transform.rotation.x = float(q[0])
    msg.transform.rotation.y = float(q[1])
    msg.transform.rotation.z = float(q[2])
    msg.transform.rotation.w = float(q[3])
    return msg


class PiperPBVSNode(Node):
    def __init__(self) -> None:
        super().__init__('piper_pbvs_node')

        # Topics & frames
        self.declare_parameter('joint_state_topic', '/pbvs/plant/measured')
        self.declare_parameter('joint_cmd_topic', '/pbvs/plant/reference')
        self.declare_parameter('hole_pose_topic', '/hole_pose_in_camera')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('flange_source_frame', 'link6')
        self.declare_parameter('flange_frame', 'flange')
        self.declare_parameter('camera_frame', 'camera_color_optical_frame')

        # Hand-eye calibration & tool offset
        self.declare_parameter('handeye_calibration_file', '')
        self.declare_parameter('handeye_method', 'AUTO')
        self.declare_parameter('handeye_xyz_m', [0.0, -0.05, 0.04])
        self.declare_parameter('handeye_rpy_rad', [0.0, 0.0, 0.0])
        self.declare_parameter('tool_offset_xyz_m', [0.0, 0.0, 0.1358])
        self.declare_parameter('tool_offset_rpy_rad', [0.0, 0.0, 0.0])
        self.declare_parameter('align_camera_center', False)
        self.declare_parameter('hole_standoff_z_m', 0.0)
        self.declare_parameter('hole_standoff_rpy_rad', [0.0, 0.0, 0.0])

        # Control loop parameters
        self.declare_parameter('control_rate_hz', 30.0)
        self.declare_parameter('max_joint_vel_scale', 0.45)
        self.declare_parameter('kp_pos_far', 2.8)
        self.declare_parameter('kp_pos_near', 1.8)
        self.declare_parameter('kp_rot_far', 2.6)
        self.declare_parameter('kp_rot_near', 1.7)
        self.declare_parameter('max_lin_vel', 0.25)
        self.declare_parameter('max_ang_vel', 1.0)
        self.declare_parameter('enable_control', False)

        # Load hand-eye calibration
        calib_file = str(self.get_parameter('handeye_calibration_file').value)
        calib_method = str(self.get_parameter('handeye_method').value)
        fallback_xyz = list(self.get_parameter('handeye_xyz_m').value)
        fallback_rpy = list(self.get_parameter('handeye_rpy_rad').value)
        t_flange_cam, calib_src = load_flange_from_camera(
            candidates_json_path=calib_file,
            method=calib_method,
            fallback_xyz_m=fallback_xyz,
            fallback_rpy_rad=fallback_rpy,
        )
        self.get_logger().info(f'Loaded T_flange_camera from {calib_src}')

        if bool(self.get_parameter('align_camera_center').value):
            t_flange_tool = t_flange_cam.copy()
            self.get_logger().info('align_camera_center=True: locking target to camera optical center')
        else:
            t_flange_tool = make_transform(
                list(self.get_parameter('tool_offset_xyz_m').value),
                list(self.get_parameter('tool_offset_rpy_rad').value),
            )
        self.kin = PiperKinematics(
            t_flange_tool=t_flange_tool,
            max_joint_vel_scale=float(self.get_parameter('max_joint_vel_scale').value),
        )

        cfg = PBVSConfig(
            kp_pos_far=float(self.get_parameter('kp_pos_far').value),
            kp_pos_near=float(self.get_parameter('kp_pos_near').value),
            kp_rot_far=float(self.get_parameter('kp_rot_far').value),
            kp_rot_near=float(self.get_parameter('kp_rot_near').value),
            max_lin_vel=float(self.get_parameter('max_lin_vel').value),
            max_ang_vel=float(self.get_parameter('max_ang_vel').value),
            hole_to_desired_tool_xyz=(0.0, 0.0, float(self.get_parameter('hole_standoff_z_m').value)),
            hole_to_desired_tool_rpy=tuple(float(x) for x in self.get_parameter('hole_standoff_rpy_rad').value),
        )
        self.controller = PBVSController(self.kin, t_flange_cam, cfg)

        # Publish static TFs: link6 -> flange (for handeye_calibrate.py compatibility) and flange -> camera
        self._static_tf = StaticTransformBroadcaster(self)
        now_msg = self.get_clock().now().to_msg()
        tf_flange = _matrix_to_transform_stamped(
            np.eye(4),
            str(self.get_parameter('flange_source_frame').value),
            str(self.get_parameter('flange_frame').value),
            now_msg,
        )
        tf_cam = _matrix_to_transform_stamped(
            t_flange_cam,
            str(self.get_parameter('flange_frame').value),
            str(self.get_parameter('camera_frame').value),
            now_msg,
        )
        self._static_tf.sendTransform([tf_flange, tf_cam])

        # Internal state
        self._q_current: np.ndarray | None = None
        self._gripper_pos: float = 0.0
        self._last_tick_s: float = time.monotonic()
        self._rate_hz = float(self.get_parameter('control_rate_hz').value)
        self._enable_control = bool(self.get_parameter('enable_control').value)
        self._base_frame = str(self.get_parameter('base_frame').value)

        # ROS interfaces
        self.create_subscription(
            JointState,
            str(self.get_parameter('joint_state_topic').value),
            self._on_joint_state,
            10,
        )
        self.create_subscription(
            PoseStamped,
            str(self.get_parameter('hole_pose_topic').value),
            self._on_hole_pose,
            10,
        )
        if self.get_parameter('joint_cmd_topic').value != '/pbvs/plant/reference' or self.resolve_topic_name('/pbvs/plant/reference') != '/pbvs/plant/reference':
            raise ValueError('Legacy output restricted to isolated numerical plant')
        self._joint_pub = self.create_publisher(
            JointState,
            str(self.get_parameter('joint_cmd_topic').value),
            10,
        )
        self._status_pub = self.create_publisher(String, '/pbvs/status', 10)
        self._target_pub = self.create_publisher(PoseStamped, '/pbvs/target_pose_base', 10)

        self.create_timer(1.0 / max(self._rate_hz, 1.0), self._on_timer)
        self.get_logger().info(f'PiperPBVSNode started at {self._rate_hz:.1f} Hz')

    def _on_joint_state(self, msg: JointState) -> None:
        name_to_pos = dict(zip(msg.name, msg.position))
        if all(n in name_to_pos for n in JOINT_NAMES):
            self._q_current = np.array([name_to_pos[n] for n in JOINT_NAMES], dtype=np.float64)
            if 'joint7' in name_to_pos:
                self._gripper_pos = float(name_to_pos['joint7'])
            elif 'gripper' in name_to_pos:
                self._gripper_pos = float(name_to_pos['gripper'])
        elif len(msg.position) >= 6:
            self._q_current = np.array(msg.position[:6], dtype=np.float64)
            if len(msg.position) >= 7:
                self._gripper_pos = float(msg.position[6])

    def _on_hole_pose(self, msg: PoseStamped) -> None:
        if self._q_current is None:
            return
        t_cam_hole = _pose_msg_to_matrix(msg.pose)
        t_base_target = self.controller.update_visual_observation(
            self._q_current, t_cam_hole, time.monotonic()
        )
        out = PoseStamped()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = self._base_frame
        out.pose.position.x = float(t_base_target[0, 3])
        out.pose.position.y = float(t_base_target[1, 3])
        out.pose.position.z = float(t_base_target[2, 3])
        q = Rotation.from_matrix(t_base_target[:3, :3]).as_quat()
        out.pose.orientation.x = float(q[0])
        out.pose.orientation.y = float(q[1])
        out.pose.orientation.z = float(q[2])
        out.pose.orientation.w = float(q[3])
        self._target_pub.publish(out)

    def _on_timer(self) -> None:
        now_s = time.monotonic()
        dt = now_s - self._last_tick_s
        self._last_tick_s = now_s
        if self._q_current is None:
            return

        step = self.controller.compute_step(self._q_current, now_s, dt)

        if self._enable_control and step.state.value != 'IDLE':
            cmd = JointState()
            cmd.header.stamp = self.get_clock().now().to_msg()
            cmd.name = JOINT_NAMES + ['gripper']
            cmd.position = [float(x) for x in step.q_cmd] + [self._gripper_pos]
            self._joint_pub.publish(cmd)

        status = {
            'state': step.state.value,
            'pos_err_mm': None if np.isnan(step.pos_err_m) else round(step.pos_err_m * 1000.0, 3),
            'rot_err_deg': None if np.isnan(step.rot_err_deg) else round(step.rot_err_deg, 3),
            'sigma_min': round(step.min_singular_value, 4),
            'loop_hz': round(1.0 / max(dt, 1e-4), 1),
        }
        s_msg = String()
        s_msg.data = json.dumps(status)
        self._status_pub.publish(s_msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PiperPBVSNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
