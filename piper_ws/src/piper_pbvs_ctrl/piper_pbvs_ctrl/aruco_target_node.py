"""ROS 2 ArUco marker 6D pose detector publishing /hole_pose_in_camera for PBVS testing."""
from __future__ import annotations

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image


class ArucoTargetNode(Node):
    def __init__(self) -> None:
        super().__init__('aruco_target_node')

        self.declare_parameter('image_topic', '/camera/color/image_raw')
        self.declare_parameter('camera_info_topic', '/camera/color/camera_info')
        self.declare_parameter('pose_topic', '/hole_pose_in_camera')
        self.declare_parameter('debug_image_topic', '/aruco/debug_image')
        self.declare_parameter('aruco_dict', 'DICT_ARUCO_ORIGINAL')
        self.declare_parameter('target_id', 582)
        self.declare_parameter('marker_size_m', 0.05)  # Measure black square side length in meters
        self.declare_parameter('pose_lpf_alpha', 0.35)  # 0<alpha<=1, smaller = smoother
        self.declare_parameter('publish_debug_every_n', 2)  # Decimate debug image to keep high FPS

        dict_name = str(self.get_parameter('aruco_dict').value)
        if not hasattr(cv2.aruco, dict_name):
            raise ValueError(f'Unknown ArUco dictionary: {dict_name}')
        self._dict = cv2.aruco.Dictionary_get(getattr(cv2.aruco, dict_name))
        self._params = cv2.aruco.DetectorParameters_create()
        self._params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX

        self._target_id = int(self.get_parameter('target_id').value)
        self._marker_size = float(self.get_parameter('marker_size_m').value)
        half = self._marker_size / 2.0
        # Marker corners in marker frame (Z pointing out of marker toward camera)
        self._obj_pts = np.array([
            [-half,  half, 0.0],
            [ half,  half, 0.0],
            [ half, -half, 0.0],
            [-half, -half, 0.0],
        ], dtype=np.float64)

        self._bridge = CvBridge()
        self._k: np.ndarray | None = None
        self._d: np.ndarray | None = None
        self._alpha = float(np.clip(self.get_parameter('pose_lpf_alpha').value, 0.05, 1.0))
        self._debug_every_n = max(1, int(self.get_parameter('publish_debug_every_n').value))
        self._frame_count = 0
        self._filt_t: np.ndarray | None = None
        self._filt_q: np.ndarray | None = None
        self._last_seen_ns: int = 0

        self.create_subscription(
            CameraInfo,
            str(self.get_parameter('camera_info_topic').value),
            self._on_info,
            10,
        )
        self.create_subscription(
            Image,
            str(self.get_parameter('image_topic').value),
            self._on_image,
            10,
        )
        self._pose_pub = self.create_publisher(
            PoseStamped,
            str(self.get_parameter('pose_topic').value),
            10,
        )
        self._debug_pub = self.create_publisher(
            Image,
            str(self.get_parameter('debug_image_topic').value),
            10,
        )
        self.get_logger().info(
            f'ArucoTargetNode started: dict={dict_name}, target_id={self._target_id}, '
            f'marker_size={self._marker_size * 1000:.1f} mm'
        )

    def _on_info(self, msg: CameraInfo) -> None:
        self._k = np.array(msg.k, dtype=np.float64).reshape(3, 3)
        self._d = np.array(msg.d, dtype=np.float64)

    def _on_image(self, msg: Image) -> None:
        if self._k is None or self._d is None:
            return
        self._frame_count += 1
        frame = self._bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = cv2.aruco.detectMarkers(gray, self._dict, parameters=self._params)

        publish_dbg = (self._frame_count % self._debug_every_n == 0)
        debug = frame.copy() if publish_dbg else None
        now_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec

        if ids is not None:
            if publish_dbg:
                cv2.aruco.drawDetectedMarkers(debug, corners, ids)
            for idx, marker_id in enumerate(ids.flatten()):
                if self._target_id >= 0 and int(marker_id) != self._target_id:
                    continue
                img_pts = corners[idx].reshape(4, 2).astype(np.float64)
                ok, rvec, tvec = cv2.solvePnP(
                    self._obj_pts,
                    img_pts,
                    self._k,
                    self._d,
                    flags=cv2.SOLVEPNP_IPPE_SQUARE,
                )
                if not ok or float(tvec[2, 0]) <= 0.02:
                    continue

                raw_t = tvec.ravel().astype(np.float64)
                rot_mat, _ = cv2.Rodrigues(rvec)
                raw_q = Rotation.from_matrix(rot_mat).as_quat()

                # Reset filter if target was lost for > 0.5 s
                if self._filt_t is None or (now_ns - self._last_seen_ns) > 500_000_000:
                    self._filt_t = raw_t
                    self._filt_q = raw_q
                else:
                    a = self._alpha
                    self._filt_t = (1.0 - a) * self._filt_t + a * raw_t
                    # Ensure shortest quaternion hemisphere before blending
                    if float(np.dot(self._filt_q, raw_q)) < 0.0:
                        raw_q = -raw_q
                    blended = (1.0 - a) * self._filt_q + a * raw_q
                    self._filt_q = blended / max(float(np.linalg.norm(blended)), 1e-9)
                self._last_seen_ns = now_ns

                pose_msg = PoseStamped()
                pose_msg.header = msg.header
                pose_msg.pose.position.x = float(self._filt_t[0])
                pose_msg.pose.position.y = float(self._filt_t[1])
                pose_msg.pose.position.z = float(self._filt_t[2])
                pose_msg.pose.orientation.x = float(self._filt_q[0])
                pose_msg.pose.orientation.y = float(self._filt_q[1])
                pose_msg.pose.orientation.z = float(self._filt_q[2])
                pose_msg.pose.orientation.w = float(self._filt_q[3])
                self._pose_pub.publish(pose_msg)

                if publish_dbg:
                    cv2.drawFrameAxes(debug, self._k, self._d, rvec, tvec, self._marker_size * 0.6)
                    txt = f'ID {marker_id} xyz=({self._filt_t[0]*1000:.0f}, {self._filt_t[1]*1000:.0f}, {self._filt_t[2]*1000:.0f}) mm'
                    cv2.putText(debug, txt, (12, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
                break

        if publish_dbg:
            h, w = debug.shape[:2]
            cx, cy = w // 2, h // 2
            cv2.line(debug, (cx - 25, cy), (cx + 25, cy), (0, 255, 255), 2)
            cv2.line(debug, (cx, cy - 25), (cx, cy + 25), (0, 255, 255), 2)
            cv2.circle(debug, (cx, cy), 6, (0, 255, 255), 1)
            dbg_msg = self._bridge.cv2_to_imgmsg(debug, encoding='bgr8')
            dbg_msg.header = msg.header
            self._debug_pub.publish(dbg_msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ArucoTargetNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
