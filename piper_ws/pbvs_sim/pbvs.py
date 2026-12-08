"""Track the simulated four-corner target using YOLOv8-Pose, PnP and PBVS."""

import argparse
import csv
from collections import deque
from pathlib import Path
import signal
from threading import Lock, Thread
import time
import xml.etree.ElementTree as ET

from builtin_interfaces.msg import Duration
import cv2
from cv_bridge import CvBridge
import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image, JointState
from geometry_msgs.msg import PoseStamped
from tf2_ros import Buffer, TransformException, TransformListener
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from detector import Detector

from scene import DISTANCE, POINTS, TCP_OFFSET, TCP_STANDOFF, OPTICAL_ROTATION

JOINTS = [f"joint{i}" for i in range(1, 7)]
BASE = "base_link"
OPTICAL = "pbvs_camera_optical_frame"


def transform_pose(transform):
    p, q = transform.transform.translation, transform.transform.rotation
    return np.array([p.x, p.y, p.z]), Rotation.from_quat([q.x, q.y, q.z, q.w])


def pose_msg(position, rotation, header, frame):
    msg = PoseStamped()
    msg.header.stamp = header.stamp
    msg.header.frame_id = frame
    msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = position.tolist()
    (msg.pose.orientation.x, msg.pose.orientation.y,
     msg.pose.orientation.z, msg.pose.orientation.w) = rotation.as_quat().tolist()
    return msg


def limit_norm(vector, limit):
    return vector * min(1., limit / max(1e-9, np.linalg.norm(vector)))


def refine_corners(image, detection):
    """Find marker centers in the YOLO crop and associate them with its landmarks."""
    h, w = image.shape[:2]
    left, top, right, bottom = detection.box
    padding = max(12., .25 * max(right - left, bottom - top))
    x0, x1 = max(0, int(left - padding)), min(w, int(right + padding) + 1)
    y0, y1 = max(0, int(top - padding)), min(h, int(bottom + padding) + 1)
    if x1 <= x0 or y1 <= y0:
        return None
    crop = cv2.cvtColor(image[y0:y1, x0:x1], cv2.COLOR_BGR2HSV).astype(np.int16)
    refined = []
    for landmark, hue in zip(detection.corners, [0, 60, 109, 30]):
        dh = np.abs(crop[..., 0] - hue)
        mask = (np.minimum(dh, 180 - dh) <= 15) & (crop[..., 1] > 100) & (crop[..., 2] > 80)
        _, _, stats, centers = cv2.connectedComponentsWithStats(mask.astype(np.uint8))
        candidates = centers[1:][stats[1:, cv2.CC_STAT_AREA] >= 12] + [x0, y0]
        if not len(candidates):
            return None
        nearest = candidates[np.argmin(np.linalg.norm(candidates - landmark, axis=1))]
        if np.linalg.norm(nearest - landmark) > max(40., .65 * max(right - left, bottom - top)):
            return None
        refined.append(nearest)
    return np.array(refined, dtype=np.float64)


def estimate_pose(keypoints, camera_matrix, distortion, previous):
    if not cv2.isContourConvex(keypoints.astype(np.float32)) or abs(cv2.contourArea(keypoints.astype(np.float32))) < 150:
        return None
    found, rotations, translations, _ = cv2.solvePnPGeneric(
        POINTS, keypoints, camera_matrix, distortion, flags=cv2.SOLVEPNP_IPPE)
    if not found:
        return None
    solutions = []
    for rvec, tvec in zip(rotations, translations):
        rvec, tvec = cv2.solvePnPRefineLM(POINTS, keypoints, camera_matrix, distortion, rvec, tvec)
        rotation = Rotation.from_rotvec(rvec.ravel())
        position = tvec.ravel()
        if np.any((rotation.apply(POINTS) + position)[:, 2] <= 0):
            continue
        if rotation.apply([0, 0, 1])[2] < .35:
            continue
        projected, _ = cv2.projectPoints(POINTS, rvec, tvec, camera_matrix, distortion)
        residual = np.sqrt(np.mean(np.sum((projected.reshape(-1, 2) - keypoints) ** 2, axis=1)))
        if residual > 3.0:
            continue
        continuity = 0. if previous is None else .55 * (previous.inv() * rotation).magnitude()
        solutions.append((residual + continuity, position, rotation, residual))
    if not solutions:
        return None
    _, position, rotation, residual = min(solutions, key=lambda entry: entry[0])
    return position, rotation, residual


class Servo(Node):
    def __init__(self, args):
        super().__init__("piper_pbvs")
        self.args = args
        self.model = Detector(args.weights, args.conf)
        self.bridge = CvBridge()
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.frames = deque(maxlen=8)
        self.frame_lock = Lock()
        self.camera, self.joints = None, None
        self.frame_count = 0
        self.tf_wait = 0
        self.last_tf_error = ''
        self.target = None
        self.history = deque(maxlen=12)
        self.previous = None
        self.estimate_stamp = None
        self.processing_period = .15
        self.rejections = {}
        self.last_detection = None
        self.velocity = np.zeros(6)
        self.held = True
        self.valid_streak = 0
        self.logged_lost = False
        self.preview_written = False
        self.arm = ET.parse(Path(__file__).with_name("piper_camera.urdf")).getroot()
        origin = self.arm.find("joint[@name='pbvs_camera_mount']/origin")
        self.offset = TCP_OFFSET
        mount_r = Rotation.from_euler("xyz", np.fromstring(origin.get("rpy"), sep=" "))
        self.target_to_tcp = (mount_r * OPTICAL_ROTATION).inv()
        chain = [self.arm.find(f"joint[@name='{name}']") for name in JOINTS]
        self.chain = [
            (np.fromstring(j.find("origin").get("xyz"), sep=" "),
             Rotation.from_euler("xyz", np.fromstring(j.find("origin").get("rpy"), sep=" ")),
             np.fromstring(j.find("axis").get("xyz"), sep=" "))
            for j in chain
        ]
        limits = [j.find("limit") for j in chain]
        self.lower = np.array([float(l.get("lower")) for l in limits])
        self.upper = np.array([float(l.get("upper")) for l in limits])
        latest = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.image_sub = self.create_subscription(Image, args.image, self.set_image, latest)
        self.info_sub = self.create_subscription(CameraInfo, args.info, self.set_info, qos_profile_sensor_data)
        self.state_sub = self.create_subscription(JointState, "/joint_states", self.set_joints, latest)
        self.pose_pub = self.create_publisher(PoseStamped, "/pbvs/target_pose_base", 10)
        self.raw_pub = self.create_publisher(PoseStamped, "/pbvs/target_pose_camera", 10)
        self.command = self.create_publisher(JointTrajectory, "/arm_controller/joint_trajectory", 10)
        self.file = open(args.log, "w", newline="", buffering=1)
        self.csv = csv.writer(self.file)
        self.csv.writerow(["wall", "sim", "detected", "confidence", "reproj_px",
                           "target_x", "target_y", "target_z", "tx", "ty", "tz", "tw",
                           "tcp_x", "tcp_y", "tcp_z", "qx", "qy", "qz", "qw",
                           "position_error_m", "angle_error_deg", "commanded", "camera_sim"])

    def set_image(self, msg):
        with self.frame_lock:
            self.frame_count += 1
            self.frames.append(msg)

    def set_info(self, msg):
        self.camera = np.array(msg.k).reshape(3, 3), np.array(msg.d)

    def set_joints(self, msg):
        available = dict(zip(msg.name, msg.position))
        if all(j in available for j in JOINTS):
            self.joints = np.array([available[j] for j in JOINTS])

    def jacobian(self, angles):
        position = np.zeros(3)
        rotation = Rotation.identity()
        origins = np.empty((6, 3))
        axes = np.empty((6, 3))
        for i, (q, (offset, fixed, axis)) in enumerate(zip(angles, self.chain)):
            position += rotation.apply(offset)
            rotation = rotation * fixed
            origins[i] = position
            axes[i] = rotation.apply(axis)
            rotation = rotation * Rotation.from_rotvec(axis * q)
        camera = position + rotation.apply(self.offset)
        return np.vstack((np.cross(axes, camera - origins).T, axes.T))

    def publish(self, q, horizon):
        if not self.args.enable_motion:
            return False
        goal = JointTrajectory()
        goal.joint_names = JOINTS
        goal.points = [JointTrajectoryPoint(positions=q.tolist(),
                                           time_from_start=Duration(nanosec=int(horizon * 1e9)))]
        self.command.publish(goal)
        return True

    def hold_if_stale(self):
        if self.last_detection is not None and time.monotonic() - self.last_detection <= max(.65, min(4., 2.5 * self.processing_period)):
            return
        if not self.held and self.joints is not None:
            self.publish(np.clip(self.joints + self.velocity * .035, self.lower, self.upper), .15)
        self.held = True
        self.velocity.fill(0.)
        self.valid_streak = 0
        self.history.clear()
        self.target = None
        self.previous = None
        if self.last_detection is not None and not self.logged_lost:
            self.get_logger().warn("Target lost or stale. Holding.")
            self.logged_lost = True

    def cycle(self):
        with self.frame_lock:
            frames = tuple(self.frames)
        if not frames or self.camera is None or self.joints is None:
            return
        for image_msg in reversed(frames):
            stamp = Time.from_msg(image_msg.header.stamp)
            if self.estimate_stamp is not None and stamp <= self.estimate_stamp:
                return
            try:
                observed = transform_pose(self.buffer.lookup_transform(BASE, image_msg.header.frame_id, stamp))
                latest = self.buffer.lookup_transform(BASE, "piper_tcp", Time())
                current = transform_pose(latest)
                camera_sec = Time.from_msg(latest.header.stamp).nanoseconds / 1e9
                break
            except TransformException as error:
                self.last_tf_error = str(error)
                self.tf_wait += 1
        else:
            return
        self.estimate_stamp = stamp
        image = self.bridge.imgmsg_to_cv2(image_msg, "bgr8")
        processing_start = time.monotonic()
        detection = self.model.predict(image)
        elapsed = time.monotonic() - processing_start
        self.processing_period = .7 * self.processing_period + .3 * elapsed
        now = time.monotonic()
        sec = stamp.nanoseconds / 1e9

        def missing(reason='pnp_rejected'):
            self.rejections[reason] = self.rejections.get(reason, 0) + 1
            if self.held:
                self.valid_streak = 0
            camera_p, camera_r = current
            self.csv.writerow([now, sec, 0] + [""] * 9 +
                              [*camera_p, *camera_r.as_quat(), "", "", 0, camera_sec])
            self.hold_if_stale()

        if detection is None or detection.corners.shape != (4, 2):
            return missing('no_detection')
        refined = refine_corners(image, detection)
        if refined is None:
            return missing('corner_refinement')
        try:
            measurement = estimate_pose(refined, *self.camera, self.previous)
        except cv2.error:
            return missing()
        if measurement is None:
            return missing()

        local_p, local_r, reproj = measurement
        self.previous = local_r
        capture_p, capture_r = observed
        raw_p, raw_r = capture_p + capture_r.apply(local_p), capture_r * local_r
        if self.target is not None and (self.target[1].inv() * raw_r).magnitude() > np.deg2rad(8):
            return missing()
        self.pose_pub.publish(pose_msg(raw_p, raw_r, image_msg.header, BASE))
        self.raw_pub.publish(pose_msg(local_p, local_r, image_msg.header, image_msg.header.frame_id))
        if self.history and np.linalg.norm(raw_p - self.history[-1][1]) > .028:
            self.history.clear()
        self.history.append((sec, raw_p))
        recent = [(t, p) for t, p in self.history if sec - t <= .37]
        goal_p = raw_p
        target_velocity = np.zeros(3)
        if len(recent) >= 3 and recent[-1][0] - recent[0][0] >= .10:
            times = np.array([t for t, _ in recent])
            positions = np.array([p for _, p in recent])
            dt_fit = times - times.mean()
            target_velocity = limit_norm(dt_fit @ positions / (dt_fit @ dt_fit), .135)
            goal_p = positions.mean(axis=0) + target_velocity * (sec - times.mean())
        if self.target is None:
            goal_r = raw_r
        else:
            old_time, old_r = self.target
            alpha = 1. - np.exp(-max(.005, sec - old_time) / .8)
            goal_r = old_r * Rotation.from_rotvec(alpha * (old_r.inv() * raw_r).as_rotvec())
        self.target = sec, goal_r
        self.valid_streak += 1
        ready = self.valid_streak >= 2
        if self.logged_lost and ready:
            self.get_logger().info("Target reacquired")
            self.logged_lost = False
        dt = .08 if self.last_detection is None else np.clip(camera_sec - sec + self.processing_period, .025, .5)
        self.last_detection = now
        self.held = not ready

        camera_p, camera_r = current
        prediction = np.clip(camera_sec - sec, 0., .16)
        position_error = goal_p + target_velocity * prediction - goal_r.apply([0, 0, TCP_STANDOFF]) - camera_p
        angle_error = (goal_r * self.target_to_tcp * camera_r.inv()).as_rotvec()
        twist = np.r_[limit_norm(1.8 * position_error + .8 * target_velocity, .18),
                      limit_norm(1.5 * angle_error, .75)]
        joints = self.joints
        jac = self.jacobian(joints)
        # Balance translational metres and angular radians in the damped inverse.
        weights = np.diag([1., 1., 1., .20, .20, .20])
        weighted = weights @ jac
        velocity = weighted.T @ np.linalg.solve(weighted @ weighted.T + .014 ** 2 * np.eye(6),
                                                weights @ twist)
        velocity = np.clip(velocity, -1.10, 1.10)
        velocity = np.clip(velocity, self.velocity - 4. * dt, self.velocity + 4. * dt)
        self.velocity = velocity
        horizon = float(np.clip(1.3 * self.processing_period, .16, .65))
        q = np.clip(joints + horizon * velocity, self.lower, self.upper)
        commanded = ready and self.publish(q, horizon)
        confidence = detection.confidence
        if self.args.preview and not self.preview_written:
            preview = image.copy()
            left, top, right, bottom = detection.box.astype(int)
            cv2.rectangle(preview, (left, top), (right, bottom), (246, 240, 220), 1)
            for i, (x, y) in enumerate(np.round(refined).astype(int)):
                cv2.circle(preview, (x, y), 4, (246, 240, 220), 1)
                cv2.putText(preview, str(i + 1), (x + 5, y - 5), cv2.FONT_HERSHEY_SIMPLEX,
                            .45, (246, 240, 220), 1, cv2.LINE_AA)
            cv2.putText(preview, f"YOLOv8-Pose {confidence:.2f} | PnP {reproj:.2f} px",
                        (8, 20), cv2.FONT_HERSHEY_SIMPLEX, .48, (246, 240, 220), 1, cv2.LINE_AA)
            self.preview_written = cv2.imwrite(self.args.preview, preview)
        self.csv.writerow([now, sec, 1, confidence, reproj, *raw_p, *raw_r.as_quat(),
                           *camera_p, *camera_r.as_quat(), np.linalg.norm(position_error),
                           np.degrees(np.linalg.norm(angle_error)), int(commanded), camera_sec])

    def close(self):
        if not self.held and self.joints is not None:
            self.publish(np.clip(self.joints, self.lower, self.upper), .12)
        self.get_logger().info(f"Images received: {self.frame_count}; TF waits: {self.tf_wait}; "
                               f"last TF wait: {self.last_tf_error}; rejections: {self.rejections}; "
                               f"inference EMA: {self.processing_period:.3f}s")
        self.file.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--weights", default="runs/target_pretrained/weights/best.onnx")
    parser.add_argument("--image", default="/pbvs/camera/image_raw")
    parser.add_argument("--info", default="/pbvs/camera/camera_info")
    parser.add_argument("--log", default="pbvs.csv")
    parser.add_argument("--preview")
    parser.add_argument("--conf", type=float, default=.25)
    parser.add_argument("--seconds", type=float, default=30.)
    parser.add_argument("--enable-motion", action="store_true")
    args = parser.parse_args()
    if args.weights.endswith(".pt"):
        import torch
        torch.set_num_threads(2)
        torch.set_num_interop_threads(1)
    cv2.setNumThreads(1)
    shutdown = False

    def stop(signum, frame):
        nonlocal shutdown
        shutdown = True

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    servo = Servo(args)
    executor = SingleThreadedExecutor()
    executor.add_node(servo)
    worker = Thread(target=executor.spin, daemon=True)
    worker.start()
    try:
        end = time.monotonic() + args.seconds
        while not shutdown and time.monotonic() < end and rclpy.ok():
            servo.hold_if_stale()
            servo.cycle()
            time.sleep(.005)
    finally:
        if rclpy.ok():
            servo.close()
            time.sleep(.05)
        executor.shutdown(timeout_sec=3.)
        worker.join(timeout=3.)
        servo.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
