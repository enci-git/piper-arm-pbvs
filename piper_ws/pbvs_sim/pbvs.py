"""Track the simulated four-corner target using YOLOv8-Pose, PnP and PBVS."""

import argparse
import csv
import os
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
from piper_pbvs_ctrl.tracking import (
    fit_motion, joint_velocity, limit_norm, observe, periodic_motion, rotation_count, tracking_twist,
)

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
    # IPPE may return two NaN solutions for a fronto-parallel board.
    if not found or not any(np.isfinite(r).all() and np.isfinite(t).all()
                            for r, t in zip(rotations, translations)):
        ok, r, t = cv2.solvePnP(POINTS, keypoints, camera_matrix, distortion,
                                flags=cv2.SOLVEPNP_ITERATIVE)
        if not ok:
            return None
        rotations, translations = (r,), (t,)
    solutions = []
    for rvec, tvec in zip(rotations, translations):
        if not np.isfinite(rvec).all() or not np.isfinite(tvec).all():
            continue
        rvec, tvec = cv2.solvePnPRefineLM(POINTS, keypoints, camera_matrix, distortion, rvec, tvec)
        if not np.isfinite(rvec).all() or not np.isfinite(tvec).all():
            continue
        rotation = Rotation.from_rotvec(rvec.ravel())
        position = tvec.ravel()
        if np.any((rotation.apply(POINTS) + position)[:, 2] <= 0):
            continue
        if rotation.apply([0, 0, 1])[2] < .35:
            continue
        projected, _ = cv2.projectPoints(POINTS, rvec, tvec, camera_matrix, distortion)
        residual = np.sqrt(np.mean(np.sum((projected.reshape(-1, 2) - keypoints) ** 2, axis=1)))
        if not np.isfinite(residual) or residual > 3.0:
            continue
        continuity = 0. if previous is None else .55 * (previous.inv() * rotation).magnitude()
        solutions.append((residual + continuity, position, rotation, residual))
    if not solutions:
        return None
    _, position, rotation, residual = min(solutions, key=lambda entry: entry[0])
    return position, rotation, residual


class PanelFilter:
    """Keep a visual anchor while the panel target is stationary."""

    def __init__(self):
        self.anchor = None
        self.turns = deque(maxlen=24)

    def predict_rotation(self, sec, raw, filtered):
        """Fit local angular motion from camera observations only, in panel mode."""
        if self.turns and not 0 < sec - self.turns[-1][0] < .15:
            self.turns.clear()
        self.turns.append((sec, raw))
        while sec - self.turns[0][0] > .38:
            self.turns.popleft()
        if len(self.turns) < 7 or sec - self.turns[0][0] < .23:
            return filtered
        t = np.array([stamp - sec for stamp, _ in self.turns])
        rv = (filtered.inv() * Rotation.concatenate([r for _, r in self.turns])).as_rotvec()
        # Reject isolated PnP outliers before extrapolating. Tilt changes the
        # hover point too, so give it a shorter lead than in-plane turns.
        dt = t - t.mean()
        half = len(t) // 2
        rate = np.median((rv[half:] - rv[:-half]) / (t[half:] - t[:-half])[:, None], axis=0)
        residual = rv - dt[:, None] * rate
        center = np.median(residual, axis=0)
        noise = np.median(abs(residual - center), axis=0)
        # A stationary board can show sub-degree PnP tilt jitter. Require
        # coherent motion across the window before moving the hover offset.
        evidence = abs(rate) * np.ptp(t) - 3*noise
        confidence = np.clip((evidence - np.deg2rad([.55, .55, .15])) /
                             np.deg2rad([.65, .65, .35]), 0., 1.)
        if self.anchor is not None:
            confidence[:2] = 0.
        prediction = center + (np.array([.15, .15, .32]) - t.mean()) * rate
        correction = confidence * np.clip(prediction, -np.deg2rad(9), np.deg2rad(9))
        return filtered * Rotation.from_rotvec(correction)

    def estimate(self, history, rotation):
        sec = history[-1][0]
        recent = [(t, p) for t, p in history if sec - t <= .28]
        xyz = np.array([p for _, p in recent])
        center = np.median(xyz[-3:], axis=0)
        if self.anchor is not None:
            point, orientation = self.anchor
            if (np.linalg.norm(center - point) > .0025 or
                    (orientation.inv() * rotation).magnitude() > np.deg2rad(1.5)):
                self.anchor = None
        elif len(recent) >= 6 and sec - recent[0][0] >= .2:
            # Use two robust centroids so one noisy PnP sample cannot restart motion.
            long_tail = [p for t, p in history if sec - t <= .65]
            if (np.linalg.norm(np.median(long_tail[:4], axis=0) - center) < .0022 and
                    np.linalg.norm(np.median(xyz[:3], axis=0) - center) < .0016 and
                    np.linalg.norm(np.ptp(xyz, axis=0)) < .0045):
                self.anchor = np.median(xyz, axis=0), rotation
        if self.anchor is not None:
            return self.anchor[0], np.zeros(3), np.zeros(3), self.anchor[1]
        # Manual moves can stop or reverse at any time. Avoid periodic extrapolation.
        window = [(t, p) for t, p in recent if sec - t <= .17]
        pos, vel, acc = fit_motion(window)
        return pos, vel, acc, rotation


class Servo(Node):
    def __init__(self, args):
        super().__init__("piper_pbvs")
        self.args = args
        self.get_logger().info(f"Prediction lead: {args.lead:.3f} s")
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
        self.history = deque(maxlen=100)
        self.motion = None
        self.panel_filter = PanelFilter() if os.getenv("PBVS_PANEL") == "1" else None
        self.tick_stamp = None
        self.last_detection_sim = None
        self.previous = None
        self.estimate_stamp = None
        self.jump_candidate = None
        self.processing_period = .15
        self.rejections = {}
        self.velocity = np.zeros(6)
        self.command_stamp = None
        self.held = True
        self.valid_streak = 0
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

        self.control_file = open(Path(args.log).with_suffix(".control.csv"), "w", newline="", buffering=1)
        self.control_log = csv.writer(self.control_file)
        self.control_log.writerow(["wall", "sim", "image_sim", "tcp_x", "tcp_y", "tcp_z",
                                   "qx", "qy", "qz", "qw", "commanded", *JOINTS])

    def set_image(self, msg):
        with self.frame_lock:
            self.frame_count += 1
            self.frames.append(msg)

    def set_info(self, msg):
        self.camera = np.array(msg.k).reshape(3, 3), np.array(msg.d)

    def set_joints(self, msg):
        available = dict(zip(msg.name, msg.position))
        if all(j in available for j in JOINTS):
            self.joints = (Time.from_msg(msg.header.stamp).nanoseconds / 1e9,
                           np.array([available[j] for j in JOINTS]))

            sec, joints = self.joints
            if self.tick_stamp is None or sec - self.tick_stamp >= .019999:
                self.tick_stamp = sec
                self.control(sec, joints)

    def kinematics(self, angles):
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
        tcp = position + rotation.apply(self.offset)
        return (tcp, rotation), np.vstack((np.cross(axes, tcp - origins).T, axes.T))

    def publish(self, q, horizon):
        if not self.args.enable_motion:
            return False
        goal = JointTrajectory()
        goal.joint_names = JOINTS
        goal.points = [JointTrajectoryPoint(positions=q.tolist(),
                                           time_from_start=Duration(nanosec=int(horizon * 1e9)))]
        self.command.publish(goal)
        return True

    def control(self, sec, joints):
        # Only the ROS executor writes command state. Vision replaces one snapshot.
        motion = self.motion
        now = time.monotonic()
        (tcp, rotation), jac = self.kinematics(joints)
        stamp = motion[0] if motion is not None else None
        valid = (motion is not None and -.005 <= sec - stamp <= .15
                 and now - motion[1] < .25)
        commanded = False
        if valid:
            dt = .02 if self.command_stamp is None else min(sec - self.command_stamp, .05)
            age = max(0., sec - stamp) + self.args.lead
            twist = tracking_twist(motion[2:], tcp, rotation, self.target_to_tcp,
                                   TCP_STANDOFF, age)
            commanded = self.command_twist(joints, jac, twist, dt)
            if commanded:
                self.command_stamp = sec
                self.held = False
        elif not self.held:
            self.publish(np.clip(joints, self.lower, self.upper), .08)
            self.held = True
            self.velocity.fill(0.)
            self.command_stamp = None
        self.control_log.writerow([now, sec, stamp, *tcp, *rotation.as_quat(), int(commanded), *joints])

    def command_twist(self, joints, jac, twist, dt):
        velocity = joint_velocity(jac, twist, self.velocity, dt)
        horizon = .06
        # Leave room for tracking error at the simulated joint stops.
        q = np.clip(joints + horizon * velocity, self.lower + .01, self.upper - .01)
        commanded = self.publish(q, horizon)
        if commanded:
            self.velocity = (q - joints) / horizon
        return commanded

    def reset_vision(self):
        self.history.clear()
        self.jump_candidate = None
        self.last_detection_sim = None
        self.motion = self.target = self.previous = None
        if self.panel_filter is not None:
            self.panel_filter.anchor = None
            self.panel_filter.turns.clear()
        self.valid_streak = 0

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

        # Refresh feedback after inference. Use a single joint snapshot for FK and IK.
        camera_sec, joints = self.joints
        current, _ = self.kinematics(joints)
        if abs(camera_sec - sec) > .15:
            return

        if self.last_detection_sim is not None and sec - self.last_detection_sim > .15:
            self.valid_streak = 0
        if self.last_detection_sim is not None and sec - self.last_detection_sim > .5:
            self.reset_vision()

        def missing(reason='pnp_rejected'):
            self.rejections[reason] = self.rejections.get(reason, 0) + 1
            self.valid_streak = 0
            camera_p, camera_r = current
            self.csv.writerow([now, sec, 0] + [""] * 9 +
                              [*camera_p, *camera_r.as_quat(), "", "", 0, camera_sec])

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
        capture_p, capture_r = observed
        raw_p, raw_r = capture_p + capture_r.apply(local_p), capture_r * local_r
        if self.target is not None and (self.target[1].inv() * raw_r).magnitude() > np.deg2rad(8):
            count = rotation_count(self.jump_candidate, sec, raw_p, raw_r)
            if count < 3:
                self.jump_candidate = sec, raw_p, raw_r, count
                return missing('confirm_rotation')
            self.reset_vision()
        self.jump_candidate = None
        self.previous = local_r
        self.pose_pub.publish(pose_msg(raw_p, raw_r, image_msg.header, BASE))
        self.raw_pub.publish(pose_msg(local_p, local_r, image_msg.header, image_msg.header.frame_id))
        goal_r = observe(self.history, self.target, sec, raw_p, raw_r)
        self.target = sec, goal_r
        if self.panel_filter is not None:
            goal_p, target_velocity, acceleration, anchor_r = self.panel_filter.estimate(self.history, goal_r)
            goal_r = self.panel_filter.predict_rotation(sec, raw_r, anchor_r)
        else:
            goal_p, target_velocity, acceleration = fit_motion(self.history)
        self.valid_streak += 1
        ready = self.valid_streak >= 2
        self.last_detection_sim = sec
        if ready:
            self.motion = (sec, now, goal_p, target_velocity, acceleration, goal_r)
        camera_p, camera_r = current
        position_error = goal_p - goal_r.apply([0, 0, TCP_STANDOFF]) - camera_p
        angle_error = (goal_r * self.target_to_tcp * camera_r.inv()).as_rotvec()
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
                           np.degrees(np.linalg.norm(angle_error)), "", camera_sec])

    def close(self):
        if not self.held and self.joints is not None:
            self.publish(np.clip(self.joints[1], self.lower, self.upper), .12)
        self.get_logger().info(f"Images received: {self.frame_count}; TF waits: {self.tf_wait}; "
                               f"last TF wait: {self.last_tf_error}; rejections: {self.rejections}; "
                               f"inference EMA: {self.processing_period:.3f}s")
        self.file.close()
        self.control_file.close()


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
    parser.add_argument("--lead", type=float, default=os.getenv("PBVS_LEAD", "0.068"),
                        help="Extra prediction in seconds after image-age compensation")
    args = parser.parse_args()
    if not 0. <= args.lead <= .12:
        parser.error("--lead must be between 0 and 0.12 s")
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
            if not worker.is_alive():
                raise RuntimeError("ROS control executor stopped")
            servo.cycle()
            time.sleep(.005)
    finally:
        executor.shutdown(timeout_sec=3.)
        worker.join(timeout=3.)
        if rclpy.ok():
            servo.close()
            time.sleep(.05)
        servo.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
