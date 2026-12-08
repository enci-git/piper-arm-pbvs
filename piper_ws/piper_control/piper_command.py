#!/usr/bin/env python3
"""Command a PiPER Gazebo arm in joint space or place its gripper base in XYZ."""

import argparse
from pathlib import Path
import time
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from action_msgs.msg import GoalStatus
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformListener
from trajectory_msgs.msg import JointTrajectoryPoint

JOINTS = [f"joint{i}" for i in range(1, 7)]
BASE = "base_link"
TIP = "gripper_base"
JOINT_TOLERANCE = 0.01
POSITION_TOLERANCE = 0.003


class ArmModel:
    def __init__(self):
        model = Path(get_package_share_directory("piper_description"))
        root = ET.parse(model / "urdf/piper_description_gazebo.xacro").getroot()
        by_child = {j.find("child").get("link"): j for j in root.findall("joint")}
        chain = []
        lower, upper, velocity, names = [], [], [], []
        link = TIP
        while link != BASE:
            joint = by_child[link]
            chain.append(joint)
            link = joint.find("parent").get("link")
        self.chain = []
        for joint in reversed(chain):
            origin = joint.find("origin")
            translation = np.fromstring(origin.get("xyz"), sep=" ")
            rotation = Rotation.from_euler("xyz", np.fromstring(origin.get("rpy"), sep=" "))
            axis = None
            if joint.get("type") == "revolute":
                axis = np.fromstring(joint.find("axis").get("xyz"), sep=" ")
                limit = joint.find("limit")
                lower.append(float(limit.get("lower")))
                upper.append(float(limit.get("upper")))
                velocity.append(float(limit.get("velocity")))
                names.append(joint.get("name"))
            elif joint.get("type") != "fixed":
                raise ValueError("Unexpected joint type in arm chain")
            self.chain.append((translation, rotation, axis))
        if names != JOINTS:
            raise ValueError(f"Unexpected joint order: {names}")
        self.lower, self.upper, self.velocity = map(np.asarray, (lower, upper, velocity))

    def position(self, angles):
        point = np.zeros(3)
        orientation = Rotation.identity()
        angles = iter(angles)
        for translation, rotation, axis in self.chain:
            point += orientation.apply(translation)
            orientation = orientation * rotation
            if axis is not None:
                orientation = orientation * Rotation.from_rotvec(axis * next(angles))
        return point

    def inverse_position(self, target, current):
        midpoint = (self.lower + self.upper) / 2
        seeds = [np.clip(current, self.lower, self.upper), midpoint]
        seeds.extend(np.random.default_rng(0).uniform(self.lower, self.upper, (12, 6)))
        solutions = []
        for seed in seeds:
            result = least_squares(lambda q: self.position(q) - target, seed,
                                   bounds=(self.lower, self.upper), max_nfev=150)
            if np.linalg.norm(result.fun) < 0.0005:
                solutions.append(result.x)
        if not solutions:
            raise ValueError("IK could not find a solution within the URDF joint limits")
        return min(solutions, key=lambda q: np.linalg.norm(q - current))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="mode", required=True)
    commands.add_parser("joints", help="Six joint angles in radians").add_argument(
        "target", nargs=6, type=float)
    commands.add_parser("xyz", help="gripper_base in base_link, metres").add_argument(
        "target", nargs=3, type=float)
    args = parser.parse_args()
    target = np.asarray(args.target)
    if not np.all(np.isfinite(target)):
        parser.error("Target values must be finite")

    model = ArmModel()
    rclpy.init()
    node = rclpy.create_node("piper_sim_command")
    state = {}

    def update(msg):
        state.update(zip(msg.name, msg.position))

    node.create_subscription(JointState, "/joint_states", update, qos_profile_sensor_data)
    tf = Buffer()
    listener = TransformListener(tf, node)
    client = ActionClient(node, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory")

    def wait_until(condition, seconds):
        deadline = time.monotonic() + seconds
        while not condition() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        return condition()

    def measured_xyz():
        p = tf.lookup_transform(BASE, TIP, Time()).transform.translation
        return np.array([p.x, p.y, p.z])

    def measured_joints():
        return np.array([state[j] for j in JOINTS])

    def wait_result(future, seconds):
        if not wait_until(future.done, seconds):
            raise RuntimeError("Trajectory action timed out")
        return future.result()

    try:
        if not client.wait_for_server(timeout_sec=10):
            raise RuntimeError("arm_controller trajectory action unavailable")
        if not wait_until(lambda: all(j in state for j in JOINTS)
                          and tf.can_transform(BASE, TIP, Time()), 10):
            raise RuntimeError("Missing simulated joint states or gripper TF")
        start = measured_joints()
        start_xyz = measured_xyz()
        if np.linalg.norm(model.position(start) - start_xyz) > POSITION_TOLERANCE:
            raise RuntimeError("Installed model and measured TF disagree")
        angles = target if args.mode == "joints" else model.inverse_position(target, start)
        if np.any(angles < model.lower) or np.any(angles > model.upper):
            raise ValueError("Joint target exceeds URDF limits")
        seconds = int(np.ceil(max(3, 2 * np.max(np.abs(angles - start) / model.velocity))))
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = JOINTS
        point = JointTrajectoryPoint(positions=angles.tolist(),
                                     time_from_start=Duration(sec=seconds))
        goal.trajectory.points = [point]
        print(f"Start joints (rad): {start}\nStart XYZ (m): {start_xyz}", flush=True)
        print(f"Command joints (rad): {angles}", flush=True)
        handle = wait_result(client.send_goal_async(goal), 10)
        if not handle.accepted:
            raise RuntimeError("Controller rejected trajectory")
        try:
            result = wait_result(handle.get_result_async(), 60)
        except (RuntimeError, KeyboardInterrupt):
            wait_result(handle.cancel_goal_async(), 5)
            raise
        if result.status != GoalStatus.STATUS_SUCCEEDED or result.result.error_code != 0:
            raise RuntimeError(f"Controller status {result.status}: {result.result}")
        expected_xyz = target if args.mode == "xyz" else model.position(angles)

        def settled():
            return (np.max(np.abs(measured_joints() - angles)) <= JOINT_TOLERANCE
                    and np.linalg.norm(measured_xyz() - expected_xyz) <= POSITION_TOLERANCE)

        reached = wait_until(settled, 6)
        final_joints = measured_joints()
        final_xyz = measured_xyz()
        print(f"Action: SUCCEEDED (error_code={result.result.error_code})")
        print(f"Measured joints (rad): {final_joints}")
        print(f"Max joint error (rad): {np.max(np.abs(final_joints - angles)):.6f}")
        print(f"Target XYZ (m): {expected_xyz}\nMeasured XYZ (m): {final_xyz}")
        print(f"XYZ error (m): {np.linalg.norm(final_xyz - expected_xyz):.6f}")
        print(f"XYZ displacement (m): {np.linalg.norm(final_xyz - start_xyz):.6f}")
        if not reached:
            raise RuntimeError("Feedback did not reach target within tolerance")
    except (RuntimeError, ValueError) as error:
        parser.exit(1, f"{error}\n")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
