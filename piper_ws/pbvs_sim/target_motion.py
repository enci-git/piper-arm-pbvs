"""Drive a reproducible Gazebo test and record independently observed target truth."""
import argparse
import csv
import os
from pathlib import Path
import time

from gazebo_msgs.msg import ModelStates
from gazebo_msgs.srv import SetEntityState
import numpy as np
import rclpy
from rclpy.node import Node
from scipy.spatial.transform import Rotation


def acceptance(t, speed):
    if t < 2:
        return "warmup", np.zeros(3), 0.
    if t < 122:
        i = int((t - 2) // 4)
        axis = i // 10
        angle = (1 if i % 2 == 0 else -1) * 7.5
        offset = np.array([-.01, .015 * np.sin(2*i), .01 * np.cos(i)])
        return f"step{i:02d}", offset, Rotation.from_euler("xyz"[axis], angle, degrees=True)
    # Repeat the original dynamic test with a one-second occlusion.
    t -= 122
    return pattern(t if t < 18 else t + 1.5, speed)


def pattern(t, speed):
    if t < 1.5:
        return "initial", np.zeros(3), 0.
    if t < 7.:
        return "static_offset", np.array([-.01, .028, .012]), .09
    if t < 17.:
        if os.getenv("PBVS_CONSTANT") == "1":
            travel = (t - 7.) * speed
            offset = .10 - abs((travel + .10) % .40 - .20)
            return "moving", np.array([-.01, .028 + offset, .012]), .09
        phase = (t - 7.) * speed / .04
        return "moving", np.array([-.01, .028 + .04 * np.sin(phase), .012]), .09
    if t < (18. if os.getenv("PBVS_CONSTANT") == "1" else 19.5):
        return "hidden", np.array([0., .9, .012]), .09
    return "reappeared", np.array([-.01, .028, .012]), .09


class Scenario(Node):
    def __init__(self, args):
        super().__init__("pbvs_target_scenario")
        data = np.load(Path(__file__).with_name("scene.npz"))
        self.center = data["board_xyz"]
        self.orientation = Rotation.from_quat(data["board_quat"])
        self.args = args
        self.client = self.create_client(SetEntityState, "/pbvs_truth/set_entity_state")
        self.sub = self.create_subscription(ModelStates, "/pbvs_truth/model_states", self.record, 10)
        self.file = open(args.log, "w", newline="", buffering=1)
        self.log = csv.writer(self.file)
        self.log.writerow(["wall", "sim", "phase", "x", "y", "z", "qx", "qy", "qz", "qw"])
        self.phase = "setup"
        self.pending = None

    def record(self, msg):
        if "pbvs_target" not in msg.name:
            return
        pose = msg.pose[msg.name.index("pbvs_target")]
        p, q = pose.position, pose.orientation
        self.log.writerow([time.monotonic(), self.get_clock().now().nanoseconds / 1e9, self.phase,
                           p.x, p.y, p.z, q.x, q.y, q.z, q.w])

    def move(self, offset, yaw, phase):
        if self.pending and not self.pending.done():
            return
        if self.pending and not self.pending.result().success:
            raise RuntimeError("Gazebo rejected target pose")
        request = SetEntityState.Request()
        request.state.name = "pbvs_target"
        request.state.reference_frame = "world"
        p = request.state.pose.position
        p.x, p.y, p.z = (self.center + offset).tolist()
        q = request.state.pose.orientation
        orientation = (self.orientation * yaw if isinstance(yaw, Rotation)
                       else Rotation.from_rotvec([0, 0, yaw]) * self.orientation)
        q.x, q.y, q.z, q.w = orientation.as_quat().tolist()
        self.phase = phase
        self.pending = self.client.call_async(request)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--speed", type=float, default=.035, help="Peak speed along world Y in m/s")
    parser.add_argument("--log", default="truth.csv")
    parser.add_argument("--reset", action="store_true")
    args = parser.parse_args()
    rclpy.init(args=["--ros-args", "-p", "use_sim_time:=true"])
    node = Scenario(args)
    try:
        if not node.client.wait_for_service(timeout_sec=10):
            raise RuntimeError("Gazebo world state service unavailable")
        suite = os.getenv("PBVS_ACCEPT") == "1"
        wall_deadline = time.monotonic() + (360 if suite else 85)
        while node.get_clock().now().nanoseconds == 0 and time.monotonic() < wall_deadline:
            rclpy.spin_once(node, timeout_sec=.1)
        start = node.get_clock().now().nanoseconds / 1e9
        if args.reset:
            node.move(np.zeros(3), 0., "reset")
            rclpy.spin_until_future_complete(node, node.pending, timeout_sec=5)
            if not node.pending.done() or not node.pending.result().success:
                raise RuntimeError("Could not reset target")
            return
        last = -1.
        while rclpy.ok() and time.monotonic() < wall_deadline:
            rclpy.spin_once(node, timeout_sec=.015)
            t = node.get_clock().now().nanoseconds / 1e9 - start
            if t >= (144.5 if suite else 24.):
                print(f"Scenario completed with {args.speed:.3f} m/s peak target speed")
                return
            if t - last >= .04:
                phase, offset, yaw = (acceptance if suite else pattern)(t, args.speed)
                node.move(offset, yaw, phase)
                last = t
        raise RuntimeError("Gazebo scenario exceeded wall timeout")
    finally:
        node.file.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
