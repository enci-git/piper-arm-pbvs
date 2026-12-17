#!/usr/bin/env python3
"""Real PiPER CAN bridge for hardware PBVS testing.

Features:
- Automatically exits TEACHING_MODE (0x2) if active
- Loops EnablePiper() until all 6 motor drivers report enabled
- Optional smooth cosine lift (--lift) to centered dexterous ready pose
- Publishes /joint_states_single at 50 Hz and forwards /joint_states to CAN
"""
import argparse
import math
import time

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from piper_sdk import C_PiperInterface_V2

FACTOR = 57324.840764
NAMES = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6', 'gripper']
READY_POSE = np.array([0.0, 1.0, -0.95, 0.0, 0.65, 0.0], dtype=np.float64)


class PiperBridge(Node):
    def __init__(self, can_port: str, speed_pct: int, do_lift: bool):
        super().__init__('piper_can_bridge')
        self.speed_pct = int(np.clip(speed_pct, 10, 100))
        self.piper = C_PiperInterface_V2(can_port)
        self.piper.ConnectPort()
        time.sleep(0.5)

        st = self.piper.GetArmStatus().arm_status
        info0 = self.piper.GetArmLowSpdInfoMsgs()
        flags = [
            getattr(info0, f'motor_{i}').foc_status.driver_enable_status
            for i in range(1, 7)
        ]
        self.get_logger().info(f'Initial ctrl_mode={st.ctrl_mode}, enabled={flags}')

        # SAFETY: Never send MotionCtrl_1 when arm is already in CAN_CTRL with motors enabled!
        # Sending MotionCtrl_1(0x02, 0, 0) in CAN_CTRL drops motors to STANDBY/disabled.
        if int(st.ctrl_mode) == 2:
            self.piper.MotionCtrl_1(0x02, 0x00, 0x02)
            time.sleep(0.8)

        if not all(flags):
            ok_count = 0
            t0 = time.monotonic()
            while time.monotonic() - t0 < 8.0:
                self.piper.EnablePiper()
                time.sleep(0.2)
                info = self.piper.GetArmLowSpdInfoMsgs()
                flags = [
                    getattr(info, f'motor_{i}').foc_status.driver_enable_status
                    for i in range(1, 7)
                ]
                if all(flags):
                    ok_count += 1
                    if ok_count >= 2:
                        break
                else:
                    ok_count = 0

        self.get_logger().info(
            f'All 6 motors enabled={all(flags)}, flags={flags}, '
            f'mode={self.piper.GetArmStatus().arm_status.ctrl_mode}'
        )
        if not all(flags):
            raise RuntimeError(f'Failed to enable all 6 PiPER motors: {flags}')

        if do_lift:
            jm = self.piper.GetArmJointMsgs().joint_state
            q_start = np.array([
                jm.joint_1, jm.joint_2, jm.joint_3,
                jm.joint_4, jm.joint_5, jm.joint_6,
            ], dtype=np.float64) / FACTOR
            self.get_logger().info(
                f'Lifting smoothly from {np.round(q_start, 3).tolist()} '
                f'to {READY_POSE.tolist()}'
            )
            for k in range(1, 76):
                s = 0.5 * (1.0 - math.cos(math.pi * k / 75.0))
                q = q_start + s * (READY_POSE - q_start)
                self.piper.MotionCtrl_2(0x01, 0x01, min(self.speed_pct, 40), 0x00)
                self.piper.JointCtrl(*[int(round(v * FACTOR)) for v in q])
                time.sleep(1.0 / 30.0)
            time.sleep(0.4)

        self.piper.MotionCtrl_2(0x01, 0x01, self.speed_pct, 0x00)
        jm2 = self.piper.GetArmJointMsgs().joint_state
        q_end = np.array([
            jm2.joint_1, jm2.joint_2, jm2.joint_3,
            jm2.joint_4, jm2.joint_5, jm2.joint_6,
        ], dtype=np.float64) / FACTOR
        self.get_logger().info(
            f'Ready joints={np.round(q_end, 3).tolist()}, '
            f'mode={self.piper.GetArmStatus().arm_status.ctrl_mode}, '
            f'speed={self.speed_pct}%'
        )

        self.pub = self.create_publisher(JointState, '/joint_states_single', 10)
        self.create_subscription(JointState, '/joint_states', self._on_cmd, 10)
        self.create_timer(1.0 / 50.0, self._pub_state)

    def _pub_state(self):
        jm = self.piper.GetArmJointMsgs().joint_state
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = NAMES
        msg.position = [
            jm.joint_1 / FACTOR, jm.joint_2 / FACTOR, jm.joint_3 / FACTOR,
            jm.joint_4 / FACTOR, jm.joint_5 / FACTOR, jm.joint_6 / FACTOR, 0.0,
        ]
        self.pub.publish(msg)

    def _on_cmd(self, msg: JointState):
        if len(msg.position) < 6:
            return
        self.piper.MotionCtrl_2(0x01, 0x01, self.speed_pct, 0x00)
        self.piper.JointCtrl(*[int(round(float(msg.position[i]) * FACTOR)) for i in range(6)])


def main():
    parser = argparse.ArgumentParser(description='PiPER CAN bridge for real-robot PBVS')
    parser.add_argument('--can', default='can0', help='CAN interface name (default: can0)')
    parser.add_argument('--speed', type=int, default=60, help='Firmware speed cap 10..100 (default: 60)')
    parser.add_argument('--lift', action='store_true', help='Smoothly lift to centered ready pose on startup')
    args, ros_args = parser.parse_known_args()

    rclpy.init(args=ros_args)
    node = PiperBridge(args.can, args.speed, args.lift)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.piper.DisconnectPort()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
