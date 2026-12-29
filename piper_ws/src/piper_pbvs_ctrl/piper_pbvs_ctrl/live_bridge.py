"""Pragmatic real-robot CAN bridge for AgileX PiPER dynamic PBVS tracking.

Combines the proven 4800bd8 startup sequence (exit teaching, retry 6-motor
enable with 2x confirmation, smooth cosine lift from natural standby pose)
with lightweight non-blocking runtime safety guardrails:
- Exclusive process lock (/tmp/piper-pbvs-owner.lock) to avoid dual CAN owners
- Explicit CAN_CTRL mode verification before lifting or accepting commands
- Joint-limit clamping, per-tick step limiting, max lead-from-measured cap,
  and soft Cartesian table/reach workspace protection
- Dedicated topics (/pbvs/live/measured_joints, /pbvs/live/joint_cmd) so
  /joint_states is never polluted
- Watchdog hold on command timeout without latching or crashing
"""
from __future__ import annotations

import argparse
from contextlib import contextmanager
import fcntl
import json
import math
import os
from pathlib import Path
import re
import time
from dataclasses import dataclass
from typing import Callable, Optional, Tuple

import numpy as np

from .kinematics import JOINT_LOWER, JOINT_MAX_VEL, JOINT_NAMES, JOINT_UPPER, PiperKinematics

LOCK = Path('/tmp/piper-pbvs-owner.lock')


@contextmanager
def exclusive(path: Path = LOCK):
    """Non-blocking exclusive file lock to prevent dual CAN owners."""
    fd = os.open(path, os.O_RDWR | os.O_CREAT | os.O_NOFOLLOW, 0o600)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        yield
    finally:
        os.close(fd)

DEG_TO_MILLIDEG = 1000.0 * 180.0 / math.pi  # exact: 57295.77951308232
MILLIDEG_TO_RAD = math.pi / 180000.0
READY_POSE = np.array([0.0, 1.0, -0.95, 0.0, 0.65, 0.0], dtype=np.float64)

# Natural unpowered resting angles observed on PiPER (e.g., J2=-2.24 deg, J3=+4.24 deg).
# Reject clearly corrupted encoder readings outside this generous physical tolerance.
STANDBY_LOWER = JOINT_LOWER - np.deg2rad([3.0, 6.0, 3.0, 3.0, 3.0, 3.0])
STANDBY_UPPER = JOINT_UPPER + np.deg2rad([3.0, 3.0, 8.0, 3.0, 3.0, 3.0])


@dataclass(frozen=True)
class BridgeSafetyConfig:
    """Lightweight runtime guardrails applied to every outgoing JointCtrl."""

    joint_margin_rad: float = 0.03
    max_step_rad: float = 0.06
    max_lead_from_measured_rad: float = 0.16
    workspace_z_min_m: float = 0.05
    workspace_max_radius_m: float = 0.72
    cmd_timeout_s: float = 0.25
    kinematic_model: str = 'pre_1_6_3'
    tcp_z_m: float = 0.1358


class CommandGuard:
    """Stateful, non-crashing safety filter for outgoing joint commands."""

    def __init__(self, cfg: BridgeSafetyConfig | None = None) -> None:
        self.cfg = cfg or BridgeSafetyConfig()
        t_tool = np.eye(4, dtype=np.float64)
        t_tool[2, 3] = self.cfg.tcp_z_m
        self.kin = PiperKinematics(
            t_flange_tool=t_tool,
            limit_margin_rad=self.cfg.joint_margin_rad,
            kinematic_model=self.cfg.kinematic_model,
        )
        self.last_cmd: Optional[np.ndarray] = None

    def reset(self, q_measured: np.ndarray) -> None:
        self.last_cmd = np.asarray(q_measured, dtype=np.float64).reshape(6).copy()

    def filter(
        self,
        q_req: np.ndarray,
        q_measured: np.ndarray,
    ) -> Tuple[Optional[np.ndarray], str]:
        """Validate and clamp a requested joint vector.

        Returns (safe_q, reason). If safe_q is None, caller should hold position.
        """
        q_req = np.asarray(q_req, dtype=np.float64).reshape(6)
        q_meas = np.asarray(q_measured, dtype=np.float64).reshape(6)
        if not np.isfinite(q_req).all() or not np.isfinite(q_meas).all():
            return None, 'non_finite_joints'

        # Allow inward motion if currently resting near a boundary, never outward.
        lo = np.minimum(self.kin.safe_lower, np.maximum(JOINT_LOWER, q_meas))
        hi = np.maximum(self.kin.safe_upper, np.minimum(JOINT_UPPER, q_meas))
        q_safe = np.clip(q_req, lo, hi)

        # Rate-limit step relative to last sent command
        ref = self.last_cmd if self.last_cmd is not None else q_meas
        delta = q_safe - ref
        max_delta = float(np.max(np.abs(delta)))
        if max_delta > self.cfg.max_step_rad and max_delta > 1e-9:
            q_safe = ref + delta * (self.cfg.max_step_rad / max_delta)

        # Prevent target from running too far ahead of measured arm
        q_safe = np.clip(
            q_safe,
            q_meas - self.cfg.max_lead_from_measured_rad,
            q_meas + self.cfg.max_lead_from_measured_rad,
        )
        q_safe = np.clip(q_safe, lo, hi)

        # Soft Cartesian workspace protection (table height & radial reach)
        fk = self.kin.forward_kinematics(q_safe)
        flange_p = fk.t_base_flange[:3, 3]
        tool_p = fk.t_base_tool[:3, 3]
        if flange_p[2] < self.cfg.workspace_z_min_m or tool_p[2] < self.cfg.workspace_z_min_m:
            return None, (
                f'workspace_z_low(flange={flange_p[2]:.3f}m, tool={tool_p[2]:.3f}m)'
            )
        if (
            float(np.linalg.norm(flange_p[:2])) > self.cfg.workspace_max_radius_m
            or float(np.linalg.norm(tool_p[:2])) > self.cfg.workspace_max_radius_m
        ):
            return None, f'workspace_radius_exceeded(r={np.linalg.norm(tool_p[:2]):.3f}m)'

        self.last_cmd = q_safe.copy()
        return q_safe, 'ok'


def read_joints_rad(piper) -> np.ndarray:
    """Read 6 joint angles in radians from piper_sdk interface."""
    jm = piper.GetArmJointMsgs().joint_state
    return np.array(
        [jm.joint_1, jm.joint_2, jm.joint_3, jm.joint_4, jm.joint_5, jm.joint_6],
        dtype=np.float64,
    ) * MILLIDEG_TO_RAD


def read_enable_flags(piper) -> list[bool]:
    """Read driver_enable_status for motors 1..6."""
    info = piper.GetArmLowSpdInfoMsgs()
    return [
        bool(getattr(info, f'motor_{i}').foc_status.driver_enable_status)
        for i in range(1, 7)
    ]


def read_ctrl_mode(piper) -> int:
    return int(piper.GetArmStatus().arm_status.ctrl_mode)


def send_joint_rad(piper, q_rad: np.ndarray, speed_pct: int) -> None:
    piper.MotionCtrl_2(0x01, 0x01, int(speed_pct), 0x00)
    piper.JointCtrl(*[int(round(float(v) * DEG_TO_MILLIDEG)) for v in q_rad])


def validate_standby_pose(q_start: np.ndarray) -> None:
    """Verify initial encoder readings are within plausible PiPER standby bounds."""
    q_start = np.asarray(q_start, dtype=np.float64).reshape(6)
    if not np.isfinite(q_start).all():
        raise RuntimeError('Initial joint feedback contains NaN/Inf')
    for i in range(6):
        if not (STANDBY_LOWER[i] <= q_start[i] <= STANDBY_UPPER[i]):
            raise RuntimeError(
                f'Initial J{i + 1}={math.degrees(q_start[i]):.2f} deg outside standby sanity '
                f'bounds [{math.degrees(STANDBY_LOWER[i]):.1f}, {math.degrees(STANDBY_UPPER[i]):.1f}] deg'
            )


def startup_piper(
    piper,
    *,
    speed_pct: int,
    do_lift: bool,
    ready_pose: np.ndarray = READY_POSE,
    lift_duration_s: float = 3.0,
    lift_speed_pct: int = 35,
    enable_timeout_s: float = 8.0,
    mode_timeout_s: float = 3.0,
    clock: Callable[[], float] = time.monotonic,
    sleep: Callable[[float], None] = time.sleep,
    log: Callable[[str], None] = print,
) -> np.ndarray:
    """Proven 4800bd8-derived startup sequence with explicit CAN_CTRL confirmation."""
    piper.ConnectPort()
    sleep(0.5)

    mode = read_ctrl_mode(piper)
    flags = read_enable_flags(piper)
    log(f'Initial ctrl_mode={mode}, enabled={all(flags)}')
    if mode == 1 and all(flags):
        log('Arm already enabled in CAN_CTRL (mode=1); skipping MotionCtrl_1 reset to prevent sag')
    else:
        if mode == 2:
            log('Detected TEACHING_MODE (2), exiting teaching mode...')
            piper.MotionCtrl_1(0x02, 0x00, 0x02)
            sleep(0.8)
        piper.MotionCtrl_1(0x02, 0x00, 0x00)
        sleep(0.3)

    # Require 2 consecutive confirmations that all 6 motor drivers are enabled.
    ok_count = 0
    t0 = clock()
    while clock() - t0 < enable_timeout_s:
        if not all(flags):
            piper.EnablePiper()
        sleep(0.2)
        flags = read_enable_flags(piper)
        if all(flags):
            ok_count += 1
            if ok_count >= 2:
                break
        else:
            ok_count = 0

    log(f'All 6 motors enabled={all(flags)}, flags={flags}, mode={read_ctrl_mode(piper)}')
    if not all(flags):
        raise RuntimeError(f'Failed to enable all 6 PiPER motors: {flags}')

    # Ensure controller actually enters CAN_CTRL (mode == 1) before any motion.
    # Fixes the STANDBY failure observed in legacy-lift-audit (python3_30706).
    effective_lift_speed = int(np.clip(min(speed_pct, lift_speed_pct), 10, 100))
    t_mode = clock()
    can_ready = False
    while clock() - t_mode < mode_timeout_s:
        piper.MotionCtrl_2(0x01, 0x01, effective_lift_speed, 0x00)
        sleep(0.1)
        if read_ctrl_mode(piper) == 1:
            can_ready = True
            break
    if not can_ready:
        raise RuntimeError(
            f'PiPER did not enter CAN_CTRL (mode=1) within {mode_timeout_s:.1f}s; '
            f'current mode={read_ctrl_mode(piper)}'
        )

    q_start = read_joints_rad(piper)
    validate_standby_pose(q_start)

    if do_lift:
        goal = np.asarray(ready_pose, dtype=np.float64).reshape(6)
        steps = max(25, int(round(max(1.0, lift_duration_s) * 50.0)))
        dt = max(1.0, lift_duration_s) / steps
        log(
            f'Lifting smoothly from {np.round(np.degrees(q_start), 2).tolist()} deg '
            f'to {np.round(np.degrees(goal), 2).tolist()} deg '
            f'({steps} steps, {lift_duration_s:.1f}s, speed={effective_lift_speed}%)'
        )
        for k in range(1, steps + 1):
            if hasattr(piper, 'isOk') and not piper.isOk():
                raise RuntimeError('CAN connection lost during startup lift')
            s = 0.5 * (1.0 - math.cos(math.pi * k / steps))
            q = q_start + s * (goal - q_start)
            send_joint_rad(piper, q, effective_lift_speed)
            sleep(dt)
        sleep(0.35)
        q_end = read_joints_rad(piper)
        max_err_deg = float(np.degrees(np.max(np.abs(goal - q_end))))
        log(
            f'Lift complete: joints={np.round(np.degrees(q_end), 2).tolist()} deg, '
            f'max_err={max_err_deg:.2f} deg, mode={read_ctrl_mode(piper)}'
        )
        if max_err_deg > 8.0:
            raise RuntimeError(
                f'Arm did not reach READY_POSE (max error {max_err_deg:.2f} deg); '
                'check E-stop, power, or mechanical obstruction'
            )
    else:
        q_end = q_start

    piper.MotionCtrl_2(0x01, 0x01, int(speed_pct), 0x00)
    log(
        f'Bridge ready: joints={np.round(q_end, 3).tolist()} rad, '
        f'mode={read_ctrl_mode(piper)}, speed={speed_pct}%'
    )
    return q_end


def run_bridge_node(args: argparse.Namespace, ros_args: list[str]) -> None:
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import JointState
    from std_msgs.msg import String
    from piper_sdk import C_PiperInterface_V2

    if not re.fullmatch(r'can[0-9]+', args.can):
        raise ValueError(f'Expected physical CAN interface (e.g. can0), got {args.can!r}')

    speed_pct = int(np.clip(args.speed, 10, 100))
    safety_cfg = BridgeSafetyConfig(
        joint_margin_rad=args.joint_margin,
        max_step_rad=args.max_step,
        max_lead_from_measured_rad=args.max_lead,
        workspace_z_min_m=args.z_min,
        workspace_max_radius_m=args.max_radius,
        cmd_timeout_s=args.cmd_timeout,
        kinematic_model=args.kinematic_model,
        tcp_z_m=args.tcp_z,
    )

    with exclusive(LOCK):
        rclpy.init(args=ros_args)
        piper = C_PiperInterface_V2(args.can)

        class LivePiperBridge(Node):
            def __init__(self) -> None:
                super().__init__('piper_live_can_bridge')
                self.piper = piper
                self.speed_pct = speed_pct
                self.guard = CommandGuard(safety_cfg)
                self._q_meas = startup_piper(
                    self.piper,
                    speed_pct=self.speed_pct,
                    do_lift=args.lift,
                    lift_duration_s=args.lift_duration,
                    lift_speed_pct=args.lift_speed,
                    log=self.get_logger().info,
                )
                self.guard.reset(self._q_meas)
                self._last_cmd_t = 0.0
                self._last_warn_t = 0.0
                self._reject_count = 0
                self._cmd_count = 0

                self._pub_state = self.create_publisher(
                    JointState, args.state_topic, 10
                )
                self._pub_status = self.create_publisher(
                    String, '/pbvs/live/bridge_status', 10
                )
                self.create_subscription(
                    JointState, args.cmd_topic, self._on_cmd, 10
                )
                self.create_timer(1.0 / args.pub_hz, self._pub_joint_state)
                self.create_timer(0.5, self._pub_bridge_status)

            def _pub_joint_state(self) -> None:
                q = read_joints_rad(self.piper)
                self._q_meas = q
                msg = JointState()
                msg.header.stamp = self.get_clock().now().to_msg()
                msg.name = list(JOINT_NAMES)
                msg.position = [float(v) for v in q]
                self._pub_state.publish(msg)

                now = time.monotonic()
                if self._last_cmd_t > 0.0 and (now - self._last_cmd_t) > safety_cfg.cmd_timeout_s:
                    # Resync guard reference to measured joints while idle/holding.
                    self.guard.reset(q)

            def _on_cmd(self, msg: JointState) -> None:
                if len(msg.position) < 6:
                    return
                if hasattr(self.piper, 'isOk') and not self.piper.isOk():
                    self._warn_throttled('CAN connection not OK; ignoring command')
                    return
                q_req = np.array(msg.position[:6], dtype=np.float64)
                q_safe, reason = self.guard.filter(q_req, self._q_meas)
                if q_safe is None:
                    self._reject_count += 1
                    self._warn_throttled(f'Command held by safety guard: {reason}')
                    return
                send_joint_rad(self.piper, q_safe, self.speed_pct)
                self._last_cmd_t = time.monotonic()
                self._cmd_count += 1

            def _warn_throttled(self, text: str) -> None:
                now = time.monotonic()
                if now - self._last_warn_t >= 1.0:
                    self.get_logger().warn(text)
                    self._last_warn_t = now

            def _pub_bridge_status(self) -> None:
                now = time.monotonic()
                cmd_age = (now - self._last_cmd_t) if self._last_cmd_t > 0.0 else None
                payload = {
                    'can': args.can,
                    'mode': read_ctrl_mode(self.piper),
                    'speed_pct': self.speed_pct,
                    'cmd_count': self._cmd_count,
                    'reject_count': self._reject_count,
                    'cmd_age_s': round(cmd_age, 3) if cmd_age is not None else None,
                    'q_deg': np.round(np.degrees(self._q_meas), 2).tolist(),
                }
                self._pub_status.publish(String(data=json.dumps(payload)))

        node = None
        try:
            node = LivePiperBridge()
            rclpy.spin(node)
        except KeyboardInterrupt:
            pass
        finally:
            try:
                if node is not None and hasattr(piper, 'isOk') and piper.isOk():
                    # Hold current measured position cleanly on exit rather than dropping power.
                    q_hold = read_joints_rad(piper)
                    send_joint_rad(piper, q_hold, min(speed_pct, 25))
            except Exception:
                pass
            try:
                piper.DisconnectPort()
            except Exception:
                pass
            if node is not None:
                node.destroy_node()
            rclpy.try_shutdown()


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description='Pragmatic PiPER CAN bridge for real-robot PBVS tracking'
    )
    parser.add_argument('--can', default='can0', help='CAN interface (default: can0)')
    parser.add_argument('--speed', type=int, default=40, help='Firmware speed cap 10..100 (default: 40)')
    parser.add_argument('--lift', action='store_true', help='Smoothly lift to READY_POSE on startup')
    parser.add_argument('--lift-duration', type=float, default=3.0, help='Lift duration in seconds (default: 3.0)')
    parser.add_argument('--lift-speed', type=int, default=35, help='Max firmware speed during lift (default: 35)')
    parser.add_argument('--pub-hz', type=float, default=100.0, help='Joint feedback publish Hz (default: 100)')
    parser.add_argument('--kinematic-model', default='pre_1_6_3', choices=['pre_1_6_3', 'current'])
    parser.add_argument('--tcp-z', type=float, default=0.1358, help='TCP Z offset for workspace check (m)')
    parser.add_argument('--joint-margin', type=float, default=0.03, help='Soft joint limit margin (rad)')
    parser.add_argument('--max-step', type=float, default=0.06, help='Max per-command step (rad)')
    parser.add_argument('--max-lead', type=float, default=0.16, help='Max command lead from measured joints (rad)')
    parser.add_argument('--z-min', type=float, default=0.05, help='Minimum flange/TCP height Z (m)')
    parser.add_argument('--max-radius', type=float, default=0.72, help='Maximum horizontal reach (m)')
    parser.add_argument('--cmd-timeout', type=float, default=0.25, help='Command timeout for resync (s)')
    parser.add_argument('--state-topic', default='/pbvs/live/measured_joints')
    parser.add_argument('--cmd-topic', default='/pbvs/live/joint_cmd')
    return parser


def main(argv: Optional[list[str]] = None) -> None:
    parser = build_arg_parser()
    args, ros_args = parser.parse_known_args(argv)
    if os.environ.get('ROS_DOMAIN_ID') is None:
        os.environ['ROS_DOMAIN_ID'] = '76'
    run_bridge_node(args, ros_args)


if __name__ == '__main__':
    main()
