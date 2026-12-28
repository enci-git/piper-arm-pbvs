#!/usr/bin/env python3
"""Passive PiPER V2 feedback report. No SDK, ROS, transmit or approval path."""
import argparse
from collections import Counter
import json
from pathlib import Path
import re
import sys
import time

import can
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'piper_ws/src/piper_pbvs_ctrl'))
from piper_pbvs_ctrl.hardware_backend.driver import exclusive
from piper_pbvs_ctrl.hardware_backend.owner import LOCK
from piper_pbvs_ctrl.kinematics import PiperKinematics, describe_start, initialization_issues
from piper_pbvs_ctrl.safety.permit import site_policy, validate
from piper_pbvs_ctrl.safety.supervisor import SafetySupervisor
from piper_pbvs_ctrl.shadow import kinematics, preview_only
from piper_pbvs_ctrl.hardware_backend.initialize import plan, READY
from piper_pbvs_ctrl.state_monitor import startup_mode
from piper_pbvs_ctrl.state_monitor import FrameCache


def inspect(bus, seconds=5):
    cache = FrameCache()
    states = Counter()
    drives = {key: Counter() for key in cache.STATUS[1:]}
    samples, skew, ages = [], [], []
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        msg = bus.recv(.1)
        if msg is None:
            continue
        cache.receive(msg)
        if cache.error:
            raise ValueError('invalid or non-monotonic feedback')
        if len(cache.frames) == len(cache.PAIRS + cache.STATUS):
            ages.append(time.time() - min(t for t, _ in cache.frames.values()))
        key = msg.arbitration_id
        if key == 0x2A1:
            states[msg.data.hex()] += 1
        elif key in drives:
            drives[key][hex(msg.data[5])] += 1
        elif key in cache.PAIRS:
            sample = cache.sample(time.time(), .15, .03)
            if sample:
                samples.append(sample)
                skew.append(np.ptp([cache.frames[k][0] for k in cache.PAIRS]))
    report = dict(diagnostic_only=True, status_hex=states, drive_status_hex={
        hex(k): v for k, v in drives.items()}, joint_samples=len(samples))
    if ages:
        report['max_oldest_feedback_ms'] = max(ages)*1000
    if samples:
        stamps, angles = zip(*samples)
        report.update(joint_deg_range=np.degrees([np.min(angles, axis=0),
                      np.max(angles, axis=0)]).round(4).tolist(),
                      max_pair_skew_ms=max(skew)*1000,
                      max_gap_ms=max(np.diff(stamps), default=0.)*1000,
                      last_planning_issues=PiperKinematics().planning_issues(angles[-1]))
        report["last_q_rad"] = list(angles[-1])
    return report


def first_step_audit(q, limits):
    """Necessary position constraints only. Never return a motion reference."""
    distance = np.maximum(0., np.maximum(limits.lower - q, q - limits.upper))
    return {
        'minimum_delta_deg': np.degrees(distance).round(6).tolist(),
        'step_limit_deg': round(float(np.degrees(limits.step)), 6),
        'following_limit_deg': round(float(np.degrees(limits.following)), 6),
        'no_admissible_first_step': bool(np.any(distance > min(limits.step, limits.following))),
    }


def diagnose(report, channel):
    """Offline calculations on a completed passive capture. Never authorize."""
    site, _ = site_policy()
    cfg = site['settings']
    kin = kinematics(cfg)
    guard = SafetySupervisor(validate(site), kin)
    for key in ('startup_sequence', 'estimated_move_seconds', 'offline_path_check', 'first_step_audit'):
        report.pop(key, None)
    problems = []
    if site['channel'] != channel:
        problems.append(f"通道不符，现场配置为 {site['channel']}")
    states = list(report['status_hex'])
    drives = [list(flags) for flags in report['drive_status_hex'].values()]
    if len(states) != 1:
        problems.append('模式变化或缺少状态反馈')
    else:
        try:
            mode = startup_mode(bytes.fromhex(states[0]), site.get('allow_mode_switch') is True)
            report['mode'] = mode
            if drives == [['0x0']]*6:
                report['drives'] = '六轴未使能'
                if mode == 'teaching':
                    report['startup_sequence'] = '先确认退出示教和停稳，再按需请求使能'
            elif drives == [['0x40']]*6:
                report['drives'] = '六轴已使能'
            else:
                problems.append('驱动状态不一致、缺失或有故障，查看 drive_status_hex')
        except ValueError as exc:
            problems.append(str(exc))
    for field, limit in [('max_oldest_feedback_ms','joint_age'), ('max_pair_skew_ms','pair_skew')]:
        if field in report and report[field] > cfg[limit]*1000:
            problems.append(f'{field} {report[field]:.3f} ms，配置上限 {cfg[limit]*1000:.3f} ms')
    if 'last_q_rad' not in report:
        problems.append('缺少完整的六轴关节反馈')
    else:
        q = np.array(report['last_q_rad'])
        report['first_step_audit'] = first_step_audit(q, guard.limits)
        report['last_planning_issues'] = kin.planning_issues(q)
        report['initialization_issues'] = initialization_issues(kin, q)
        reasons = describe_start(kin, q, guard.limits, initialize=True)
        problems.extend(reasons)
        if preview_only(kin, report['initialization_issues']):
            report['startup_sequence'] = 'J2/J3 位于开机诊断窗口，仅允许只读预览，禁止使能或回位'
            # Geometry audit only. No command stream or controller output.
            points = np.linspace(q, READY, 1001)
            outside = (points < guard.limits.lower) | (points > guard.limits.upper)
            report['offline_path_check'] = dict(
                points=len(points), outside_by_joint=outside.sum(axis=0).tolist(),
                outside_total=int(outside.any(axis=1).sum()),
                goal_inside_limits=not bool(outside[-1].any()))
        if not reasons:
            try:
                _, duration = plan(guard, q)
                report['estimated_move_seconds'] = round(duration, 2)
            except ValueError as exc:
                problems.append(str(exc))
    report['startup_diagnostics'] = problems


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--channel', required=True, type=str)
    parser.add_argument('--recorded', type=Path, help='offline report only, never open CAN')
    args = parser.parse_args()
    if not re.fullmatch('can[0-9]+', args.channel):
        parser.error('physical canN interface required')
    if args.recorded:
        result = json.loads(args.recorded.read_text())
        if result.get('diagnostic_only') is not True:
            parser.error('expected a diagnostic capture')
        if 'last_q_rad' not in result:
            bounds = np.asarray(result['joint_deg_range'], dtype=float)
            if bounds.shape != (2, 6) or not np.array_equal(*bounds):
                parser.error('历史记录没有末帧且关节范围不固定，不能推断同步姿态')
            result['last_q_rad'] = np.deg2rad(bounds[0]).tolist()
        result['source_file'] = str(args.recorded)
    else:
        filters = [dict(can_id=k, can_mask=0x7ff, extended=False)
                   for k in FrameCache.PAIRS + FrameCache.STATUS]
        with exclusive(LOCK), can.Bus(channel=args.channel, interface='socketcan',
                                      can_filters=filters) as bus:
            result = inspect(bus)
    try:
        diagnose(result, args.channel)
    except (OSError, ValueError, KeyError, TypeError) as exc:
        result['startup_diagnostics'] = [f'无法核对现场配置 {exc}']
    print(json.dumps(result, indent=2, ensure_ascii=False))
    if not result['joint_samples'] or not result['status_hex'] or not all(result['drive_status_hex'].values()):
        sys.exit('incomplete feedback')
    if result['startup_diagnostics']:
        sys.exit('只读检查发现异常，未发送控制指令')
