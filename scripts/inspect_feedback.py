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
from piper_pbvs_ctrl.kinematics import PiperKinematics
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
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--channel', required=True, type=str)
    args = parser.parse_args()
    if not re.fullmatch('can[0-9]+', args.channel):
        parser.error('physical canN interface required')
    filters = [dict(can_id=k, can_mask=0x7ff, extended=False)
               for k in FrameCache.PAIRS + FrameCache.STATUS]
    with exclusive(LOCK), can.Bus(channel=args.channel, interface='socketcan',
                                  can_filters=filters) as bus:
        result = inspect(bus)
    print(json.dumps(result, indent=2))
    if not result['joint_samples'] or not result['status_hex'] or not all(result['drive_status_hex'].values()):
        sys.exit('incomplete feedback')
