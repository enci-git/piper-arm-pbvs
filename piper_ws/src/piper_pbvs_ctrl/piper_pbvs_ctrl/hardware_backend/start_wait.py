"""Passive startup observation only, before the local confirmation and SDK session."""
import time
import numpy as np

from ..kinematics import describe_start, require_start, initialization_issues
from ..robot_interface import check
from ..shadow import kinematics, preview_only
from ..state_monitor import FrameCache, startup_mode
from ..safety.permit import validate
from ..safety.supervisor import SafetySupervisor
from .driver import exclusive
from .initialize import plan


def wait_for_pose(bus, cfg, guard, *, clock=time.monotonic, wall=time.time, report=print):
    cache = FrameCache()
    needed = set(cache.PAIRS + cache.STATUS)
    seen = set()
    last = clock()
    stable_state = None
    previous = 0.
    next_message = last
    deadline = last + 10.
    blocked_since = None
    while True:
        msg = bus.recv(.025)
        now = clock()
        check(now < deadline, '只读初姿检查超过 10 秒，未确认姿态合规并停稳。未发送指令。')
        check(now-last < 1., '只读等待中断：超过 1 秒没有完整有效反馈，检查 CAN 和帧时差')
        if msg is None or msg.arbitration_id not in needed:
            continue
        cache.receive(msg)
        check(not cache.error, 'invalid CAN startup feedback')
        key = msg.arbitration_id
        if key == 0x2A1:
            startup_mode(msg.data, True)
        if key in cache.STATUS[1:]:
            check(msg.data[5] in (0, 0x40), f'drive fault {key:#x}: {msg.data[5]:#x}')
        seen.add(key)
        if seen != needed:
            continue
        sample = cache.startup_snapshot(cfg['joint_age'], cfg['pair_skew'], previous,
                                        inspect_drives=True)
        if sample is None:
            continue
        seen.clear()
        mode, stamp, q, on = sample
        previous = stamp
        last = now
        issues = initialization_issues(guard.kin, q)
        if preview_only(guard.kin, issues):
            stable_state = None
            guard.last_sample = guard.still_since = None
            if not on:
                if blocked_since is None:
                    blocked_since = now
                if now - blocked_since >= 2.:
                    details = ' / '.join(describe_start(guard.kin, q, guard.limits, initialize=True))
                    raise ValueError(f'六轴未使能，初姿连续 2 秒未进入规划区。{details}。'
                                     '已退出，请核对实际姿态与零位，无需反复启动。')
            else:
                blocked_since = None
            if now >= next_message:
                report('只读等待，不会使能或移动。' + ' / '.join(describe_start(guard.kin, q, guard.limits, initialize=True)))
                next_message = now + 3
            continue
        blocked_since = None
        require_start(guard, q, initialize=True)
        if stable_state != (mode, on):
            stable_state = (mode, on)
            guard.last_sample = guard.still_since = None
        guard.feedback(now, now-(wall()-stamp), q)
        if guard.stopped(now):
            _, duration = plan(guard, np.asarray(q))
            report(f'初姿检查通过，模式 {mode}，预计回位 {duration:.1f} 秒。仍需人工确认。')
            return


def passive_start(site, lock):
    import can
    cfg = site['settings']
    guard = SafetySupervisor(validate(site), kinematics(cfg))
    filters = [dict(can_id=k, can_mask=0x7ff, extended=False)
               for k in FrameCache.PAIRS + FrameCache.STATUS]
    print('正在只读检查开机姿态。按 Ctrl+C 可退出。', flush=True)
    with exclusive(lock), can.Bus(channel=site['channel'], interface='socketcan',
                              can_filters=filters) as bus:
        wait_for_pose(bus, cfg, guard)
