"""Explicit, operator-confirmed startup only. No emergency reset or gripper commands."""
import time
import numpy as np
from ..kinematics import require_start, initialization_issues
from ..robot_interface import check, Reference
from ..safety.supervisor import SafetySupervisor
from .driver import PiperHardwareBackend

# 4800bd8 real_piper_can_bridge.READY_POSE, radians
READY = (0., 1., -.95, 0., .65, 0.)


def validate_goal(guard):
    goal = np.array(READY)
    guard.inside(goal)
    check(not guard.kin.planning_issues(goal), 'invalid ready pose')
    return goal


def plan(guard, start):
    goal = validate_goal(guard)
    speed = min(.08, guard.limits.velocity * .5, min(guard.kin.max_joint_vel) * .5)
    duration = max(2.5, 1.875 * max(abs(goal-start)) / speed)
    check(duration <= 60, 'initial path too long')
    for q in np.linspace(start, goal, int(duration * 50) + 2):
        guard.inside(q)
        check(not initialization_issues(guard.kin, q), 'initial path outside planning margin')
    return goal, duration


def enable(arm, cache, guard, site, mode, valid, deadline):
    """Require stable, uniform drive state before a single enable request."""
    cfg = site['settings']
    after = time.time()
    previous = after
    enabled = None
    planned = False
    sent = False
    first = None
    exiting = False
    confirmations = 0
    stage_end = deadline
    while time.monotonic() < min(deadline, stage_end):
        check(valid() and arm.isOk(), 'startup interrupted')
        sample = cache.startup_snapshot(cfg['joint_age'], cfg['pair_skew'], after,
                                        inspect_drives=True)
        if sample and sample[1] > previous:
            state, previous, q, on = sample
            if exiting and state != 'teaching':
                check(state in ('standby', 'ready'), f'退出示教后状态异常 {state}')
                mode = state
                exiting = False
                stage_end = deadline
                guard.last_sample = guard.still_since = None
            check(state == mode, f'mode changed during enable: expected {mode}, got {state}')
            if enabled is None:
                enabled = on
                first = np.array(q)
            check(on == enabled or (sent and on), 'unexpected drive change')
            delta = abs(first-q)
            if max(delta) > guard.limits.step:
                raise ValueError(f'使能阶段 J{delta.argmax()+1} 偏移 {max(delta):.5f} rad，'
                                 f'上限 {guard.limits.step:.5f} rad')
            if sent and on and not enabled:
                enabled = True
                guard.last_sample = guard.still_since = None
            now = time.monotonic()
            require_start(guard, q, initialize=True)
            guard.feedback(now, now-(time.time()-previous), q)
            if on:
                confirmations += 1
            if guard.stopped(now):
                if on and confirmations >= 2:
                    return mode
                if not sent and not exiting:
                    check(mode in ('ready', 'standby', 'teaching'), 'unknown mode')
                    if not planned:
                        plan(guard, first)
                        planned = True
                        guard.last_sample = guard.still_since = None
                        after = time.time()
                        continue
                    check(valid() and arm.isOk() and time.monotonic() < deadline, 'enable cancelled')
                    if mode == 'teaching':
                        check(site.get('allow_mode_switch') is True, '现场配置未允许退出示教')
                        arm.MotionCtrl_1(0, 0, 2)
                        exiting = True
                        stage_end = time.monotonic() + guard.limits.stop_timeout
                        after = time.time()
                        guard.last_sample = guard.still_since = None
                        continue
                    arm.EnableArm(7, 0x02)
                    sent = True
                    after = time.time()
        time.sleep(.002)
    stage = '等待退出示教反馈' if exiting else ('等待六轴使能确认' if sent else '等待初始停稳')
    raise ValueError(f'enable or standstill timeout: {stage}，模式 {mode}，使能确认 {confirmations} 帧')


def move(arm, cache, guard, site, valid):
    """Separate joint-only session; never substitute synthetic camera observations."""
    cfg = site['settings']
    check(guard.stopped(time.monotonic()), 'initial standstill required')
    start = np.array(guard.last_sample[1])
    goal, duration = plan(guard, start)
    g = SafetySupervisor(guard.limits, guard.kin)
    backend = PiperHardwareBackend(arm, g, time.monotonic)
    period = .02
    begin = time.monotonic()
    last = origin = begin
    while time.monotonic() - begin < duration + 2*g.limits.stop_timeout:
        check(valid() and arm.isOk(), 'initialization interrupted')
        result = cache.sample(None, cfg['joint_age'], cfg['pair_skew'], True)
        now = time.monotonic()
        if g.state == 'ACTIVE':
            check(now-origin <= duration + g.limits.stop_timeout, 'arrival timeout')
            g.watchdog(now)
        else:
            check(now-begin <= g.limits.stop_timeout, 'no stable feedback before ready move')
        if result:
            stamp, q = result
            check(not initialization_issues(g.kin, q), 'initial feedback outside margin')
            g.feedback(now, now-(time.time()-stamp), q)
            if g.state == 'DISABLED':
                check(max(abs(start-q)) <= g.limits.step, 'initial pose changed')
                if g.stopped(now):
                    g.authorize(now, permit=True, owner=True)
                    last = origin = now
            elif now-last >= period:
                elapsed = now-origin
                u = min(1., elapsed/duration)
                point = start + (goal-start)*(u**3*(10-15*u+6*u*u))
                ref = Reference(now, tuple(point), min(5, site['speed_percent']), now-last)
                # Check the quantized accepted reference before sending. The fixed
                # goal lies inside both margins and the interpolant is monotone.
                previous = g.q.copy()
                g.accept_initial(now, ref)
                if previous[1] < g.kin.safe_lower[1]:
                    check(g.q[1] >= previous[1], 'J2 outward startup step')
                if previous[2] > g.kin.safe_upper[2]:
                    check(g.q[2] <= previous[2], 'J3 outward startup step')
                check(valid(), 'initialization cancelled')
                backend.send_checked(ref)
                last = now
                if elapsed >= duration and max(abs(goal-q)) <= min(.003, g.limits.following) and g.stopped(now):
                    require_start(g, q)  # Strict tracking margins before handoff.
                    return
        time.sleep(.002)
    raise ValueError('ready pose or standstill not confirmed')
