"""Startup-only mode handshake. No enable, emergency recovery, or position commands."""
import time
from ..robot_interface import check
from ..kinematics import initialization_issues


def transition(arm, initial, wait_still, authorized, speed):
    """Each request is single-shot and must be followed by fresh feedback."""
    check(initial in ('teaching', 'standby', 'ready'), 'unknown startup mode')
    check(type(speed) is int and 1 <= speed <= 100, 'missing approved speed')
    mode = wait_still({initial}, None)
    if mode == 'teaching':
        check(authorized() and arm.isOk(), 'mode transition denied')
        arm.MotionCtrl_1(0, 0, 2)  # end drag teaching; emergency field stays inactive
        mode = wait_still({'standby', 'ready'}, 'teaching')
    if mode == 'standby':
        check(authorized() and arm.isOk(), 'mode transition denied')
        arm.ModeCtrl(1, 1, speed, 0)
        mode = wait_still({'ready'}, 'standby')
    check(mode == 'ready', 'CAN MOVE J not confirmed')


def prepare_mode(arm, cache, guard, site, initial, authorized, deadline, *, initialize=False):
    cfg = site['settings']
    check(site.get('allow_mode_switch') is True, 'mode switch not approved')

    def wait_still(expected, previous):
        after = time.time()
        end = min(deadline, time.monotonic() + guard.limits.stop_timeout)
        guard.last_sample = guard.still_since = None
        selected = None
        last_wall = after
        while time.monotonic() < end:
            sample = cache.startup_snapshot(cfg['joint_age'], cfg['pair_skew'], after)
            if sample:
                mode, stamp, q = sample
                if stamp > last_wall:
                    last_wall = stamp
                    now = time.monotonic()
                    guard.feedback(now, now - (time.time() - stamp), q)
                    issues = (initialization_issues(guard.kin, q) if initialize
                              else guard.kin.planning_issues(q))
                    check(not issues, f'initial pose blocked: {issues}')
                    if mode != previous or selected is not None:
                        check(mode in expected and selected in (None, mode), 'unexpected mode')
                        if selected is None:
                            selected = mode
                            guard.still_since = None
                        elif guard.stopped(now):
                            return selected
            time.sleep(.002)
        raise ValueError('mode or standstill not confirmed')

    transition(arm, initial, wait_still, authorized, site['speed_percent'])
