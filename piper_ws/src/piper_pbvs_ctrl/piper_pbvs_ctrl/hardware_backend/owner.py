"""One CAN owner. Private parent/child IPC, no ROS command subscriptions."""
import hashlib
import os
from pathlib import Path
import signal
import time
from .driver import exclusive, connect, PiperHardwareBackend
from ..state_monitor import FrameCache, startup_feedback
from ..safety.supervisor import SafetySupervisor
from ..safety.permit import site_policy, validate
from ..shadow import kinematics
from ..robot_interface import check

LOCK = '/tmp/piper-pbvs-owner.lock'
LATCH = Path('/var/lib/piper-pbvs/stop.lock')


def standstill(cache, guard, cfg, control=False):
    end = time.monotonic()+guard.limits.stop_timeout
    guard.last_sample = guard.still_since = None
    while time.monotonic() < end:
        result = cache.sample(None, cfg['joint_age'], cfg['pair_skew'], control)
        if result:
            stamp, q = result
            wall, mono = time.time(), time.monotonic()
            guard.feedback(mono, mono-(wall-stamp), q)
            if guard.stopped(mono):
                return True
        time.sleep(.002)
    return False


def finite_request(ref, image, goal, site, now):
    from ..robot_interface import vector
    from ..safety.supervisor import fresh
    ref.validate(hardware=True)
    vector(goal, 7)
    fresh(now, image, site['settings']['image_age'])
    fresh(now, ref.stamp, site['limits']['command_age'])
    return ref.speed_percent == site['speed_percent'] and image <= ref.stamp


def serve(line, arm, cache, site, guard, permit, clock=time.monotonic):
    cfg = site['settings']
    backend = PiperHardwareBackend(arm, guard, clock)
    try:
        check(standstill(cache, guard, cfg, True), 'initial standstill unconfirmed')
        if cfg.get('controller') == 'alignment':
            issues = guard.kin.planning_issues(guard.last_sample[1])
            if issues:
                line.send(('initial_pose_blocked', issues))
                return
        line.send(('ready',))
        start = clock()
        while True:
            now = clock()
            check(permit(), 'site configuration or session changed')
            check(arm.isOk(), 'communication fault')
            if guard.state == 'ACTIVE':
                guard.watchdog(now)
            else:
                check(now-start < 10, 'no validated observation within start window')
            result = cache.sample(None, cfg['joint_age'], cfg['pair_skew'], True)
            if result:
                stamp, q = result
                wall, now = time.time(), clock()
                guard.feedback(now, now-(wall-stamp), q)
            if guard.state == 'ACTIVE':
                check(guard.last_sample is not None, 'no measured joints')
            if line.poll(.002):
                request = line.recv()
                if request is None:
                    break
                if request == 'sample':
                    stamp, q = guard.last_sample
                    # Single small reply per outstanding request; never stream to a blocked reader.
                    line.send(('state', stamp, tuple(q)))
                    continue
                ref, image, goal = request
                if guard.state == 'DISABLED':
                    check(finite_request(ref, image, goal, site, clock()), 'invalid first request')
                    guard.authorize(clock(), permit=True, owner=True)
                    line.send(('armed',))
                    continue  # discard the first reference, require a fresh post-arm command
                check(ref.speed_percent == site['speed_percent'], 'unapproved speed')
                backend.observe(image, goal)
                backend.submit(ref)
                line.send(('accepted',))
    finally:
        try:
            if guard.state != 'DISABLED':
                backend.stop()
        finally:
            ok = standstill(cache, guard, cfg)
            print('STOP_CONFIRMED' if ok else 'STOP UNCONFIRMED: INDEPENDENT PROTECTION REQUIRED', flush=True)
            check(ok, 'unconfirmed stop')


def owner(line, digest, deadline, reset=False, switch=False, initialize=False):
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    def terminate(*_):
        raise SystemExit('owner termination requested')
    signal.signal(signal.SIGTERM, terminate)
    with exclusive(LOCK):
        site, approved = site_policy()
        check(digest == approved and time.monotonic() < deadline, 'stale authorization')
        check(not switch or (not reset and site.get('allow_mode_switch') is True),
              'mode switch not approved')
        guard = SafetySupervisor(validate(site), kinematics(site['settings']))
        if initialize:
            from .initialize import enable, move, validate_goal
            check(not reset and site['settings'].get('controller') == 'alignment', 'invalid initialization')
            validate_goal(guard)
        cache = FrameCache()
        if not reset:
            import can
            filters = [dict(can_id=k, can_mask=0x7ff, extended=False)
                       for k in cache.PAIRS + cache.STATUS]
            try:
                with can.Bus(channel=site['channel'], interface='socketcan',
                             can_filters=filters) as bus:
                    initial = startup_feedback(bus, site['settings'], guard,
                                               min(deadline, time.monotonic()+1.), switch=switch, initialize=initialize)
                check(time.monotonic() < deadline and site_policy()[1] == digest,
                      'stale authorization')
            except (ValueError, OSError, can.CanError) as exc:
                line.send(('startup_blocked', str(exc)))
                return
            # A crash, abrupt power loss or normal exit must all require a new manual reset.
            with LATCH.open('x') as f:
                f.write(digest+'\n')
                f.flush()
                os.fsync(f.fileno())
        else:
            check(LATCH.is_file(), 'nothing to reset')
        legacy = site['settings'].get('kinematic_model') == 'pre_1_6_3'
        arm = connect(site['channel'], cache, dh_is_offset=0 if legacy else 1)
        try:
            if reset:
                guard.latch('manual reset')
                check(standstill(cache, guard, site['settings']), 'standstill required')
                guard.reset(time.monotonic(), manual=True)
                LATCH.rename(LATCH.with_name(f'stop.{time.time_ns()}.ack'))
                print('Reset acknowledged. No enable or motion sent.')
            else:
                def valid():
                    return LATCH.is_file() and hashlib.sha256(Path('/etc/piper-pbvs/site.yaml').read_bytes()).hexdigest() == digest
                def authorized():
                    return time.monotonic() < deadline and not line.poll() and valid()

                try:
                    if initialize:
                        initial = enable(arm, cache, guard, site, initial, authorized, deadline)
                    if switch and initial != 'ready':
                        from .mode import prepare_mode
                        prepare_mode(arm, cache, guard, site, initial, authorized, deadline, initialize=initialize)
                        check(authorized(), 'mode transition authorization expired')
                    if initialize:
                        pulse = 0.

                        def connected():
                            nonlocal pulse
                            if line.poll() or not valid():
                                return False
                            if time.monotonic() >= pulse:
                                line.send(('initializing',))
                                if not line.poll(.03) or line.recv() != ('continue',):
                                    return False
                                pulse = time.monotonic() + .04
                            return True

                        check(authorized(), 'startup expired')
                        move(arm, cache, guard, site, connected)
                        check(connected(), 'initialization interrupted before tracking')
                        print('READY_POSE_CONFIRMED', flush=True)
                except BaseException as exc:
                    if initialize:
                        PiperHardwareBackend(arm, guard).stop()
                    line.send(('initialization_failed' if initialize else 'mode_switch_failed', str(exc)))
                    raise
                serve(line, arm, cache, site, guard, valid)
        finally:
            arm.DisconnectPort()
