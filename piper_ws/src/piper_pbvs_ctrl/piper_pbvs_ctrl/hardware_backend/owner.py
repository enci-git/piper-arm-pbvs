"""One CAN owner. Private parent/child IPC, no ROS command subscriptions."""
import os
from pathlib import Path
import signal
import time
from .driver import exclusive, connect, PiperHardwareBackend
from ..state_monitor import FrameCache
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
            wall = time.time()
            check(wall < site['expires_unix'] and permit(), 'permission revoked')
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


def owner(line, digest, deadline, reset=False):
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    def terminate(*_):
        raise SystemExit('owner termination requested')
    signal.signal(signal.SIGTERM, terminate)
    with exclusive(LOCK):
        site, approved = site_policy()
        check(digest == approved and time.monotonic() < deadline, 'stale authorization')
        guard = SafetySupervisor(validate(site), kinematics(site['settings']))
        cache = FrameCache()
        if not reset:
            # A crash, abrupt power loss or normal exit must all require a new manual reset.
            with LATCH.open('x') as f:
                f.write(digest+'\n')
                f.flush()
                os.fsync(f.fileno())
        else:
            check(LATCH.is_file(), 'nothing to reset')
        arm = connect(site['channel'], cache)
        try:
            if reset:
                guard.latch('manual reset')
                check(standstill(cache, guard, site['settings']), 'standstill required')
                guard.reset(time.monotonic(), manual=True)
                LATCH.rename(LATCH.with_name(f'stop.{time.time_ns()}.ack'))
                print('Reset acknowledged. No enable or motion sent.')
            else:
                def valid():
                    return LATCH.is_file() and Path('/etc/piper-pbvs/accepted.sha256').read_text().strip() == digest
                serve(line, arm, cache, site, guard, valid)
        finally:
            arm.DisconnectPort()
