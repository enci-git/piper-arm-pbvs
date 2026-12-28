"""Simulated time and feedback only. Never construct a hardware connection."""
from unittest.mock import Mock
from dataclasses import replace
import numpy as np
import pytest
from piper_pbvs_ctrl.hardware_backend import initialize as init
from piper_pbvs_ctrl.kinematics import PiperKinematics
from piper_pbvs_ctrl.safety.supervisor import Limits, SafetySupervisor
from piper_pbvs_ctrl.state_monitor import FrameCache

SITE = dict(speed_percent=5, settings=dict(joint_age=.05, pair_skew=.001))
Q = (0., 1.1, -1., 0., .61, 0.)


class Fake:
    now = 10.
    q = target = Q
    enabled = False

    def monotonic(self):
        return self.now

    time = monotonic

    def sleep(self, dt):
        self.now += dt
        self.q = tuple(np.array(self.q) + np.clip(np.subtract(self.target, self.q), -.13*dt, .13*dt))

    def startup_snapshot(self, age, skew, after, **kw):
        return 'ready', self.now, self.q, self.enabled

    def sample(self, *args):
        return self.now, self.q


@pytest.fixture
def setup(monkeypatch):
    sim = Fake()
    monkeypatch.setattr(init, 'time', sim)
    arm = Mock()
    arm.isOk.return_value = True
    arm.EnableArm.side_effect = lambda *a: setattr(sim, 'enabled', True)
    arm.JointCtrl.side_effect = lambda *a: setattr(sim, 'target', tuple(np.deg2rad(np.array(a)/1000)))
    limits = Limits((-2., 0., -2., -1., -1., -1.), (2., 2., 0., 1., 1., 1.),
                    (.16, -.2, .08), (.69, .39, .52), .2, 4., 400., .006, .01, .02, .12,
                    .14, .05, .08, .04, .005, .5, 2., 5)
    guard = SafetySupervisor(limits, PiperKinematics(max_joint_vel_scale=.04))
    return arm, sim, guard


@pytest.mark.parametrize('enabled', [False, True])
def test_ready_path(setup, enabled):
    arm, sim, g = setup
    sim.enabled = enabled
    init.enable(arm, sim, g, SITE, 'ready', lambda: True, 15.)
    if enabled:
        arm.EnableArm.assert_not_called()
    else:
        arm.EnableArm.assert_called_once_with(7, 2)
    arm.JointCtrl.assert_not_called()
    init.move(arm, sim, g, SITE, lambda: True)
    np.testing.assert_allclose(sim.q, init.READY, atol=.00001)
    assert arm.JointCtrl.call_count > 100
    assert g.state == 'DISABLED'
    arm.MotionCtrl_1.assert_not_called()


@pytest.mark.parametrize('problem', ['expired', 'disabled', 'outside', 'outage', 'goal'])
def test_refuse_start(setup, problem):
    arm, sim, g = setup
    if problem == 'disabled':
        arm.EnableArm.side_effect = None
    if problem == 'outside':
        sim.q = (0., -.04, .07, 0., .4, 0.)
    if problem == 'outage':
        arm.isOk.return_value = False
    if problem == 'goal':
        g.limits = replace(g.limits, upper=(2., 2., 0., 1., .63, 1.))
    with pytest.raises(ValueError):
        init.enable(arm, sim, g, SITE, 'ready', lambda: problem != 'expired', 14.)
    assert arm.EnableArm.call_count == int(problem == 'disabled')
    arm.JointCtrl.assert_not_called()


@pytest.mark.parametrize('problem', ['cancel', 'stuck', 'lost'])
def test_interrupt(setup, problem):
    arm, sim, g = setup
    init.enable(arm, sim, g, SITE, 'ready', lambda: True, 15.)
    if problem == 'stuck':
        arm.JointCtrl.side_effect = None
    if problem == 'lost':
        sim.sample = lambda *args: None
    with pytest.raises(ValueError):
        init.move(arm, sim, g, SITE, lambda: problem != 'cancel' or arm.JointCtrl.call_count < 3)
    if problem == 'cancel':
        assert arm.JointCtrl.call_count == 3
    if problem == 'lost':
        arm.JointCtrl.assert_not_called()


def test_mixed_status_rejected():
    import time
    c = FrameCache()
    for key in c.PAIRS + c.STATUS:
        data = bytearray(8)
        if key == 0x261:
            data[5] = 0x40
        c.frames[key] = time.time(), bytes(data)
    with pytest.raises(ValueError, match='drives'):
        c.startup_snapshot(.05, .001, 0., inspect_drives=True)


@pytest.mark.parametrize('destination', ['standby', 'ready'])
def test_exit_disabled_teaching_before_enable(setup, destination):
    arm, sim, g = setup
    site = dict(SITE, allow_mode_switch=True)
    events = []

    def snapshot(age, skew, after, **kw):
        mode = destination if events and sim.now-events[0][1] > .08 else 'teaching'
        return mode, sim.now, sim.q, sim.enabled

    sim.startup_snapshot = snapshot
    arm.MotionCtrl_1.side_effect = lambda *a: events.append(('exit', sim.now))

    def turn_on(*args):
        events.append(('enable', sim.now))
        sim.enabled = True

    arm.EnableArm.side_effect = turn_on
    assert init.enable(arm, sim, g, site, 'teaching', lambda: True, 16.) == destination
    arm.MotionCtrl_1.assert_called_once_with(0, 0, 2)
    arm.EnableArm.assert_called_once_with(7, 2)
    assert events[1][1]-events[0][1] >= .08 + g.limits.still_time
    arm.JointCtrl.assert_not_called()


@pytest.mark.parametrize('reason', ['stuck', 'revoked', 'forbidden', 'unexpected', 'drift'])
def test_disabled_teaching_no_unconfirmed_enable(setup, reason):
    arm, sim, g = setup
    site = dict(SITE, allow_mode_switch=reason != 'forbidden')

    def snapshot(*args, **kwargs):
        q = sim.q
        mode = 'teaching'
        if arm.MotionCtrl_1.called:
            if reason == 'unexpected':
                mode = 'fault'
            if reason == 'drift':
                q = tuple(np.array(q) + .01)
        return mode, sim.now, q, False

    sim.startup_snapshot = snapshot
    with pytest.raises(ValueError):
        init.enable(arm, sim, g, site, 'teaching',
                    lambda: reason != 'revoked' or not arm.MotionCtrl_1.called, 14.)
    assert arm.MotionCtrl_1.call_count == int(reason != 'forbidden')
    arm.EnableArm.assert_not_called()
    arm.JointCtrl.assert_not_called()


@pytest.mark.parametrize('j2,j3,reason', [(-2.237, 4.239, '超出现场关节限位'),
                                          (-1.181, 1.637, '超出现场关节限位'),
                                          (177.6, -169., '超出现场关节限位')])
def test_historical_joint_diagnostics(setup, j2, j3, reason):
    arm, sim, g = setup
    sim.q = sim.target = tuple(np.deg2rad([0., j2, j3, 0., 22., 0.]))
    with pytest.raises(ValueError) as exc:
        init.enable(arm, sim, g, SITE, 'ready', lambda: True, 15.)
    assert all(v in str(exc.value) for v in [reason, f'J2 {j2:.3f}°', f'J3 {j3:.3f}°'])
    arm.EnableArm.assert_not_called()
    arm.JointCtrl.assert_not_called()


def test_teaching_enabled_skips_enable(setup):
    arm, sim, g = setup
    sim.startup_snapshot = lambda *a, **kw: ('teaching', sim.now, sim.q, True)
    assert init.enable(arm, sim, g, SITE, 'teaching', lambda: True, 14.) == 'teaching'
    arm.EnableArm.assert_not_called()
    arm.MotionCtrl_1.assert_not_called()


def test_passive_report(setup, monkeypatch):
    from pathlib import Path
    import runpy
    _, _, g = setup
    diagnose = runpy.run_path(str(Path(__file__).resolve().parents[4] /
                                  'scripts/inspect_feedback.py'))['diagnose']
    scope = diagnose.__globals__
    site = dict(SITE, channel='can0', allow_mode_switch=True)
    monkeypatch.setitem(scope, 'site_policy', lambda: (site, 'test'))
    monkeypatch.setitem(scope, 'validate', lambda _: g.limits)
    monkeypatch.setitem(scope, 'kinematics', lambda _: g.kin)
    report = dict(status_hex={'0200000000000000': 5},
                  drive_status_hex={hex(i): {'0x0': 1} for i in range(0x261, 0x267)},
                  last_q_rad=Q, max_pair_skew_ms=.1)
    diagnose(report, 'can0')
    assert not report['startup_diagnostics'] and '退出示教' in report['startup_sequence']
    assert report['estimated_move_seconds'] >= 2.5
    report.update(last_q_rad=[0., -.02, .05, 0., .3, 0.], max_pair_skew_ms=2.)
    diagnose(report, 'can0')
    text = ' '.join(report['startup_diagnostics'])
    assert 'J2' in text and 'J3' in text and '2.000 ms' in text
    assert 'estimated_move_seconds' not in report
    assert report['first_step_audit']['no_admissible_first_step']
    for j2, j3 in [(-2.237, 4.239), (-3., 6.), (0., 0.)]:
        report['last_q_rad'] = np.deg2rad([0., j2, j3, 0., 22., 0.]).tolist()
        diagnose(report, 'can0')
        audit = report['first_step_audit']
        assert audit['minimum_delta_deg'][1:3] == [-j2, j3]
        assert audit['no_admissible_first_step'] == (j2 < 0)
        if not j2:
            assert not report['initialization_issues'] and report['last_planning_issues']


@pytest.mark.parametrize('j2,j3,preview', [(-3., 6., True), (-2.237, 4.239, True),
                                         (-3.001, 6., False), (-3., 6.001, False)])
def test_preview_is_not_drive_authority(setup, j2, j3, preview):
    from piper_pbvs_ctrl.shadow import preview_only
    arm, sim, g = setup
    q = np.deg2rad([-2.023, j2, j3, 3.13, 22.756, -10.474])
    assert preview_only(g.kin, g.kin.planning_issues(q)) == preview
    sim.q = sim.target = tuple(q)
    with pytest.raises(ValueError, match='initial_pose_blocked'):
        init.enable(arm, sim, g, SITE, 'ready', lambda: True, 15.)
    arm.EnableArm.assert_not_called()
    arm.JointCtrl.assert_not_called()


@pytest.mark.parametrize('case', ['recover', 'outside', 'lost', 'fault', 'cancel', 'fixed', 'fixed_enabled'])
def test_passive_wait_before_confirmation(setup, monkeypatch, case):
    import struct
    from types import SimpleNamespace
    from piper_pbvs_ctrl.hardware_backend import start_wait
    from piper_pbvs_ctrl import state_monitor
    _, sim, guard = setup
    monkeypatch.setattr(state_monitor, 'time', sim)
    rows = []
    old = [-2023, -2237, 4239, 3130, 22756, -10474]
    if case == 'outside':
        old[1] = -3001
    def frames():
        for cycle in range(1100):
            sim.now += .01
            if cycle >= 5 and case == 'lost':
                continue
            if cycle == 5 and case == 'cancel':
                raise KeyboardInterrupt
            values = old if cycle < 5 or case.startswith('fixed') else [0, 60000, -55000, 0, 35000, 0]
            for key in FrameCache.PAIRS + FrameCache.STATUS:
                data = bytes(8)
                if key in FrameCache.PAIRS:
                    i = 2*FrameCache.PAIRS.index(key)
                    data = struct.pack('>ii', *values[i:i+2])
                if key in FrameCache.STATUS[1:] and case == 'fixed_enabled':
                    data = bytes([0]*5+[0x40,0,0])
                if key == 0x261 and case == 'fault':
                    data = bytes([0]*5+[1,0,0])
                yield SimpleNamespace(arbitration_id=key, timestamp=sim.now, data=data,
                                      is_extended_id=False, is_error_frame=False, is_remote_frame=False)
        while True:
            sim.now += .025
            yield None
    bus = Mock()
    bus.recv.side_effect = frames()
    def run():
        start_wait.wait_for_pose(bus, SITE['settings'], guard, clock=sim.time, wall=sim.time, report=rows.append)
    if case == 'recover':
        run()
        assert '只读等待' in rows[0] and '仍需人工确认' in rows[-1]
        assert sim.now >= 10.55
    elif case.startswith('fixed'):
        disabled = case == 'fixed'
        with pytest.raises(ValueError, match='六轴未使能.*J2.*J3' if disabled else '10 秒'):
            run()
        assert sim.now < (12.1 if disabled else 20.1)
    else:
        with pytest.raises(KeyboardInterrupt if case == 'cancel' else ValueError):
            run()
    bus.send.assert_not_called()


def test_zero_to_ready_and_strict_handoff(setup):
    from piper_pbvs_ctrl.kinematics import require_start
    arm, sim, g = setup
    from pathlib import Path
    import yaml
    from piper_pbvs_ctrl.shadow import kinematics
    cfg = yaml.safe_load((Path(__file__).resolve().parents[1]/'config/shadow.yaml').read_text())
    cfg['joint_scale'] = .04
    g = SafetySupervisor(g.limits, kinematics(cfg))
    sim.q = sim.target = (0.,)*6
    # Sample at 100 Hz to simulate a finite feedback rate.
    advance = sim.sleep
    sim.sleep = lambda dt: advance(.01)
    with pytest.raises(ValueError, match='规划余量'):
        require_start(g, sim.q)
    init.enable(arm, sim, g, SITE, 'ready', lambda: True, 15.)
    arm.EnableArm.assert_called_once_with(7, 2)
    init.move(arm, sim, g, SITE, lambda: True)
    sent = np.array([c.args for c in arm.JointCtrl.call_args_list])
    assert len(sent) > 100
    assert np.all(sent[:, 1] >= 0) and np.all(sent[:, 2] <= 0)
    assert np.all(np.diff(sent[:, 1]) >= 0) and np.all(np.diff(sent[:, 2]) <= 0)
    require_start(g, sim.q)
    np.testing.assert_allclose(sim.q, init.READY, atol=.00001)
    with pytest.raises(ValueError, match='规划余量'):
        require_start(g, (0.,)*6)


@pytest.mark.parametrize('axis,deg', [(1, -.001), (2, .001), (1, 179.), (2, -169.), (0, 149.)])
def test_zero_margin_exceptions_are_one_sided(setup, axis, deg):
    from piper_pbvs_ctrl.kinematics import initialization_issues
    _, _, g = setup
    q = np.zeros(6)
    q[axis] = np.deg2rad(deg)
    assert initialization_issues(g.kin, q)
