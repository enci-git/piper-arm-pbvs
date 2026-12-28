"""Synthetic only. Fixtures are not hardware settings."""
import io
import json
import struct
from dataclasses import replace
from types import SimpleNamespace
from unittest.mock import Mock
import numpy as np
import pytest

from piper_pbvs_ctrl.kinematics import PiperKinematics
from piper_pbvs_ctrl.robot_interface import Reference, NAMES
from piper_pbvs_ctrl.state_monitor import StateMonitor, FrameCache
from piper_pbvs_ctrl.safety.supervisor import SafetySupervisor, Limits
from piper_pbvs_ctrl.hardware_backend.driver import exclusive, PiperHardwareBackend
from piper_pbvs_ctrl.shadow import ShadowBackend
from piper_pbvs_ctrl.gazebo_backend.backend import GazeboBackend

Q = (0., 1., -1., 0., .5, 0.)
GOAL = (.3, .2, .4, 0., 0., 0., 1.)
REF = Reference(1.1, Q, 5, .1)
LIMITS = Limits((-1., 0., -2., -1., -1., -1.), (1., 2., 0., 1., 1., 1.),
                (-1.,)*3, (1.,)*3, 1., 5., 50., .05, .06, .02, .1,
                .15, .2, .15, .05, .01, .08, 1., 10)


def armed():
    guard = SafetySupervisor(LIMITS, PiperKinematics())
    guard.feedback(.9, .9, Q)
    guard.feedback(1., 1., Q)
    guard.authorize(1., permit=True, owner=True)
    sdk = Mock()
    sdk.isOk.return_value = True
    b = PiperHardwareBackend(sdk, guard, lambda: 1.101)
    b.observe(1.08, GOAL)
    return b


@pytest.mark.parametrize('change', [
    {'speed_percent': v} for v in (None, 0, -1, 11, 101, True, 1.3, float('nan'))
]+[{'q': Q[:5]}, {'q': Q+(0.,)}, {'q': (np.nan,)+Q[1:]}, {'q': (np.inf,)+Q[1:]},
   {'names': NAMES[::-1]}, {'names': NAMES[:-1]}, {'unit': 'deg'}, {'stamp': 0.},
   {'stamp': 1.02}, {'stamp': 1.2}, {'duration': 0}, {'q': (1.4,)+Q[1:]},
   {'q': (.051,)+Q[1:]}])
def test_bad_command_latches(change):
    b = armed()
    with pytest.raises(ValueError):
        b.submit(replace(REF, **change))
    assert b.guard.state == 'FAULT'
    b.sdk.JointCtrl.assert_not_called()
    b.sdk.GripperCtrl.assert_not_called()
    b.sdk.EmergencyStop.assert_called_once_with(1)
    with pytest.raises(ValueError):
        b.submit(REF)


@pytest.mark.parametrize('limit,value', [('velocity', .02), ('acceleration', .1),
                                         ('jerk', 1.), ('step', .001), ('following', .001)])
def test_derivatives(limit, value):
    b = armed()
    b.guard.limits = replace(LIMITS, **{limit: value})
    with pytest.raises(ValueError):
        b.submit(replace(REF, q=(.01,)+Q[1:]))


def test_joint_only_and_repeat():
    b = armed()
    b.submit(REF)
    b.sdk.MotionCtrl_2.assert_called_once_with(1, 1, 5)
    b.sdk.JointCtrl.assert_called_once_with(0, 57296, -57296, 0, 28648, 0)
    b.sdk.GripperCtrl.assert_not_called()
    b.sdk.EnableArm.assert_not_called()
    b.observe(1.08, GOAL)
    with pytest.raises(ValueError):
        b.submit(REF)
    assert b.sdk.JointCtrl.call_count == 1


@pytest.mark.parametrize('stamp,target', [(.5,GOAL), (1.08,(2.,)+GOAL[1:]),
                                           (1.08,(.6,)+GOAL[1:]),
                                           (1.08,GOAL[:3]+(1.,0.,0.,0.))])
def test_observation(stamp, target):
    b = armed()
    b.guard.target = np.array(GOAL)
    b.guard.image = 1.
    b.observe(stamp, target)
    with pytest.raises(ValueError):
        b.submit(REF)


def test_stale_watchdog_and_manual_reset():
    g = armed().guard
    with pytest.raises(ValueError):
        g.watchdog(1.16)
    g.feedback(1.18, 1.18, Q)
    with pytest.raises(ValueError):
        g.reset(1.18, manual=False)
    g.reset(1.18, manual=True)
    assert g.state == 'DISABLED' and not g.gripper_authorized
    with pytest.raises(ValueError):
        g.authorize(1.18, permit=True, owner=False)


def test_motion_not_standstill():
    g = armed().guard
    g.feedback(1.1, 1.1, (.02,)+Q[1:])
    assert not g.stopped(1.1)
    with pytest.raises(ValueError):
        g.feedback(2., 1.2, Q)
    assert g.state == 'FAULT'


def test_can_loss():
    b = armed()
    b.sdk.isOk.return_value = False
    with pytest.raises(ConnectionError):
        b.submit(REF)
    b.sdk.EmergencyStop.assert_not_called()
    b.sdk.JointCtrl.assert_not_called()
    assert b.guard.state == 'FAULT'


def test_unique_owner(tmp_path):
    with exclusive(tmp_path/'lock'):
        with pytest.raises(BlockingIOError):
            with exclusive(tmp_path/'lock'):
                pytest.fail('second owner')


def test_feedback_groups():
    c = FrameCache()
    def add(key, t):
        c.receive(SimpleNamespace(arbitration_id=key, timestamp=t, is_error_frame=False,
                                  is_extended_id=False, is_remote_frame=False,
                                  data=struct.pack('>ii', 90000, -90000)))
    for key in (0x155,0x156,0x157):
        add(key, 1.)
    assert c.sample(1., .1, .01) is None
    for k in c.PAIRS:
        add(k, 1.)
    np.testing.assert_allclose(c.sample(1.,.1,.01)[1], (np.pi/2,-np.pi/2)*3)
    add(c.PAIRS[0], 1.01)
    assert c.sample(1.01,.1,.01) is None
    with pytest.raises(ValueError):
        c.sample(1.2,.1,.01)


def test_monitor():
    m = StateMonitor(.2)
    m.add(1., 1., Q)
    m.add(1.1, 1.1, (.02,)+Q[1:])
    assert m.at(1.05)[0] == pytest.approx(.01)
    with pytest.raises(ValueError):
        m.latest(1.4)
    with pytest.raises(ValueError):
        m.add(1.11, 1.11, Q, NAMES[::-1])


def test_backends():
    record = io.StringIO()
    ShadowBackend(record).submit(REF)
    assert json.loads(record.getvalue())['q'] == list(Q)
    pub = Mock()
    GazeboBackend(pub).submit(REF)
    msg = pub.publish.call_args.args[0]
    assert msg.joint_names == list(NAMES) and msg.points[0].time_from_start.nanosec == 100000000
    assert tuple(msg.points[0].positions) == Q


def test_heartbeat_stops_without_parent(monkeypatch):
    """Exercise owner loop with no ROS, SDK or CAN, using a paused parent."""
    from piper_pbvs_ctrl.hardware_backend import owner
    b = armed()
    guard = b.guard
    guard.state = 'DISABLED'
    line = Mock()
    line.poll.side_effect = [True, False]
    line.recv.return_value = (replace(REF, stamp=1.), .98, GOAL)
    cache = Mock()
    cache.sample.return_value = None
    monkeypatch.setattr(owner, 'standstill', lambda *a: True)
    times = iter([1., 1., 1., 1., 1.16])
    with pytest.raises(ValueError, match='stale'):
        owner.serve(line, b.sdk, cache,
                    {'speed_percent':5,'limits':{'command_age':.05},
                     'settings':{'image_age':.15,'joint_age':.2,'pair_skew':.03}},
                    guard, lambda: True, lambda: next(times))
    b.sdk.EmergencyStop.assert_called_once_with(1)
    b.sdk.JointCtrl.assert_not_called()


def test_channel_failure_during_motion():
    b = armed()
    b.sdk.MotionCtrl_2.side_effect = ConnectionError('write failed')
    with pytest.raises(ConnectionError):
        b.submit(REF)
    b.sdk.JointCtrl.assert_not_called()
    assert b.guard.state == 'FAULT'


def test_incomplete_policy():
    import yaml
    from pathlib import Path
    from piper_pbvs_ctrl.safety.permit import validate, transform
    with pytest.raises(ValueError):
        validate(yaml.safe_load((Path(__file__).resolve().parents[1]/'config/site.template.yaml').read_text()))
    with pytest.raises(ValueError):
        transform(np.zeros((4, 4)))


@pytest.mark.parametrize('changes', [{'depth_status':'missing'}, {'stamp':1.9}, {'stamp':.7},
                                     {'x_m':float('nan')}, {'frame_id':'world'}, {'source':'replay'},
                                     {'qw':0.},{'sync_dt_ms':1.},{'depth_minus_pnp_mm':25}])
def test_reject_vision(changes):
    from piper_pbvs_ctrl.vision.observation import Observation
    data = dict(source='live', stamp=1., state='TRACKING', status='valid', depth_status='valid',
                frame_id='camera_color_optical_frame', x_m=0.,y_m=0.,z_m=.3,qx=0.,qy=0.,qz=0.,qw=1.,
                depth_minus_pnp_mm=0.,depth_m=.3,reprojection_px=.5,sync_dt_ms=0.)
    cfg = dict(frame=data['frame_id'], depth_mm=10, image_age=.15)
    Observation.parse(data,1.05,cfg)
    with pytest.raises(ValueError):
        Observation.parse(dict(data,**changes),1.05,cfg)


def test_original_math_equivalence():
    import yaml
    from pathlib import Path
    from piper_pbvs_ctrl.vision.observation import Observation
    from piper_pbvs_ctrl.shadow import Planner
    from piper_pbvs_ctrl.pbvs_controller import PBVSController, PBVSConfig
    from piper_pbvs_ctrl.handeye_loader import make_transform
    cfg = yaml.safe_load((Path(__file__).resolve().parents[1]/'config/shadow_legacy.yaml').read_text())
    planner = Planner(cfg,np.eye(4))
    kin = PiperKinematics(make_transform([0.,0.,.1358],[0.,0.,0.]),max_joint_vel_scale=.18)
    config = PBVSConfig(hole_to_desired_tool_xyz=(0.,0.,.15),
                        hole_to_desired_tool_rpy=(np.pi,0.,0.),**cfg['pbvs'])
    expected = PBVSController(kin,np.eye(4),config)
    planner.monitor.add(.96,.96,Q)
    for i in range(30):
        t = 1+i/30
        planner.monitor.add(t,t,Q)
        obs = Observation(t-.01,(i*.0001,0.,.3,1.,0.,0.,0.))
        expected.update_visual_observation(np.array(Q),obs.matrix(),obs.stamp)
        truth = expected.compute_step(np.array(Q),t,1/30)
        ref = planner.step(t,t,obs)
        np.testing.assert_allclose(ref.q,truth.q_cmd,rtol=0,atol=1e-12)


def test_owner_lifecycle(monkeypatch):
    from piper_pbvs_ctrl.hardware_backend import owner
    guard = armed().guard
    guard.state = 'DISABLED'
    arm, line, cache = Mock(), Mock(), Mock()
    start = replace(REF, stamp=1.)
    line.recv.side_effect = ['sample', (start, .99, GOAL), (REF,1.08,GOAL), None]
    line.poll.return_value = True
    cache.sample.return_value = None
    times = iter([1., 1., 1., 1., 1., 1.101, 1.101, 1.101, 1.102])
    monkeypatch.setattr(owner, 'standstill', lambda *a: True)
    owner.serve(line, arm, cache,
                {'speed_percent':5,'limits':{'command_age':.05},
                 'settings':{'image_age':.15,'joint_age':.2,'pair_skew':.03}},
                guard,lambda: True,lambda: next(times))
    assert [call.args[0][0] for call in line.send.call_args_list] == ['ready','state','armed','accepted']
    arm.JointCtrl.assert_called_once()
    arm.EmergencyStop.assert_called_once_with(1)
    assert guard.state == 'FAULT'


def test_alignment_owner_rejects_boundary_before_ready(monkeypatch):
    from piper_pbvs_ctrl.hardware_backend import owner
    guard = SafetySupervisor(LIMITS, PiperKinematics())
    guard.feedback(1., 1., (0.,)*6)
    guard.feedback(1.1, 1.1, (0.,)*6)
    arm, line = Mock(), Mock()
    monkeypatch.setattr(owner, 'standstill', lambda *args: True)
    owner.serve(line, arm, Mock(), {'settings': {'controller': 'alignment'}}, guard, lambda: True)
    result, issues = line.send.call_args.args[0]
    assert result == 'initial_pose_blocked'
    assert [x['joint'] for x in issues] == ['joint2', 'joint3']
    assert guard.state == 'DISABLED'
    assert not arm.mock_calls


def test_locked_frame_snapshot_rejects_future(monkeypatch):
    from piper_pbvs_ctrl import state_monitor
    cache = FrameCache()
    def now():
        assert cache.lock.locked()
        return 2.
    monkeypatch.setattr(state_monitor.time, 'time', now)
    for stamp in (1.99, 2.01):
        for key in cache.PAIRS:
            cache.receive(SimpleNamespace(arbitration_id=key, timestamp=stamp, is_error_frame=False,
                                        is_extended_id=False, is_remote_frame=False, data=bytes(8)))
        if stamp < 2:
            assert cache.sample(None, .1, .01)[0] == stamp
        else:
            with pytest.raises(ValueError, match='future'):
                cache.sample(None, .1, .01)


@pytest.mark.parametrize('problem,reason', [
    (None, None), ('teaching', 'CAN MOVE J'), ('disabled', 'drive 3'),
    ('missing', '1/2 cycles'), ('zero', 'initial_pose_blocked'), ('initialize_zero', None),
    ('replay', 'invalid CAN startup feedback')])
def test_startup_reads_two_distinct_cycles(monkeypatch, problem, reason):
    from piper_pbvs_ctrl import state_monitor as sm
    clock = SimpleNamespace(time=lambda: 2., monotonic=lambda: 1.)
    monkeypatch.setattr(sm, 'time', clock)
    frames = []
    for i in range(2):
        for key in FrameCache.PAIRS + FrameCache.STATUS:
            if i and problem == 'missing' and key == 0x263:
                continue
            data = bytearray(8)
            if key == 0x2A1:
                data[:4] = bytes((1, 0, 1, 0))
                if i and problem == 'teaching':
                    data[0] = 2
            elif key in FrameCache.STATUS:
                data[5] = 0 if i and key == 0x263 and problem == 'disabled' else 0x40
            elif problem not in ('zero', 'initialize_zero'):
                j = 2 * FrameCache.PAIRS.index(key)
                data = struct.pack('>ii', *np.rint(np.degrees(Q[j:j+2])*1000).astype(int))
            frames.append(SimpleNamespace(arbitration_id=key, data=data, is_error_frame=False,
                          is_extended_id=False, is_remote_frame=False,
                          timestamp=1.93 if problem == 'replay' else 1.93+.03*i))

    def recv(timeout):
        if frames:
            return frames.pop(0)
        clock.monotonic = lambda: 4.
        return None

    bus = SimpleNamespace(recv=recv)
    cfg = dict(controller='alignment', joint_age=.15, pair_skew=.01)
    guard = SafetySupervisor(LIMITS, PiperKinematics())
    if reason:
        with pytest.raises(ValueError, match=reason):
            sm.startup_feedback(bus, cfg, guard, 3.)
    else:
        sm.startup_feedback(bus, cfg, guard, 3., initialize=problem == 'initialize_zero')
        assert not frames
    assert guard.state == 'DISABLED' and guard.last_sample is None
