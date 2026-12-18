"""Numerical loop only. No ROS, camera, SDK or CAN."""
from pathlib import Path
import numpy as np
import pytest
import yaml
from scipy.spatial.transform import Rotation as R

from piper_pbvs_ctrl.runtime import alignment_camera
from piper_pbvs_ctrl.safety.permit import settings
from piper_pbvs_ctrl.shadow import Planner
from piper_pbvs_ctrl.vision.observation import Observation

ROOT = Path(__file__).resolve().parents[1]
CAL = ROOT.parents[1]/'pbvs_sim/sim_mount.calib'
Q = np.array([.25, 1.3, -1.4, .05, .6, -.05])


def config(name):
    return yaml.safe_load((ROOT/'config'/name).read_text())


def planner():
    cfg = settings(config('shadow.yaml'))
    camera = alignment_camera(CAL, config('site.template.yaml')['flange_from_optical'])
    return Planner(cfg, camera)


def test_identity_of_calibration(tmp_path):
    np.testing.assert_allclose(alignment_camera(CAL)[:3, 3],
                               [-.06081451, .03107296, .06242599], atol=1e-8)
    with pytest.raises(ValueError):
        alignment_camera(CAL, np.eye(4))
    changed = tmp_path/'other.calib'
    changed.write_bytes(CAL.read_bytes()+b'\n')
    with pytest.raises(ValueError):
        alignment_camera(changed)


def test_confirmation_and_stale_data():
    plan = planner()
    plan.monitor.add(.98, .98, tuple(Q))
    for i, angle in enumerate([0, 0, 15, 15, 15, 15]):
        t = 1+i*.03
        plan.monitor.add(t, t, tuple(Q))
        obs = Observation(t-.01, (0., 0., .3, *R.from_euler('z', angle, degrees=True).as_quat()))
        ref = plan.step(t, t, obs)
        assert (ref is not None) == (i in (1, 5))
        if i == 0:
            assert plan.step(t+.001, t+.001, obs) is None
    with pytest.raises(ValueError, match='stale'):
        plan.step(t+.2, t+.2, obs)
    with pytest.raises(ValueError, match='normal'):
        plan.step(t+.01, t+.01, Observation(t, (0., 0., .3, 1., 0., 0., 0.)))


def test_closed_loop():
    plan = planner()
    camera = plan.ctrl.camera
    fk = plan.kin.forward_kinematics
    start = fk(Q)
    optical = start.t_base_flange @ camera
    errors = []
    for i in range(30):
        plan = Planner(plan.cfg, camera)
        q = Q.copy()
        plan.monitor.add(.98, .98, tuple(q))
        board = optical.copy()
        board[:3, :3] = optical[:3, :3] @ R.from_euler(
            'xyz'[i//10], (-1)**i*(11+i%5), degrees=True).as_matrix()
        goal = start.t_base_tool[:3, 3] + [.005*np.sin(i), .012*(-1)**i, .004*np.cos(i)]
        board[:3, 3] = goal + .29*board[:3, 2]
        desired = board[:3, :3] @ optical[:3, :3].T @ start.t_base_tool[:3, :3]
        tail = []
        for j in range(180):
            t = 1+j*.02
            plan.monitor.add(t, t, tuple(q))
            if j % 2 == 0:
                local = np.linalg.inv(fk(q).t_base_flange @ camera) @ board
                obs = Observation(t, (*local[:3, 3], *R.from_matrix(local[:3, :3]).as_quat()))
            ref = plan.step(t, t, obs)
            if ref is None:
                assert j < 2
                continue
            assert ref.speed_percent is None
            np.testing.assert_allclose(plan.goal[:3], goal, atol=1e-10)
            assert np.all(abs(ref.q-q) <= plan.kin.max_joint_vel*.02+1e-10)
            q = np.asarray(ref.q)
            if j >= 149:
                tool = fk(q).t_base_tool
                tail.append([1000*np.linalg.norm(tool[:3, 3]-goal),
                             np.rad2deg(R.from_matrix(tool[:3, :3].T@desired).magnitude())])
        errors.append(np.max(tail, axis=0))
    print('30 ideal trials; worst final window mm, deg:', np.max(errors, axis=0))
    assert np.all(np.asarray(errors) < 5)


def test_slow_tracking_with_capture_latency():
    plan = planner()
    camera = plan.ctrl.camera
    fk = plan.kin.forward_kinematics
    base = fk(Q)
    board = base.t_base_flange @ camera
    q = Q.copy()
    plan.monitor.add(.98, .98, tuple(q))
    errors = []
    for j in range(300):
        t = 1+j*.02
        plan.monitor.add(t, t, tuple(q))
        if j % 2 == 0:
            stamp = t-.02
            goal = base.t_base_tool[:3, 3] + [0., .02*np.sin(1.75*(stamp-1)), 0.]
            board[:3, 3] = goal + .29*board[:3, 2]
            local = np.linalg.inv(fk(plan.monitor.at(stamp)).t_base_flange @ camera) @ board
            obs = Observation(stamp, (*local[:3, 3], *R.from_matrix(local[:3, :3]).as_quat()))
        ref = plan.step(t, t, obs)
        if ref is not None:
            q = np.asarray(ref.q)
            truth = base.t_base_tool[:3, 3] + [0., .02*np.sin(1.75*(t+.02-1)), 0.]
            errors.append(1000*np.linalg.norm(fk(q).t_base_tool[:3, 3]-truth))
    print('35 mm/s synthetic mean, max mm', np.mean(errors), max(errors))
    assert len(errors) == 298 and max(errors) < 5


def test_zero_is_inside_model_but_not_planning_margin():
    plan = planner()
    zero = np.zeros(6)
    issues = plan.kin.planning_issues(zero)
    assert [i['joint'] for i in issues] == ['joint2', 'joint3']
    assert all(i['kind'] == 'margin' for i in issues)
    assert plan.kin.planning_issues(Q) == []
    assert plan.kin.planning_issues(Q * 10)[0]['kind'] == 'model'
    with pytest.raises(ValueError, match='joint2.*joint3'):
        plan.ctrl.command(zero, 1., .02)
    assert plan.ctrl.motion is None
    with pytest.raises(ValueError):
        plan.kin.planning_issues([float('nan')]*6)


def test_preflight_is_offline_and_never_authorizes(monkeypatch):
    from piper_pbvs_ctrl import runtime

    def missing():
        raise FileNotFoundError('site.yaml')

    monkeypatch.setattr(runtime, 'site_policy', missing)
    report = runtime.preflight(CAL, [0.]*6)
    assert report['site_error'] == 'site.yaml' and not report['motion_authorized']
    assert len(report['planning_issues']) == 2
    assert 'calibration_error' not in report
    with pytest.raises(ValueError, match='SHA256'):
        runtime.control_camera(dict(config('site.template.yaml'), calibration_sha256='0'*64), CAL)


def test_preflight_draft_never_grants_permission(tmp_path, monkeypatch):
    from piper_pbvs_ctrl import runtime
    from piper_pbvs_ctrl.hardware_backend import owner
    monkeypatch.setattr(owner, 'LATCH', tmp_path/'missing'/'stop.lock')
    monkeypatch.setattr(runtime, 'site_policy', lambda: (_ for _ in ()).throw(FileNotFoundError('no site')))
    custom = config('shadow.yaml')
    custom['standoff_m'] = .281
    path = tmp_path/'custom.yaml'
    path.write_text(yaml.safe_dump(custom))
    result = runtime.preflight(CAL, config=path, draft=ROOT/'config/site.template.yaml')
    assert result['shadow_settings']['standoff_m'] == .281
    assert 'settings.tcp_m' in result['draft_error'] and 'limits.velocity' in result['draft_error']
    assert result['site_error'] == 'no site' and 'latch_error' in result
    assert not result['motion_authorized']
    custom['standoff_m'] = -1.
    path.write_text(yaml.safe_dump(custom))
    assert 'shadow_error' in runtime.preflight(CAL, config=path)


def test_latched_state_is_visible_offline(tmp_path, monkeypatch):
    from piper_pbvs_ctrl import runtime
    from piper_pbvs_ctrl.hardware_backend import owner
    latch = tmp_path/'stop.lock'
    latch.touch()
    monkeypatch.setattr(owner, 'LATCH', latch)
    assert runtime.preflight(CAL)['stop_latched']
    assert latch.is_file()
