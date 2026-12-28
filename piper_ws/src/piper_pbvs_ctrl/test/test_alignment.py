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


def test_shadow_boundary_preview_is_inward_only():
    from piper_pbvs_ctrl.shadow import BoundaryPreview
    plan = planner()
    q = np.deg2rad([-2.023, -2.237, 4.239, 3.13, 22.756, -10.474])
    with pytest.raises(ValueError, match='planning margin'):
        plan.ctrl.command(q, 1., .02)
    plan.ctrl = BoundaryPreview(plan.kin, plan.ctrl.camera, plan.cfg)
    for j2, j3, allowed in [(-2, 2, True), (-3, 6, True), (0, 0, True), (-3.001, 0, False),
                             (0, 6.001, False), (180, 0, False), (0, -170, False)]:
        pose = q.copy()
        pose[1:3] = np.deg2rad([j2, j3])
        assert plan.ctrl.accepts(plan.kin.planning_issues(pose)) == allowed
    other = q.copy()
    other[0] = 3.
    with pytest.raises(ValueError, match='planning margin'):
        plan.ctrl.command(other, 1., .02)
    plan.monitor.add(.98, .98, tuple(q))
    for t in (1., 1.02, 1.04):
        plan.monitor.add(t, t, tuple(q))
        ref = plan.step(t, t, Observation(t-.01, (0., 0., .36, 0., 0., 0., 1.)))
    assert ref.q[1] >= q[1] and ref.q[2] <= q[2]
    assert np.all(abs(ref.q-q) <= ref.duration*plan.kin.max_joint_vel+1e-10)
    assert len(plan.kin.planning_issues(q)) == 2


def test_firmware_geometry_isolated_from_joint_limits():
    from piper_pbvs_ctrl.safety.permit import check_model
    from piper_pbvs_ctrl.kinematics import PiperKinematics
    cfg = config('shadow.yaml')
    check_model('S-V1.5-8', cfg)
    check_model('S-V1.6-3', {'kinematic_model': 'current'})
    for wrong in ('S-V1.6-3', 'unknown'):
        with pytest.raises(ValueError):
            check_model(wrong, cfg)
    q = np.deg2rad([-1.686, -1.181, 1.637, 3.222, 21.266, -10.3])
    old, current = planner().kin, PiperKinematics()
    # SDK 0.6.2 CalFK with dh_is_offset=0 and 1 respectively, in mm.
    for kin, expected in [(old, [51.2883, .3462, 161.4994]),
                          (current, [52.2585, .3177, 171.4008])]:
        pos = kin.forward_kinematics(q).t_base_flange[:3, 3]
        np.testing.assert_allclose(pos*1000, expected, atol=.12)
    assert old.planning_issues(q) == current.planning_issues(q)


def test_readback_limits_and_mechanical_zero_are_distinct():
    from types import SimpleNamespace
    from piper_pbvs_ctrl.controller_limits import ControllerLimits
    from piper_pbvs_ctrl.kinematics import PiperKinematics
    rows = config('shadow.yaml')['motor_replies']
    motors = ControllerLimits.decode(rows)
    np.testing.assert_allclose(np.rad2deg(motors.lower), [-150, 0, -170, -100, -70, -180])
    np.testing.assert_allclose(np.rad2deg(motors.upper), [150, 180, 0, 100, 70, 180])
    b = motors.intersection()
    assert b.upper[5] == 2.0944
    site = SimpleNamespace(lower=b.lower, upper=b.upper, velocity=.2)
    motors.validate_site(site)
    site.velocity = .201
    with pytest.raises(ValueError, match='controller speed'):
        motors.validate_site(site)
    site.velocity = .1
    site.lower = b.lower.copy()
    site.lower[1] = -.04
    with pytest.raises(ValueError, match='controller angle'):
        motors.validate_site(site)
    kin = planner().kin
    np.testing.assert_allclose(kin.max_joint_vel, [.2]*6)
    assert PiperKinematics().max_joint_vel[1] > .2
    q = np.deg2rad([-2.023, -2.237, 4.239, 3.13, 22.756, -10.474])
    assert [i['joint'] for i in kin.planning_issues(q)] == ['joint2', 'joint3']
    for bad in [rows[:-1], rows[::-1], ['0000000000000000'] + rows[1:]]:
        with pytest.raises(ValueError):
            ControllerLimits.decode(bad)


def test_aruco_quality_profile():
    cfg = settings(config('shadow_aruco.yaml'), hardware=True)
    data = dict(source='live', stamp=1., state='TRACKING', status='valid', depth_status='valid',
                frame_id=cfg['frame'], x_m=0., y_m=0., z_m=.4, qx=0., qy=0., qz=0., qw=1.,
                depth_minus_pnp_mm=0., depth_m=.4, reprojection_px=.2, sync_dt_ms=0.)
    for field in ('aruco_id','aruco_dict','board_mm','intrinsics_sha256'):
        data[field] = cfg[field]
    Observation.parse(data, 1.05, cfg)
    for change in [dict(aruco_id=581), dict(aruco_dict='other'), dict(board_mm=[49,49]),
                   dict(depth_minus_pnp_mm=-12.01), dict(state='LOST'), dict(sync_dt_ms=1)]:
        with pytest.raises(ValueError):
            Observation.parse(dict(data, **change), 1.05, cfg)
    with pytest.raises(ValueError):
        Observation.parse(data, 1.05, config('shadow.yaml'))
    # The wider diagnostic threshold must not change a stricter site policy.
    biased = dict(data, depth_minus_pnp_mm=-10.)
    Observation.parse(biased, 1.05, cfg)
    with pytest.raises(ValueError):
        Observation.parse(biased, 1.05, dict(cfg, depth_mm=6.))


def test_local_draft_ignores_legacy_expiry_but_rejects_offline():
    from piper_pbvs_ctrl import runtime
    fixture = dict(channel="can0", serial="test", firmware="S-V1.5-8",
                   settings={"kinematic_model": "pre_1_6_3"}, offline_only=True)
    for data in (fixture, dict(fixture, expires_unix=None)):
        with pytest.raises(ValueError, match="offline configuration"):
            runtime.check_draft(data, CAL)


def test_local_config_needs_no_approval_file(tmp_path, monkeypatch):
    from piper_pbvs_ctrl.safety import permit
    folder = tmp_path / "site"
    folder.mkdir(mode=0o755)
    path = folder / "site.yaml"
    path.write_text("test: 1\n")
    path.chmod(0o644)
    monkeypatch.setattr(permit, "Path", lambda _: folder)
    monkeypatch.setattr(permit, "validate", lambda obj: None)
    # Emulate root ownership only for the isolated fixture.
    original = type(path).lstat
    def owned(p):
        info = original(p)
        if p in (folder, path):
            from types import SimpleNamespace
            return SimpleNamespace(st_uid=0, st_mode=info.st_mode)
        return info
    monkeypatch.setattr(type(path), "lstat", owned)
    site, before = permit.site_policy()
    assert site == {"test": 1}
    path.write_text("test: 2\n")
    assert permit.site_policy()[1] != before
    path.chmod(0o666)
    with pytest.raises(ValueError, match="untrusted"):
        permit.site_policy()
