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
CAL = ROOT.parents[2]/'handeye_ws/calibrations/piper_d435_eih.calib'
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
        board[:3, 3] = goal + .15*board[:3, 2]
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
            board[:3, 3] = goal + .15*board[:3, 2]
            local = np.linalg.inv(fk(plan.monitor.at(stamp)).t_base_flange @ camera) @ board
            obs = Observation(stamp, (*local[:3, 3], *R.from_matrix(local[:3, :3]).as_quat()))
        ref = plan.step(t, t, obs)
        if ref is not None:
            q = np.asarray(ref.q)
            truth = base.t_base_tool[:3, 3] + [0., .02*np.sin(1.75*(t+.02-1)), 0.]
            errors.append(1000*np.linalg.norm(fk(q).t_base_tool[:3, 3]-truth))
    print('35 mm/s synthetic mean, max mm', np.mean(errors), max(errors))
    assert len(errors) == 298 and max(errors) < 5
