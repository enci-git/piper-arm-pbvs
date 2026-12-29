"""Numerical algorithm unit tests for Alignment, Kinematics, and ControllerLimits.

No ROS, camera, SDK, CAN, or external site config required.
"""
from pathlib import Path
from types import SimpleNamespace
import numpy as np
import pytest
from scipy.spatial.transform import Rotation as R

from piper_pbvs_ctrl.alignment import Alignment
from piper_pbvs_ctrl.controller_limits import ControllerLimits
from piper_pbvs_ctrl.handeye_loader import load_flange_from_camera, make_transform
from piper_pbvs_ctrl.kinematics import PiperKinematics

ROOT = Path(__file__).resolve().parents[1]
CAL = ROOT.parents[1] / 'pbvs_sim/sim_mount.calib'
Q = np.array([0.25, 1.3, -1.4, 0.05, 0.6, -0.05])

MOTOR_REPLIES = [
    '0105dcfa2400c800',
    '020708000000c800',
    '030000f95c00c800',
    '0403e8fc1800c800',
    '0502bcfd4400c800',
    '060708f8f800c800',
]


def default_settings():
    return {
        'standoff_m': 0.29,
        'image_age': 0.15,
        'pbvs': {
            'kp_pos': 7.0,
            'kp_rot': 3.0,
            'lead_s': 0.022,
            'max_lin_vel': 0.06,
            'max_ang_vel': 0.35,
            'max_lin_acc': 1.8,
            'max_ang_acc': 5.0,
            'ff_gain': 1.0,
            'max_target_vel_est': 0.135,
        },
    }


def make_alignment(joint_scale=0.18):
    t_tool = make_transform(np.array([0.0, 0.0, 0.1358]), np.zeros(3))
    kin = PiperKinematics(
        t_flange_tool=t_tool,
        max_joint_vel_scale=joint_scale,
        kinematic_model='pre_1_6_3',
    )
    camera, _ = load_flange_from_camera(CAL)
    return Alignment(kin, camera, default_settings())


def test_confirmation_and_reversed_normal():
    ctrl = make_alignment()
    for i, angle in enumerate([0, 0, 15, 15, 15, 15]):
        t = 1.0 + i * 0.03
        meas = np.eye(4)
        meas[:3, 3] = [0.0, 0.0, 0.3]
        meas[:3, :3] = R.from_euler('z', angle, degrees=True).as_matrix()
        ctrl.update_visual_observation(Q, meas, t - 0.01)
        assert (ctrl.motion is not None) == (i in (1, 5))

    flipped = np.eye(4)
    flipped[:3, 3] = [0.0, 0.0, 0.3]
    flipped[:3, :3] = R.from_euler('x', 180.0, degrees=True).as_matrix()
    with pytest.raises(ValueError, match='normal'):
        ctrl.update_visual_observation(Q, flipped, 2.0)


def test_closed_loop():
    base_ctrl = make_alignment()
    camera = base_ctrl.camera
    fk = base_ctrl.kin.forward_kinematics
    start = fk(Q)
    optical = start.t_base_flange @ camera
    errors = []
    for i in range(30):
        ctrl = Alignment(base_ctrl.kin, camera, default_settings())
        q = Q.copy()
        board = optical.copy()
        board[:3, :3] = optical[:3, :3] @ R.from_euler(
            'xyz'[i // 10], (-1) ** i * (11 + i % 5), degrees=True
        ).as_matrix()
        goal = start.t_base_tool[:3, 3] + [
            0.005 * np.sin(i),
            0.012 * (-1) ** i,
            0.004 * np.cos(i),
        ]
        board[:3, 3] = goal + 0.29 * board[:3, 2]
        desired = board[:3, :3] @ optical[:3, :3].T @ start.t_base_tool[:3, :3]
        tail = []
        for j in range(180):
            t = 1.0 + j * 0.02
            if j % 2 == 0:
                local = np.linalg.inv(fk(q).t_base_flange @ camera) @ board
                g = ctrl.update_visual_observation(q, local, t)
                np.testing.assert_allclose(g[:3, 3], goal, atol=1e-10)
            if ctrl.motion is None:
                assert j < 2
                continue
            q_next = ctrl.command(q, t, 0.02)
            assert np.all(np.abs(q_next - q) <= ctrl.kin.max_joint_vel * 0.02 + 1e-10)
            q = q_next
            if j >= 149:
                tool = fk(q).t_base_tool
                tail.append([
                    1000.0 * np.linalg.norm(tool[:3, 3] - goal),
                    np.rad2deg(R.from_matrix(tool[:3, :3].T @ desired).magnitude()),
                ])
        errors.append(np.max(tail, axis=0))
    assert np.all(np.asarray(errors) < 5.0)


def test_slow_tracking_with_capture_latency():
    ctrl = make_alignment()
    camera = ctrl.camera
    fk = ctrl.kin.forward_kinematics
    base = fk(Q)
    board = base.t_base_flange @ camera
    q = Q.copy()
    history = {0.98: q.copy()}
    errors = []
    for j in range(300):
        t = 1.0 + j * 0.02
        history[round(t, 4)] = q.copy()
        if j % 2 == 0:
            stamp = round(t - 0.02, 4)
            q_at_stamp = history[stamp]
            goal = base.t_base_tool[:3, 3] + [0.0, 0.02 * np.sin(1.75 * (stamp - 1.0)), 0.0]
            board[:3, 3] = goal + 0.29 * board[:3, 2]
            local = np.linalg.inv(fk(q_at_stamp).t_base_flange @ camera) @ board
            ctrl.update_visual_observation(q_at_stamp, local, stamp)
        if ctrl.motion is not None:
            q = ctrl.command(q, t, 0.02)
            truth = base.t_base_tool[:3, 3] + [0.0, 0.02 * np.sin(1.75 * (t + 0.02 - 1.0)), 0.0]
            errors.append(1000.0 * np.linalg.norm(fk(q).t_base_tool[:3, 3] - truth))
    assert len(errors) == 298 and max(errors) < 5.0


def test_zero_is_inside_model_but_not_planning_margin():
    ctrl = make_alignment()
    zero = np.zeros(6)
    issues = ctrl.kin.planning_issues(zero)
    assert [i['joint'] for i in issues] == ['joint2', 'joint3']
    assert all(i['kind'] == 'margin' for i in issues)
    assert ctrl.kin.planning_issues(Q) == []
    assert ctrl.kin.planning_issues(Q * 10)[0]['kind'] == 'model'
    with pytest.raises(ValueError, match='joint2.*joint3'):
        ctrl.command(zero, 1.0, 0.02)
    assert ctrl.motion is None
    with pytest.raises(ValueError):
        ctrl.kin.planning_issues([float('nan')] * 6)


def test_firmware_geometry_isolated_from_joint_limits():
    q = np.deg2rad([-1.686, -1.181, 1.637, 3.222, 21.266, -10.3])
    old = PiperKinematics(kinematic_model='pre_1_6_3')
    current = PiperKinematics(kinematic_model='current')
    # SDK 0.6.2 CalFK with dh_is_offset=0 and 1 respectively, in mm.
    for kin, expected in [
        (old, [51.2883, 0.3462, 161.4994]),
        (current, [52.2585, 0.3177, 171.4008]),
    ]:
        pos = kin.forward_kinematics(q).t_base_flange[:3, 3]
        np.testing.assert_allclose(pos * 1000.0, expected, atol=0.12)
    assert old.planning_issues(q) == current.planning_issues(q)


def test_readback_limits_and_mechanical_zero_are_distinct():
    motors = ControllerLimits.decode(MOTOR_REPLIES)
    np.testing.assert_allclose(np.rad2deg(motors.lower), [-150, 0, -170, -100, -70, -180])
    np.testing.assert_allclose(np.rad2deg(motors.upper), [150, 180, 0, 100, 70, 180])
    b = motors.intersection()
    assert b.upper[5] == 2.0944
    site = SimpleNamespace(lower=b.lower, upper=b.upper, velocity=0.2)
    motors.validate_site(site)
    site.velocity = 0.201
    with pytest.raises(ValueError, match='controller speed'):
        motors.validate_site(site)
    site.velocity = 0.1
    site.lower = b.lower.copy()
    site.lower[1] = -0.04
    with pytest.raises(ValueError, match='controller angle'):
        motors.validate_site(site)
    for bad in [MOTOR_REPLIES[:-1], MOTOR_REPLIES[::-1], ['0000000000000000'] + MOTOR_REPLIES[1:]]:
        with pytest.raises(ValueError):
            ControllerLimits.decode(bad)
