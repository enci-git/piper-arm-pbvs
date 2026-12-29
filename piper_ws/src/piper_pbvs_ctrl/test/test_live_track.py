"""Offline unit tests for live_bridge and live_track (no hardware or CAN I/O)."""
from __future__ import annotations

from pathlib import Path
from types import SimpleNamespace
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from piper_pbvs_ctrl.handeye_loader import load_flange_from_camera
from piper_pbvs_ctrl.live_bridge import (
    BridgeSafetyConfig,
    CommandGuard,
    DEG_TO_MILLIDEG,
    READY_POSE,
    startup_piper,
)
from piper_pbvs_ctrl.live_track import LivePBVSTracker, LiveTrackerConfig


CALIB_PATH = str(
    Path(__file__).resolve().parents[4]
    / 'handeye_ws'
    / 'calibrations'
    / 'piper_d435_eih.calib'
)


class FakePiperSDK:
    """In-memory fake of C_PiperInterface_V2 for offline startup/lift testing."""

    def __init__(
        self,
        q_start_deg,
        *,
        initial_mode: int = 0,
        enable_after_calls: int = 2,
        enter_can_after_calls: int = 1,
        stay_stuck_standby: bool = False,
        drop_can_on_step: int | None = None,
    ) -> None:
        self.q_rad = np.deg2rad(np.asarray(q_start_deg, dtype=np.float64))
        self.ctrl_mode = initial_mode
        self.enable_after = enable_after_calls
        self.enter_can_after = enter_can_after_calls
        self.stay_stuck_standby = stay_stuck_standby
        self.drop_can_on_step = drop_can_on_step
        self.enable_calls = 0
        self.mode_calls = 0
        self.joint_cmds: list[np.ndarray] = []
        self.motion_ctrl_1_calls: list[tuple] = []
        self.connected = False
        self.ok = True

    def ConnectPort(self):
        self.connected = True

    def DisconnectPort(self):
        self.connected = False

    def isOk(self):
        return self.ok

    def MotionCtrl_1(self, a, b, c):
        self.motion_ctrl_1_calls.append((a, b, c))
        if c == 2 and self.ctrl_mode == 2:
            self.ctrl_mode = 0

    def EnablePiper(self):
        self.enable_calls += 1
        return self.enable_calls >= self.enable_after

    def MotionCtrl_2(self, ctrl_mode, move_mode, speed_pct, is_mit):
        self.mode_calls += 1
        if (
            ctrl_mode == 1
            and not self.stay_stuck_standby
            and self.mode_calls >= self.enter_can_after
        ):
            self.ctrl_mode = 1

    def JointCtrl(self, *vals):
        q = np.array(vals, dtype=np.float64) / DEG_TO_MILLIDEG
        self.joint_cmds.append(q)
        if self.drop_can_on_step is not None and len(self.joint_cmds) >= self.drop_can_on_step:
            self.ok = False
            return
        if self.ctrl_mode == 1:
            self.q_rad = q.copy()

    def GetArmStatus(self):
        return SimpleNamespace(arm_status=SimpleNamespace(ctrl_mode=self.ctrl_mode))

    def GetArmLowSpdInfoMsgs(self):
        enabled = self.enable_calls >= self.enable_after
        motors = {
            f'motor_{i}': SimpleNamespace(
                foc_status=SimpleNamespace(driver_enable_status=enabled)
            )
            for i in range(1, 7)
        }
        return SimpleNamespace(**motors)

    def GetArmJointMsgs(self):
        mdeg = [int(round(v * DEG_TO_MILLIDEG)) for v in self.q_rad]
        return SimpleNamespace(
            joint_state=SimpleNamespace(
                joint_1=mdeg[0],
                joint_2=mdeg[1],
                joint_3=mdeg[2],
                joint_4=mdeg[3],
                joint_5=mdeg[4],
                joint_6=mdeg[5],
            )
        )


@pytest.mark.parametrize('initial_mode', [0, 2])
def test_startup_lifts_from_real_standby_pose(initial_mode):
    # Exact natural standby reading from standby-check.json: J2=-2.237 deg, J3=+4.239 deg
    real_standby_deg = [-2.023, -2.237, 4.239, 3.13, 22.756, -10.474]
    fake = FakePiperSDK(
        real_standby_deg,
        initial_mode=initial_mode,
        enable_after_calls=3,
        enter_can_after_calls=2,
    )
    now = [0.0]

    def clock():
        return now[0]

    def sleep(dt):
        now[0] += dt

    q_end = startup_piper(
        fake,
        speed_pct=45,
        do_lift=True,
        lift_duration_s=2.0,
        clock=clock,
        sleep=sleep,
        log=lambda _: None,
    )
    assert fake.connected
    assert fake.ctrl_mode == 1
    assert len(fake.joint_cmds) == 100
    np.testing.assert_allclose(q_end, READY_POSE, atol=1e-3)
    # Cosine lift monotonically brings J2 up and J3 down into the safe workspace
    j2_traj = np.array([q[1] for q in fake.joint_cmds])
    j3_traj = np.array([q[2] for q in fake.joint_cmds])
    assert np.all(np.diff(j2_traj) >= -1e-6)
    assert np.all(np.diff(j3_traj) <= 1e-6)
    if initial_mode == 2:
        assert (0x02, 0x00, 0x02) in fake.motion_ctrl_1_calls


def test_startup_rejects_stuck_standby_and_corrupted_pose():
    stuck = FakePiperSDK([0, -2.2, 4.2, 0, 20, 0], stay_stuck_standby=True)
    now = [0.0]
    with pytest.raises(RuntimeError, match='CAN_CTRL'):
        startup_piper(
            stuck,
            speed_pct=40,
            do_lift=True,
            mode_timeout_s=0.5,
            clock=lambda: now[0],
            sleep=lambda dt: now.__setitem__(0, now[0] + dt),
            log=lambda _: None,
        )

    bad_encoder = FakePiperSDK([0, -35.0, 4.0, 0, 20, 0])
    now = [0.0]
    with pytest.raises(RuntimeError, match='standby sanity'):
        startup_piper(
            bad_encoder,
            speed_pct=40,
            do_lift=True,
            clock=lambda: now[0],
            sleep=lambda dt: now.__setitem__(0, now[0] + dt),
            log=lambda _: None,
        )


def test_command_guard_clamps_steps_limits_and_table_height():
    guard = CommandGuard(BridgeSafetyConfig(max_step_rad=0.05, max_lead_from_measured_rad=0.12))
    guard.reset(READY_POSE)

    # Normal small step succeeds
    q_ok, reason = guard.filter(READY_POSE + np.array([0.02, 0, 0, 0, 0, 0]), READY_POSE)
    assert q_ok is not None and reason == 'ok'
    np.testing.assert_allclose(q_ok[0], 0.02, atol=1e-6)

    # Huge jump is rate-limited to max_step_rad
    q_lim, reason = guard.filter(READY_POSE + np.array([1.0, 0, 0, 0, 0, 0]), READY_POSE)
    assert q_lim is not None and reason == 'ok'
    assert abs(q_lim[0] - q_ok[0]) <= 0.05 + 1e-9

    # NaN is rejected gracefully (holds position, no exception)
    q_bad, reason = guard.filter(np.array([np.nan, 1, -1, 0, 0.5, 0]), READY_POSE)
    assert q_bad is None and reason == 'non_finite_joints'

    # Low table pose is rejected gracefully (flange z=-0.028 m, tool z=-0.096 m)
    q_low = np.array([0.0, 2.5, -0.8, 0.0, 1.0, 0.0])
    guard.reset(q_low)
    q_res, reason = guard.filter(q_low, q_low)
    assert q_res is None and 'workspace_z_low' in reason


def _make_board_in_camera(tracker: LivePBVSTracker, q: np.ndarray, t_base_board: np.ndarray):
    t_base_cam = tracker.kin.forward_kinematics(q).t_base_flange @ tracker.t_fc
    t_cam_board = np.linalg.inv(t_base_cam) @ t_base_board
    pos = t_cam_board[:3, 3]
    quat = Rotation.from_matrix(t_cam_board[:3, :3]).as_quat()
    return pos, quat


@pytest.mark.parametrize('controller', ['smooth', 'dynamic', 'decoupled'])
@pytest.mark.parametrize('align_mode', ['tcp', 'camera'])
def test_static_convergence_all_modes(controller, align_mode):
    t_fc, desc = load_flange_from_camera(CALIB_PATH)
    assert desc != 'parameter_fallback'

    cfg = LiveTrackerConfig(
        controller=controller,
        speed_profile='dynamic',
        align_mode=align_mode,
        standoff_m=0.29,
    )
    tracker = LivePBVSTracker(t_fc, cfg)
    q = READY_POSE.copy()

    # Construct a static board offset 40 mm and 8 deg from initial aligned hover pose
    fk0 = tracker.kin.forward_kinematics(q)
    r_cam0 = (fk0.t_base_flange @ t_fc)[:3, :3]
    r_board = Rotation.from_matrix(r_cam0) * Rotation.from_euler('xyz', [6.0, -5.0, 4.0], degrees=True)
    t_base_board = np.eye(4)
    t_base_board[:3, :3] = r_board.as_matrix()
    t_base_board[:3, 3] = fk0.t_base_tool[:3, 3] + r_board.apply([0.0, 0.0, 0.29]) + np.array([0.03, -0.025, 0.02])

    t = 100.0
    dt = 0.02
    last_res = None
    for step_idx in range(240):
        t += dt
        tracker.on_joint_state(t, q, t)
        if step_idx % 2 == 0:  # ~25 Hz vision
            pos, quat = _make_board_in_camera(tracker, q, t_base_board)
            assert tracker.on_target_pose(t, pos, quat, t)
        res = tracker.step(t, t, dt)
        last_res = res
        if res.q_cmd is not None:
            # First-order lag arm response
            q = q + 0.65 * (res.q_cmd - q)

    assert last_res is not None
    assert last_res.state in ('ALIGNED', 'TRACKING')
    assert last_res.pos_err_mm is not None and last_res.pos_err_mm < 5.0
    assert last_res.rot_err_deg is not None and last_res.rot_err_deg < 3.0


def test_dynamic_moving_target_and_occlusion_hold_reacquire():
    t_fc, _ = load_flange_from_camera(CALIB_PATH)
    cfg = LiveTrackerConfig(
        controller='dynamic',
        speed_profile='dynamic',
        align_mode='tcp',
        standoff_m=0.29,
    )
    tracker = LivePBVSTracker(t_fc, cfg)
    q = READY_POSE.copy()

    fk0 = tracker.kin.forward_kinematics(q)
    r_cam0 = (fk0.t_base_flange @ t_fc)[:3, :3]
    center = fk0.t_base_tool[:3, 3] + r_cam0 @ np.array([0.0, 0.0, 0.29])

    t = 200.0
    dt = 0.02
    saw_hold = False
    post_occlusion_errs = []

    for step_idx in range(300):
        t += dt
        elapsed = step_idx * dt
        tracker.on_joint_state(t, q, t)

        # 0.1 m/s peak sinusoidal target along Y (A=0.05m, omega=2.0 rad/s -> v_peak=0.10 m/s)
        t_base_board = np.eye(4)
        t_base_board[:3, :3] = r_cam0
        t_base_board[:3, 3] = center + np.array([0.0, 0.05 * np.sin(2.0 * elapsed), 0.0])

        # Simulate a full 1.0 s occlusion between 2.0 s and 3.0 s
        occluded = 2.0 <= elapsed < 3.0
        if not occluded and step_idx % 2 == 0:
            pos, quat = _make_board_in_camera(tracker, q, t_base_board)
            assert tracker.on_target_pose(t, pos, quat, t)

        res = tracker.step(t, t, dt)
        if occluded and elapsed > 2.3:
            assert res.state == 'HOLD'
            assert res.q_cmd is None
            saw_hold = True
        if res.q_cmd is not None:
            q = q + 0.75 * (res.q_cmd - q)
        if elapsed >= 4.2 and res.pos_err_mm is not None:
            post_occlusion_errs.append(res.pos_err_mm)

    assert saw_hold
    assert len(post_occlusion_errs) > 30
    assert float(np.mean(post_occlusion_errs)) < 8.0


def test_near_margin_pose_does_not_crash():
    t_fc, _ = load_flange_from_camera(CALIB_PATH)
    tracker = LivePBVSTracker(t_fc, LiveTrackerConfig(controller='dynamic', speed_profile='slow'))
    # J2 slightly inside the 0.04 rad planning margin (0.015 rad > 0)
    q = np.array([0.0, 0.015, -0.5, 0.0, 0.4, 0.0])
    fk = tracker.kin.forward_kinematics(q)
    r_cam = (fk.t_base_flange @ t_fc)[:3, :3]
    t_base_board = np.eye(4)
    t_base_board[:3, :3] = r_cam
    t_base_board[:3, 3] = fk.t_base_tool[:3, 3] + r_cam @ np.array([0.0, 0.0, 0.29])

    t = 50.0
    for k in range(5):
        t += 0.02
        tracker.on_joint_state(t, q, t)
        pos, quat = _make_board_in_camera(tracker, q, t_base_board)
        tracker.on_target_pose(t, pos, quat, t)
        res = tracker.step(t, t, 0.02)
        assert res.state in ('ACQUIRING', 'TRACKING', 'ALIGNED')
        if res.q_cmd is not None:
            assert res.q_cmd[1] >= 0.015 - 1e-9
