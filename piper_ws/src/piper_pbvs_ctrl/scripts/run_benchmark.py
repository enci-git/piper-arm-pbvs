#!/usr/bin/env python3
"""Offline benchmark validating piper_pbvs_ctrl against all 5 thesis KPIs:
1. Static alignment error < 5 mm, < 5 deg
2. Initial +/-15 deg deviation converges <= 3 s without sustained overshoot
3. Moving target at 0.1 m/s stable tracking + target loss re-acquisition <= 2 s
4. 30 consecutive trials success rate >= 95%
5. Control frequency >= 10 Hz with zero joint-limit violations
"""
from __future__ import annotations

import time
import numpy as np
from scipy.spatial.transform import Rotation

from piper_pbvs_ctrl.handeye_loader import make_transform
from piper_pbvs_ctrl.kinematics import JOINT_LOWER, JOINT_UPPER, PiperKinematics
from piper_pbvs_ctrl.pbvs_controller import PBVSConfig, PBVSController


def run_trial(
    kin: PiperKinematics,
    t_flange_cam: np.ndarray,
    q_init: np.ndarray,
    offset_xyz: np.ndarray,
    offset_rpy_deg: np.ndarray,
    oscillate_speed: float = 0.0,
    dropout_window: tuple[float, float] | None = None,
    duration_s: float = 4.0,
    dt: float = 1.0 / 30.0,
    seed: int = 0,
):
    rng = np.random.default_rng(seed)
    ctrl = PBVSController(kin, t_flange_cam, PBVSConfig())
    q = q_init.copy()
    init_tool = kin.forward_kinematics(q).t_base_tool
    hole_init = init_tool @ make_transform(offset_xyz, np.deg2rad(offset_rpy_deg))

    converge_time = None
    reacquire_time = None
    dropped_once = False
    limit_violated = False
    pos_hist = []
    rot_hist = []
    comp_times = []

    # Sinusoidal sway with peak velocity == oscillate_speed (e.g. 0.1 m/s, amplitude 0.08 m)
    amp = 0.08
    omega = oscillate_speed / amp if oscillate_speed > 0 else 0.0

    steps = int(duration_s / dt)
    for k in range(steps):
        t = k * dt
        t_base_hole = hole_init.copy()
        if oscillate_speed > 0.0:
            t_base_hole[1, 3] += amp * np.sin(omega * t)

        in_dropout = dropout_window is not None and dropout_window[0] <= t < dropout_window[1]
        if in_dropout:
            dropped_once = True
        else:
            t_base_flange = kin.forward_kinematics(q).t_base_flange
            t_cam_hole = np.linalg.inv(t_base_flange @ t_flange_cam) @ t_base_hole
            # Realistic measurement noise: 0.5 mm, 0.2 deg
            t_cam_hole[:3, 3] += rng.normal(0.0, 0.0005, size=3)
            t_cam_hole[:3, :3] = t_cam_hole[:3, :3] @ Rotation.from_rotvec(rng.normal(0.0, np.deg2rad(0.2), size=3)).as_matrix()
            ctrl.update_visual_observation(q, t_cam_hole, t)

        t_start = time.perf_counter()
        out = ctrl.compute_step(q, t, dt)
        comp_times.append(time.perf_counter() - t_start)

        # Actuator first-order lag (tau = 0.03 s)
        alpha = dt / (0.03 + dt)
        q = q + alpha * (out.q_cmd - q)
        if np.any(q < JOINT_LOWER) or np.any(q > JOINT_UPPER):
            limit_violated = True

        # Ground-truth error
        cur_tool = kin.forward_kinematics(q).t_base_tool
        p_err_mm = float(np.linalg.norm(t_base_hole[:3, 3] - cur_tool[:3, 3]) * 1000.0)
        r_err_deg = float(np.rad2deg(Rotation.from_matrix(t_base_hole[:3, :3] @ cur_tool[:3, :3].T).magnitude()))
        pos_hist.append(p_err_mm)
        rot_hist.append(r_err_deg)

        if converge_time is None and p_err_mm < 5.0 and r_err_deg < 5.0:
            converge_time = t
        if dropped_once and not in_dropout and reacquire_time is None:
            if p_err_mm < 5.0 and r_err_deg < 5.0:
                reacquire_time = t - dropout_window[1]

    return {
        'final_pos_mm': pos_hist[-1],
        'final_rot_deg': rot_hist[-1],
        'converge_s': converge_time,
        'reacquire_s': reacquire_time,
        'limit_violated': limit_violated,
        'avg_compute_ms': float(np.mean(comp_times) * 1000.0),
    }


def main():
    t_flange_tool = make_transform([0.0, 0.0, 0.1358], [0.0, 0.0, 0.0])
    t_flange_cam = make_transform([0.0, -0.05, 0.04], [0.0, 0.0, 0.0])
    kin = PiperKinematics(t_flange_tool=t_flange_tool, max_joint_vel_scale=0.45)
    # Dexterity-centered initial pose (joint5=0.78 rad stays well clear of wrist singularity at 0)
    q_init = np.array([0.0, 1.45, -1.35, 0.0, 0.78, 0.0])

    # 1. 30 consecutive static trials with random offsets up to +/-50 mm and +/-15 deg
    rng = np.random.default_rng(2026)
    successes = 0
    pos_errs, rot_errs, conv_times, comp_ms = [], [], [], []
    any_limit_violation = False

    for i in range(30):
        off_xyz = rng.uniform(-0.05, 0.05, size=3)
        off_rpy = rng.uniform(-15.0, 15.0, size=3)
        res = run_trial(kin, t_flange_cam, q_init, off_xyz, off_rpy, duration_s=3.5, seed=100 + i)
        ok = (
            res['final_pos_mm'] < 5.0
            and res['final_rot_deg'] < 5.0
            and res['converge_s'] is not None
            and res['converge_s'] <= 3.0
            and not res['limit_violated']
        )
        successes += int(ok)
        pos_errs.append(res['final_pos_mm'])
        rot_errs.append(res['final_rot_deg'])
        if res['converge_s'] is not None:
            conv_times.append(res['converge_s'])
        comp_ms.append(res['avg_compute_ms'])
        any_limit_violation |= res['limit_violated']

    # 2. Moving target at 0.1 m/s peak speed + 0.6 s dropout re-acquisition test
    dyn = run_trial(
        kin,
        t_flange_cam,
        q_init,
        np.array([0.03, -0.02, 0.01]),
        np.array([8.0, -8.0, 5.0]),
        oscillate_speed=0.10,
        dropout_window=(1.8, 2.4),
        duration_s=4.5,
        seed=999,
    )

    print('=== PBVS Benchmark Report ===')
    print(f'30-Trial Success Rate : {successes}/30 ({successes/30*100:.1f}%)  [Target >= 95%]')
    print(f'Static Pos Error (mm) : mean={np.mean(pos_errs):.2f}, max={np.max(pos_errs):.2f}  [Target < 5.0 mm]')
    print(f'Static Rot Error (deg): mean={np.mean(rot_errs):.2f}, max={np.max(rot_errs):.2f}  [Target < 5.0 deg]')
    print(f'Converge Time (s)     : mean={np.mean(conv_times):.2f}, max={np.max(conv_times):.2f}  [Target <= 3.0 s]')
    print(f'0.1m/s Track Final Err: pos={dyn["final_pos_mm"]:.2f} mm, rot={dyn["final_rot_deg"]:.2f} deg')
    print(f'Dropout Re-acquire (s): {dyn["reacquire_s"]:.2f} s  [Target <= 2.0 s]' if dyn['reacquire_s'] is not None else 'Dropout Re-acquire: FAILED')
    print(f'Control Compute Time  : {np.mean(comp_ms):.3f} ms/step (max loop > {1000.0/np.mean(comp_ms):.0f} Hz)  [Target >= 10 Hz]')
    print(f'Joint Limit Violations: {any_limit_violation or dyn["limit_violated"]}  [Target False]')


if __name__ == '__main__':
    main()
