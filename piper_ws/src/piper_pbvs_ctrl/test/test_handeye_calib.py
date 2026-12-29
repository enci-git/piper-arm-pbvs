"""Offline unit tests for high-precision eye-in-hand calibration (handeye_calib.py)."""
from __future__ import annotations

import json
from pathlib import Path
import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from piper_pbvs_ctrl.handeye_calib import (
    apply_candidate,
    chessboard_object_points,
    detect_alternate_hint,
    detect_chessboard,
    generate_orbit_poses,
    make_se3,
    rotation_coverage_deg,
    se3_inv,
    solve_dataset,
    solve_with_joint_offsets,
)
from piper_pbvs_ctrl.handeye_loader import load_flange_from_camera
from piper_pbvs_ctrl.kinematics import PiperKinematics


def _make_synthetic_dataset(
    folder: Path,
    *,
    cols: int = 11,
    rows: int = 8,
    square_mm: float = 15.0,
    n_samples: int = 20,
    pixel_noise_std: float = 0.0,
    corrupt_index: int | None = None,
    seed: int = 42,
):
    rng = np.random.default_rng(seed)
    kin = PiperKinematics(kinematic_model='pre_1_6_3')
    obj_pts = chessboard_object_points(cols, rows, square_mm)

    k_mat = np.array([[910.0, 0.0, 640.0], [0.0, 910.0, 360.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    d_vec = np.zeros(5, dtype=np.float64)

    t_fc_true = make_se3(
        Rotation.from_euler('xyz', [-2.5, 1.8, -86.2], degrees=True).as_matrix(),
        np.array([-0.052, 0.032, 0.068], dtype=np.float64),
    )

    q_center = np.array([0.0, 1.05, -1.00, 0.0, 0.65, 0.0], dtype=np.float64)
    t_bf0 = kin.forward_kinematics(q_center).t_base_flange
    t_cb0 = make_se3(
        Rotation.from_euler('xyz', [5.0, -4.0, 2.0], degrees=True).as_matrix(),
        np.array([-0.075, -0.052, 0.42], dtype=np.float64),
    )
    t_bb_true = t_bf0 @ t_fc_true @ t_cb0

    folder.mkdir(parents=True, exist_ok=True)
    x_cf = se3_inv(t_fc_true)
    saved = 0
    attempt = 0
    while saved < n_samples and attempt < 400:
        attempt += 1
        dq = rng.uniform([-0.38, -0.22, -0.22, -0.55, -0.35, -0.60], [0.38, 0.22, 0.22, 0.55, 0.35, 0.60])
        q = q_center + dq
        t_bf = kin.forward_kinematics(q).t_base_flange
        t_cb = x_cf @ se3_inv(t_bf) @ t_bb_true
        if t_cb[2, 3] < 0.20 or t_cb[2, 3] > 0.75:
            continue
        rvec, _ = cv2.Rodrigues(t_cb[:3, :3])
        tvec = t_cb[:3, 3].reshape(3, 1)
        proj, _ = cv2.projectPoints(obj_pts, rvec, tvec, k_mat, d_vec)
        uv = proj.reshape(-1, 2)
        if np.any(uv[:, 0] < 20) or np.any(uv[:, 0] > 1260) or np.any(uv[:, 1] < 20) or np.any(uv[:, 1] > 700):
            continue
        if pixel_noise_std > 0.0:
            uv = uv + rng.normal(0.0, pixel_noise_std, size=uv.shape)

        t_bf_rec = t_bf.copy()
        if corrupt_index is not None and saved == corrupt_index:
            t_bf_rec[:3, 3] += np.array([0.018, -0.014, 0.010])

        rec = {
            'kinematic_model': 'pre_1_6_3',
            'q_rad': q.tolist(),
            'base_from_flange': t_bf_rec.tolist(),
            'k': k_mat.ravel().tolist(),
            'd': d_vec.tolist(),
            'size': [1280, 720],
            'inner_corners': [cols, rows],
            'square_m': square_mm * 1e-3,
            'corners': uv.tolist(),
        }
        (folder / f'sample_{saved + 1:03d}.json').write_text(json.dumps(rec), encoding='utf-8')
        saved += 1

    assert saved == n_samples
    return t_fc_true


def test_solve_noiseless_and_noisy_bundle_adjustment(tmp_path):
    clean_dir = tmp_path / 'clean'
    t_true = _make_synthetic_dataset(clean_dir, n_samples=18, pixel_noise_std=0.0, seed=7)
    rep = solve_dataset(clean_dir)
    ba = next(s for s in rep['solutions'] if s['method'] == 'BUNDLE_LM')
    t_est = np.array(ba['flange_from_camera'])
    pos_err_mm = np.linalg.norm(t_est[:3, 3] - t_true[:3, 3]) * 1000.0
    rot_err_deg = np.rad2deg(Rotation.from_matrix(t_est[:3, :3].T @ t_true[:3, :3]).magnitude())
    assert pos_err_mm < 0.05
    assert rot_err_deg < 0.01
    assert ba['all_reproj_rms_px'] < 1e-3

    noisy_dir = tmp_path / 'noisy'
    t_true2 = _make_synthetic_dataset(noisy_dir, n_samples=22, pixel_noise_std=0.25, seed=13)
    rep2 = solve_dataset(noisy_dir)
    ba2 = next(s for s in rep2['solutions'] if s['method'] == 'BUNDLE_LM')
    t_est2 = np.array(ba2['flange_from_camera'])
    pos_err2_mm = np.linalg.norm(t_est2[:3, 3] - t_true2[:3, 3]) * 1000.0
    rot_err2_deg = np.rad2deg(Rotation.from_matrix(t_est2[:3, :3].T @ t_true2[:3, :3]).magnitude())
    assert pos_err2_mm < 1.0
    assert rot_err2_deg < 0.15
    assert ba2['all_reproj_rms_px'] < 0.5


def test_outlier_detection_and_pruning(tmp_path):
    ds = tmp_path / 'with_outlier'
    t_true = _make_synthetic_dataset(ds, n_samples=20, pixel_noise_std=0.15, corrupt_index=4, seed=21)
    rep_raw = solve_dataset(ds, drop_outliers=False)
    assert 'sample_005.json' in rep_raw['flagged_outliers']

    rep_clean = solve_dataset(ds, drop_outliers=True)
    assert 'sample_005.json' in rep_clean['dropped_outliers']
    ba = next(s for s in rep_clean['solutions'] if s['method'] == 'BUNDLE_LM')
    t_est = np.array(ba['flange_from_camera'])
    assert np.linalg.norm(t_est[:3, 3] - t_true[:3, 3]) * 1000.0 < 1.0


def test_apply_and_handeye_loader_roundtrip(tmp_path):
    ds = tmp_path / 'roundtrip'
    t_true = _make_synthetic_dataset(ds, n_samples=16, pixel_noise_std=0.0, seed=99)
    solve_dataset(ds)

    calib_target = tmp_path / 'handeye_ws/calibrations/piper_d435_eih.calib'
    calib_target.parent.mkdir(parents=True, exist_ok=True)
    calib_target.write_text('old_backup_marker: true\n', encoding='utf-8')

    apply_candidate(ds, target_calib=calib_target, method='BUNDLE_LM', sync_home=False)
    backups = list((tmp_path / 'handeye_ws/runtime/backups').glob('piper_d435_eih.calib.*.bak'))
    assert len(backups) == 1
    assert 'old_backup_marker' in backups[0].read_text(encoding='utf-8')

    loaded_mat, desc = load_flange_from_camera(str(calib_target))
    assert 'optical_frame' not in desc  # Already in camera_color_optical_frame, no double transform
    np.testing.assert_allclose(loaded_mat, t_true, atol=1e-4)


def test_chessboard_detection_and_alternate_hint():
    # Render a crisp 12x9 squares (= 11x8 inner corners) chessboard with white margin.
    sq = 32
    cols_sq, rows_sq = 12, 9
    margin = 40
    img = np.full((rows_sq * sq + 2 * margin, cols_sq * sq + 2 * margin), 235, dtype=np.uint8)
    for r in range(rows_sq):
        for c in range(cols_sq):
            if (r + c) % 2 == 0:
                y0, x0 = margin + r * sq, margin + c * sq
                img[y0:y0 + sq, x0:x0 + sq] = 20

    corners = detect_chessboard(img, 11, 8)
    assert corners is not None and corners.shape == (88, 1, 2)
    assert detect_chessboard(img, 12, 9) is None
    assert detect_alternate_hint(img, 12, 9) == (11, 8)

    # Rotation coverage helper sanity
    t0 = np.eye(4)
    t1 = make_se3(Rotation.from_euler('xyz', [20, -15, 30], degrees=True).as_matrix(), [0, 0, 0])
    rx, ry, rz = rotation_coverage_deg([t0, t1])
    assert rx >= 19.0 and ry >= 14.0 and rz >= 29.0


def test_generate_orbit_poses_safety_and_diversity():
    kin = PiperKinematics(kinematic_model='pre_1_6_3')
    q0 = np.array([0.0, 1.0, -0.95, 0.0, 0.65, 0.0], dtype=np.float64)
    calib_path = Path(__file__).resolve().parents[4] / 'handeye_ws/calibrations/piper_d435_eih.calib'
    t_fc, desc = load_flange_from_camera(str(calib_path))
    assert desc != 'parameter_fallback'
    obj_pts = chessboard_object_points(11, 8, 15.0)
    t_cb0 = make_se3(np.eye(3), np.array([-0.075, -0.052, 0.38], dtype=np.float64))

    poses = generate_orbit_poses(q0, t_cb0, obj_pts, t_fc, kinematic_model='pre_1_6_3')
    assert len(poses) >= 18
    tfs = [kin.forward_kinematics(q).t_base_flange for q in poses]
    for tf in tfs:
        assert tf[2, 3] >= 0.16
        assert np.linalg.norm(tf[:2, 3]) <= 0.62
        assert (tf @ t_fc)[2, 3] >= 0.12
    rx, ry, rz = rotation_coverage_deg(tfs)
    assert rx >= 20.0 and ry >= 20.0 and rz >= 30.0


def test_solve_with_joint_offsets_recovers_truth(tmp_path):
    from piper_pbvs_ctrl.kinematics import _rot_z

    rng = np.random.default_rng(77)
    kin = PiperKinematics(kinematic_model='pre_1_6_3')
    obj_pts = chessboard_object_points(11, 8, 15.0)
    k_mat = np.array([[910.0, 0.0, 640.0], [0.0, 910.0, 360.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    d_vec = np.zeros(5, dtype=np.float64)
    true_offs = np.deg2rad([0.0, 0.5, -3.2, -0.6, 3.4, 0.0])
    t_fc_true = make_se3(
        Rotation.from_euler('xyz', [0.4, 0.8, -89.9], degrees=True).as_matrix(),
        np.array([-0.050, 0.031, 0.062], dtype=np.float64),
    )

    def fk_true(q):
        t = np.eye(4)
        for orig, ang, off in zip(kin.origins, q, true_offs):
            t = t @ orig @ _rot_z(float(ang + off))
        return t

    q_c = np.array([0.0, 1.05, -1.00, 0.0, 0.65, 0.0])
    t_bb = fk_true(q_c) @ t_fc_true @ make_se3(np.eye(3), np.array([-0.075, -0.052, 0.40]))
    ds = tmp_path / 'with_j_offs'
    ds.mkdir()
    x_cf = se3_inv(t_fc_true)
    saved = 0
    while saved < 16:
        q = q_c + rng.uniform([-0.35, -0.20, -0.20, -0.50, -0.30, -0.55], [0.35, 0.20, 0.20, 0.50, 0.30, 0.55])
        t_bf_true = fk_true(q)
        t_cb = x_cf @ se3_inv(t_bf_true) @ t_bb
        if not (0.22 <= t_cb[2, 3] <= 0.65):
            continue
        rvec, _ = cv2.Rodrigues(t_cb[:3, :3])
        proj, _ = cv2.projectPoints(obj_pts, rvec, t_cb[:3, 3].reshape(3, 1), k_mat, d_vec)
        uv = proj.reshape(-1, 2)
        if np.any(uv[:, 0] < 20) or np.any(uv[:, 0] > 1260) or np.any(uv[:, 1] < 20) or np.any(uv[:, 1] > 700):
            continue
        rec = {
            'kinematic_model': 'pre_1_6_3',
            'q_rad': q.tolist(),
            'base_from_flange': kin.forward_kinematics(q).t_base_flange.tolist(),
            'k': k_mat.ravel().tolist(),
            'd': d_vec.tolist(),
            'size': [1280, 720],
            'inner_corners': [11, 8],
            'square_m': 0.015,
            'corners': uv.tolist(),
        }
        (ds / f'sample_{saved + 1:03d}.json').write_text(json.dumps(rec), encoding='utf-8')
        saved += 1

    rep = solve_with_joint_offsets([ds], kinematic_model='pre_1_6_3')
    sol = rep['solutions'][0]
    t_est = np.array(sol['flange_from_camera'])
    assert np.linalg.norm(t_est[:3, 3] - t_fc_true[:3, 3]) * 1000.0 < 0.1
    assert np.rad2deg(Rotation.from_matrix(t_est[:3, :3].T @ t_fc_true[:3, :3]).magnitude()) < 0.02
    np.testing.assert_allclose(sol['joint_zero_offsets_deg'], np.rad2deg(true_offs), atol=0.05)


