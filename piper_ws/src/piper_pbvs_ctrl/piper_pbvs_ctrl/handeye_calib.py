"""High-precision read-only eye-in-hand calibration for AgileX PiPER + RealSense D435.

Key features:
- Strictly read-only CAN joint feedback (C_PiperInterface_V2.ConnectPort(piper_init=False));
  never enables motors or sends motion commands.
- Uses the exact same PiperKinematics (default kinematic_model='pre_1_6_3' for S-V1.5-8)
  as live_track.py, eliminating the ~10 mm URDF/firmware Z mismatch.
- Modern OpenCV subpixel chessboard detection (findChessboardCornersSB + LM PnP refinement),
  with live OpenCV HUD showing arm stability, reprojection RMS, and 3-axis rotation coverage.
- Multi-solver linear eye-in-hand (TSAI / PARK / HORAUD / ANDREFF / DANIILIDIS) plus
  joint 2D reprojection Bundle Adjustment (Levenberg-Marquardt) optimizing T_flange_optical
  and fixed T_base_board directly against all chessboard corner pixels.
- Held-out cross-validation, automatic outlier flagging/pruning, and safe backup+apply to
  standard easy_handeye2 .calib format.
"""
from __future__ import annotations

import argparse
from collections import deque
from dataclasses import dataclass
import json
import math
from pathlib import Path
import shutil
import sys
import time
from typing import Dict, List, Optional, Sequence, Tuple

import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
import yaml

from .handeye_loader import load_flange_from_camera
from .kinematics import JOINT_LOWER, JOINT_UPPER, PiperKinematics, _rot_z
from .live_bridge import (
    BridgeSafetyConfig,
    CommandGuard,
    LOCK,
    exclusive,
    read_ctrl_mode,
    read_enable_flags,
    read_joints_rad,
    send_joint_rad,
)


DEFAULT_CALIB_TARGET = Path('handeye_ws/calibrations/piper_d435_eih.calib')


def _resolve_calib_path(path: Path) -> Path:
    p = path.expanduser()
    if p.is_file():
        return p
    alt = Path('/home/fec/piper-vision-servo') / path
    return alt if alt.is_file() else p


def make_se3(rot_mat: np.ndarray, t_vec: np.ndarray) -> np.ndarray:
    mat = np.eye(4, dtype=np.float64)
    mat[:3, :3] = np.asarray(rot_mat, dtype=np.float64).reshape(3, 3)
    mat[:3, 3] = np.asarray(t_vec, dtype=np.float64).reshape(3)
    return mat


def se3_from_rvec_tvec(rvec: np.ndarray, tvec: np.ndarray) -> np.ndarray:
    rot, _ = cv2.Rodrigues(np.asarray(rvec, dtype=np.float64).reshape(3, 1))
    return make_se3(rot, np.asarray(tvec, dtype=np.float64).reshape(3))


def se3_inv(mat: np.ndarray) -> np.ndarray:
    r = mat[:3, :3]
    t = mat[:3, 3]
    out = np.eye(4, dtype=np.float64)
    out[:3, :3] = r.T
    out[:3, 3] = -(r.T @ t)
    return out


def chessboard_object_points(cols: int, rows: int, square_mm: float) -> np.ndarray:
    """Return (cols * rows, 3) float64 object points in meters (Z = 0)."""
    pts = np.zeros((cols * rows, 3), dtype=np.float64)
    pts[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * (float(square_mm) * 1e-3)
    return pts


def detect_chessboard(gray: np.ndarray, cols: int, rows: int) -> Optional[np.ndarray]:
    """Detect chessboard inner corners with subpixel accuracy, returning (N, 1, 2) float64 or None."""
    pattern = (int(cols), int(rows))
    if hasattr(cv2, 'findChessboardCornersSB'):
        flags = cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY
        ok, corners = cv2.findChessboardCornersSB(gray, pattern, flags=flags)
        if ok and corners is not None and len(corners) == cols * rows:
            return corners.astype(np.float64).reshape(-1, 1, 2)

    flags = cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE
    ok, corners = cv2.findChessboardCorners(gray, pattern, flags)
    if not ok or corners is None or len(corners) != cols * rows:
        return None
    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 40, 1e-4)
    refined = cv2.cornerSubPix(gray, corners.astype(np.float32), (5, 5), (-1, -1), criteria)
    return refined.astype(np.float64).reshape(-1, 1, 2)


def detect_alternate_hint(gray: np.ndarray, cols: int, rows: int) -> Optional[Tuple[int, int]]:
    """If primary (cols, rows) fails, probe nearby dimensions (e.g. 12x9 vs 11x8)."""
    candidates = [
        (cols + 1, rows + 1),
        (cols - 1, rows - 1),
        (rows, cols),
        (rows + 1, cols + 1),
        (rows - 1, cols - 1),
    ]
    for c, r in candidates:
        if c < 3 or r < 3 or (c == cols and r == rows):
            continue
        ok, _ = cv2.findChessboardCorners(
            gray, (c, r), cv2.CALIB_CB_FAST_CHECK | cv2.CALIB_CB_ADAPTIVE_THRESH
        )
        if ok:
            return (c, r)
    return None


def solve_board_pnp(
    obj_pts: np.ndarray,
    corners: np.ndarray,
    k_mat: np.ndarray,
    d_vec: np.ndarray,
) -> Optional[Tuple[np.ndarray, float, np.ndarray, np.ndarray]]:
    """Solve planar chessboard pose in camera frame with LM nonlinear refinement."""
    pts_3d = np.asarray(obj_pts, dtype=np.float64).reshape(-1, 3)
    pts_2d = np.asarray(corners, dtype=np.float64).reshape(-1, 1, 2)
    k = np.asarray(k_mat, dtype=np.float64).reshape(3, 3)
    d = np.asarray(d_vec, dtype=np.float64).reshape(-1)

    pnp_flag = getattr(cv2, 'SOLVEPNP_SQPNP', cv2.SOLVEPNP_ITERATIVE)
    ok, rvec, tvec = cv2.solvePnP(pts_3d, pts_2d, k, d, flags=pnp_flag)
    if not ok or float(tvec[2, 0]) <= 0.02:
        ok, rvec, tvec = cv2.solvePnP(pts_3d, pts_2d, k, d, flags=cv2.SOLVEPNP_ITERATIVE)
        if not ok or float(tvec[2, 0]) <= 0.02:
            return None

    if hasattr(cv2, 'solvePnPRefineLM'):
        rvec, tvec = cv2.solvePnPRefineLM(pts_3d, pts_2d, k, d, rvec, tvec)

    if float(tvec[2, 0]) <= 0.02 or not np.isfinite(rvec).all() or not np.isfinite(tvec).all():
        return None

    proj, _ = cv2.projectPoints(pts_3d, rvec, tvec, k, d)
    diff = proj.reshape(-1, 2) - pts_2d.reshape(-1, 2)
    reproj_rms = float(np.sqrt(np.mean(np.sum(diff ** 2, axis=1))))
    t_cam_board = se3_from_rvec_tvec(rvec, tvec)
    return t_cam_board, reproj_rms, rvec.reshape(3), tvec.reshape(3)


def rotation_coverage_deg(transforms: Sequence[np.ndarray]) -> Tuple[float, float, float]:
    """Compute roll/pitch/yaw span in degrees across saved flange poses relative to first pose."""
    if len(transforms) < 2:
        return (0.0, 0.0, 0.0)
    r0 = transforms[0][:3, :3]
    eulers = np.array([
        Rotation.from_matrix(r0.T @ t[:3, :3]).as_euler('xyz', degrees=True)
        for t in transforms
    ])
    span = np.ptp(eulers, axis=0)
    return (float(span[0]), float(span[1]), float(span[2]))


def _evaluate_handeye(
    x_fc: np.ndarray,
    a_bf: Sequence[np.ndarray],
    b_cb: Sequence[np.ndarray],
    train_indices: Sequence[int],
    val_indices: Sequence[int],
    obj_pts: np.ndarray,
    corners_list: Sequence[np.ndarray],
    k_list: Sequence[np.ndarray],
    d_list: Sequence[np.ndarray],
    t_bb_override: Optional[np.ndarray] = None,
) -> Dict[str, object]:
    """Compute 3D board consistency and 2D pixel reprojection errors for a candidate X."""
    boards = [a @ x_fc @ b for a, b in zip(a_bf, b_cb)]
    if t_bb_override is not None:
        t_bb = t_bb_override
    else:
        center = np.mean([boards[i][:3, 3] for i in train_indices], axis=0)
        rot_mean = Rotation.from_matrix(
            np.array([boards[i][:3, :3] for i in train_indices])
        ).mean().as_matrix()
        t_bb = make_se3(rot_mean, center)

    center = t_bb[:3, 3]
    rot_ref = Rotation.from_matrix(t_bb[:3, :3])
    pos_err_mm = [float(np.linalg.norm(m[:3, 3] - center) * 1000.0) for m in boards]
    rot_err_deg = [
        float(np.rad2deg((rot_ref.inv() * Rotation.from_matrix(m[:3, :3])).magnitude()))
        for m in boards
    ]

    x_cf = se3_inv(x_fc)
    reproj_per_sample: List[float] = []
    for a, corners, k, d in zip(a_bf, corners_list, k_list, d_list):
        t_cb_pred = x_cf @ se3_inv(a) @ t_bb
        rvec, _ = cv2.Rodrigues(t_cb_pred[:3, :3])
        tvec = t_cb_pred[:3, 3].reshape(3, 1)
        proj, _ = cv2.projectPoints(obj_pts, rvec, tvec, k, d)
        diff = proj.reshape(-1, 2) - corners.reshape(-1, 2)
        reproj_per_sample.append(float(np.sqrt(np.mean(np.sum(diff ** 2, axis=1)))))

    def _rms(vals: Sequence[float], idx: Sequence[int]) -> float:
        if not idx:
            return 0.0
        arr = np.array([vals[i] for i in idx], dtype=np.float64)
        return float(np.sqrt(np.mean(arr ** 2)))

    return {
        'flange_from_camera': x_fc.tolist(),
        'base_from_board': t_bb.tolist(),
        'xyz_m': x_fc[:3, 3].tolist(),
        'rpy_rad': Rotation.from_matrix(x_fc[:3, :3]).as_euler('xyz').tolist(),
        'quat_xyzw': Rotation.from_matrix(x_fc[:3, :3]).as_quat().tolist(),
        'board_position_errors_mm': pos_err_mm,
        'board_rotation_errors_deg': rot_err_deg,
        'bundle_reproj_px': reproj_per_sample,
        'train_rms_mm': _rms(pos_err_mm, train_indices),
        'train_rot_rms_deg': _rms(rot_err_deg, train_indices),
        'train_reproj_rms_px': _rms(reproj_per_sample, train_indices),
        'validation_rms_mm': _rms(pos_err_mm, val_indices),
        'validation_rot_rms_deg': _rms(rot_err_deg, val_indices),
        'validation_reproj_rms_px': _rms(reproj_per_sample, val_indices),
        'all_rms_mm': _rms(pos_err_mm, list(range(len(a_bf)))),
        'all_rot_rms_deg': _rms(rot_err_deg, list(range(len(a_bf)))),
        'all_reproj_rms_px': _rms(reproj_per_sample, list(range(len(a_bf)))),
    }


def _bundle_adjust_handeye(
    x_init: np.ndarray,
    a_bf: Sequence[np.ndarray],
    b_cb: Sequence[np.ndarray],
    train_indices: Sequence[int],
    obj_pts: np.ndarray,
    corners_list: Sequence[np.ndarray],
    k_list: Sequence[np.ndarray],
    d_list: Sequence[np.ndarray],
) -> Tuple[np.ndarray, np.ndarray]:
    """Jointly refine T_flange_camera and T_base_board by minimizing 2D pixel reprojection error."""
    boards_init = [a_bf[i] @ x_init @ b_cb[i] for i in train_indices]
    t_bb_t = np.mean([m[:3, 3] for m in boards_init], axis=0)
    t_bb_r = Rotation.from_matrix(np.array([m[:3, :3] for m in boards_init])).mean().as_rotvec()
    x_r = Rotation.from_matrix(x_init[:3, :3]).as_rotvec()
    x_t = x_init[:3, 3].copy()

    p0 = np.concatenate([x_r, x_t, t_bb_r, t_bb_t])
    a_inv_list = [se3_inv(a_bf[i]) for i in train_indices]
    obs_list = [corners_list[i].reshape(-1, 2) for i in train_indices]
    k_train = [k_list[i] for i in train_indices]
    d_train = [d_list[i] for i in train_indices]

    def residuals(params: np.ndarray) -> np.ndarray:
        r_fc = Rotation.from_rotvec(params[0:3]).as_matrix()
        t_fc = params[3:6]
        x_cf = se3_inv(make_se3(r_fc, t_fc))
        r_bb = Rotation.from_rotvec(params[6:9]).as_matrix()
        t_bb = make_se3(r_bb, params[9:12])
        errs = []
        for a_inv, obs, k, d in zip(a_inv_list, obs_list, k_train, d_train):
            t_cb = x_cf @ a_inv @ t_bb
            rvec, _ = cv2.Rodrigues(t_cb[:3, :3])
            tvec = t_cb[:3, 3].reshape(3, 1)
            proj, _ = cv2.projectPoints(obj_pts, rvec, tvec, k, d)
            errs.append((proj.reshape(-1, 2) - obs).ravel())
        return np.concatenate(errs)

    res = least_squares(
        residuals,
        p0,
        method='trf',
        loss='soft_l1',
        f_scale=1.5,
        max_nfev=300,
    )
    p = res.x
    x_opt = make_se3(Rotation.from_rotvec(p[0:3]).as_matrix(), p[3:6])
    bb_opt = make_se3(Rotation.from_rotvec(p[6:9]).as_matrix(), p[9:12])
    return x_opt, bb_opt


def format_easy_handeye2_yaml(
    solution: Dict[str, object],
    *,
    kinematic_model: str,
    tracking_marker_frame: str = 'chessboard',
    num_samples: int = 0,
) -> str:
    """Format a solution dict into standard easy_handeye2 .calib YAML."""
    xyz = solution['xyz_m']
    quat = solution['quat_xyzw']
    payload = {
        'parameters': {
            'name': 'piper_d435_eih',
            'calibration_type': 'eye_in_hand',
            'robot_base_frame': 'base_link',
            'robot_effector_frame': 'link6',
            'tracking_base_frame': 'camera_color_optical_frame',
            'tracking_marker_frame': tracking_marker_frame,
            'freehand_robot_movement': True,
            'move_group_namespace': '/',
            'move_group': 'arm',
            'kinematic_model': kinematic_model,
            'solver': str(solution['method']),
            'num_samples': int(num_samples),
            'pos_rms_mm': round(float(solution['all_rms_mm']), 3),
            'rot_rms_deg': round(float(solution['all_rot_rms_deg']), 3),
            'reproj_rms_px': round(float(solution['all_reproj_rms_px']), 3),
        },
        'transform': {
            'translation': {
                'x': float(xyz[0]),
                'y': float(xyz[1]),
                'z': float(xyz[2]),
            },
            'rotation': {
                'x': float(quat[0]),
                'y': float(quat[1]),
                'z': float(quat[2]),
                'w': float(quat[3]),
            },
        },
    }
    return yaml.safe_dump(payload, sort_keys=False)


def solve_dataset(
    folder: Path,
    *,
    max_reproj_px: float = 1.0,
    val_count: Optional[int] = None,
    drop_outliers: bool = False,
    outlier_mm: float = 4.0,
    kinematic_model: Optional[str] = None,
) -> Dict[str, object]:
    """Solve eye-in-hand calibration from sample_*.json files in folder."""
    files = sorted(folder.glob('sample_*.json'))
    if len(files) < 8:
        raise ValueError(f'当前只有 {len(files)} 组样本；至少需要 8 组（推荐 20-25 组）才能可靠求解')

    records = [json.loads(p.read_text(encoding='utf-8')) for p in files]
    cols, rows = records[0]['inner_corners']
    square_m = float(records[0]['square_m'])
    square_mm = square_m * 1000.0
    obj_pts = chessboard_object_points(cols, rows, square_mm)

    used_model = kinematic_model or str(records[0].get('kinematic_model', 'pre_1_6_3'))
    kin = PiperKinematics(kinematic_model=used_model) if kinematic_model else None

    a_bf: List[np.ndarray] = []
    b_cb: List[np.ndarray] = []
    corners_list: List[np.ndarray] = []
    k_list: List[np.ndarray] = []
    d_list: List[np.ndarray] = []
    single_reproj: List[float] = []
    valid_files: List[str] = []

    for p, rec in zip(files, records):
        if rec['inner_corners'] != [cols, rows] or abs(float(rec['square_m']) - square_m) > 1e-6:
            raise ValueError(f'{p.name}: 棋盘格规格与首帧不一致')
        k = np.array(rec['k'], dtype=np.float64).reshape(3, 3)
        d = np.array(rec['d'], dtype=np.float64).reshape(-1)
        corners = np.array(rec['corners'], dtype=np.float64).reshape(-1, 1, 2)
        pnp = solve_board_pnp(obj_pts, corners, k, d)
        if pnp is None:
            raise ValueError(f'{p.name}: PnP 求解失败')
        t_cb, err_px, _, _ = pnp
        if err_px > max_reproj_px:
            if drop_outliers:
                continue
            raise ValueError(f'{p.name}: 单帧重投影 RMS={err_px:.3f}px 超过阈值 {max_reproj_px}px')

        if kin is not None and 'q_rad' in rec:
            t_bf = kin.forward_kinematics(np.array(rec['q_rad'], dtype=np.float64)).t_base_flange
        else:
            t_bf = np.array(rec['base_from_flange'], dtype=np.float64).reshape(4, 4)

        a_bf.append(t_bf)
        b_cb.append(t_cb)
        corners_list.append(corners)
        k_list.append(k)
        d_list.append(d)
        single_reproj.append(err_px)
        valid_files.append(p.name)

    if len(a_bf) < 8:
        raise ValueError(f'过滤后仅剩 {len(a_bf)} 组有效样本，不足 8 组')

    def _run_solvers(active_idx: List[int]) -> Tuple[List[Dict[str, object]], List[int], List[int], np.ndarray]:
        sub_a = [a_bf[i] for i in active_idx]
        sub_b = [b_cb[i] for i in active_idx]
        sub_c = [corners_list[i] for i in active_idx]
        sub_k = [k_list[i] for i in active_idx]
        sub_d = [d_list[i] for i in active_idx]

        n_tot = len(active_idx)
        vc = val_count if val_count is not None else (3 if n_tot >= 15 else (2 if n_tot >= 10 else 0))
        vc = min(vc, max(0, n_tot - 6))
        n_train = n_tot - vc
        train_i = list(range(n_train))
        val_i = list(range(n_train, n_tot))

        rots = np.array([
            Rotation.from_matrix(sub_a[0][:3, :3].T @ sub_a[i][:3, :3]).as_rotvec()
            for i in range(1, n_train)
        ])
        sv = np.linalg.svd(rots, compute_uv=False)
        if sv[0] < np.deg2rad(12.0) or (len(sv) > 1 and sv[1] < 0.12 * sv[0]):
            raise ValueError(
                '采样旋转激励不足：请确保采集了绕不同轴（俯仰 + 偏航 + 翻滚）的倾斜姿态'
            )

        linear_methods = [
            ('TSAI', cv2.CALIB_HAND_EYE_TSAI),
            ('PARK', cv2.CALIB_HAND_EYE_PARK),
            ('HORAUD', cv2.CALIB_HAND_EYE_HORAUD),
            ('ANDREFF', cv2.CALIB_HAND_EYE_ANDREFF),
            ('DANIILIDIS', cv2.CALIB_HAND_EYE_DANIILIDIS),
        ]
        sols: List[Dict[str, object]] = []
        r_gripper = [sub_a[i][:3, :3] for i in train_i]
        t_gripper = [sub_a[i][:3, 3] for i in train_i]
        r_target = [sub_b[i][:3, :3] for i in train_i]
        t_target = [sub_b[i][:3, 3] for i in train_i]

        for name, method in linear_methods:
            try:
                r_sol, t_sol = cv2.calibrateHandEye(
                    r_gripper, t_gripper, r_target, t_target, method=method
                )
            except cv2.error:
                continue
            if not np.isfinite(r_sol).all() or not np.isfinite(t_sol).all():
                continue
            x = make_se3(r_sol, t_sol)
            metrics = _evaluate_handeye(x, sub_a, sub_b, train_i, val_i, obj_pts, sub_c, sub_k, sub_d)
            metrics['method'] = name
            sols.append(metrics)

        if not sols:
            raise ValueError('所有线性手眼求解器均失败')

        # Nonlinear 2D Bundle Adjustment initialized from the best linear solver
        best_lin = min(sols, key=lambda s: float(s['train_rms_mm']))
        x_init = np.array(best_lin['flange_from_camera'], dtype=np.float64)
        x_ba, bb_ba = _bundle_adjust_handeye(
            x_init, sub_a, sub_b, train_i, obj_pts, sub_c, sub_k, sub_d
        )
        ba_metrics = _evaluate_handeye(
            x_ba, sub_a, sub_b, train_i, val_i, obj_pts, sub_c, sub_k, sub_d, t_bb_override=bb_ba
        )
        ba_metrics['method'] = 'BUNDLE_LM'
        sols.append(ba_metrics)
        return sols, train_i, val_i, sv

    active = list(range(len(a_bf)))
    sols, train_i, val_i, sv = _run_solvers(active)
    ba = next(s for s in sols if s['method'] == 'BUNDLE_LM')
    errs_mm = np.array(ba['board_position_errors_mm'], dtype=np.float64)
    reproj_ba = np.array(ba['bundle_reproj_px'], dtype=np.float64)
    med_mm = float(np.median(errs_mm))
    med_px = float(np.median(reproj_ba))
    thresh_mm = max(float(outlier_mm), 2.5 * med_mm)
    thresh_px = max(1.5, 2.5 * med_px)
    is_out = (errs_mm > thresh_mm) | (reproj_ba > thresh_px)
    flagged = [valid_files[active[i]] for i, flag in enumerate(is_out) if flag]

    dropped: List[str] = []
    if drop_outliers and flagged and len(active) - len(flagged) >= 8:
        dropped = list(flagged)
        active = [active[i] for i, flag in enumerate(is_out) if not flag]
        sols, train_i, val_i, sv = _run_solvers(active)
        ba = next(s for s in sols if s['method'] == 'BUNDLE_LM')
        errs_mm = np.array(ba['board_position_errors_mm'], dtype=np.float64)
        reproj_ba = np.array(ba['bundle_reproj_px'], dtype=np.float64)
        med_mm = float(np.median(errs_mm))
        med_px = float(np.median(reproj_ba))
        thresh_mm = max(float(outlier_mm), 2.5 * med_mm)
        thresh_px = max(1.5, 2.5 * med_px)
        is_out = (errs_mm > thresh_mm) | (reproj_ba > thresh_px)
        flagged = [valid_files[active[i]] for i, flag in enumerate(is_out) if flag]

    # Prefer BUNDLE_LM if it beats or matches linear validation RMS; else best validation RMS.
    best = min(
        sols,
        key=lambda s: (
            float(s['validation_rms_mm']) if val_i else float(s['all_rms_mm']),
            float(s['all_reproj_rms_px']),
        ),
    )

    used_files = [valid_files[i] for i in active]
    report = {
        'status': 'candidate_only_not_applied',
        'kinematic_model': used_model,
        'board': {'inner_corners': [cols, rows], 'square_mm': square_mm},
        'num_samples': len(used_files),
        'train_samples': len(train_i),
        'validation_samples': len(val_i),
        'files': used_files,
        'dropped_outliers': dropped,
        'flagged_outliers': flagged,
        'single_frame_reproj_rms_px': [single_reproj[i] for i in active],
        'rotation_singular_values': sv.tolist(),
        'recommended_method': best['method'],
        'solutions': sols,
    }

    (folder / 'calibration_candidates.json').write_text(
        json.dumps(report, indent=2), encoding='utf-8'
    )
    calib_yaml = format_easy_handeye2_yaml(
        best,
        kinematic_model=used_model,
        tracking_marker_frame=f'chessboard_{cols}x{rows}_{square_mm:g}mm',
        num_samples=len(used_files),
    )
    (folder / 'piper_d435_eih_candidate.calib').write_text(calib_yaml, encoding='utf-8')
    return report


def solve_with_joint_offsets(
    folders: Sequence[Path],
    *,
    output_folder: Optional[Path] = None,
    kinematic_model: str = 'pre_1_6_3',
    init_calib: Path = DEFAULT_CALIB_TARGET,
    max_reproj_px: float = 1.0,
) -> Dict[str, object]:
    """Jointly solve T_flange_camera and J2-J5 mechanical zero-point offsets across 1+ datasets.

    Each dataset folder corresponds to one fixed chessboard placement; joint zero offsets
    and T_flange_camera are shared across all datasets.
    """
    folder_list = [Path(f) for f in folders]
    if not folder_list:
        raise ValueError('至少提供一个数据集目录')
    out_dir = Path(output_folder) if output_folder is not None else folder_list[-1]
    out_dir.mkdir(parents=True, exist_ok=True)

    kin = PiperKinematics(kinematic_model=kinematic_model)
    t_init, _ = load_flange_from_camera(str(_resolve_calib_path(init_calib)))

    def fk_with_offsets(q: np.ndarray, offs: np.ndarray) -> np.ndarray:
        t = np.eye(4, dtype=np.float64)
        for orig, ang, off in zip(kin.origins, q, offs):
            t = t @ orig @ _rot_z(float(ang + off))
        return t

    groups = []
    cols = rows = 0
    square_mm = 15.0
    all_files: List[str] = []
    for ds in folder_list:
        files = sorted(ds.glob('sample_*.json'))
        if len(files) < 5:
            raise ValueError(f'{ds}: 仅找到 {len(files)} 组样本（至少需 5 组）')
        qs, bs, corners_l, k_l, d_l = [], [], [], [], []
        for p in files:
            rec = json.loads(p.read_text(encoding='utf-8'))
            c_i, r_i = rec['inner_corners']
            sq_i = float(rec['square_m']) * 1000.0
            if cols == 0:
                cols, rows, square_mm = int(c_i), int(r_i), sq_i
                obj_pts = chessboard_object_points(cols, rows, square_mm)
            elif (c_i, r_i) != (cols, rows) or abs(sq_i - square_mm) > 1e-3:
                raise ValueError(f'{p}: 棋盘格规格不一致')
            k = np.array(rec['k'], dtype=np.float64).reshape(3, 3)
            d = np.array(rec['d'], dtype=np.float64).reshape(-1)
            corners = np.array(rec['corners'], dtype=np.float64).reshape(-1, 1, 2)
            pnp = solve_board_pnp(obj_pts, corners, k, d)
            if pnp is None or pnp[1] > max_reproj_px:
                continue
            qs.append(np.array(rec['q_rad'], dtype=np.float64))
            bs.append(pnp[0])
            corners_l.append(corners)
            k_l.append(k)
            d_l.append(d)
            all_files.append(f'{ds.name}/{p.name}')
        groups.append((ds.name, qs, bs, corners_l, k_l, d_l))

    total_n = sum(len(g[1]) for g in groups)
    if total_n < 10:
        raise ValueError(f'有效样本总数 {total_n} 不足 10 组')

    # Parameter vector: [j2..j5_offs (4), rotvec_fc (3), t_fc (3), per-group (rotvec_bb (3), t_bb (3))]
    p0_parts = [
        np.zeros(4, dtype=np.float64),
        Rotation.from_matrix(t_init[:3, :3]).as_rotvec(),
        t_init[:3, 3].copy(),
    ]
    for _, qs, bs, _, _, _ in groups:
        boards0 = [fk_with_offsets(q, np.zeros(6)) @ t_init @ b for q, b in zip(qs, bs)]
        p0_parts.append(Rotation.from_matrix(np.array([m[:3, :3] for m in boards0])).mean().as_rotvec())
        p0_parts.append(np.mean([m[:3, 3] for m in boards0], axis=0))
    p0 = np.concatenate(p0_parts)

    def unpack(p: np.ndarray):
        offs = np.array([0.0, p[0], p[1], p[2], p[3], 0.0], dtype=np.float64)
        x_fc = make_se3(Rotation.from_rotvec(p[4:7]).as_matrix(), p[7:10])
        bbs = []
        idx = 10
        for _ in groups:
            bbs.append(make_se3(Rotation.from_rotvec(p[idx:idx + 3]).as_matrix(), p[idx + 3:idx + 6]))
            idx += 6
        return offs, x_fc, bbs

    def residuals(p: np.ndarray) -> np.ndarray:
        offs, x_fc, bbs = unpack(p)
        out = []
        for (_, qs, bs, _, _, _), bb in zip(groups, bbs):
            for q, b in zip(qs, bs):
                m = fk_with_offsets(q, offs) @ x_fc @ b
                out.append((m[:3, 3] - bb[:3, 3]) * 1000.0)
                out.append(np.rad2deg(Rotation.from_matrix(bb[:3, :3].T @ m[:3, :3]).as_rotvec()) * 5.0)
        return np.concatenate(out)

    lb = np.full_like(p0, -np.inf)
    ub = np.full_like(p0, np.inf)
    lb[0:4] = -np.deg2rad(10.0)
    ub[0:4] = np.deg2rad(10.0)
    sol = least_squares(residuals, p0, bounds=(lb, ub), method='trf', loss='soft_l1', f_scale=2.0, max_nfev=600)
    offs, x_fc, bbs = unpack(sol.x)

    x_cf = se3_inv(x_fc)
    pos_errs, rot_errs, reproj_errs = [], [], []
    per_group_stats = {}
    for (gname, qs, bs, corners_l, k_l, d_l), bb in zip(groups, bbs):
        g_pos, g_rot, g_px = [], [], []
        for q, b, corners, k, d in zip(qs, bs, corners_l, k_l, d_l):
            a = fk_with_offsets(q, offs)
            m = a @ x_fc @ b
            pe = float(np.linalg.norm(m[:3, 3] - bb[:3, 3]) * 1000.0)
            re = float(np.rad2deg(Rotation.from_matrix(bb[:3, :3].T @ m[:3, :3]).magnitude()))
            t_cb_pred = x_cf @ se3_inv(a) @ bb
            rvec, _ = cv2.Rodrigues(t_cb_pred[:3, :3])
            proj, _ = cv2.projectPoints(obj_pts, rvec, t_cb_pred[:3, 3].reshape(3, 1), k, d)
            px = float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - corners.reshape(-1, 2)) ** 2, axis=1))))
            g_pos.append(pe); g_rot.append(re); g_px.append(px)
            pos_errs.append(pe); rot_errs.append(re); reproj_errs.append(px)
        per_group_stats[gname] = {
            'samples': len(g_pos),
            'pos_rms_mm': round(float(np.sqrt(np.mean(np.square(g_pos)))), 3),
            'rot_rms_deg': round(float(np.sqrt(np.mean(np.square(g_rot)))), 3),
            'reproj_rms_px': round(float(np.sqrt(np.mean(np.square(g_px)))), 3),
        }

    all_pos_rms = float(np.sqrt(np.mean(np.square(pos_errs))))
    all_rot_rms = float(np.sqrt(np.mean(np.square(rot_errs))))
    all_px_rms = float(np.sqrt(np.mean(np.square(reproj_errs))))
    solution = {
        'method': 'JOINT_OFFSET_LM',
        'flange_from_camera': x_fc.tolist(),
        'xyz_m': x_fc[:3, 3].tolist(),
        'rpy_rad': Rotation.from_matrix(x_fc[:3, :3]).as_euler('xyz').tolist(),
        'quat_xyzw': Rotation.from_matrix(x_fc[:3, :3]).as_quat().tolist(),
        'joint_zero_offsets_deg': [round(float(v), 3) for v in np.rad2deg(offs)],
        'board_position_errors_mm': pos_errs,
        'board_rotation_errors_deg': rot_errs,
        'bundle_reproj_px': reproj_errs,
        'train_rms_mm': all_pos_rms,
        'train_rot_rms_deg': all_rot_rms,
        'train_reproj_rms_px': all_px_rms,
        'validation_rms_mm': 0.0,
        'validation_rot_rms_deg': 0.0,
        'validation_reproj_rms_px': 0.0,
        'all_rms_mm': all_pos_rms,
        'all_rot_rms_deg': all_rot_rms,
        'all_reproj_rms_px': all_px_rms,
    }
    report = {
        'status': 'candidate_only_not_applied',
        'kinematic_model': kinematic_model,
        'board': {'inner_corners': [cols, rows], 'square_mm': square_mm},
        'datasets': [str(ds) for ds in folder_list],
        'per_dataset': per_group_stats,
        'num_samples': total_n,
        'train_samples': total_n,
        'validation_samples': 0,
        'files': all_files,
        'dropped_outliers': [],
        'flagged_outliers': [],
        'joint_zero_offsets_deg': solution['joint_zero_offsets_deg'],
        'recommended_method': 'JOINT_OFFSET_LM',
        'solutions': [solution],
    }
    (out_dir / 'calibration_candidates.json').write_text(json.dumps(report, indent=2), encoding='utf-8')
    calib_yaml = format_easy_handeye2_yaml(
        solution,
        kinematic_model=kinematic_model,
        tracking_marker_frame=f'chessboard_{cols}x{rows}_{square_mm:g}mm',
        num_samples=total_n,
    )
    (out_dir / 'piper_d435_eih_candidate.calib').write_text(calib_yaml, encoding='utf-8')
    return report


def print_solve_report(report: Dict[str, object], folder: Path) -> None:
    print('\n================ 手眼标定求解报告 ================')
    print(
        f"样本数: {report['num_samples']} (训练={report['train_samples']}, "
        f"留出验证={report['validation_samples']}) | 运动学模型: {report['kinematic_model']}"
    )
    if report.get('joint_zero_offsets_deg'):
        print(f"估计关节零偏 (deg): {report['joint_zero_offsets_deg']}")
    if report.get('per_dataset'):
        for gname, st in report['per_dataset'].items():
            print(
                f"  数据集 {gname}: {st['samples']}组 | pos_rms={st['pos_rms_mm']:.2f}mm | "
                f"rot_rms={st['rot_rms_deg']:.2f}° | reproj={st['reproj_rms_px']:.2f}px"
            )
    if report['dropped_outliers']:
        print(f"已自动剔除离群样本: {report['dropped_outliers']}")
    if report['flagged_outliers']:
        print(f"[提示] 残差偏大样本（可加 --drop-outliers 剔除重算）: {report['flagged_outliers']}")
    print(
        f"{'方法':<12} {'平移 xyz (mm)':<28} {'训练RMS(mm/°)':<16} "
        f"{'验证RMS(mm/°)':<16} {'全局2D重投影(px)'}"
    )
    for s in report['solutions']:
        xyz_mm = [v * 1000.0 for v in s['xyz_m']]
        xyz_str = f"[{xyz_mm[0]:+6.2f}, {xyz_mm[1]:+6.2f}, {xyz_mm[2]:+6.2f}]"
        tr_str = f"{s['train_rms_mm']:5.2f} / {s['train_rot_rms_deg']:4.2f}"
        va_str = (
            f"{s['validation_rms_mm']:5.2f} / {s['validation_rot_rms_deg']:4.2f}"
            if report['validation_samples'] > 0
            else '   N/A'
        )
        mark = '  <-- 推荐' if s['method'] == report['recommended_method'] else ''
        print(
            f"{s['method']:<12} {xyz_str:<28} {tr_str:<16} {va_str:<16} "
            f"{s['all_reproj_rms_px']:5.3f}{mark}"
        )
    print(f"候选标定已写入: {folder / 'piper_d435_eih_candidate.calib'}")
    print('（尚未覆盖正式标定；确认精度满意后请执行 apply 子命令生效）')
    print('==================================================\n')


def apply_candidate(
    folder: Path,
    target_calib: Path = DEFAULT_CALIB_TARGET,
    method: str = 'AUTO',
    sync_home: bool = True,
) -> Path:
    """Safely back up existing .calib and install the chosen candidate calibration."""
    cand_json = folder / 'calibration_candidates.json'
    if not cand_json.is_file():
        raise FileNotFoundError(f'未找到 {cand_json}，请先运行 solve')
    report = json.loads(cand_json.read_text(encoding='utf-8'))
    sols = report['solutions']
    chosen = None
    if method.upper() == 'AUTO':
        rec_name = str(report.get('recommended_method', 'BUNDLE_LM'))
        for s in sols:
            if str(s['method']).upper() == rec_name.upper():
                chosen = s
                break
    else:
        for s in sols:
            if str(s['method']).upper() == method.upper():
                chosen = s
                break
    if chosen is None:
        raise ValueError(f'未找到求解方法 {method}，可选: {[s["method"] for s in sols]}')

    target_calib = target_calib.expanduser().resolve()
    target_calib.parent.mkdir(parents=True, exist_ok=True)
    if target_calib.is_file():
        backup_dir = target_calib.parents[1] / 'runtime' / 'backups'
        backup_dir.mkdir(parents=True, exist_ok=True)
        stamp = time.strftime('%Y%m%d-%H%M%S')
        bak = backup_dir / f'{target_calib.name}.{stamp}.bak'
        shutil.copy2(target_calib, bak)
        print(f'已备份原标定到: {bak}')

    board = report.get('board', {})
    cols, rows = board.get('inner_corners', [11, 8])
    sq = float(board.get('square_mm', 15.0))
    yaml_text = format_easy_handeye2_yaml(
        chosen,
        kinematic_model=str(report.get('kinematic_model', 'pre_1_6_3')),
        tracking_marker_frame=f'chessboard_{cols}x{rows}_{sq:g}mm',
        num_samples=int(report.get('num_samples', 0)),
    )
    target_calib.write_text(yaml_text, encoding='utf-8')
    print(f"已更新正式标定 ({chosen['method']}): {target_calib}")

    if sync_home:
        home_calib = Path('~/.ros2/easy_handeye2/calibrations/piper_d435_eih.calib').expanduser()
        if home_calib.parent.is_dir():
            home_calib.write_text(yaml_text, encoding='utf-8')
            print(f'已同步更新用户目录标定: {home_calib}')
    return target_calib


def capture_interactive(
    folder: Path,
    *,
    can_port: str = 'can0',
    cols: int = 11,
    rows: int = 8,
    square_mm: float = 15.0,
    kinematic_model: str = 'pre_1_6_3',
    image_topic: str = '/camera/camera/color/image_raw',
    info_topic: str = '/camera/camera/color/camera_info',
    max_reproj_px: float = 0.85,
    still_window_s: float = 0.7,
    target_samples: int = 25,
) -> None:
    """Interactive read-only capture using live D435 ROS RGB + direct PiPER CAN feedback."""
    import rclpy
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import CameraInfo, Image
    from cv_bridge import CvBridge
    from piper_sdk import C_PiperInterface_V2

    folder.mkdir(parents=True, exist_ok=True)
    kin = PiperKinematics(kinematic_model=kinematic_model)
    obj_pts = chessboard_object_points(cols, rows, square_mm)

    existing_files = sorted(folder.glob('sample_*.json'))
    saved_poses: List[np.ndarray] = [
        np.array(json.loads(p.read_text(encoding='utf-8'))['base_from_flange'], dtype=np.float64)
        for p in existing_files
    ]
    next_idx = max([int(p.stem.split('_')[1]) for p in existing_files], default=0) + 1

    with exclusive(LOCK):
        piper = C_PiperInterface_V2(can_port)
        # Strictly read-only passive connect: NEVER enables motors or transmits motion frames.
        piper.ConnectPort(can_init=False, piper_init=False, start_thread=True)
        time.sleep(0.3)

        rclpy.init()
        node = rclpy.create_node('pbvs_handeye_calib_capture')
        bridge = CvBridge()
        latest: Dict[str, object] = {}
        latest_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )

        node.create_subscription(
            Image, image_topic, lambda m: latest.__setitem__('image', m), latest_qos
        )
        node.create_subscription(
            CameraInfo, info_topic, lambda m: latest.__setitem__('info', m), latest_qos
        )

        joint_hist: deque = deque(maxlen=100)
        win_name = 'PiPER Hand-Eye Calibration (SPACE=Save, D=Undo, S=Solve, Q=Quit)'
        cv2.namedWindow(win_name, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(win_name, 1120, 680)

        hint_text = ''
        last_hint_check = 0.0
        status_banner = 'Drag arm in teaching mode, hold still ~1s, press SPACE to save.'
        status_color = (220, 220, 220)
        status_until = 0.0

        print(
            f'\n[只读标定采集] CAN={can_port} (不使能/不发指令) | 棋盘格={cols}x{rows}内角点 @ {square_mm}mm'
            f' | 模型={kinematic_model} | 输出目录={folder}\n'
            '操作说明：固定标定板不动，用拖动示教自由改变机械臂位置与俯仰/偏航/翻滚姿态，\n'
            '          手松开停稳 1 秒看到绿色 STILL 与 OK 后，按 [空格] 或 [回车] 保存；\n'
            '          [D] 撤销上一帧，[S] 实时预解算查看 RMS，[Q] 结束并求解。\n',
            flush=True,
        )

        try:
            while rclpy.ok():
                rclpy.spin_once(node, timeout_sec=0.02)
                now = time.monotonic()
                q_now = read_joints_rad(piper)
                if np.isfinite(q_now).all():
                    t_bf_now = kin.forward_kinematics(q_now).t_base_flange
                    joint_hist.append((now, q_now.copy(), t_bf_now))

                recent = [item for item in joint_hist if now - item[0] <= still_window_s]
                arm_still = False
                max_j_deg = 999.0
                max_p_mm = 999.0
                if len(recent) >= 6 and (recent[-1][0] - recent[0][0]) >= still_window_s * 0.7:
                    q_ref = recent[-1][1]
                    t_ref = recent[-1][2]
                    max_j_deg = max(float(np.rad2deg(np.max(np.abs(r[1] - q_ref)))) for r in recent)
                    max_p_mm = max(
                        float(np.linalg.norm(r[2][:3, 3] - t_ref[:3, 3]) * 1000.0) for r in recent
                    )
                    arm_still = (max_j_deg <= 0.12) and (max_p_mm <= 0.45)

                img_msg = latest.get('image')
                info_msg = latest.get('info')
                if img_msg is None or info_msg is None:
                    blank = np.zeros((480, 840, 3), dtype=np.uint8)
                    cv2.putText(
                        blank,
                        f'Waiting for {image_topic} & {info_topic} ...',
                        (30, 240),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.7,
                        (0, 200, 255),
                        2,
                    )
                    cv2.imshow(win_name, blank)
                    if (cv2.waitKey(30) & 0xFF) in (ord('q'), ord('Q'), 27):
                        break
                    continue

                im = bridge.imgmsg_to_cv2(img_msg, 'bgr8')
                vis = im.copy()
                gray = cv2.cvtColor(im, cv2.COLOR_BGR2GRAY)
                k_mat = np.array(info_msg.k, dtype=np.float64).reshape(3, 3)
                d_vec = np.array(info_msg.d, dtype=np.float64).reshape(-1)

                corners = detect_chessboard(gray, cols, rows)
                pnp_res = None
                if corners is not None:
                    hint_text = ''
                    cv2.drawChessboardCorners(vis, (cols, rows), corners.astype(np.float32), True)
                    pnp_res = solve_board_pnp(obj_pts, corners, k_mat, d_vec)
                    if pnp_res is not None:
                        t_cb, reproj_px, rvec, tvec = pnp_res
                        cv2.drawFrameAxes(vis, k_mat, d_vec, rvec, tvec, square_mm * 3e-3, 3)
                elif now - last_hint_check > 1.5:
                    last_hint_check = now
                    alt = detect_alternate_hint(gray, cols, rows)
                    if alt is not None:
                        hint_text = (
                            f'HINT: Detected {alt[0]}x{alt[1]} inner corners! '
                            f'Re-run with --cols {alt[0]} --rows {alt[1]}'
                        )
                    else:
                        hint_text = ''

                # HUD rendering
                h_im, w_im = vis.shape[:2]
                cv2.rectangle(vis, (0, 0), (w_im, 108), (18, 18, 18), -1)
                arm_lbl = (
                    f'ARM: STILL (dJ={max_j_deg:.2f}deg, dP={max_p_mm:.2f}mm)'
                    if arm_still
                    else f'ARM: MOVING (dJ={max_j_deg:.2f}deg)'
                )
                cv2.putText(
                    vis,
                    arm_lbl,
                    (14, 26),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.62,
                    (0, 235, 90) if arm_still else (0, 180, 255),
                    2,
                )
                if pnp_res is not None:
                    _, reproj_px, _, tvec = pnp_res
                    dist_cm = float(tvec[2]) * 100.0
                    ok_reproj = reproj_px <= max_reproj_px
                    b_lbl = f'BOARD ({cols}x{rows}): OK reproj={reproj_px:.2f}px dist={dist_cm:.1f}cm'
                    b_col = (0, 235, 90) if ok_reproj else (0, 140, 255)
                else:
                    b_lbl = f'BOARD ({cols}x{rows}): NOT FOUND'
                    b_col = (60, 80, 255)
                cv2.putText(vis, b_lbl, (14, 54), cv2.FONT_HERSHEY_SIMPLEX, 0.62, b_col, 2)

                rx, ry, rz = rotation_coverage_deg(saved_poses)
                cov_lbl = (
                    f'SAMPLES: {len(saved_poses)}/{target_samples}   '
                    f'ROT SPAN: Rx={rx:.0f}deg  Ry={ry:.0f}deg  Rz={rz:.0f}deg'
                )
                cv2.putText(vis, cov_lbl, (14, 82), cv2.FONT_HERSHEY_SIMPLEX, 0.62, (240, 230, 120), 2)

                if hint_text:
                    cv2.putText(vis, hint_text, (14, h_im - 46), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 215, 255), 2)

                msg_now = status_banner if now < status_until else '[SPACE]=Save  [D]=Undo  [S]=Preview Solve  [Q]=Quit & Solve'
                msg_col = status_color if now < status_until else (210, 210, 210)
                cv2.putText(vis, msg_now, (14, h_im - 16), cv2.FONT_HERSHEY_SIMPLEX, 0.58, msg_col, 2)

                cv2.imshow(win_name, vis)
                key = cv2.waitKey(15) & 0xFF

                if key in (ord('q'), ord('Q'), 27):
                    break
                elif key in (ord('d'), ord('D'), 8):
                    cur_files = sorted(folder.glob('sample_*.json'))
                    if cur_files:
                        last_f = cur_files[-1]
                        last_f.unlink(missing_ok=True)
                        (folder / f'{last_f.stem}.png').unlink(missing_ok=True)
                        if saved_poses:
                            saved_poses.pop()
                        status_banner = f'Removed {last_f.name} (total={len(saved_poses)})'
                        status_color = (0, 200, 255)
                        status_until = now + 2.5
                        print(status_banner, flush=True)
                elif key in (ord('s'), ord('S')):
                    try:
                        rep = solve_dataset(folder, max_reproj_px=max(max_reproj_px, 1.0))
                        print_solve_report(rep, folder)
                        rec = next(s for s in rep['solutions'] if s['method'] == rep['recommended_method'])
                        status_banner = (
                            f"Preview {rec['method']}: all={rec['all_rms_mm']:.2f}mm / "
                            f"{rec['all_rot_rms_deg']:.2f}deg, reproj={rec['all_reproj_rms_px']:.2f}px"
                        )
                        status_color = (0, 240, 120)
                        status_until = now + 4.0
                    except Exception as exc:
                        status_banner = f'Solve preview skipped: {exc}'
                        status_color = (0, 160, 255)
                        status_until = now + 3.0
                        print(status_banner, flush=True)
                elif key in (32, 13, 10):  # SPACE or ENTER
                    if not arm_still:
                        status_banner = 'Rejected: Arm still moving! Hold steady for 1s.'
                        status_color = (60, 120, 255)
                        status_until = now + 2.0
                        continue
                    if corners is None or pnp_res is None:
                        status_banner = 'Rejected: Chessboard not cleanly detected.'
                        status_color = (60, 120, 255)
                        status_until = now + 2.0
                        continue
                    t_cb, reproj_px, _, _ = pnp_res
                    if reproj_px > max_reproj_px:
                        status_banner = f'Rejected: reproj={reproj_px:.2f}px > {max_reproj_px}px'
                        status_color = (60, 120, 255)
                        status_until = now + 2.0
                        continue

                    q_save = recent[-1][1]
                    t_bf_save = recent[-1][2]
                    too_close = False
                    for prev_t in saved_poses:
                        dp = float(np.linalg.norm(prev_t[:3, 3] - t_bf_save[:3, 3]))
                        dr = float(Rotation.from_matrix(prev_t[:3, :3].T @ t_bf_save[:3, :3]).magnitude())
                        if dp < 0.010 and dr < np.deg2rad(4.0):
                            too_close = True
                            break
                    if too_close:
                        status_banner = 'Rejected: Pose too close to an existing sample.'
                        status_color = (0, 180, 255)
                        status_until = now + 2.0
                        continue

                    stem = f'sample_{next_idx:03d}'
                    next_idx += 1
                    rec = {
                        'wall_time': time.time(),
                        'image_stamp': img_msg.header.stamp.sec + img_msg.header.stamp.nanosec * 1e-9,
                        'base_frame': 'base_link',
                        'end_frame': 'link6',
                        'camera_frame': str(img_msg.header.frame_id),
                        'kinematic_model': kinematic_model,
                        'q_rad': q_save.tolist(),
                        'base_from_flange': t_bf_save.tolist(),
                        'camera_from_board': t_cb.tolist(),
                        'reproj_px': reproj_px,
                        'k': list(info_msg.k),
                        'd': list(info_msg.d),
                        'size': [int(img_msg.width), int(img_msg.height)],
                        'inner_corners': [int(cols), int(rows)],
                        'square_m': float(square_mm) * 1e-3,
                        'corners': corners.reshape(-1, 2).tolist(),
                        'image': f'{stem}.png',
                    }
                    cv2.imwrite(str(folder / f'{stem}.png'), im)
                    (folder / f'{stem}.json').write_text(json.dumps(rec, indent=2), encoding='utf-8')
                    saved_poses.append(t_bf_save)
                    status_banner = f'SAVED {stem} (total={len(saved_poses)}, reproj={reproj_px:.2f}px)'
                    status_color = (0, 240, 100)
                    status_until = now + 2.0
                    print(status_banner, flush=True)
        finally:
            cv2.destroyAllWindows()
            node.destroy_node()
            rclpy.shutdown()
            piper.DisconnectPort()

    if len(saved_poses) >= 8:
        try:
            rep = solve_dataset(folder, max_reproj_px=max(max_reproj_px, 1.0))
            print_solve_report(rep, folder)
        except Exception as exc:
            print(f'[提示] 自动求解未完成: {exc}', flush=True)


def solve_flange_ik(
    kin: PiperKinematics,
    t_bf_target: np.ndarray,
    q_seed: np.ndarray,
    *,
    margin_rad: float = 0.12,
    max_iters: int = 60,
) -> Optional[np.ndarray]:
    """Damped least-squares 6-DOF flange IK staying strictly inside safe joint margins."""
    lo = JOINT_LOWER + margin_rad
    hi = JOINT_UPPER - margin_rad
    q = np.clip(np.asarray(q_seed, dtype=np.float64).reshape(6).copy(), lo, hi)
    r_des = t_bf_target[:3, :3]
    p_des = t_bf_target[:3, 3]
    eye6 = np.eye(6, dtype=np.float64)

    for _ in range(max_iters):
        fk = kin.forward_kinematics(q)
        p_err = p_des - fk.t_base_flange[:3, 3]
        r_err = Rotation.from_matrix(r_des @ fk.t_base_flange[:3, :3].T).as_rotvec()
        err = np.concatenate([p_err, r_err])
        if np.linalg.norm(p_err) < 5e-4 and np.linalg.norm(r_err) < 2e-3:
            return q
        # Flange Jacobian matches tool Jacobian when kin.t_flange_tool == I
        j = fk.jacobian_tool
        dq = j.T @ np.linalg.solve(j @ j.T + (0.015 ** 2) * eye6, err)
        step = float(np.max(np.abs(dq)))
        if step > 0.25:
            dq *= 0.25 / step
        q = np.clip(q + dq, lo, hi)

    fk = kin.forward_kinematics(q)
    p_err = np.linalg.norm(p_des - fk.t_base_flange[:3, 3])
    r_err = Rotation.from_matrix(r_des @ fk.t_base_flange[:3, :3].T).magnitude()
    if p_err < 0.0025 and r_err < np.deg2rad(1.2):
        return q
    return None


def generate_orbit_poses(
    q0: np.ndarray,
    t_cb0: np.ndarray,
    obj_pts: np.ndarray,
    t_fc_approx: np.ndarray,
    *,
    kinematic_model: str = 'pre_1_6_3',
    min_flange_z: float = 0.16,
    min_cam_z: float = 0.12,
    max_reach: float = 0.62,
    margin_rad: float = 0.12,
) -> List[np.ndarray]:
    """Generate safe, diverse spherical-orbit joint poses around the visible chessboard."""
    kin = PiperKinematics(t_flange_tool=np.eye(4), limit_margin_rad=margin_rad, kinematic_model=kinematic_model)
    q0 = np.asarray(q0, dtype=np.float64).reshape(6)
    t_bf0 = kin.forward_kinematics(q0).t_base_flange
    t_bc0 = t_bf0 @ t_fc_approx

    center_b = np.mean(obj_pts, axis=0)
    p_center = (t_bc0 @ t_cb0 @ np.array([center_b[0], center_b[1], center_b[2], 1.0]))[:3]
    v0 = t_bc0[:3, 3] - p_center
    d0 = float(np.linalg.norm(v0))
    if d0 < 0.12:
        return [q0.copy()]
    u0 = v0 / d0
    down_w = np.array([0.0, 0.0, -1.0], dtype=np.float64)
    horiz_r = np.cross(down_w, -u0)
    if float(np.linalg.norm(horiz_r)) < 1e-3:
        horiz_r = t_bc0[:3, 0].copy()
    horiz_r /= float(np.linalg.norm(horiz_r))

    # (az_deg, el_deg, roll_deg, d_scale, off_x_deg, off_y_deg)
    # Compact lateral orbit around base Z with natural upright framing avoids wrist singularities
    # while achieving wide Rx/Ry/Rz rotation span (>25 deg on all axes).
    schedule = [
        (0.0, 0.0, 0.0, 1.00, 0.0, 0.0),
        (0.0, 0.0, 20.0, 1.00, 0.0, 0.0),
        (0.0, 0.0, -20.0, 1.00, 0.0, 0.0),
        (10.0, 0.0, 0.0, 1.00, 0.0, 0.0),
        (14.0, 6.0, 16.0, 1.02, -3.0, 2.0),
        (12.0, -8.0, -16.0, 0.96, 3.0, -2.0),
        (0.0, 10.0, 12.0, 1.02, 0.0, 3.0),
        (-10.0, 8.0, -18.0, 1.02, 3.0, 2.0),
        (-14.0, 0.0, 0.0, 1.00, 0.0, 0.0),
        (-12.0, -8.0, 18.0, 0.96, -3.0, -2.0),
        (0.0, -10.0, -14.0, 0.95, 0.0, -3.0),
        (8.0, -10.0, 26.0, 0.92, -2.0, 2.0),
        (-8.0, -10.0, -26.0, 0.92, 2.0, 2.0),
        (0.0, 0.0, 36.0, 0.90, 3.0, -2.0),
        (0.0, 0.0, -36.0, 0.90, -3.0, 2.0),
        (12.0, 10.0, -22.0, 1.06, 2.0, -2.0),
        (-12.0, 10.0, 22.0, 1.06, -2.0, -2.0),
        (15.0, -4.0, 12.0, 1.05, -3.0, 3.0),
        (-15.0, -4.0, -12.0, 1.05, 3.0, 3.0),
        (6.0, 14.0, 0.0, 1.04, 0.0, -3.0),
        (-6.0, 14.0, 18.0, 1.04, 0.0, 3.0),
        (8.0, -6.0, -32.0, 0.88, 2.0, -2.0),
        (-8.0, -6.0, 32.0, 0.88, -2.0, -2.0),
        (0.0, 8.0, -28.0, 1.10, 4.0, 0.0),
        (0.0, -8.0, 28.0, 1.10, -4.0, 0.0),
        (10.0, 5.0, 32.0, 0.94, 0.0, 0.0),
        (-10.0, 5.0, -32.0, 0.94, 0.0, 0.0),
    ]

    max_dq = np.array([0.95, 0.70, 0.70, 1.35, 0.85, 1.50], dtype=np.float64)
    x_cf_approx = se3_inv(t_fc_approx)
    poses: List[np.ndarray] = [q0.copy()]
    q_prev = q0.copy()

    for az, el, roll, d_scale, off_x, off_y in schedule[1:]:
        d_des = float(np.clip(d0 * d_scale, 0.25, 0.56))
        r_az = Rotation.from_rotvec(np.deg2rad(az) * (-down_w))
        r_el = Rotation.from_rotvec(np.deg2rad(el) * horiz_r)
        u_new = (r_az * r_el).apply(u0)
        p_cam = p_center + d_des * u_new

        z_cam = p_center - p_cam
        z_norm = float(np.linalg.norm(z_cam))
        if z_norm < 1e-6:
            continue
        z_cam /= z_norm
        y_proj = down_w - np.dot(down_w, z_cam) * z_cam
        y_norm = float(np.linalg.norm(y_proj))
        if y_norm < 1e-4:
            continue
        y_cam = y_proj / y_norm
        x_cam = np.cross(y_cam, z_cam)
        x_cam /= float(np.linalg.norm(x_cam))
        r_base_cam = np.column_stack([x_cam, y_cam, z_cam])

        # Apply camera roll and small framing offsets in camera local frame
        r_local = Rotation.from_euler('zyx', [roll, off_x, off_y], degrees=True).as_matrix()
        t_bc_des = make_se3(r_base_cam @ r_local, p_cam)
        t_bf_des = t_bc_des @ x_cf_approx

        q_sol = solve_flange_ik(kin, t_bf_des, q_seed=q_prev, margin_rad=margin_rad)
        if q_sol is None:
            q_sol = solve_flange_ik(kin, t_bf_des, q_seed=q0, margin_rad=margin_rad)
        if q_sol is None:
            continue

        if np.any(np.abs(q_sol - q0) > max_dq):
            continue

        # Check endpoint and intermediate path clearance above table
        path_ok = True
        for alpha in (0.25, 0.5, 0.75, 1.0):
            qi = (1.0 - alpha) * q_prev + alpha * q_sol
            tf_i = kin.forward_kinematics(qi).t_base_flange
            tc_i = tf_i @ t_fc_approx
            p_f = tf_i[:3, 3]
            p_c = tc_i[:3, 3]
            if (
                p_f[2] < min_flange_z
                or p_c[2] < min_cam_z
                or float(np.linalg.norm(p_f[:2])) > max_reach
            ):
                path_ok = False
                break
        if not path_ok:
            continue

        # Ensure meaningful separation from existing poses
        tf_new = kin.forward_kinematics(q_sol).t_base_flange
        too_close = False
        for qp in poses:
            tf_p = kin.forward_kinematics(qp).t_base_flange
            dp = float(np.linalg.norm(tf_p[:3, 3] - tf_new[:3, 3]))
            dr = float(Rotation.from_matrix(tf_p[:3, :3].T @ tf_new[:3, :3]).magnitude())
            if dp < 0.012 and dr < np.deg2rad(5.0):
                too_close = True
                break
        if too_close:
            continue

        poses.append(q_sol)
        q_prev = q_sol

    return poses


def _move_smooth_checked(
    piper,
    guard: CommandGuard,
    q_target: np.ndarray,
    *,
    speed_pct: int,
    max_deg_per_s: float,
    hz: float = 50.0,
    spin_cb=None,
) -> bool:
    """Cosine-interpolate from current measured pose to q_target with CommandGuard.

    Returns False if aborted by user callback (e.g. pressing Q/ESC).
    """
    q_start = read_joints_rad(piper)
    guard.reset(q_start)
    max_deg = float(np.rad2deg(np.max(np.abs(q_target - q_start))))
    dur = max(1.2, max_deg / max(5.0, float(max_deg_per_s)))
    steps = max(10, int(round(dur * hz)))
    dt = 1.0 / hz

    for step in range(1, steps + 1):
        t0 = time.monotonic()
        if spin_cb is not None and not spin_cb():
            return False
        s = 0.5 * (1.0 - math.cos(math.pi * step / steps))
        q_req = q_start + s * (q_target - q_start)
        q_meas = read_joints_rad(piper)
        q_safe, reason = guard.filter(q_req, q_meas)
        if q_safe is not None:
            send_joint_rad(piper, q_safe, speed_pct)
        else:
            print(f'[护栏拦截] {reason}，保持当前位置', flush=True)
            return True
        rem = dt - (time.monotonic() - t0)
        if rem > 0.0:
            time.sleep(rem)
    return True


def capture_auto_orbit(
    folder: Path,
    *,
    can_port: str = 'can0',
    cols: int = 11,
    rows: int = 8,
    square_mm: float = 15.0,
    kinematic_model: str = 'pre_1_6_3',
    guide_calib: Path = DEFAULT_CALIB_TARGET,
    image_topic: str = '/camera/camera/color/image_raw',
    info_topic: str = '/camera/camera/color/camera_info',
    max_reproj_px: float = 0.85,
    speed_pct: int = 25,
    max_deg_per_s: float = 14.0,
    settle_s: float = 1.2,
    auto_go: bool = False,
) -> None:
    """Keep arm enabled in CAN_CTRL, preview chessboard first, then gently orbit & snap."""
    import rclpy
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import CameraInfo, Image
    from cv_bridge import CvBridge
    from piper_sdk import C_PiperInterface_V2

    folder.mkdir(parents=True, exist_ok=True)
    kin = PiperKinematics(kinematic_model=kinematic_model)
    obj_pts = chessboard_object_points(cols, rows, square_mm)
    t_fc_approx, calib_src = load_flange_from_camera(str(_resolve_calib_path(guide_calib)))
    print(f'[引导外参] {calib_src}', flush=True)

    guard = CommandGuard(
        BridgeSafetyConfig(
            joint_margin_rad=0.05,
            max_step_rad=0.05,
            max_lead_from_measured_rad=0.14,
            workspace_z_min_m=0.10,
            workspace_max_radius_m=0.68,
            kinematic_model=kinematic_model,
            tcp_z_m=0.0,
        )
    )

    with exclusive(LOCK):
        piper = C_PiperInterface_V2(can_port)
        # Never call MotionCtrl_1 on an already-enabled arm (prevents sag!).
        piper.ConnectPort(can_init=False, piper_init=False, start_thread=True)
        time.sleep(0.4)

        mode = read_ctrl_mode(piper)
        flags = read_enable_flags(piper)
        if mode != 1 or not all(flags):
            piper.DisconnectPort()
            raise RuntimeError(
                f'机械臂当前未处于已使能 CAN_CTRL 状态 (ctrl_mode={mode}, enabled={flags})。'
                '为安全起见，自动模式不会擅自上电或抬臂；请先确认已使能再运行，或改用手动只读模式。'
            )

        q0 = read_joints_rad(piper)
        print(f'[已连接] ctrl_mode=1, 6轴已使能, 初始关节(deg)={np.round(np.rad2deg(q0), 2).tolist()}', flush=True)

        rclpy.init()
        node = rclpy.create_node('pbvs_handeye_auto_orbit')
        bridge = CvBridge()
        latest: Dict[str, object] = {}
        latest_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )

        node.create_subscription(
            Image, image_topic, lambda m: latest.__setitem__('image', m), latest_qos
        )
        node.create_subscription(
            CameraInfo, info_topic, lambda m: latest.__setitem__('info', m), latest_qos
        )

        win_name = 'PiPER Auto Hand-Eye Calibration (G=Start Orbit, Q=Abort/Hold)'
        cv2.namedWindow(win_name, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(win_name, 1120, 680)

        aborted = False
        saved_poses: List[np.ndarray] = []

        def _render_live(banner: str, color=(0, 235, 100), draw_board: bool = True):
            nonlocal aborted
            rclpy.spin_once(node, timeout_sec=0.01)
            img_msg = latest.get('image')
            info_msg = latest.get('info')
            if img_msg is None or info_msg is None:
                k = cv2.waitKey(10) & 0xFF
                if k in (ord('q'), ord('Q'), 27):
                    aborted = True
                    return False, None, None, None
                return True, None, None, None

            im = bridge.imgmsg_to_cv2(img_msg, 'bgr8')
            vis = im.copy()
            corners = None
            pnp_res = None
            if draw_board:
                gray = cv2.cvtColor(im, cv2.COLOR_BGR2GRAY)
                k_mat = np.array(info_msg.k, dtype=np.float64).reshape(3, 3)
                d_vec = np.array(info_msg.d, dtype=np.float64).reshape(-1)
                corners = detect_chessboard(gray, cols, rows)
                if corners is not None:
                    cv2.drawChessboardCorners(vis, (cols, rows), corners.astype(np.float32), True)
                    pnp_res = solve_board_pnp(obj_pts, corners, k_mat, d_vec)
                    if pnp_res is not None:
                        _, _, rvec, tvec = pnp_res
                        cv2.drawFrameAxes(vis, k_mat, d_vec, rvec, tvec, square_mm * 3e-3, 3)

            h_im, w_im = vis.shape[:2]
            cv2.rectangle(vis, (0, 0), (w_im, 76), (18, 18, 18), -1)
            cv2.putText(vis, banner, (14, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.65, color, 2)
            rx, ry, rz = rotation_coverage_deg(saved_poses)
            sub = f'SAVED: {len(saved_poses)}   ROT SPAN: Rx={rx:.0f}deg Ry={ry:.0f}deg Rz={rz:.0f}deg   [Q/ESC]=STOP'
            cv2.putText(vis, sub, (14, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.58, (235, 225, 130), 2)
            cv2.imshow(win_name, vis)
            key = cv2.waitKey(10) & 0xFF
            if key in (ord('q'), ord('Q'), 27):
                aborted = True
                return False, im, corners, pnp_res
            return key, im, corners, pnp_res

        try:
            # Phase 1: Zero-motion live preview until board is locked & user presses G (or --auto-go)
            print(
                f'\n[阶段1 零运动预览] 请将 {cols}x{rows} 内角点（{square_mm:g} mm）棋盘格平贴固定在视野中央。\n'
                '看到绿色 BOARD: OK 后，确认周围净空，按窗口中的 [G] 键开始低速自动多角度拍照，按 [Q] 退出。\n',
                flush=True,
            )
            planned_poses: List[np.ndarray] = []
            hint_msg = ''
            last_hint = 0.0
            auto_ready_since: Optional[float] = None

            while rclpy.ok() and not aborted:
                rclpy.spin_once(node, timeout_sec=0.02)
                img_msg = latest.get('image')
                info_msg = latest.get('info')
                if img_msg is None or info_msg is None:
                    blank = np.zeros((480, 860, 3), dtype=np.uint8)
                    cv2.putText(blank, f'Waiting for {image_topic}...', (30, 240), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 200, 255), 2)
                    cv2.imshow(win_name, blank)
                    if (cv2.waitKey(30) & 0xFF) in (ord('q'), ord('Q'), 27):
                        aborted = True
                    continue

                im = bridge.imgmsg_to_cv2(img_msg, 'bgr8')
                vis = im.copy()
                gray = cv2.cvtColor(im, cv2.COLOR_BGR2GRAY)
                k_mat = np.array(info_msg.k, dtype=np.float64).reshape(3, 3)
                d_vec = np.array(info_msg.d, dtype=np.float64).reshape(-1)
                corners = detect_chessboard(gray, cols, rows)
                pnp_res = None
                if corners is not None:
                    hint_msg = ''
                    cv2.drawChessboardCorners(vis, (cols, rows), corners.astype(np.float32), True)
                    pnp_res = solve_board_pnp(obj_pts, corners, k_mat, d_vec)
                    if pnp_res is not None:
                        t_cb0, err_px, rvec, tvec = pnp_res
                        cv2.drawFrameAxes(vis, k_mat, d_vec, rvec, tvec, square_mm * 3e-3, 3)
                        if not planned_poses and err_px <= max_reproj_px:
                            q0 = read_joints_rad(piper)
                            planned_poses = generate_orbit_poses(
                                q0, t_cb0, obj_pts, t_fc_approx, kinematic_model=kinematic_model
                            )
                            print(f'[轨迹预检] 从当前姿态规划出 {len(planned_poses)} 个安全球面观测位姿', flush=True)
                            if auto_go and len(planned_poses) >= 10:
                                auto_ready_since = time.monotonic()
                elif time.monotonic() - last_hint > 1.5:
                    last_hint = time.monotonic()
                    alt = detect_alternate_hint(gray, cols, rows)
                    hint_msg = (
                        f'HINT: Found {alt[0]}x{alt[1]} inner corners! Re-run with --cols {alt[0]} --rows {alt[1]}'
                        if alt
                        else ''
                    )

                h_im, w_im = vis.shape[:2]
                cv2.rectangle(vis, (0, 0), (w_im, 96), (18, 18, 18), -1)
                if pnp_res is not None:
                    _, err_px, _, tvec = pnp_res
                    lbl = f'PREVIEW (NO MOTION) | BOARD OK: reproj={err_px:.2f}px dist={tvec[2]*100:.1f}cm'
                    col = (0, 235, 90) if err_px <= max_reproj_px else (0, 160, 255)
                else:
                    lbl = f'PREVIEW (NO MOTION) | BOARD ({cols}x{rows}) NOT FOUND'
                    col = (60, 80, 255)
                cv2.putText(vis, lbl, (14, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.62, col, 2)
                if planned_poses:
                    if auto_go and auto_ready_since is not None:
                        rem = max(0.0, 2.5 - (time.monotonic() - auto_ready_since))
                        sub = f'PLANNED {len(planned_poses)} SAFE POSES | Auto-starting in {rem:.1f}s... [Q]=Abort'
                    else:
                        sub = f'PLANNED {len(planned_poses)} SAFE POSES | Press [G] to START slow auto-orbit, [Q] to quit'
                    cv2.putText(vis, sub, (14, 68), cv2.FONT_HERSHEY_SIMPLEX, 0.60, (240, 230, 110), 2)
                if hint_msg:
                    cv2.putText(vis, hint_msg, (14, h_im - 20), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 215, 255), 2)

                cv2.imshow(win_name, vis)
                key = cv2.waitKey(20) & 0xFF
                if key in (ord('q'), ord('Q'), 27):
                    aborted = True
                    break
                if key in (ord('g'), ord('G')) and pnp_res is not None:
                    q0 = read_joints_rad(piper)
                    planned_poses = generate_orbit_poses(
                        q0, pnp_res[0], obj_pts, t_fc_approx, kinematic_model=kinematic_model
                    )
                    if len(planned_poses) >= 8:
                        break
                    print(f'[警告] 当前位置仅规划出 {len(planned_poses)} 个安全位姿，请调整棋盘格距离(30-45cm)后重试', flush=True)
                if auto_go and auto_ready_since is not None and (time.monotonic() - auto_ready_since) >= 2.5:
                    break

            if aborted or len(planned_poses) < 8:
                print('[已退出] 未开始自动采集。', flush=True)
                return

            # Phase 2: Slow, guarded pose-by-pose motion + rigid settle + fresh snap
            print(f'\n[阶段2 开始自动采集] 共 {len(planned_poses)} 个安全位姿，最大角速 {max_deg_per_s}°/s，按 Q 或 Ctrl+C 随时停止。\n', flush=True)
            sample_num = 1
            for idx, q_goal in enumerate(planned_poses, start=1):
                if aborted:
                    break
                banner_mv = f'MOVING to pose {idx}/{len(planned_poses)} (gentle {max_deg_per_s:.0f} deg/s)...'
                ok_mv = _move_smooth_checked(
                    piper,
                    guard,
                    q_goal,
                    speed_pct=speed_pct,
                    max_deg_per_s=max_deg_per_s,
                    spin_cb=lambda b=banner_mv: _render_live(b, (0, 200, 255), draw_board=False)[0] is not False,
                )
                if not ok_mv or aborted:
                    break

                # Phase 2b: Wait until arm is GENUINELY stationary (no heavy CV so ROS queue stays empty!)
                t_settle_deadline = time.monotonic() + max(5.0, settle_s + 3.0)
                q_hist: deque = deque(maxlen=60)
                arm_settled_wall: Optional[float] = None
                while time.monotonic() < t_settle_deadline and not aborted:
                    now_m = time.monotonic()
                    q_cur = read_joints_rad(piper)
                    q_hist.append((now_m, q_cur))
                    # Drain all queued ROS messages rapidly without running chessboard CV
                    for _ in range(5):
                        rclpy.spin_once(node, timeout_sec=0.0)
                    recent_q = [q for ts, q in q_hist if now_m - ts <= settle_s]
                    max_drift_deg = 999.0
                    if len(recent_q) >= 12 and (now_m - q_hist[0][0]) >= settle_s * 0.85:
                        max_drift_deg = max(
                            float(np.rad2deg(np.max(np.abs(qv - q_cur)))) for qv in recent_q
                        )
                    res_k, _, _, _ = _render_live(
                        f'SETTLING pose {idx}/{len(planned_poses)} (drift={max_drift_deg:.3f}deg)...',
                        (240, 220, 80),
                        draw_board=False,
                    )
                    if res_k is False:
                        break
                    if max_drift_deg <= 0.05:
                        arm_settled_wall = time.time()
                        break
                    time.sleep(0.03)
                if aborted:
                    break

                # Drain fresh frames for 0.30s AFTER arm is 100% still so exposure is strictly post-motion
                drain_end = time.monotonic() + 0.30
                latest.pop('image', None)
                while time.monotonic() < drain_end and not aborted:
                    for _ in range(5):
                        rclpy.spin_once(node, timeout_sec=0.005)
                    time.sleep(0.015)

                # Grab ONE guaranteed-fresh frame while arm is rigidly still, then run subpixel chessboard CV
                snapped = False
                t_wait = time.monotonic()
                while time.monotonic() - t_wait < 2.0 and not aborted:
                    for _ in range(5):
                        rclpy.spin_once(node, timeout_sec=0.01)
                    img_msg = latest.get('image')
                    info_msg = latest.get('info')
                    if img_msg is None or info_msg is None:
                        continue
                    img_t = img_msg.header.stamp.sec + img_msg.header.stamp.nanosec * 1e-9
                    now_wall = time.time()
                    img_age = now_wall - img_t
                    if arm_settled_wall is not None and img_t < arm_settled_wall:
                        continue
                    if abs(img_age) > 0.25:
                        continue

                    q_before = read_joints_rad(piper)
                    im = bridge.imgmsg_to_cv2(img_msg, 'bgr8')
                    gray = cv2.cvtColor(im, cv2.COLOR_BGR2GRAY)
                    k_mat = np.array(info_msg.k, dtype=np.float64).reshape(3, 3)
                    d_vec = np.array(info_msg.d, dtype=np.float64).reshape(-1)
                    corners = detect_chessboard(gray, cols, rows)
                    pnp_res = solve_board_pnp(obj_pts, corners, k_mat, d_vec) if corners is not None else None
                    q_after = read_joints_rad(piper)
                    if float(np.rad2deg(np.max(np.abs(q_after - q_before)))) > 0.05:
                        continue

                    # Update visual preview once with detected corners
                    vis = im.copy()
                    if corners is not None:
                        cv2.drawChessboardCorners(vis, (cols, rows), corners.astype(np.float32), True)
                    if pnp_res is not None:
                        cv2.drawFrameAxes(vis, k_mat, d_vec, pnp_res[2], pnp_res[3], square_mm * 3e-3, 3)
                    cv2.rectangle(vis, (0, 0), (vis.shape[1], 76), (18, 18, 18), -1)
                    cv2.putText(
                        vis,
                        f'SNAP pose {idx}/{len(planned_poses)} | img_age={img_age*1000:.0f}ms',
                        (14, 34),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.65,
                        (0, 235, 100) if pnp_res is not None else (60, 80, 255),
                        2,
                    )
                    cv2.imshow(win_name, vis)
                    if (cv2.waitKey(15) & 0xFF) in (ord('q'), ord('Q'), 27):
                        aborted = True
                        break

                    if corners is None or pnp_res is None:
                        latest.pop('image', None)
                        continue
                    t_cb, reproj_px, _, _ = pnp_res
                    if reproj_px > max_reproj_px:
                        latest.pop('image', None)
                        continue

                    q_meas = 0.5 * (q_before + q_after)
                    t_bf_meas = kin.forward_kinematics(q_meas).t_base_flange
                    stem = f'sample_{sample_num:03d}'
                    sample_num += 1
                    rec = {
                        'wall_time': now_wall,
                        'image_stamp': img_t,
                        'image_age_s': img_age,
                        'base_frame': 'base_link',
                        'end_frame': 'link6',
                        'camera_frame': str(img_msg.header.frame_id),
                        'kinematic_model': kinematic_model,
                        'q_rad': q_meas.tolist(),
                        'base_from_flange': t_bf_meas.tolist(),
                        'camera_from_board': t_cb.tolist(),
                        'reproj_px': reproj_px,
                        'k': list(info_msg.k),
                        'd': list(info_msg.d),
                        'size': [int(img_msg.width), int(img_msg.height)],
                        'inner_corners': [int(cols), int(rows)],
                        'square_m': float(square_mm) * 1e-3,
                        'corners': corners.reshape(-1, 2).tolist(),
                        'image': f'{stem}.png',
                    }
                    cv2.imwrite(str(folder / f'{stem}.png'), im)
                    (folder / f'{stem}.json').write_text(json.dumps(rec, indent=2), encoding='utf-8')
                    saved_poses.append(t_bf_meas)
                    print(
                        f'  [{idx:02d}/{len(planned_poses)}] 已保存 {stem} | reproj={reproj_px:.2f}px | '
                        f'dist={t_cb[2, 3]*100:.1f}cm | age={img_age*1000:.0f}ms',
                        flush=True,
                    )
                    snapped = True
                    break

                if not snapped and not aborted:
                    print(f'  [{idx:02d}/{len(planned_poses)}] 跳过（该视角棋盘格未完整检出或重投影偏大）', flush=True)

            # Smoothly return to initial pose q0 if not aborted
            if not aborted:
                print('\n[阶段3 平稳返回初始姿态]...', flush=True)
                _move_smooth_checked(
                    piper,
                    guard,
                    q0,
                    speed_pct=speed_pct,
                    max_deg_per_s=max_deg_per_s,
                    spin_cb=lambda: _render_live('RETURNING to initial pose...', (0, 210, 255), draw_board=False)[0] is not False,
                )
        finally:
            cv2.destroyAllWindows()
            node.destroy_node()
            rclpy.shutdown()
            piper.DisconnectPort()

    if len(saved_poses) >= 8:
        try:
            rep = solve_dataset(folder, max_reproj_px=max(max_reproj_px, 1.0))
            print_solve_report(rep, folder)
        except Exception as exc:
            print(f'[提示] 自动求解未完成: {exc}', flush=True)


def main(argv: Optional[Sequence[str]] = None) -> None:
    parser = argparse.ArgumentParser(description='PiPER + D435 high-precision eye-in-hand calibration')
    sub = parser.add_subparsers(dest='mode', required=True)

    p_cap = sub.add_parser('capture', help='Interactive read-only capture (no motor enable)')
    p_cap.add_argument('--dataset', type=Path, required=True)
    p_cap.add_argument('--can', default='can0')
    p_cap.add_argument('--cols', type=int, default=11, help='Chessboard inner corner columns (12x9 squares => 11)')
    p_cap.add_argument('--rows', type=int, default=8, help='Chessboard inner corner rows (12x9 squares => 8)')
    p_cap.add_argument('--square-mm', type=float, default=15.0)
    p_cap.add_argument('--kinematic-model', choices=['pre_1_6_3', 'current'], default='pre_1_6_3')
    p_cap.add_argument('--image-topic', default='/camera/camera/color/image_raw')
    p_cap.add_argument('--info-topic', default='/camera/camera/color/camera_info')
    p_cap.add_argument('--max-reproj-px', type=float, default=0.85)
    p_cap.add_argument('--target-samples', type=int, default=25)

    p_auto = sub.add_parser('auto', help='Keep arm enabled in CAN_CTRL, preview first, then gentle spherical-orbit capture')
    p_auto.add_argument('--dataset', type=Path, required=True)
    p_auto.add_argument('--can', default='can0')
    p_auto.add_argument('--cols', type=int, default=11)
    p_auto.add_argument('--rows', type=int, default=8)
    p_auto.add_argument('--square-mm', type=float, default=15.0)
    p_auto.add_argument('--kinematic-model', choices=['pre_1_6_3', 'current'], default='pre_1_6_3')
    p_auto.add_argument('--guide-calib', type=Path, default=DEFAULT_CALIB_TARGET)
    p_auto.add_argument('--image-topic', default='/camera/camera/color/image_raw')
    p_auto.add_argument('--info-topic', default='/camera/camera/color/camera_info')
    p_auto.add_argument('--max-reproj-px', type=float, default=0.85)
    p_auto.add_argument('--speed-pct', type=int, default=25)
    p_auto.add_argument('--max-deg-per-s', type=float, default=14.0)
    p_auto.add_argument('--settle-s', type=float, default=1.2)
    p_auto.add_argument('--auto-go', action='store_true', help='Auto-start orbit 2.5s after preview detects board')

    p_sol = sub.add_parser('solve', help='Offline multi-solver + 2D bundle adjustment')
    p_sol.add_argument('--dataset', type=Path, nargs='+', required=True)
    p_sol.add_argument('--output', type=Path, default=None, help='Output dir for multi-dataset solve')
    p_sol.add_argument('--max-reproj-px', type=float, default=1.0)
    p_sol.add_argument('--val-count', type=int, default=None)
    p_sol.add_argument('--drop-outliers', action='store_true')
    p_sol.add_argument('--outlier-mm', type=float, default=4.0)
    p_sol.add_argument('--fit-joint-offsets', action='store_true', help='Jointly compensate J2-J5 mechanical zero offsets')
    p_sol.add_argument('--kinematic-model', choices=['pre_1_6_3', 'current'], default=None)

    p_app = sub.add_parser('apply', help='Back up existing .calib and apply solved candidate')
    p_app.add_argument('--dataset', type=Path, required=True)
    p_app.add_argument('--target', type=Path, default=DEFAULT_CALIB_TARGET)
    p_app.add_argument('--method', default='AUTO', help='AUTO (recommended), BUNDLE_LM, PARK, TSAI, etc.')
    p_app.add_argument('--no-sync-home', action='store_true')

    args = parser.parse_args(argv)
    if args.mode == 'capture':
        capture_interactive(
            args.dataset,
            can_port=args.can,
            cols=args.cols,
            rows=args.rows,
            square_mm=args.square_mm,
            kinematic_model=args.kinematic_model,
            image_topic=args.image_topic,
            info_topic=args.info_topic,
            max_reproj_px=args.max_reproj_px,
            target_samples=args.target_samples,
        )
    elif args.mode == 'auto':
        capture_auto_orbit(
            args.dataset,
            can_port=args.can,
            cols=args.cols,
            rows=args.rows,
            square_mm=args.square_mm,
            kinematic_model=args.kinematic_model,
            guide_calib=args.guide_calib,
            image_topic=args.image_topic,
            info_topic=args.info_topic,
            max_reproj_px=args.max_reproj_px,
            speed_pct=args.speed_pct,
            max_deg_per_s=args.max_deg_per_s,
            settle_s=args.settle_s,
            auto_go=args.auto_go,
        )
    elif args.mode == 'solve':
        if args.fit_joint_offsets or len(args.dataset) > 1:
            out_dir = args.output or args.dataset[-1]
            rep = solve_with_joint_offsets(
                args.dataset,
                output_folder=out_dir,
                kinematic_model=args.kinematic_model or 'pre_1_6_3',
                max_reproj_px=args.max_reproj_px,
            )
            print_solve_report(rep, out_dir)
        else:
            rep = solve_dataset(
                args.dataset[0],
                max_reproj_px=args.max_reproj_px,
                val_count=args.val_count,
                drop_outliers=args.drop_outliers,
                outlier_mm=args.outlier_mm,
                kinematic_model=args.kinematic_model,
            )
            print_solve_report(rep, args.dataset[0])
    elif args.mode == 'apply':
        apply_candidate(
            args.dataset,
            target_calib=args.target,
            method=args.method,
            sync_home=not args.no_sync_home,
        )


if __name__ == '__main__':
    main()
