"""Loader for eye-in-hand calibration results compatible with handeye_calibrate.py."""
from __future__ import annotations

import json
from pathlib import Path
from typing import Tuple

import numpy as np
import yaml
from scipy.spatial.transform import Rotation


def make_transform(xyz_m, rpy_rad) -> np.ndarray:
    t = np.eye(4, dtype=np.float64)
    t[:3, :3] = Rotation.from_euler('xyz', rpy_rad).as_matrix()
    t[:3, 3] = xyz_m
    return t


def load_flange_from_camera(
    candidates_json_path: str = '',
    method: str = 'AUTO',
    fallback_xyz_m=(0.0, 0.0, 0.05),
    fallback_rpy_rad=(0.0, 0.0, 0.0),
) -> Tuple[np.ndarray, str]:
    """Load T_flange_camera from handeye_calibrate.py's calibration_candidates.json or fallback params.

    Returns (4x4 matrix, source_description).
    """
    if candidates_json_path:
        p = Path(candidates_json_path).expanduser()
        if p.is_file():
            if p.suffix.lower() == '.json':
                data = json.loads(p.read_text(encoding='utf-8'))
                solutions = data.get('solutions', [])
                if solutions:
                    chosen = None
                    if method.upper() != 'AUTO':
                        for s in solutions:
                            if str(s.get('method', '')).upper() == method.upper():
                                chosen = s
                                break
                    if chosen is None:
                        chosen = min(solutions, key=lambda s: float(s.get('validation_rms_mm', 1e9)))
                    mat = np.array(chosen['flange_from_camera'], dtype=np.float64)
                    if mat.shape == (4, 4):
                        desc = (
                            f"{p.name} ({chosen.get('method')}, "
                            f"val_rms={chosen.get('validation_rms_mm', -1):.2f}mm)"
                        )
                        return mat, desc
            elif p.suffix.lower() in ('.yaml', '.yml', '.calib'):
                data = yaml.safe_load(p.read_text(encoding='utf-8')) or {}
                # Support easy_handeye2 .calib format (link6 -> camera_link)
                if 'transform' in data and 'translation' in data['transform'] and 'rotation' in data['transform']:
                    tr = data['transform']['translation']
                    ro = data['transform']['rotation']
                    mat = np.eye(4, dtype=np.float64)
                    mat[:3, 3] = [float(tr['x']), float(tr['y']), float(tr['z'])]
                    mat[:3, :3] = Rotation.from_quat([
                        float(ro['x']), float(ro['y']), float(ro['z']), float(ro['w'])
                    ]).as_matrix()
                    tracking_base = str(data.get('parameters', {}).get('tracking_base_frame', ''))
                    if tracking_base == 'camera_link':
                        # Right-multiply D435 camera_link -> camera_color_optical_frame static extrinsic
                        t_cam_opt = np.eye(4, dtype=np.float64)
                        t_cam_opt[:3, 3] = [0.0, 0.015, 0.001]
                        t_cam_opt[:3, :3] = Rotation.from_quat([0.504, -0.496, 0.502, -0.498]).as_matrix()
                        mat = mat @ t_cam_opt
                        return mat, f"{p.name} (easy_handeye2 + optical_frame)"
                    return mat, f"{p.name} (easy_handeye2)"
                if 'flange_from_camera' in data:
                    mat = np.array(data['flange_from_camera'], dtype=np.float64)
                    if mat.shape == (4, 4):
                        return mat, f"{p.name} (matrix)"
                if 'xyz_m' in data and 'rpy_rad' in data:
                    return make_transform(data['xyz_m'], data['rpy_rad']), f"{p.name} (xyz+rpy)"

    return make_transform(fallback_xyz_m, fallback_rpy_rad), 'parameter_fallback'
