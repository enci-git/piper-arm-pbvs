"""Exact 6-DOF kinematics and Jacobian velocity solver for AgileX PiPER.

Parameters are extracted directly from piper_description/urdf/piper_description.urdf
and piper_description_old.urdf (before S-V1.6-3).
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Tuple

import numpy as np
from scipy.spatial.transform import Rotation


JOINT_NAMES = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']

# (xyz, rpy, lower, upper, max_vel) from piper_description.urdf
PIPER_JOINTS = [
    ((0.0, 0.0, 0.123), (0.0, 0.0, 0.0), -2.618, 2.618, 5.0),
    ((0.0, 0.0, 0.0), (1.5708, -0.1359, -3.1416), 0.0, 3.14, 5.0),
    ((0.28503, 0.0, 0.0), (0.0, 0.0, -1.7939), -2.967, 0.0, 5.0),
    ((-0.021984, -0.25075, 0.0), (1.5708, 0.0, 0.0), -1.745, 1.745, 5.0),
    ((0.0, 0.0, 0.0), (-1.5708, 0.0, 0.0), -1.22, 1.22, 5.0),
    ((8.8259e-5, -0.091, 0.0), (1.5708, 0.0, 0.0), -2.0944, 2.0944, 3.0),
]

JOINT_LOWER = np.array([j[2] for j in PIPER_JOINTS], dtype=np.float64)
JOINT_UPPER = np.array([j[3] for j in PIPER_JOINTS], dtype=np.float64)
JOINT_MAX_VEL = np.array([j[4] for j in PIPER_JOINTS], dtype=np.float64)


def _make_tf(xyz: Tuple[float, float, float], rpy: Tuple[float, float, float]) -> np.ndarray:
    t = np.eye(4, dtype=np.float64)
    t[:3, :3] = Rotation.from_euler('xyz', rpy).as_matrix()
    t[:3, 3] = xyz
    return t


def _rot_z(theta: float) -> np.ndarray:
    c, s = np.cos(theta), np.sin(theta)
    t = np.eye(4, dtype=np.float64)
    t[0, 0], t[0, 1] = c, -s
    t[1, 0], t[1, 1] = s, c
    return t


_FIXED_ORIGINS = [_make_tf(j[0], j[1]) for j in PIPER_JOINTS]


@dataclass
class KinematicsResult:
    t_base_flange: np.ndarray  # 4x4 homogeneous transform
    t_base_tool: np.ndarray    # 4x4 homogeneous transform
    jacobian_tool: np.ndarray  # 6x6 geometric Jacobian of tool origin in base_link


class PiperKinematics:
    """Analytical FK and geometric Jacobian for the 6-DOF PiPER arm."""

    def __init__(
        self,
        t_flange_tool: np.ndarray | None = None,
        limit_margin_rad: float = 0.05,
        max_joint_vel_scale: float = 0.4,
        kinematic_model: str = "current",
    ) -> None:
        self.t_flange_tool = np.eye(4, dtype=np.float64) if t_flange_tool is None else np.array(t_flange_tool, dtype=np.float64)
        if kinematic_model not in ('current', 'pre_1_6_3'):
            raise ValueError('unknown PiPER kinematic model')
        self.origins = list(_FIXED_ORIGINS)
        if kinematic_model == 'pre_1_6_3':
            # Fixed joint origins from piper_description_old.urdf. Never offset feedback.
            self.origins[1] = _make_tf(PIPER_JOINTS[1][0], (1.5708, -.10095, -3.1416))
            self.origins[2] = _make_tf(PIPER_JOINTS[2][0], (0., 0., -1.759))
        self.limit_margin = float(limit_margin_rad)
        self.safe_lower = JOINT_LOWER + self.limit_margin
        self.safe_upper = JOINT_UPPER - self.limit_margin
        self.max_joint_vel = JOINT_MAX_VEL * float(max_joint_vel_scale)

    def planning_issues(self, q):
        """Classify measured joints without projecting feedback onto a limit."""
        q = np.asarray(q, dtype=float)
        if q.shape != (6,) or not np.isfinite(q).all():
            raise ValueError('invalid measured joints')
        issues = []
        for i, angle in enumerate(q):
            if self.safe_lower[i] <= angle <= self.safe_upper[i]:
                continue
            model = not JOINT_LOWER[i] <= angle <= JOINT_UPPER[i]
            lo, hi = (JOINT_LOWER, JOINT_UPPER) if model else (self.safe_lower, self.safe_upper)
            issues.append(dict(joint=JOINT_NAMES[i], kind='model' if model else 'margin',
                               angle_rad=float(angle), lower_rad=float(lo[i]), upper_rad=float(hi[i])))
        return issues

    def forward_kinematics(self, q: np.ndarray) -> KinematicsResult:
        q = np.asarray(q, dtype=np.float64).reshape(6)
        t = np.eye(4, dtype=np.float64)
        origins = np.zeros((6, 3), dtype=np.float64)
        axes = np.zeros((6, 3), dtype=np.float64)

        for i in range(6):
            t = t @ self.origins[i] @ _rot_z(q[i])
            origins[i] = t[:3, 3]
            axes[i] = t[:3, 2]  # all 6 revolute joints rotate around local +Z

        t_base_flange = t.copy()
        t_base_tool = t_base_flange @ self.t_flange_tool
        p_tool = t_base_tool[:3, 3]

        j_mat = np.zeros((6, 6), dtype=np.float64)
        for i in range(6):
            j_mat[:3, i] = np.cross(axes[i], p_tool - origins[i])
            j_mat[3:, i] = axes[i]

        return KinematicsResult(
            t_base_flange=t_base_flange,
            t_base_tool=t_base_tool,
            jacobian_tool=j_mat,
        )

    def solve_joint_velocity(
        self,
        q: np.ndarray,
        twist_base: np.ndarray,
        damping_base: float = 0.008,
        singularity_thresh: float = 0.02,
        limit_repulsion_gain: float = 0.5,
    ) -> Tuple[np.ndarray, float]:
        """Map 6D Cartesian twist [vx, vy, vz, wx, wy, wz] in base_link to safe joint velocity dq.

        Uses adaptive Damped Least Squares (DLS) with null-space/soft-limit protection.
        Returns (dq, min_singular_value).
        """
        q = np.asarray(q, dtype=np.float64).reshape(6)
        twist_base = np.asarray(twist_base, dtype=np.float64).reshape(6)
        kin = self.forward_kinematics(q)
        j_mat = kin.jacobian_tool

        # Adaptive damping near kinematic singularities
        u, s, vt = np.linalg.svd(j_mat, full_matrices=False)
        sigma_min = float(s[-1])
        if sigma_min < singularity_thresh:
            lam = damping_base + (1.0 - (sigma_min / singularity_thresh) ** 2) * 0.05
        else:
            lam = damping_base

        # DLS pseudo-inverse: J^T (J J^T + lam^2 I)^-1
        s_inv = s / (s * s + lam * lam)
        dq = (vt.T * s_inv) @ (u.T @ twist_base)

        # Soft joint-limit avoidance in boundary band (0.15 rad inside safe limit)
        band = 0.15
        for i in range(6):
            dist_lo = q[i] - self.safe_lower[i]
            dist_hi = self.safe_upper[i] - q[i]
            if dist_lo < band and dq[i] < 0.0:
                scale = max(0.0, dist_lo / band)
                dq[i] = dq[i] * scale + limit_repulsion_gain * max(0.0, -dist_lo)
            elif dist_hi < band and dq[i] > 0.0:
                scale = max(0.0, dist_hi / band)
                dq[i] = dq[i] * scale - limit_repulsion_gain * max(0.0, -dist_hi)

        # Velocity saturation preserving direction
        ratios = np.abs(dq) / np.maximum(self.max_joint_vel, 1e-6)
        max_ratio = float(np.max(ratios))
        if max_ratio > 1.0:
            dq = dq / max_ratio

        return dq, sigma_min

    def clamp_joints(self, q: np.ndarray) -> np.ndarray:
        return np.clip(np.asarray(q, dtype=np.float64).reshape(6), self.safe_lower, self.safe_upper)


def initialization_issues(kin, q):
    """Only the zero-facing margins of J2 and J3 can be left inward.
    Physical and site bounds are always checked separately by guard.inside.
    """
    return [i for i in kin.planning_issues(q) if not (
        i['kind'] == 'margin' and (
            (i['joint'] == 'joint2' and 0 <= i['angle_rad'] < i['lower_rad'])
            or (i['joint'] == 'joint3' and i['upper_rad'] < i['angle_rad'] <= 0)))]


def describe_start(kin, q, limits=None, *, initialize=False):
    """Human-readable reasons only. Never correct or clamp measurements."""
    issues = initialization_issues(kin, q) if initialize else kin.planning_issues(q)
    details = []
    for i, angle in enumerate(q):
        issue = next((x for x in issues if x['joint'] == JOINT_NAMES[i]), None)
        if limits is not None and not limits.lower[i] <= angle <= limits.upper[i]:
            kind = '超出现场关节限位'
            lo, hi = limits.lower[i], limits.upper[i]
        elif issue:
            kind = '超出模型限位' if issue['kind'] == 'model' else '落入规划余量'
            lo, hi = issue['lower_rad'], issue['upper_rad']
        else:
            continue
        direction = '低于下限' if angle < lo else '高于上限'
        delta = max(lo-angle, angle-hi)
        hint = '核对零位和固件，不能据此重设零点' if kind.startswith('超出') else '需进入规划范围'
        details.append(f'J{i+1} {np.degrees(angle):.3f}° {kind}，'
                       f'[{np.degrees(lo):.3f}°, {np.degrees(hi):.3f}°]，'
                       f'{direction} {np.degrees(delta):.3f}°，{hint}')
    return details


def require_start(guard, q, *, initialize=False):
    reasons = describe_start(guard.kin, q, guard.limits, initialize=initialize)
    if reasons:
        raise ValueError('initial_pose_blocked: ' + ' / '.join(reasons))
    guard.inside(np.asarray(q))
