"""Motion estimation and bounded differential IK for simulated and observed poses."""
from collections import deque

import numpy as np
from scipy.optimize import lsq_linear

from .tracking import fit_motion, limit_norm, periodic_motion


def local_motion(history):
    sec = history[-1][0]
    window = [(t, p) for t, p in history if sec - t <= .17]
    pos, vel, acc = fit_motion(window)
    # At a sharp turn, the longer fit still points along the previous leg.
    if len(window) >= 4:
        elapsed = sec - window[-3][0]
        if .045 < elapsed < .10:
            recent_vel = limit_norm((window[-1][1] - window[-3][1]) / elapsed, .135)
            if np.linalg.norm(recent_vel - vel) > .035:
                pos, vel = window[-1][1], recent_vel
    return pos, vel, acc


class ReversalPredictor:
    """Estimate straight runs and remember recent visually observed turnarounds."""

    def __init__(self):
        self.samples = deque(maxlen=200)
        self.moving_since = None

    def update(self, history):
        sec, point = history[-1]
        if len(history) < 2 or (self.samples and sec - self.samples[-1][0] > .15):
            self.samples.clear()
            self.moving_since = None
        self.samples.append((sec, point))
        local = local_motion(history)
        recent = [(t, p) for t, p in history if sec - t <= .36]
        if len(recent) < 7:
            return local
        xyz = np.array([p for _, p in recent])
        if np.linalg.norm(np.ptp(xyz, axis=0)) < .003:
            self.moving_since = sec
            return xyz.mean(axis=0), np.zeros(3), np.zeros(3)

        # Start feedforward on the first clear displacement from rest.
        if self.moving_since is not None and .02 < sec - self.moving_since <= .12:
            delta = point - xyz[-2]
            if .0025 < np.linalg.norm(delta) < .007:
                return point, limit_norm(delta / (sec - recent[-2][0]), .115), np.zeros(3)
        times = np.array([t - sec for t, _ in recent])
        dt = times - times.mean()
        vel = dt @ xyz / (dt @ dt)
        pos = xyz.mean(axis=0) - times.mean() * vel
        speed = np.linalg.norm(vel)
        residual = np.linalg.norm(xyz - pos - times[:, None] * vel, axis=1)
        # A sinusoid also has locally straight portions. Prefer a consistent
        # periodic fit once observations cover enough of the curve.
        moving = [(t, p) for t, p in history if self.moving_since is None or t >= self.moving_since]
        periodic = periodic_motion(moving)
        if periodic is not None and np.linalg.norm(periodic[1] - local[1]) < .05:
            if np.linalg.norm(periodic[0] - point) < .004:
                return periodic
        # React to a measured reversal before the long fit has shifted.
        if speed > .055 and np.dot(point-xyz[-2], vel/speed) < -.0015:
            return point, -vel, np.zeros(3)
        if (.04 < speed < .135 and residual.max() < .003
                and np.linalg.norm(local[1] - vel) < .018):
            direction = vel / speed
            past = np.array([p for t, p in self.samples if .55 < sec-t < 6.])
            if len(past) > 10:
                displacement = past - pos
                along = displacement @ direction
                lateral = np.linalg.norm(displacement - along[:, None]*direction, axis=1)
                near = along[lateral < .009]
                if len(near) > 8 and near.max() - near.min() > .10:
                    remaining = near.max() / speed
                    if -.02 < remaining < .15:
                        vel = vel * np.clip((remaining-.123)/.027, -1., 1.)
            return pos, vel, np.zeros(3)

        if np.linalg.norm(local[1] - vel) < .045:
            return fit_motion(recent)
        return local


def reversal_deadline(previous, stamp, target_velocity, jac, rates):
    if target_velocity @ (jac[:3] @ rates) < -.003:
        return stamp + .28
    return previous


def bounded_velocity(jac, twist, previous, dt, cap, reversing, weight=None):
    """Allocate motion across unsaturated joints within per-axis rate limits."""
    if weight is None:
        weight = .025 if reversing else .105
    weights = np.array([1., 1., 1., weight, weight, weight])
    matrix = np.vstack((weights[:, None] * jac, .003 * np.eye(6)))
    rhs = np.r_[weights * twist, np.zeros(6)]
    previous = np.clip(previous, -cap, cap)
    lower = np.maximum(-cap, previous - 4 * dt)
    upper = np.minimum(cap, previous + 4 * dt)
    result = lsq_linear(matrix, rhs, bounds=(lower, upper), method='bvls')
    if not result.success or not np.isfinite(result.x).all():
        raise ValueError('bounded inverse failed')
    return result.x
