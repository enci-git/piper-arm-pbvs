"""Numerical core shared by Gazebo and the physical planner. No hardware I/O."""
import numpy as np
from scipy.spatial.transform import Rotation


def limit_norm(vector, limit):
    return vector * min(1., limit / max(1e-9, np.linalg.norm(vector)))


def periodic_motion(history):
    """Use a periodic model only when the observations support it."""
    if len(history) < 12 or history[-1][0] - history[0][0] < .8:
        return None
    times = np.array([t - history[-1][0] for t, _ in history])
    positions = np.array([p for _, p in history])
    if np.linalg.norm(np.ptp(positions, axis=0)) < .025:
        return None
    # Search frequency from measurements alone. No scenario or truth inputs.
    omega = np.linspace(1., 6., 101)
    phase = omega[:, None] * times
    basis = np.stack([np.ones_like(phase), np.cos(phase), np.sin(phase)], axis=2)
    transpose = basis.transpose(0, 2, 1)
    coeff = np.linalg.solve(transpose @ basis, transpose @ positions)
    residual = np.linalg.norm(basis @ coeff - positions, axis=2)
    loss = np.mean(residual**2, axis=1)
    i = np.argmin(loss)
    center, cosine, sine = coeff[i]
    if loss[i] > .0045**2 or residual[i, -1] > .009 or np.linalg.norm(cosine) > .16:
        return None
    return center + cosine, limit_norm(omega[i] * sine, .135), limit_norm(-omega[i]**2 * cosine, .35)


def fit_motion(history):
    """Fit translation at the latest image time, using irregular sample intervals."""
    periodic = periodic_motion(history)
    if periodic is not None:
        return periodic
    history = [(t, p) for t, p in history if history[-1][0] - t <= .38]
    t = np.array([stamp for stamp, _ in history])
    p = np.array([pos for _, pos in history])
    t -= t[-1]
    if len(t) < 3 or -t[0] < .08:
        return p[-1], np.zeros(3), np.zeros(3)
    # Suppress derivative noise when a full recent window is stationary.
    if -t[0] >= .24 and np.linalg.norm(np.ptp(p, axis=0)) < .0025:
        return p.mean(axis=0), np.zeros(3), np.zeros(3)
    # Center the time basis to reduce coupling between velocity and acceleration.
    x = t - t.mean()
    speed = limit_norm(x @ p / (x @ x), .135)
    acc = np.zeros(3)
    if len(t) >= 6 and -t[0] >= .25:
        basis = np.column_stack((np.ones_like(x), x, .5 * x**2))
        coeff = np.linalg.lstsq(basis, p, rcond=None)[0]
        acc = limit_norm(coeff[2], .29)
    pos = p.mean(axis=0) + speed * x[-1] + .5 * acc * (x[-1]**2 - np.mean(x**2))
    return pos, limit_norm(speed + acc * x[-1], .135), acc


def rotation_count(candidate, sec, raw_p, raw_r):
    # Require three consistent base-frame observations before relocking.
    count = 1
    if candidate is not None:
        t, p, r, n = candidate
        if (sec - t < .09 and np.linalg.norm(p - raw_p) < .012
                and (r.inv() * raw_r).magnitude() < np.deg2rad(2)):
            count = n + 1
    return count


def observe(history, target, sec, raw_p, raw_r):
    if history:
        jump = np.linalg.norm(raw_p - history[-1][1])
        if jump > .025:
            history.clear()
        elif jump > .005 and len(history) >= 6:
            # A stationary prefix biases velocity at motion onset.
            tail = list(history)[-6:]
            if np.linalg.norm(np.ptp([p for _, p in tail], axis=0)) < .003:
                history.clear()
                history.extend(tail[-2:])
    history.append((sec, raw_p))
    while sec - history[0][0] > 3.:
        history.popleft()
    if target is None:
        goal_r = raw_r
    else:
        old_time, old_r = target
        innovation = (old_r.inv() * raw_r).magnitude()
        tau = .15 if innovation > np.deg2rad(2) else .6
        alpha = 1. - np.exp(-max(.005, sec - old_time) / tau)
        goal_r = old_r * Rotation.from_rotvec(alpha * (old_r.inv() * raw_r).as_rotvec())
    return goal_r


def tracking_twist(motion, tcp, rotation, target_to_tcp, standoff, age,
                   kp=7., kr=3., linear=.18, angular=.75, ff=1., max_feed=.135):
    pos, vel, acc, goal_r = motion
    goal_p = pos + age * vel + .5 * age**2 * acc
    feedforward = limit_norm(vel + age * acc, min(.135, max_feed))
    error = goal_p - goal_r.apply([0, 0, standoff]) - tcp
    angle = (goal_r * target_to_tcp * rotation.inv()).as_rotvec()
    return np.r_[limit_norm(kp * error + ff * feedforward, linear),
                 limit_norm(kr * angle, angular)]


def joint_velocity(jac, twist, previous, dt):
    # Prioritize TCP translation when wrist motion is poorly conditioned.
    weights = np.array([1., 1., 1., .16, .16, .16])
    weighted = weights[:, None] * jac
    u, sigma, vt = np.linalg.svd(weighted, full_matrices=False)
    damping = .002 + .001 * np.clip(1. - sigma[-1] / .008, 0., 1.)
    rates = (sigma / (sigma**2 + damping**2)) * (u.T @ (weights * twist))
    velocity = vt.T @ np.clip(rates, -1.1, 1.1)
    velocity /= max(1., np.max(np.abs(velocity)) / 1.10)
    delta = velocity - previous
    velocity = previous + delta * min(1., 4. * dt / max(1e-9, np.max(np.abs(delta))))
    return velocity
