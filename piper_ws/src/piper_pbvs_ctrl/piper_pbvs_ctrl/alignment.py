"""Four-colour board adapter. Only computes candidate joint positions."""
from collections import deque
import numpy as np
from scipy.spatial.transform import Rotation
from .robot_interface import check
from .dynamic import ReversalPredictor, bounded_velocity, reversal_deadline
from .tracking import limit_norm, observe, rotation_count, tracking_twist


class Alignment:
    def __init__(self, kin, camera, settings):
        self.kin = kin
        self.camera = camera
        self.settings = settings
        self.distance = settings['standoff_m']
        # With the optical frame parallel to the board, preserve the calibrated
        # camera-to-tool rotation, while centring the TCP rather than the lens.
        self.board_tool = Rotation.from_matrix(camera[:3, :3].T @ kin.t_flange_tool[:3, :3])
        self.reset()

    def reset(self):
        self.history = deque(maxlen=256)
        self.predictor = ReversalPredictor()
        self.reversal_until = -np.inf
        self.target = self.candidate = self.motion = None
        self.prev = np.zeros(6)
        self.twist = np.zeros(6)

    def update_visual_observation(self, q, measurement, stamp):
        check(measurement[2, 2] >= .35, 'board normal reversed or grazing')
        board = self.kin.forward_kinematics(q).t_base_flange @ self.camera @ measurement
        p = board[:3, 3]
        r = Rotation.from_matrix(board[:3, :3])
        # Keep the unfiltered geometric goal for the independent jump checks.
        goal = np.eye(4)
        goal[:3, 3] = p - r.apply([0, 0, self.distance])
        goal[:3, :3] = (r * self.board_tool).as_matrix()
        if self.target and stamp-self.target[0] > self.settings['image_age'] and not self.candidate:
            self.reset()
        if self.target and (self.target[1].inv()*r).magnitude() > np.deg2rad(8):
            n = rotation_count(self.candidate, stamp, p, r)
            if n < 3:
                self.candidate = stamp, p, r, n
                self.motion = None
                return goal
            self.reset()
        self.candidate = None
        filtered = observe(self.history, self.target, stamp, p, r)
        self.target = stamp, filtered
        estimate = self.predictor.update(self.history)
        self.motion = (*estimate, filtered) if len(self.history) >= 2 else None
        return goal

    def command(self, q, wall, dt):
        issues = self.kin.planning_issues(q)
        if issues:
            self.reset()
            raise ValueError(f'outside planning margin: {issues}')
        return self._bounded_command(q, wall, dt, self.kin.safe_lower, self.kin.safe_upper)

    def _bounded_command(self, q, wall, dt, lower, upper):
        cfg = self.settings['pbvs']
        fk = self.kin.forward_kinematics(q)
        tcp = fk.t_base_tool
        age = wall - self.target[0] + cfg['lead_s']
        self.reversal_until = reversal_deadline(
            self.reversal_until, wall, self.motion[1], fk.jacobian_tool, self.prev)
        reversing = wall < self.reversal_until
        desired = tracking_twist(self.motion, tcp[:3, 3], Rotation.from_matrix(tcp[:3, :3]),
                                 self.board_tool, self.distance, age, cfg['kp_pos'], cfg['kp_rot'],
                                 cfg['max_lin_vel'], cfg['max_ang_vel'], cfg['ff_gain'],
                                 cfg['max_target_vel_est'])
        # Keep the physical Cartesian acceleration caps, then solve within controller limits.
        dt = min(dt, .05)
        for sl, key in ((slice(0, 3), 'max_lin_acc'), (slice(3, 6), 'max_ang_acc')):
            self.twist[sl] += limit_norm(desired[sl]-self.twist[sl], cfg[key]*dt)
        cap = np.minimum(self.kin.max_joint_vel, 1.1)
        dq = bounded_velocity(fk.jacobian_tool, self.twist, self.prev, dt, cap, reversing)
        # One measured cycle, never the Gazebo trajectory interpolation horizon.
        command = np.clip(q + dt*dq, lower, upper)
        self.prev = (command-q)/dt
        return command
