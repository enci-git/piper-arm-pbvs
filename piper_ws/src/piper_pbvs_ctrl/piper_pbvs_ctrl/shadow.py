"""Shared shadow and control planning with exposure-time FK. No ROS publisher or CAN import."""
from dataclasses import asdict
import json
import numpy as np
from scipy.spatial.transform import Rotation
from .robot_interface import RobotInterface, Reference, check
from .pbvs_controller import PBVSController, PBVSConfig
from .kinematics import PiperKinematics
from .controller_limits import ControllerLimits
from .handeye_loader import make_transform
from .alignment import Alignment
from .state_monitor import StateMonitor
from .safety.supervisor import fresh


class ShadowBackend(RobotInterface):
    def __init__(self, stream):
        self.stream = stream

    def submit(self, reference, *, preview=False):
        reference.validate()
        record = asdict(reference)
        if preview:
            record['diagnostic_only'] = True
        self.stream.write(json.dumps(record, allow_nan=False)+'\n')
        self.stream.flush()

    def stop(self):
        self.stream.close()


def kinematics(cfg):
    kin = PiperKinematics(make_transform(cfg['tcp_m'], cfg['tcp_rpy']), max_joint_vel_scale=cfg['joint_scale'],
                           kinematic_model=cfg.get('kinematic_model', 'current'))
    if 'motor_replies' in cfg:
        ControllerLimits.decode(cfg['motor_replies']).apply(kin)
    return kin


def preview_only(kin, issues):
    """Diagnostic window, never permission to actuate."""
    j2_min, j3_max = np.deg2rad([-3., 6.])
    return bool(issues) and all(
        (i['joint'] == 'joint2' and j2_min <= i['angle_rad'] < kin.safe_lower[1])
        or (i['joint'] == 'joint3' and kin.safe_upper[2] < i['angle_rad'] <= j3_max)
        for i in issues)

class BoundaryPreview(Alignment):
    """Shadow only. Keep measured FK and forbid further outward steps."""
    def accepts(self, issues):
        return preview_only(self.kin, issues)

    def command(self, q, wall, dt):
        if not self.accepts(self.kin.planning_issues(q)):
            return super().command(q, wall, dt)
        # Clipping to the normal margin here would create a multi-degree jump.
        return self._bounded_command(q, wall, dt, np.minimum(self.kin.safe_lower, q),
                                     np.maximum(self.kin.safe_upper, q))


class Planner:
    def __init__(self, cfg, camera):
        self.cfg = cfg
        self.monitor = StateMonitor(cfg['joint_age'])
        self.kin = kinematics(cfg)
        self.alignment = cfg.get('controller') == 'alignment'
        if self.alignment:
            self.ctrl = Alignment(self.kin, camera, cfg)
        else:
            self.ctrl = PBVSController(self.kin, camera, PBVSConfig(
                hole_to_desired_tool_xyz=(0., 0., cfg['standoff_m']),
                hole_to_desired_tool_rpy=(np.pi, 0., 0.), **cfg['pbvs']))
        self.last = self.obs = self.goal = None

    def step(self, wall, mono, obs, speed=None):
        fresh(wall, obs.stamp, self.cfg['image_age'])
        q = self.monitor.latest(wall)
        if self.obs is None or obs.stamp != self.obs.stamp:
            check(self.obs is None or obs.stamp > self.obs.stamp, 'image replay')
            at_capture = self.monitor.at(obs.stamp)
            goal = self.ctrl.update_visual_observation(at_capture, obs.matrix(), obs.stamp)
            self.goal = (*goal[:3, 3], *Rotation.from_matrix(goal[:3, :3]).as_quat())
            self.obs = obs
        else:
            check(self.obs == obs, 'changed duplicate')
        if self.alignment and self.ctrl.motion is None:
            self.last = None
            return None
        dt = 1/self.cfg['hz'] if self.last is None else mono-self.last
        check(0 < dt <= .2, 'missed control cycle')
        self.last = mono
        if self.alignment:
            command = self.ctrl.command(q, wall, dt)
        else:
            result = self.ctrl.compute_step(q, wall, dt)
            check(result.state.value in ('TRACKING', 'ALIGNED'), 'tracking unavailable')
            command = result.q_cmd
        ref = Reference(mono, tuple(command.tolist()), speed, dt)
        ref.validate()
        return ref
