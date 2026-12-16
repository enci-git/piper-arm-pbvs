"""Shared shadow and control planning with exposure-time FK. No ROS publisher or CAN import."""
from dataclasses import asdict
import json
import numpy as np
from scipy.spatial.transform import Rotation
from .robot_interface import RobotInterface, Reference, check
from .pbvs_controller import PBVSController, PBVSConfig
from .kinematics import PiperKinematics
from .handeye_loader import make_transform
from .alignment import Alignment
from .state_monitor import StateMonitor
from .safety.supervisor import fresh


class ShadowBackend(RobotInterface):
    def __init__(self, stream):
        self.stream = stream

    def submit(self, reference):
        reference.validate()
        self.stream.write(json.dumps(asdict(reference), allow_nan=False)+'\n')
        self.stream.flush()

    def stop(self):
        self.stream.close()


def kinematics(cfg):
    return PiperKinematics(make_transform(cfg['tcp_m'], cfg['tcp_rpy']), max_joint_vel_scale=cfg['joint_scale'])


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
