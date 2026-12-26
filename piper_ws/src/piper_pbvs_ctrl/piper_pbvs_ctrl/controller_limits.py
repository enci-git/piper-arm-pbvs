"""Read-only PiPER motor limits, in joint order. Never an execution permit."""
from dataclasses import dataclass
import struct
import numpy as np
from .kinematics import JOINT_LOWER, JOINT_UPPER, JOINT_MAX_VEL
from .robot_interface import check


@dataclass(frozen=True)
class ControllerLimits:
    lower: np.ndarray
    upper: np.ndarray
    speed: np.ndarray

    @classmethod
    def decode(cls, rows):
        check(isinstance(rows, list) and len(rows) == 6, 'six 0x473 replies required')
        decoded = []
        for joint, raw in enumerate(rows, 1):
            check(isinstance(raw, str) and len(raw) == 16, 'invalid motor reply')
            data = bytes.fromhex(raw)
            check(len(data) == 8, 'invalid motor reply length')
            index, high, low, speed = struct.unpack('>BhhHx', data)
            check(index == joint and -3600 <= low < high <= 3600 and speed > 0,
                  f'invalid limits for joint {joint}')
            decoded.append((low, high, speed))
        low, high, speed = np.array(decoded).T
        return cls(np.deg2rad(low/10), np.deg2rad(high/10), speed/1000)

    def intersection(self):
        lo = np.maximum(self.lower, JOINT_LOWER)
        hi = np.minimum(self.upper, JOINT_UPPER)
        check(np.all(lo < hi), 'empty controller/model intersection')
        return ControllerLimits(lo, hi, np.minimum(self.speed, JOINT_MAX_VEL))

    def validate_site(self, limits):
        bounds = self.intersection()
        check(np.all(limits.lower >= bounds.lower) and np.all(limits.upper <= bounds.upper),
              'site exceeds controller angle limits')
        check(np.all(limits.velocity <= bounds.speed), 'site exceeds controller speed')

    def apply(self, kin):
        bounds = self.intersection()
        kin.safe_lower = np.maximum(kin.safe_lower, bounds.lower + kin.limit_margin)
        kin.safe_upper = np.minimum(kin.safe_upper, bounds.upper - kin.limit_margin)
        check(np.all(kin.safe_lower < kin.safe_upper), 'no planning margin')
        kin.max_joint_vel = np.minimum(kin.max_joint_vel, bounds.speed)
