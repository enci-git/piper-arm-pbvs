"""Physical units only. JointState is never an execution request."""
from abc import ABC, abstractmethod
from dataclasses import dataclass
from numbers import Real
import math

NAMES = tuple(f'joint{i}' for i in range(1, 7))


def check(ok, reason):
    if not ok:
        raise ValueError(reason)


def finite(x):
    return isinstance(x, Real) and not isinstance(x, bool) and math.isfinite(x)


def vector(x, size=6):
    check(isinstance(x, tuple) and len(x) == size and all(map(finite, x)), 'invalid vector')
    return x


@dataclass(frozen=True)
class Reference:
    stamp: float                 # monotonic seconds, local machine
    q: tuple                     # joint1 ... joint6
    speed_percent: int | None   # only Gazebo and observation can omit this
    duration: float
    names: tuple = NAMES
    unit: str = 'rad'

    def validate(self, hardware=False):
        check(self.names == NAMES and self.unit == 'rad', 'joint schema')
        vector(self.q)
        check(finite(self.stamp) and self.stamp > 0 and
              finite(self.duration) and self.duration > 0, 'time')
        if hardware or self.speed_percent is not None:
            check(type(self.speed_percent) is int and 1 <= self.speed_percent <= 100, 'speed_percent')


class RobotInterface(ABC):
    @abstractmethod
    def submit(self, reference):
        """Reject invalid references. Hardware additionally requires an active safety session."""

    @abstractmethod
    def stop(self):
        """Stop requests do not imply confirmed standstill."""
