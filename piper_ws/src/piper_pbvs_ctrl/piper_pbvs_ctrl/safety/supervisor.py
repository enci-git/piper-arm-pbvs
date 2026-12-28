"""Pure, deterministic, fail-closed supervision. All time arguments are monotonic."""
from dataclasses import dataclass, fields
import numpy as np
from scipy.spatial.transform import Rotation
from ..kinematics import JOINT_LOWER, JOINT_UPPER, JOINT_MAX_VEL
from ..robot_interface import check, finite, vector


@dataclass(frozen=True)
class Limits:
    lower: tuple
    upper: tuple
    xyz_min: tuple
    xyz_max: tuple
    velocity: float
    acceleration: float
    jerk: float
    step: float
    following: float
    target_jump: float
    rotation_jump: float
    image_age: float
    joint_age: float
    heartbeat: float
    command_age: float
    still_speed: float
    still_time: float
    stop_timeout: float
    percent_cap: int

    def __post_init__(self):
        for field in fields(self):
            x = getattr(self, field.name)
            if field.name in ('lower', 'upper', 'xyz_min', 'xyz_max'):
                vector(x, 3 if field.name.startswith('xyz') else 6)
            else:
                check(finite(x) and x > 0, field.name)
        check(type(self.percent_cap) is int and self.percent_cap <= 100, 'percent_cap')
        check(self.still_time < self.stop_timeout and self.still_speed < self.velocity, 'stop limits')
        check(np.all(JOINT_LOWER <= self.lower) and np.all(JOINT_UPPER >= self.upper)
              and np.all(np.array(self.lower) < self.upper)
              and np.all(np.array(self.xyz_min) < self.xyz_max), 'bounds')


def fresh(now, t, maximum):
    check(finite(now) and finite(t) and t > 0 and 0 <= now-t <= maximum, 'stale/future stamp')


class SafetySupervisor:
    def __init__(self, limits, kin):
        self.limits = limits
        self.kin = kin
        self.state = 'DISABLED'
        self.reason = ''
        self.target = None
        self.last_sample = None
        self.still_since = None

    @property
    def gripper_authorized(self):
        # No separate gripper capability has been commissioned. A joint permit
        # cannot create one. There is deliberately no writable flag.
        return False

    def latch(self, reason):
        self.state = 'FAULT'
        self.reason = self.reason or str(reason)

    def inside(self, q):
        p = self.limits
        check(np.all(q >= p.lower) and np.all(q <= p.upper), 'joint limits')
        xyz = self.kin.forward_kinematics(q).t_base_tool[:3, 3]
        if not (np.all(xyz >= p.xyz_min) and np.all(xyz <= p.xyz_max)):
            raise ValueError(f'workspace: TCP {xyz.round(5).tolist()} m, min {p.xyz_min}, max {p.xyz_max}')

    def feedback(self, now, stamp, q):
        try:
            p = self.limits
            fresh(now, stamp, p.joint_age)
            q = np.array(vector(q), dtype=float)
            self.inside(q)
            if self.last_sample is not None:
                t, prev = self.last_sample
                check(stamp > t, 'feedback replay')
                dt = stamp-t
                speed = np.max(np.abs(q-prev))/dt
                if dt > p.joint_age or speed > p.still_speed:
                    self.still_since = None
                elif self.still_since is None:
                    self.still_since = t
                if self.state == 'ACTIVE':
                    if dt > p.joint_age or speed > p.velocity:
                        raise ValueError(f'feedback gap/overspeed: {dt*1000:.2f}/{p.joint_age*1000:.2f} ms, '
                                         f'{speed:.4f}/{p.velocity:.4f} rad/s (actual/limit)')
                    error = abs(q-self.q)
                    if max(error) > p.following:
                        raise ValueError(f'following error: J{error.argmax()+1} {max(error):.5f} rad, '
                                         f'limit {p.following:.5f} rad')
            self.last_sample = stamp, q
        except Exception as exc:
            self.still_since = self.last_sample = None
            self.latch(exc)
            raise

    def stopped(self, now):
        return (self.still_since is not None and self.last_sample is not None
                and 0 <= now-self.last_sample[0] <= self.limits.joint_age
                and self.last_sample[0]-self.still_since >= self.limits.still_time)

    def authorize(self, now, *, permit, owner):
        check(self.state == 'DISABLED' and permit is True and owner is True, 'not authorized')
        check(self.stopped(now), 'unconfirmed initial standstill')
        self.q = self.last_sample[1].copy()
        self.v = self.a = np.zeros(6)
        self.last = self.executed = now
        self.image = None
        self.target = None
        self.state = 'ACTIVE'

    def reset(self, now, *, manual):
        check(manual is True and self.state == 'FAULT' and self.stopped(now), 'unsafe reset')
        self.__init__(self.limits, self.kin)

    def watchdog(self, now):
        try:
            check(self.state == 'ACTIVE', 'no permission')
            fresh(now, self.last, self.limits.heartbeat)
            fresh(now, self.last_sample[0], self.limits.joint_age)
            if self.image is not None:
                fresh(now, self.image, self.limits.image_age)
        except Exception as exc:
            self.latch(exc)
            raise

    def accept(self, now, ref, image, target):
        try:
            self.watchdog(now)
            p = self.limits
            ref.validate(hardware=True)
            fresh(now, ref.stamp, p.command_age)
            fresh(now, image, p.image_age)
            check(image <= ref.stamp and self.last < ref.stamp and
                  ref.speed_percent <= p.percent_cap, 'time order or speed cap')
            pose = np.array(vector(target, 7))
            check(abs(np.linalg.norm(pose[3:])-1) < 1e-5, 'quaternion')
            check(np.all(pose[:3] >= p.xyz_min) and np.all(pose[:3] <= p.xyz_max), 'goal workspace')
            if self.target is not None:
                check(image >= self.image, 'image replay')
                if image == self.image:
                    check(np.array_equal(self.target, pose), 'changed duplicate')
                check(np.linalg.norm(pose[:3]-self.target[:3]) <= p.target_jump, 'jump')
                turn = Rotation.from_quat(pose[3:]) * Rotation.from_quat(self.target[3:]).inv()
                check(turn.magnitude() <= p.rotation_jump, 'rotation jump')
            self._joint_step(now, ref)
            self.image, self.target = image, pose
        except Exception as exc:
            self.latch(exc)
            raise

    def accept_initial(self, now, ref):
        try:
            self.watchdog(now)
            check(self.image is None and self.target is None, 'not an initialization session')
            ref.validate(hardware=True)
            fresh(now, ref.stamp, self.limits.command_age)
            check(self.last < ref.stamp and ref.speed_percent <= min(5, self.limits.percent_cap),
                  'initial time or speed')
            self._joint_step(now, ref)
        except Exception as exc:
            self.latch(exc)
            raise

    def _joint_step(self, now, ref):
        p = self.limits
        # Bound the actual quantized reference, not just the planner output.
        q = np.radians(np.rint(np.degrees(ref.q)*1000)/1000)
        self.inside(np.array(ref.q))
        measured = self.last_sample[1]
        for point in np.linspace(measured, q, 9):
            self.inside(point)
        check(np.max(abs(q-measured)) <= min(p.step, p.following), 'measured step')
        dt = min(ref.stamp-self.last, ref.duration, now-self.executed)
        check(dt > 0, 'nonpositive dt')
        dq = q-self.q
        v = dq/dt
        a = (v-self.v)/dt
        j = (a-self.a)/dt
        check(np.max(abs(dq)) <= p.step, 'step')
        check(np.all(abs(v) <= np.minimum(p.velocity, JOINT_MAX_VEL)), 'velocity')
        check(np.max(abs(a)) <= p.acceleration, 'acceleration')
        check(np.max(abs(j)) <= p.jerk, 'jerk')
        self.q, self.v, self.a = q, v, a
        self.last, self.executed = ref.stamp, now
