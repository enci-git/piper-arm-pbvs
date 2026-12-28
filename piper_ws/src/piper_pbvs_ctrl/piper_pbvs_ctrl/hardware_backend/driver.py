"""Only the authorized owner process may construct a Piper. No gripper commands."""
import fcntl
import os
import time
from contextlib import contextmanager
from importlib.metadata import version
import numpy as np
from ..robot_interface import RobotInterface, check
from ..safety.supervisor import fresh


@contextmanager
def exclusive(path):
    fd = os.open(path, os.O_RDWR | os.O_CREAT | os.O_NOFOLLOW, 0o600)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        yield
    finally:
        os.close(fd)


def connect(channel, cache, *, dh_is_offset):
    check(version('piper_sdk') == '0.6.2', 'unaudited SDK')
    from piper_sdk import C_PiperInterface

    class Observed(C_PiperInterface):
        def ParseCANFrame(self, rx_message):
            cache.receive(rx_message)
            super().ParseCANFrame(rx_message)

    arm = Observed(can_name=channel, dh_is_offset=dh_is_offset)
    # SDK methods only log failed sends. Check each low-level return in this
    # version-pinned instance. Fail closed if the audited transport changes.
    port = arm._C_PiperInterface__arm_can
    send = port.SendCanMessage

    def checked_send(*args, **kwargs):
        result = send(*args, **kwargs)
        if result != port.CAN_STATUS.SEND_MESSAGE_SUCCESS:
            raise ConnectionError('CAN send failed')
        return result

    port.SendCanMessage = checked_send
    arm.ConnectPort(piper_init=False)
    return arm


class PiperHardwareBackend(RobotInterface):
    def __init__(self, sdk, supervisor, clock=time.monotonic):
        self.sdk, self.guard, self.clock = sdk, supervisor, clock
        self.pending = None
        self.stopping = False

    def observe(self, image, goal):
        self.pending = (image, goal)

    def submit(self, reference):
        try:
            check(not self.stopping and self.pending is not None, 'no observation')
            image, target = self.pending
            self.pending = None
            self.guard.accept(self.clock(), reference, image, target)
            self.send_checked(reference)
        except Exception as exc:
            self.guard.latch(exc)
            self.stop()
            raise

    def send_checked(self, reference):
        check(not self.stopping and self.guard.last == reference.stamp, "unchecked reference")
        check(self.sdk.isOk(), 'CAN unavailable')
        self.sdk.MotionCtrl_2(0x01, 0x01, reference.speed_percent)
        now = self.clock()
        fresh(now, reference.stamp, self.guard.limits.command_age)
        self.guard.watchdog(now)
        self.sdk.JointCtrl(*(int(x) for x in np.rint(np.degrees(self.guard.q)*1000)))

    def stop(self):
        if not self.stopping:
            self.stopping = True
            self.guard.latch('stop requested')
            if self.sdk.isOk():
                self.sdk.EmergencyStop(1)
            else:
                raise ConnectionError('CAN lost: independent protection required')
