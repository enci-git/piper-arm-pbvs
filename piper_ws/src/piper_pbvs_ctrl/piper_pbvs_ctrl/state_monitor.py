"""Timestamped measured feedback. Never accept command echoes as feedback."""
from collections import deque
from threading import Lock
import math
import struct
import time
import numpy as np
from .robot_interface import NAMES, vector, check, finite
from .safety.supervisor import fresh
from .kinematics import require_start


class StateMonitor:
    def __init__(self, max_age):
        self.age = max_age
        self.history = deque(maxlen=512)

    def add(self, now, stamp, q, names=NAMES):
        check(tuple(names) == NAMES, 'joint names/order')
        fresh(now, stamp, self.age)
        check(not self.history or stamp > self.history[-1][0], 'feedback out of order')
        self.history.append((stamp, np.array(vector(q))))

    def latest(self, now):
        check(self.history, 'no measured state')
        stamp, q = self.history[-1]
        fresh(now, stamp, self.age)
        return q

    def at(self, stamp):
        for i in range(len(self.history)-1, 0, -1):
            a, q = self.history[i-1]
            b, r = self.history[i]
            if a <= stamp <= b and b-a <= self.age:
                return q + (r-q)*((stamp-a)/(b-a))
        raise ValueError('missing exposure-time feedback')


class FrameCache:
    """Piper SDK 0.6.2 protocol_v2. Publish only complete three-pair updates."""
    PAIRS = (0x2A5, 0x2A6, 0x2A7)
    STATUS = (0x2A1, *range(0x261, 0x267))

    def __init__(self):
        self.frames = {}
        self.lock = Lock()
        self.previous = 0.
        self.error = False

    def receive(self, msg):
        key = msg.arbitration_id
        if key not in self.PAIRS+self.STATUS:
            return
        with self.lock:
            stamp = msg.timestamp
            if (msg.is_extended_id or msg.is_error_frame or msg.is_remote_frame
                    or len(msg.data) != 8 or not finite(stamp)
                    or (key in self.frames and stamp <= self.frames[key][0])):
                self.error = True
                return
            self.frames[key] = stamp, bytes(msg.data)

    def startup_snapshot(self, age, skew, after, *, inspect_drives=False):
        """Independent snapshot for the mode handshake, never for motion."""
        with self.lock:
            check(not self.error, 'invalid CAN startup feedback')
            keys = self.PAIRS + self.STATUS
            if not all(k in self.frames for k in keys):
                return None
            now = time.time()
            for k in keys:
                fresh(now, self.frames[k][0], age)
            mode = startup_mode(self.frames[0x2A1][1], True)
            flags = [self.frames[k][1][5] for k in self.STATUS[1:]]
            drives = set(flags)
            if min(self.frames[k][0] for k in keys) <= after and drives <= {0, 0x40}:
                return None
            if not (drives == {0x40} or (inspect_drives and drives == {0})):
                raise ValueError('not all drives enabled and healthy: ' +
                                 ' '.join(f'J{i}=0x{x:02x}' for i, x in enumerate(flags, 1)))
            stamps = [self.frames[k][0] for k in self.PAIRS]
            if max(stamps)-min(stamps) > skew:
                return None
            q = tuple(math.radians(x/1000) for k in self.PAIRS
                      for x in struct.unpack('>ii', self.frames[k][1]))
            return (mode, min(stamps), q, drives == {0x40}) if inspect_drives else (mode, min(stamps), q)

    def sample(self, wall, age, skew, control=False):
        with self.lock:
            # A frame may arrive between the caller reading the clock and taking this lock.
            if wall is None:
                wall = time.time()
            check(not self.error, 'invalid CAN feedback')
            needed = self.PAIRS + (self.STATUS if control else ())
            if not all(k in self.frames for k in needed):
                return None
            for k in needed:
                fresh(wall, self.frames[k][0], age)
            if control:
                status = self.frames[0x2A1][1]
                check(status[:4] == bytes((1, 0, 1, 0)) and status[6:] == bytes(2),
                      'not healthy CAN MOVE J')
                check(all(self.frames[k][1][5] == 0x40 for k in self.STATUS[1:]),
                      'not all drives enabled and healthy')
            stamps = [self.frames[k][0] for k in self.PAIRS]
            if min(stamps) <= self.previous or max(stamps)-min(stamps) > skew:
                return None
            self.previous = max(stamps)
            return min(stamps), tuple(math.radians(x/1000) for k in self.PAIRS
                                      for x in struct.unpack('>ii', self.frames[k][1]))


def startup_mode(data, switch):
    if data[:4] == bytes((1, 0, 1, 0)) and data[6:] == bytes(2):
        return 'ready'
    if switch and data[1:] == bytes(7) and data[0] in (0, 2):
        return 'teaching' if data[0] == 2 else 'standby'
    raise ValueError(f'expected healthy CAN MOVE J, received 0x2A1={data.hex()}')


def startup_feedback(bus, cfg, guard, deadline, *, switch=False, initialize=False):
    """Two independent, complete feedback cycles before opening the SDK.

    The caller owns the physical interface lock. No writes or latch changes.
    The normal owner still has to establish fresh standstill after connecting.
    """
    cache = FrameCache()
    needed = set(cache.PAIRS + cache.STATUS)
    seen = set()
    mode = None
    drive = None
    cycles = 0
    while time.monotonic() < deadline:
        msg = bus.recv(.025)
        if msg is None or msg.arbitration_id not in needed:
            continue
        cache.receive(msg)
        check(not cache.error, 'invalid CAN startup feedback')
        key = msg.arbitration_id
        data = cache.frames[key][1]
        if key == 0x2A1:
            current = startup_mode(data, switch)
            check(mode is None or current == mode, 'changing startup mode')
            mode = current
        elif key in cache.STATUS:
            check(data[5] == 0x40 or (initialize and data[5] == 0), f'drive {key-0x260} status {data[5]:#04x}')
        seen.add(key)
        if seen != needed:
            continue
        sample = cache.startup_snapshot(cfg['joint_age'], cfg['pair_skew'], 0., inspect_drives=initialize)
        if sample is None:
            continue
        if initialize:
            check(drive is None or drive == sample[3], "changing drive state")
            drive = sample[3]
        q = np.array(sample[2])
        if cfg.get('controller') == 'alignment':
            require_start(guard, q, initialize=initialize)
        else:
            guard.inside(q)
        cycles += 1
        if cycles == 2:
            return mode
        seen.clear()
    missing = ', '.join(hex(k) for k in sorted(needed-seen))
    skew = ''
    if all(k in cache.frames for k in cache.PAIRS):
        actual = np.ptp([cache.frames[k][0] for k in cache.PAIRS])
        skew = f"，关节帧时差 {actual*1000:.3f} ms，上限 {cfg['pair_skew']*1000:.3f} ms"
    raise ValueError(f'incomplete startup feedback: {cycles}/2 cycles，缺失帧 {missing or "无"}{skew}')
