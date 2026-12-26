"""Site policy is distinct from a single-use, local operator confirmation."""
import hashlib
import os
from pathlib import Path
import re
import secrets
import stat
import sys
import time
import yaml
import numpy as np
from .supervisor import Limits
from ..controller_limits import ControllerLimits
from ..robot_interface import check, vector, finite


def transform(matrix):
    m = np.asarray(matrix, dtype=float)
    check(m.shape == (4, 4) and np.isfinite(m).all()
          and np.allclose(m[3], [0, 0, 0, 1]) and np.allclose(m[:3, :3].T @ m[:3, :3], np.eye(3))
          and np.isclose(np.linalg.det(m[:3, :3]), 1.), 'invalid calibration')
    return m


def settings(c, hardware=False):
    for key in ('tcp_m', 'tcp_rpy'):
        vector(tuple(c[key]), 3)
    check(isinstance(c['frame'], str) and c['frame'].endswith('optical_frame'), 'frame')
    for key in ('hz','image_age','joint_age','pair_skew','depth_mm','joint_scale','standoff_m'):
        check(finite(c[key]) and c[key] > 0, key)
    check(c['pair_skew'] <= c['joint_age'] and c['image_age'] <= .15 and c['joint_scale'] <= 1,
          'age/scale')
    keys = {'kp_pos_far','kp_pos_near','kp_rot_far','kp_rot_near','max_lin_vel','max_ang_vel'}
    aruco = 'aruco_id' in c
    if aruco:
        check(type(c['aruco_id']) is int and 0 <= c['aruco_id'] < 1024
              and c.get('aruco_dict') == 'DICT_ARUCO_ORIGINAL'
              and c.get('controller') == 'alignment', 'ArUco profile')
        width, height = vector(tuple(c['board_mm']), 2)
        check(width == height and width > 0, 'ArUco dimensions')
        check('weights_sha256' not in c and 'confidence_gate' not in c, 'mixed target profile')
    if hardware:
        for tag in (('intrinsics_sha256',) if aruco else ('intrinsics_sha256','weights_sha256')):
            check(re.fullmatch('[a-f0-9]{64}', str(c[tag])), tag)
        check(all(n > 0 for n in vector(tuple(c['board_mm']), 2)), 'board dimensions')
        if not aruco:
            check(finite(c['confidence_gate']) and 0 < c['confidence_gate'] <= 1, 'confidence')
        keys.update(('max_lin_acc','max_ang_acc','ff_gain','ff_lpf_alpha','max_target_vel_est'))
    check(c.get('controller', 'legacy') in ('legacy', 'alignment'), 'unknown controller')
    if c.get('controller') == 'alignment':
        check(c['frame'] == 'camera_color_optical_frame', 'D435 optical frame required')
        keys = {'kp_pos','kp_rot','lead_s','max_lin_vel','max_ang_vel','max_lin_acc',
                'max_ang_acc','ff_gain','max_target_vel_est'}
    check(set(c['pbvs']) == keys, 'pbvs keys')
    for key, value in c['pbvs'].items():
        check(finite(value) and (value >= 0 if key in ('ff_gain', 'lead_s') else value > 0), key)
    check(c['pbvs'].get('lead_s', 0) <= .05, 'prediction lead')
    check(c['pbvs'].get('ff_lpf_alpha', 1) <= 1, 'alpha')
    return c


def check_model(firmware, cfg):
    match = re.fullmatch(r'S-V(\d+)\.(\d+)-(\d+)', firmware)
    check(match is not None, 'expected PiPER firmware S-Vx.y-z')
    version = tuple(map(int, match.groups()))
    model = 'pre_1_6_3' if version < (1, 6, 3) else 'current'
    check(cfg.get('kinematic_model', 'current') == model, 'firmware/kinematics mismatch')


def validate(site):
    check(re.fullmatch('can[0-9]+', str(site['channel'])), 'physical interface')
    for name in ('serial','firmware'):
        check(isinstance(site[name], str) and site[name].strip(), name)
    check_model(site['firmware'], site['settings'])
    check(finite(site['expires_unix']) and time.time() < site['expires_unix'], 'site permission expired')
    transform(site['flange_from_optical'])
    c = settings(site['settings'], True)
    p = Limits(**{k: tuple(v) if isinstance(v, list) else v for k,v in site['limits'].items()},
               joint_age=c['joint_age'], image_age=c['image_age'])
    ControllerLimits.decode(c.get('motor_replies')).validate_site(p)
    check(type(site['speed_percent']) is int and 0 < site['speed_percent'] <= p.percent_cap,
          'explicit speed required')
    check(p.heartbeat > 1/c['hz'] and p.command_age <= p.heartbeat, 'heartbeat')
    return p


def site_policy():
    directory = Path('/etc/piper-pbvs')
    for path in (directory, directory/'site.yaml', directory/'accepted.sha256'):
        info = path.lstat()
        check(info.st_uid == 0 and not info.st_mode & 0o022 and
              (stat.S_ISDIR(info.st_mode) if path == directory else stat.S_ISREG(info.st_mode)),
              'untrusted site policy')
    raw = (directory/'site.yaml').read_bytes()
    digest = hashlib.sha256(raw).hexdigest()
    check((directory/'accepted.sha256').read_text().strip() == digest, 'unapproved site digest')
    site = yaml.safe_load(raw)
    validate(site)
    return site, digest


def confirm(site, action):
    check(sys.stdin.isatty() and os.geteuid() != 0, 'non-root local terminal required')
    phrase = f"{action} {site['serial']} {secrets.token_hex(4)}"
    print('Verify protection, isolated bus, model, load and work envelope:', site['channel'],
          site['firmware'], site['speed_percent'], '%')
    before = time.monotonic()
    check(input(f'Type {phrase} within 30 s: ') == phrase and time.monotonic()-before <= 30,
          'authorization denied')
