"""Score measured TCP against Gazebo model states. Run from the isolated scene."""
import sys
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation as R
from stats import read, a, auto


def score(base):
    root = ET.parse('piper_camera.urdf')
    mount = root.find("joint[@name='pbvs_camera_mount']/origin")
    optical = R.from_euler('xyz', [-np.pi/2, 0, -np.pi/2])
    relative = (R.from_euler('xyz', np.fromstring(mount.get('rpy'), sep=' ')) * optical).inv()
    truth = read(base+'.truth.csv')
    controls = read(base+'.servo.control.csv')
    vision = read(base+'.servo.csv')
    ts = a(truth, 'sim').ravel()
    t = a(controls, 'sim').ravel()
    wall = a(controls, 'wall').ravel()
    cmd = a(controls, 'commanded').ravel().astype(bool)
    xyz = a(controls, 'tcp_x tcp_y tcp_z')
    tcp = R.from_quat(a(controls, 'qx qy qz qw'))
    board = R.from_quat(a(truth, 'qx qy qz qw'))
    center = a(truth, 'x y z')
    goals = center - board.apply([0, 0, .29])
    phase = np.array([r['phase'] for r in truth])
    if np.any(np.diff(ts) < 0) or np.any(np.diff(t) <= 0):
        raise ValueError('Non-monotonic simulation timestamps')
    passed = 0
    print('step initial_deg settle_s final_1s_max_mm max_deg span_mm cmd_hz pass')
    for i in range(30):
        name = f'step{i:02d}'
        rows = np.flatnonzero(phase == name)
        if not len(rows):
            raise ValueError('Missing '+name)
        start = ts[rows[0]]
        k = rows[len(rows)//2]
        mask = (t >= start) & (t < ts[rows[-1]])
        elapsed = t[mask]-start
        if not len(elapsed) or elapsed[-1] < 3.9:
            raise ValueError('Incomplete control record for '+name)
        err = np.linalg.norm(xyz[mask]-goals[k], axis=1)*1000
        angle = np.rad2deg((tcp[mask].inv()*board[k]*relative).magnitude())
        tail = elapsed >= 3
        bad = np.flatnonzero((err >= 5) | (angle >= 5) | ~cmd[mask])
        j = bad[-1]+1 if len(bad) else 0
        settle = elapsed[j] if j < len(elapsed) else np.inf
        span = np.linalg.norm(np.ptp(xyz[mask][tail], axis=0))*1000
        hz = cmd[mask].sum()/np.ptp(wall[mask])
        ok = (settle <= 3 and elapsed[-1] >= 3.9 and elapsed[0] < .1
              and np.diff(elapsed).max() <= .1 and span < 5 and hz >= 10)
        passed += int(ok)
        print(name, *np.round([angle[0], settle, max(err[tail]), max(angle[tail]), span, hz], 3), int(ok))
    print('success', passed, '/30')
    hidden = ts[phase == 'hidden'][0]
    shown = ts[phase == 'reappeared'][0]
    detected = a([r for r in vision if r['detected']=='1'], 'sim').ravel()
    first = detected[detected >= shown].min(initial=np.inf)
    resumed = t[cmd & (t >= shown)].min(initial=np.inf)
    print('loss to detection/resume, shown to detection/resume (sim s)',
          np.round([first-hidden, resumed-hidden, first-shown, resumed-shown], 3))
    moving = (t >= ts[phase=='moving'][0]) & (t <= ts[phase=='moving'][-1])
    moving_hz = cmd[moving].sum()/np.ptp(wall[moving])
    y = np.interp(t[moving], ts, goals[:, 1])
    corr = np.corrcoef(y, xyz[moving, 1])[0, 1]
    active = t[moving & cmd]
    gap = np.diff(np.r_[ts[phase=='moving'][0], active, hidden]).max()
    stopped = (t >= hidden+.25) & (t < shown-.05)
    print('moving command Hz, Y correlation, longest gap s', moving_hz, corr, gap)
    print('commands during sustained occlusion', cmd[stopped].sum())
    auto(base)
    names = [f'joint{i}' for i in range(1,7)]
    q = a(controls, ' '.join(names))
    limits = [root.find(f"joint[@name='{n}']/limit") for n in names]
    margin = np.minimum(q-[float(l.get('lower')) for l in limits],
                        [float(l.get('upper')) for l in limits]-q)
    print('samples, min joint margin rad', len(q), margin.min())
    from clearance import check
    index = np.clip(np.searchsorted(ts, t, side='right')-1, 0, len(ts)-1)
    clear = check(root, q, center[index], board[index])
    return (passed >= 29 and resumed-hidden <= 2 and first-hidden <= 2
            and margin.min() >= 0 and clear and moving_hz >= 10 and corr >= .95
            and gap <= .15 and stopped.any() and not cmd[stopped].any())


if __name__ == '__main__':
    sys.exit(0 if score(sys.argv[1]) else 1)
