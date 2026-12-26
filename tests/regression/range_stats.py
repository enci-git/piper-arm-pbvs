"""Check actual Gazebo panel excursions and sampled joint/mesh clearance."""
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation
from stats import a, read
from clearance import check


def main():
    rows = read('results/qt.csv')
    failures = []
    with np.load('scene.npz') as scene:
        origin = scene['board_xyz']
        basis = Rotation.from_quat(scene['board_quat'])
    phases = dict.fromkeys(r['phase'] for r in rows)
    required = {'eight', 'helix', 'random', 'circle', 'sweep', 'mixed'}
    if not required.issubset(phases) or sum(k.startswith('axis') for k in phases) != 12:
        raise ValueError('Incomplete range run')
    for phase in phases:
        if phase.startswith('home'):
            continue
        group = [r for r in rows if r['phase'] == phase]
        t, live, error, angle, edge = a(group, 'sim live err_mm angle_deg edge').T
        xyz = a(group, 'tx ty tz')
        positions = basis.inv().apply(xyz - origin) * [1000, -1000, 1000]
        rotations = basis.inv() * Rotation.from_quat(a(group, 'bx by bz bw'))
        reached = np.column_stack((positions, rotations.as_euler('xyz', degrees=True)))
        settled = t > t[-1] - .5
        print(phase, 'live %.3f' % live.mean(), 'p95 mm/deg %.2f %.2f' %
              (np.percentile(error, 95), np.percentile(angle, 95)),
              'last 0.5s mean mm %.2f' % error[settled].mean(),
              'span mm', np.round(np.ptp(xyz, axis=0)*1000, 1), 'edge', int(edge.max()))
        if phase.startswith('axis'):
            axis, goal = map(int, phase[4:].split('_'))
            print('actual endpoint', round(reached[-1, axis], 2),
                  'last 0.5s mean deg %.2f' % angle[settled].mean())
            if abs(reached[-1, axis]-goal) > .1 or error[settled].mean() > 5 or angle[settled].mean() > 5:
                failures.append(phase)
        if live.mean() < .98 or edge.any():
            failures.append(phase)

    root = ET.parse('piper_camera.urdf')
    controls = read('results/panel.servo.control.csv')
    names = [f'joint{i}' for i in range(1, 7)]
    q = a(controls, ' '.join(names))
    limits = [root.find(f"joint[@name='{n}']/limit") for n in names]
    margin = np.minimum(q-[float(l.get('lower')) for l in limits],
                        [float(l.get('upper')) for l in limits]-q)
    print('samples, min joint margin rad', len(q), margin.min())
    times = a(rows, 'sim').ravel()
    idx = np.clip(np.searchsorted(times, a(controls, 'sim').ravel(), side='right')-1, 0, len(times)-1)
    center = a(rows, 'tx ty tz')[idx]
    board = Rotation.from_quat(a(rows, 'bx by bz bw')[idx])
    clear = check(root, q, center, board)
    print('failed phases', sorted(set(failures)))
    return int(bool(failures) or margin.min() < 0 or not clear)


if __name__ == '__main__':
    raise SystemExit(main())
