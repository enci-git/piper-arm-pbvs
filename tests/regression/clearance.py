"""Conservative separation test at recorded six-axis joint states."""
from pathlib import Path
import subprocess
import tempfile
import numpy as np
from scipy.spatial.transform import Rotation as R


def box(root, name):
    collision = root.find(f"link[@name='{name}']/collision")
    mesh = collision.find('geometry/mesh')
    origin = collision.find('origin')
    if mesh.get('scale') or any(float(x) for k in ('rpy','xyz') for x in origin.get(k).split()):
        raise ValueError('Expected identity collision transform')
    with open(mesh.get('filename').removeprefix('file://'), 'rb') as f:
        f.seek(80)
        count = int.from_bytes(f.read(4), 'little')
        faces = np.fromfile(f, dtype='3<f4,(3,3)<f4,<u2')
    if len(faces) != count:
        raise ValueError('Expected binary STL')
    points = faces['f1'].reshape(-1, 3).astype(float)
    return (points.max(0)+points.min(0))/2, np.ptp(points, axis=0)/2


def gap(a, b):
    # Test both sets of box normals. Positive separation proves disjointness.
    p, u, h = a
    q, v, k = b
    axes = np.concatenate([u, v], axis=2).transpose(0, 2, 1)
    delta = (axes @ (p-q)[..., None])[..., 0]
    return (abs(delta) - abs(axes @ u) @ h - abs(axes @ v) @ k).max(axis=1)


def check(root, q, center, board):
    p = np.zeros_like(center)
    m = np.broadcast_to(np.eye(3), (len(q), 3, 3))
    bodies = {}
    transforms = {}
    for i, name in enumerate(['base_link']+[f'link{k}' for k in range(1, 7)]+['gripper_base']):
        if i:
            joint = root.find(
                f"joint[@name='joint{i}']" if i <= 6 else "joint[@name='joint6_to_gripper_base']")
            origin = joint.find('origin')
            p = p + m @ np.fromstring(origin.get('xyz'), sep=' ')
            m = m @ R.from_euler('xyz', np.fromstring(origin.get('rpy'), sep=' ')).as_matrix()
            if i <= 6:
                axis = np.fromstring(joint.find('axis').get('xyz'), sep=' ')
                m = m @ R.from_rotvec(q[:, i-1, None]*axis).as_matrix()
        transforms[name] = np.concatenate((m, p[..., None]), axis=2)
        c, h = box(root, name)
        bodies[name] = (p+m@c, m, h)
    # Bound each passive finger over its entire URDF stroke.
    for i in (7, 8):
        name = f'link{i}'
        joint = root.find(f"joint[@name='joint{i}']")
        origin = joint.find('origin')
        pos = p + m @ np.fromstring(origin.get('xyz'), sep=' ')
        rot = m @ R.from_euler('xyz', np.fromstring(origin.get('rpy'), sep=' ')).as_matrix()
        axis = np.fromstring(joint.find('axis').get('xyz'), sep=' ')
        lo, hi = [float(joint.find('limit').get(key)) for key in ('lower', 'upper')]
        c, h = box(root, name)
        bodies[name] = (pos+rot@(c+axis*(lo+hi)/2), rot, h+abs(axis)*(hi-lo)/2)
    bodies['board'] = (center+board.apply([0, 0, .003]), board.as_matrix(), np.array([.072,.056,.002]))
    gaps = {}
    for i, (name, body) in enumerate(bodies.items()):
        if i:
            pos, rot, half = body
            gaps[name+'/ground'] = (pos[:,2]-abs(rot[:,2])@half).min()
        for j, (other, obj) in enumerate(bodies.items()):
            if name == 'gripper_base' and other in ('link7', 'link8'):
                continue
            if j > i and (j > i+1 or other == 'board'):
                gaps[name+'/'+other] = gap(body, obj).min()
    print('ground and board min box gap mm', 1000*min(
        v for k, v in gaps.items() if k.endswith(('/ground', '/board'))))
    pending = [k for k,v in gaps.items() if v <= 0]
    if not pending:
        return True
    with tempfile.TemporaryDirectory() as directory:
        exe = Path(directory)/'mesh_check'
        flags = subprocess.check_output(['pkg-config', '--cflags', '--libs', 'fcl', 'assimp'],
                                        text=True).split()
        subprocess.run(['g++', '-O2', Path(__file__).with_name('mesh_check.cpp'),
                        *flags, '-o', exe], check=True)
        clear = True
        for pair in pending:
            names = pair.split('/')
            if not all(n in transforms for n in names):
                print('unresolved', pair)
                clear = False
                continue
            files = [root.find(f"link[@name='{n}']/collision/geometry/mesh")
                     .get('filename').removeprefix('file://') for n in names]
            data = np.stack([transforms[n] for n in names], axis=1)
            result = subprocess.check_output([exe, *files], input=data.tobytes())
            samples, hits = map(int, result.split())
            print('mesh samples/hits', pair, samples, hits)
            clear &= samples == len(q) and hits == 0
    return clear
