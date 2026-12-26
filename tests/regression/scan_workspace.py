"""Trace each signed panel axis from home to its first rejected IK sample."""
from pathlib import Path
import tempfile
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation
from scene import generate
from target_panel import LIMIT, ANGLES, Workspace
from clearance import check


def main():
    with tempfile.TemporaryDirectory() as directory:
        generate(Path(directory))
        root = ET.parse(Path(directory) / 'piper_camera.urdf')
        with np.load(Path(directory) / 'scene.npz') as scene:
            start = scene['q_start']
            center = scene['board_xyz']
            rot = Rotation.from_quat(scene['board_quat'])
    joints, positions, rotations = [], [], []
    for axis, limit in enumerate(np.r_[LIMIT, ANGLES]):
        step = 1 if axis < 3 else .25
        endpoints = []
        for sign in (-1, 1):
            workspace = Workspace(root, start, rot)
            last = None
            for offset in np.arange(0, limit + step, step):
                delta = np.eye(6)[axis] * sign * offset
                position = center + rot.apply(delta[:3] * [.001, -.001, .001])
                board = rot * Rotation.from_euler('xyz', delta[3:], degrees=True)
                if not workspace.accept(position, board):
                    break
                last = offset * sign
                joints.append(workspace.q.copy())
                positions.append(position)
                rotations.append(board)
            if last is None:
                raise ValueError('Centre unreachable')
            endpoints.append(last)
        print(('horizontal', 'vertical', 'depth', 'roll', 'pitch', 'yaw')[axis],
              *endpoints, 'mm' if axis < 3 else 'deg', flush=True)
    if not check(root, np.array(joints), np.array(positions), Rotation.concatenate(rotations)):
        raise ValueError('Unresolved clearance on sampled IK path')


if __name__ == '__main__':
    main()
