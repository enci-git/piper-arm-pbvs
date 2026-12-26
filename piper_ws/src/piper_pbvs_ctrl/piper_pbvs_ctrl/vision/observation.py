"""Atomic, timestamped, depth-checked output of camera_vision/vision.py."""
from dataclasses import dataclass
import numpy as np
from scipy.spatial.transform import Rotation
from ..robot_interface import check, finite, vector
from ..safety.supervisor import fresh


@dataclass(frozen=True)
class Observation:
    stamp: float
    pose: tuple

    @classmethod
    def parse(cls, data, now, settings):
        check(data['state'] == 'TRACKING' and data['status'] == 'valid'
              and data['source'] == 'live' and data['frame_id'] == settings['frame']
              and data['depth_status'] == 'valid', 'vision not valid')
        check(('aruco_id' in data) == ('aruco_id' in settings), 'target type mismatch')
        if 'aruco_id' in settings:
            check(type(data['aruco_id']) is int and data.get('aruco_dict') == 'DICT_ARUCO_ORIGINAL',
                  'ArUco identification')
        for key in ('intrinsics_sha256','weights_sha256','board_mm','confidence_gate','aruco_id','aruco_dict'):
            if key in settings:
                check(data[key] == settings[key], 'vision profile mismatch: '+key)
        t = data['stamp']
        fresh(now, t, settings['image_age'])
        xyz = vector(tuple(data[k+'_m'] for k in 'xyz'), 3)
        quat = vector(tuple(data['q'+k] for k in 'xyzw'), 4)
        check(xyz[2] > 0 and abs(np.linalg.norm(quat)-1) < 1e-5, 'invalid pose')
        err = data['depth_minus_pnp_mm']
        check(finite(err) and abs(err) <= settings['depth_mm']
              and finite(data['depth_m']) and data['depth_m'] > 0
              and finite(data['reprojection_px']) and 0 <= data['reprojection_px'] < 3
              and data['sync_dt_ms'] == 0, 'depth or reprojection')
        return cls(t, xyz+quat)

    def matrix(self):
        m = np.eye(4)
        m[:3, 3] = self.pose[:3]
        m[:3, :3] = Rotation.from_quat(self.pose[3:]).as_matrix()
        return m
