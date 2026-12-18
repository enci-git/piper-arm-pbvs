"""Offline geometry regression, independent of ROS, detector weights and hardware."""
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

ws = Path(__file__).resolve().parents[2] / 'piper_ws'
sys.path[:0] = [str(ws/'pbvs_sim'), str(ws/'camera_vision')]
import board_pose
from vision_core import TargetEstimator

K = np.array([[800., 0., 320.], [0., 800., 240.], [0., 0., 1.]])
MODEL = np.array([[-57., -40., 0.], [57., -40., 0.], [57., 40., 0.], [-57., 40., 0.]]) / 1000
COLORS = [(25, 30, 190), (50, 150, 46), (184, 92, 29), (25, 178, 221)]


def scene():
    image = np.zeros((480, 640, 3), np.uint8)
    centers = MODEL[:, :2] * 2_000 + [320, 240]
    landmarks = centers + [28, 0]
    for center, landmark, color in zip(centers.astype(int), landmarks.astype(int), COLORS):
        cv2.rectangle(image, center-20, center+20, color, -1)
        # Small same-colour patch exactly on the predicted landmark.
        cv2.rectangle(image, landmark-3, landmark+3, color, -1)
    return image, SimpleNamespace(corners=landmarks, box=np.array([176,128,464,352]), confidence=.96)


class BoardTest(unittest.TestCase):
    def setUp(self):
        self.frame, self.det = scene()
        with patch('detector.Detector') as detector:
            self.est = TargetEstimator(dict(k=K, d=np.zeros(5), width=640, height=480),
                                       None, None, (114, 80))
            detector.return_value.predict.return_value = self.det

    def test_print_noise_depth_and_loss(self):
        pts = board_pose.refine_corners(self.frame, self.det, printed=True)
        np.testing.assert_allclose(pts, self.det.corners-[28, 0])
        result, _ = self.est.measure(self.frame, np.full((480,640),400,np.uint16), '16UC1', 0., stamp=1.)
        self.assertEqual(result['status'], 'valid')
        self.assertAlmostEqual(result['z_m'], .4, places=6)
        self.assertAlmostEqual(result['depth_minus_pnp_mm'], 0., places=5)
        self.assertIsNotNone(self.est.last_rotation)
        self.frame[:220, :320] = 0
        self.assertEqual(self.est.measure(self.frame, stamp=1.03)[0]['status'], 'corner_refinement')
        self.assertIsNone(self.est.last_rotation)
        self.est.detector.predict.return_value = None
        self.assertEqual(self.est.measure(self.frame)[0]['status'], 'no_detection')

    def test_truncated_and_inconsistent(self):
        self.frame[:, :200] = 0
        self.assertIsNone(board_pose.refine_corners(self.frame[:, 200:],
            SimpleNamespace(box=self.det.box-[200,0,200,0], corners=self.det.corners-[200,0]), printed=True))
        pts = self.det.corners.copy()
        pts[0] += [40, 60]
        with patch.object(self.est, 'corners', return_value=(pts, .99)):
            self.assertEqual(self.est.measure(self.frame)[0]['status'], 'pnp_rejected')

    def test_both_profiles_and_long_gap(self):
        frame, det = scene()
        det.corners -= [28, 0]
        for printed in (False, True):
            np.testing.assert_allclose(board_pose.refine_corners(frame, det, printed=printed), det.corners)
        with patch.object(board_pose, 'estimate_pose', wraps=board_pose.estimate_pose) as solve:
            for stamp, prior in [(1., False), (1.03, True), (2., False), (1., False)]:
                self.assertEqual(self.est.measure(frame, stamp=stamp)[0]['status'], 'valid')
                self.assertEqual(solve.call_args.args[3] is not None, prior)

    def test_tilted_poses(self):
        for angle in range(-30, 31, 5):
            rot = Rotation.from_euler('xy', [angle, 10], degrees=True)
            xyz = np.array([.01, -.02, .45])
            pts = cv2.projectPoints(MODEL, rot.as_rotvec(), xyz, K, None)[0].reshape(-1, 2)
            p, r, residual = board_pose.estimate_pose(pts, K, None, rot, MODEL)
            np.testing.assert_allclose(p, xyz, atol=1e-7)
            self.assertLess((rot.inv()*r).magnitude(), 1e-6)
            self.assertLess(residual, 1e-6)


if __name__ == '__main__':
    unittest.main()
