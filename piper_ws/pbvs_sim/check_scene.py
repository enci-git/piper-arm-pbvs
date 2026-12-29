"""Run with system Python after sourcing ROS and the runtime workspace."""
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation


class SceneTests(unittest.TestCase):
    def test_hover_workspace(self):
        from scene import generate, STARTS, PANEL_J3_GOAL_MIN
        from target_panel import EXCURSIONS, Motion, Workspace

        with tempfile.TemporaryDirectory() as tmp, patch(
                'scene.Q_START', STARTS['alignment']):
            generate(Path(tmp))
            arm = ET.parse(Path(tmp) / "piper_camera.urdf")
            with np.load(Path(tmp) / "scene.npz") as data:
                center = data['board_xyz']
                rot = Rotation.from_quat(data['board_quat'])
                start = data['q_start']
        # Sweep single axes from home. Combined limits depend on the IK branch.
        for axis, endpoints in enumerate(EXCURSIONS):
            for endpoint in endpoints:
                guard = Workspace(arm, start, rot)
                for x in np.linspace(0., endpoint, 32):
                    delta = x * np.eye(6)[axis]
                    goal = center + rot.apply(delta[:3] * [.001, -.001, .001])
                    board = rot * Rotation.from_euler('xyz', delta[3:], degrees=True)
                    self.assertTrue(guard.accept(goal, board), (axis, x))
        before = guard.q.copy()
        self.assertFalse(guard.accept(center + [1., 0., 0.], rot))
        self.assertFalse(guard.accept(np.zeros(3), rot))
        np.testing.assert_array_equal(guard.q, before)

        # Reproduce the upward sweep that previously crossed the folded elbow.
        guard = Workspace(arm, start, rot)
        tilt = Rotation.from_euler('xyz', [14., 2., 0.], degrees=True)
        for fraction in np.linspace(0, 1, 80):
            offset = np.array([-.058, -.044, .035]) * fraction
            board = rot * Rotation.from_rotvec(tilt.as_rotvec() * fraction)
            self.assertTrue(guard.accept(center + rot.apply(offset), board))
        for height in range(45, 253):
            goal = center + rot.apply([-.058, -height / 1000, .035])
            if not guard.accept(goal, rot * tilt):
                break
        self.assertTrue(240 < height < 252)
        self.assertGreaterEqual(guard.q[2], PANEL_J3_GOAL_MIN)
        for back in range(height - 1, 239, -1):
            goal = center + rot.apply([-.058, -back / 1000, .035])
            self.assertTrue(guard.accept(goal, rot * tilt))

        # A helix may be individually in range on every axis yet fail in combination.
        for mode in ('circle', 'helix', 'eight', 'random', 'sweep', 'mixed', 'rotate'):
            with self.subTest(mode=mode):
                guard = Workspace(arm, start, rot)
                motion = Motion()
                motion.mode = mode
                for _ in range(350):
                    motion.advance(.1, 80, set(), 18)
                    goal = center + rot.apply(motion.pos * [.001, -.001, .001])
                    board = rot * Rotation.from_euler('xyz', motion.angles, degrees=True)
                    self.assertTrue(guard.accept(goal, board), motion.pos)

    def test_centered_housing_and_calibrated_optics(self):
        from scene import generate
        from piper_pbvs_ctrl.handeye_loader import load_flange_from_camera

        with tempfile.TemporaryDirectory() as tmp:
            generate(Path(tmp))
            arm = ET.parse(Path(tmp) / "piper_camera.urdf")

        def pose(path):
            origin = arm.find(path + "/origin")
            matrix = np.eye(4)
            matrix[:3, 3] = np.fromstring(origin.get("xyz"), sep=" ")
            rpy = np.fromstring(origin.get("rpy", "0 0 0"), sep=" ")
            matrix[:3, :3] = Rotation.from_euler("xyz", rpy).as_matrix()
            return matrix

        wrist = "link[@name='link6']/visual"
        body = pose(wrist + "[@name='d435_official_mesh']")
        self.assertAlmostEqual(body[1, 3], 0)
        np.testing.assert_allclose(body[:3, 0], [0, 1, 0], atol=1e-9)
        np.testing.assert_allclose(body[:3, 2], [0, 0, 1], atol=1e-9)
        self.assertAlmostEqual(pose(wrist + "[@name='d435_backplate']")[1, 3], 0)
        camera = pose("joint[@name='pbvs_camera_mount']") @ pose("joint[@name='pbvs_camera_optical']")
        calib = Path(__file__).with_name("sim_mount.calib")
        expected, _ = load_flange_from_camera(str(calib))
        np.testing.assert_allclose(camera, expected, atol=1e-10)
