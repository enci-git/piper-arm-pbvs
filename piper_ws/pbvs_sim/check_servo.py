"""Offline regression tests. Run with the simulation venv after sourcing ROS and runtime/install."""
from types import SimpleNamespace
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from pbvs import JOINTS, PanelFilter, Servo, estimate_pose, fit_motion, periodic_motion
from scene import POINTS, STARTS, TCP_OFFSET, pose_chain, robot_xacro


class ServoTests(unittest.TestCase):
    def test_panel_noise_and_slow_restart(self):
        filt = PanelFilter()
        history = []
        for i in range(32):
            history.append((i / 30, np.array([(-1)**i * .0006, 0., .3])))
            pos, vel, acc, _ = filt.estimate(history, Rotation.identity())
            if i == 12:
                anchor = pos.copy()
            if i > 12:
                np.testing.assert_array_equal(pos, anchor)
                np.testing.assert_array_equal(vel, np.zeros(3))
                np.testing.assert_array_equal(acc, np.zeros(3))
        for i in range(32, 80):
            history.append((i / 30, np.array([0., (i-31)*.005/30, .3])))
            pos, vel, _, _ = filt.estimate(history, Rotation.identity())
        self.assertIsNone(filt.anchor)
        self.assertAlmostEqual(vel[1], .005)

    def test_panel_turn_prediction_and_loss(self):
        filt = PanelFilter()
        for i in range(12):
            t = i / 30
            raw = Rotation.from_euler('z', 10*t + (4 if i == 4 else 0), degrees=True)
            predicted = filt.predict_rotation(t, raw, Rotation.identity())
        self.assertAlmostEqual(predicted.as_rotvec()[2], np.deg2rad(10*(t+.32)))
        held = filt.predict_rotation(t+.3, raw, Rotation.identity())
        self.assertAlmostEqual(held.magnitude(), 0.)

    def test_panel_anchor_ignores_apparent_tilt(self):
        filt = PanelFilter()
        identity = Rotation.identity()
        filt.anchor = np.zeros(3), identity
        for i in range(12):
            raw = Rotation.from_euler('x', .2*i, degrees=True)
            result = filt.predict_rotation(i/30, raw, identity)
            self.assertAlmostEqual(result.magnitude(), 0.)

    def test_irregular_constant_velocity(self):
        v = np.array([.06, -.04, .02])
        samples = [(t, v * t) for t in (.01, .035, .1, .14, .205, .28, .32)]
        p, speed, acc = fit_motion(samples)
        np.testing.assert_allclose(p, samples[-1][1], atol=1e-9)
        np.testing.assert_allclose(speed, v, atol=1e-9)
        np.testing.assert_allclose(acc, 0., atol=1e-9)

    def test_periodic_fit_and_rejection(self):
        samples = [(t, np.array([.02 * np.sin(3.15 * t), 0., .1]))
                   for t in np.arange(0., 3., .037)]
        p, v, acc = periodic_motion(samples)
        np.testing.assert_allclose(p, samples[-1][1], atol=1e-8)
        self.assertAlmostEqual(v[0], .063 * np.cos(3.15 * samples[-1][0]))
        self.assertAlmostEqual(acc[0], -3.15**2 * p[0])
        samples[-1] = (3., np.array([.1, .1, .1]))
        self.assertIsNone(periodic_motion(samples))

    def test_control_expires_without_vision(self):
        from unittest.mock import Mock
        from time import monotonic
        rot = Rotation.identity()
        q = np.zeros(6)
        state = SimpleNamespace(
            args=SimpleNamespace(lead=.068), motion=(2., monotonic(), np.zeros(3), np.zeros(3), np.zeros(3), rot),
            command_stamp=None, held=True, velocity=q.copy(), target_to_tcp=rot,
            kinematics=lambda joints: ((np.zeros(3), rot), np.eye(6)),
            command_twist=Mock(return_value=True), publish=Mock(), control_log=Mock(),
            lower=q-1., upper=q+1.)
        for t in (2.01, 2.03, 2.16, 2.18):
            Servo.control(state, t, q)
        self.assertEqual(state.command_twist.call_count, 2)
        state.publish.assert_called_once()
        self.assertTrue(state.held)
        self.assertIsNone(state.command_stamp)

    def test_degenerate_ippe(self):
        k = np.array([[490., 0., 320.], [0., 490., 240.], [0., 0., 1.]])
        xyz = np.array([0., .095, .38])
        pixels, _ = cv2.projectPoints(POINTS, np.zeros(3), xyz, k, None)
        bad = np.full((3, 1), np.nan)
        with patch.object(cv2, 'solvePnPGeneric', return_value=(1, [bad], [bad], None)):
            p, r, residual = estimate_pose(pixels.reshape(-1, 2), k, None, Rotation.identity())
        np.testing.assert_allclose(p, xyz, atol=1e-6)
        self.assertLess(r.magnitude(), 1e-5)
        self.assertLess(residual, 1e-4)

    def test_tcp_jacobian(self):
        # All six joint origins and axes are literal XML in the installed xacro.
        root = ET.parse(robot_xacro()).getroot()
        chain = []
        for name in JOINTS:
            joint = root.find(f"joint[@name='{name}']")
            origin = joint.find("origin")
            chain.append((np.fromstring(origin.get("xyz"), sep=" "),
                          Rotation.from_euler("xyz", np.fromstring(origin.get("rpy"), sep=" ")),
                          np.fromstring(joint.find("axis").get("xyz"), sep=" ")))
        model = SimpleNamespace(chain=chain, offset=TCP_OFFSET)
        for q in STARTS.values():
            (tcp, rot), jac = Servo.kinematics(model, q)
            for index, step in enumerate(np.eye(6) * 1e-6):
                p, r = pose_chain(root, q + step)
                delta = np.r_[p + r.apply(TCP_OFFSET) - tcp, (r * rot.inv()).as_rotvec()]
                np.testing.assert_allclose(delta / 1e-6, jac[:, index], atol=1e-6)


if __name__ == "__main__":
    unittest.main()
