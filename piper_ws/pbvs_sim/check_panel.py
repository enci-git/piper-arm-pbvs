"""Offline motion checks, using system Python after sourcing sim_env.sh."""
import unittest
import numpy as np
from target_panel import ANGLES, C, LIMIT, Motion, RADIUS


class MotionTests(unittest.TestCase):
    def test_direction_and_stop(self):
        m = Motion()
        m.mode = 'manual'
        m.advance(.1, 100, {C.Qt.Key_Right, C.Qt.Key_Up})
        self.assertAlmostEqual(np.linalg.norm(m.pos), 10.)
        self.assertGreater(m.pos[1], 0.)
        before = m.pos.copy()
        m.mode = 'stop'
        m.advance(.1, 100, set())
        np.testing.assert_array_equal(m.pos, before)

    def test_limits_and_home(self):
        m = Motion()
        m.mode = 'manual'
        for _ in range(200):
            m.advance(.02, 100, {C.Qt.Key_Q})
        self.assertEqual(m.mode, 'edge')
        self.assertEqual(m.pos[2], -LIMIT[2])
        m.mode = 'home'
        for _ in range(200):
            m.advance(.02, 100, set())
        self.assertEqual(m.mode, 'stop')
        np.testing.assert_array_equal(m.pos, np.zeros(3))

    def test_auto_paths(self):
        m = Motion()
        for mode in ('sweep', 'circle'):
            m.phase = None
            m.mode = mode
            for i in range(250):
                before = m.pos.copy()
                dt = .01 if i % 2 else .02
                m.advance(dt, 100, set())
                self.assertTrue(np.all(np.abs(m.pos) <= LIMIT))
                self.assertLessEqual(np.linalg.norm(m.pos - before), dt * 100 + 1e-8)
        self.assertAlmostEqual(np.linalg.norm(m.pos), RADIUS)

    def test_manual_rotation_and_home(self):
        for axis, key in enumerate((C.Qt.Key_S, C.Qt.Key_D, C.Qt.Key_X)):
            m = Motion()
            m.mode = 'manual'
            m.advance(.05, 80, {key, C.Qt.Key_Left}, 12)
            self.assertAlmostEqual(m.angles[axis], .6)
            self.assertAlmostEqual(m.pos[0], -4.)
            for _ in range(200):
                m.advance(.1, 80, {key}, 12)
            self.assertEqual(m.mode, 'edge')
            self.assertEqual(m.angles[axis], ANGLES[axis])
            m.mode = 'home'
            for _ in range(200):
                m.advance(.1, 80, set(), 12)
            self.assertEqual(m.mode, 'stop')
            np.testing.assert_array_equal(m.angles, np.zeros(3))

    def test_wide_paths_and_slider(self):
        for mode in ('eight', 'helix', 'random', 'slider'):
            motion = Motion()
            motion.mode = mode
            motion.goal[:] = [270, 0, 0, 0, 0, 100]
            samples = []
            for _ in range(600):
                before = motion.pos.copy()
                motion.advance(.05, 80, set(), 10)
                self.assertLessEqual(np.linalg.norm(motion.pos - before), 4 + 1e-8)
                samples.append(motion.pos.copy())
            self.assertGreater(np.ptp(samples, axis=0)[0], 150)
            if mode == 'slider':
                np.testing.assert_allclose(motion.pos, motion.goal[:3])
                np.testing.assert_allclose(motion.angles, motion.goal[3:])

    def test_rotation_and_mixed_rates(self):
        for mode in ('rotate', 'mixed'):
            m = Motion()
            m.mode = mode
            turns = []
            for _ in range(800):
                pos, angles = m.pos.copy(), m.angles.copy()
                m.advance(.05, 35, set(), 10)
                turns.append(m.angles.copy())
                self.assertLessEqual(np.linalg.norm(m.pos-pos), 1.75 + 1e-8)
                self.assertLessEqual(np.linalg.norm(m.angles-angles), .5 + 1e-8)
            self.assertGreater(np.ptp(turns, axis=0)[2], 110 if mode == 'rotate' else 45)
            if mode == 'mixed':
                self.assertTrue(np.all(np.ptp(turns, axis=0) > 7))


if __name__ == '__main__':
    unittest.main()
