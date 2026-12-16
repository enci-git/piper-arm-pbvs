"""Offline motion checks, using system Python after sourcing sim_env.sh."""
import unittest
import numpy as np
from target_panel import C, LIMIT, Motion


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
        for _ in range(50):
            m.advance(.02, 100, {C.Qt.Key_Q})
        self.assertEqual(m.mode, 'edge')
        self.assertEqual(m.pos[2], -LIMIT[2])
        m.mode = 'home'
        for _ in range(20):
            m.advance(.02, 100, set())
        self.assertEqual(m.mode, 'stop')
        np.testing.assert_array_equal(m.pos, np.zeros(3))

    def test_auto_paths(self):
        m = Motion()
        for mode in ('sweep', 'circle'):
            m.mode = mode
            for i in range(250):
                before = m.pos.copy()
                dt = .01 if i % 2 else .02
                m.advance(dt, 100, set())
                self.assertTrue(np.all(np.abs(m.pos) <= LIMIT))
                self.assertLessEqual(np.linalg.norm(m.pos - before), dt * 100 + 1e-8)
        self.assertAlmostEqual(np.linalg.norm(m.pos), 22.)


if __name__ == '__main__':
    unittest.main()
