"""Check the new planner without requiring the simulator."""
import unittest

import numpy as np

from scripts.torque_gait_working import commands, targets, PERIOD, SEQUENCE, SIDE, WEIGHTS


class TorqueGait(unittest.TestCase):
    def test_smooth_handoffs(self):
        def joints(t):
            q, theta, _ = commands(t)
            return np.r_[q.ravel(), theta]

        h = .00001*PERIOD
        for step in (0, .5, 1, 2, 3, 4, 5):
            t = 5 + step*PERIOD
            a, b, c = (joints(t+s) for s in (-h, 0., h))
            self.assertLess(np.max(abs(c-a)), .0001)
            self.assertLess(np.max(abs(c-2*b+a))/h, .0001)
            jump = joints(t+2*h)-2*c+2*a-joints(t-2*h)
            self.assertLess(np.max(abs(jump))/h**2, .01)
            if step>=1:
                self.assertGreater(np.linalg.norm(c-a)/(2*h), .01)

    def test_inverse_solution(self):
        for t in np.linspace(5, 17, 481):
            q, theta, swing = commands(t)
            goal, _ = targets(t)
            angles = np.column_stack((np.zeros(4), q.cumsum(axis=1)))
            depth = np.sin(angles) @ WEIGHTS
            inferred = np.column_stack((depth*np.sin(theta), SIDE*(np.cos(angles) @ WEIGHTS),
                                        -depth*np.cos(theta)))
            np.testing.assert_allclose(inferred, goal, atol=1e-7)
            self.assertLess(np.max(np.abs(q)), np.deg2rad(30))
            self.assertLess(np.max(np.abs(theta)), np.deg2rad(65))

    def test_stride(self):
        for i, foot in enumerate(SEQUENCE):
            self.assertEqual(commands(5+PERIOD*(i+.5))[2], foot)
        for t in np.linspace(5+PERIOD/2, 5+4.5*PERIOD, 49):
            np.testing.assert_allclose(targets(t)[0], targets(t+4*PERIOD)[0], atol=1e-12)
        np.testing.assert_allclose(commands(5)[0], commands(5.000001)[0], atol=1e-10)
