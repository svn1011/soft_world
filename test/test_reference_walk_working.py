"""Numerical checks for the kinematic preview, independent of Isaac Sim."""
import unittest

import numpy as np

from scripts.reference_walk_working import ORDER, STEP, calibration_pose, pose


def sample(t):
    return np.array(list(pose(t).values()))


class ReferenceWalk(unittest.TestCase):
    def test_disc_handoffs(self):
        h = .0001
        for t in range(2, 27, 3):
            left, mid, right = (sample(s) for s in (t-h, t, t+h))
            self.assertLess(np.max(abs(right-left)), .0001)
            self.assertLess(np.max(abs(right-2*mid+left))/h, .0001)
            jump = sample(t+2*h)-2*right+2*left-sample(t-2*h)
            self.assertLess(np.max(abs(jump))/h**2, .01)

    def test_stride_and_stance(self):
        for i, leg in enumerate(ORDER):
            start = 14+3*i
            a, b, c = (pose(start+s) for s in (0, 1.5, 3))
            for name in ORDER:
                tip = a[name][0][-1]
                stride = STEP if name == leg else 0.
                height = .018 if name == leg else 0.
                np.testing.assert_allclose(b[name][0][-1]-tip, [stride/2, 0, height], atol=1e-10)
                np.testing.assert_allclose(c[name][0][-1]-tip, [stride, 0, 0], atol=1e-10)

    def test_dynamic_calibration(self):
        a, b = (calibration_pose(t)["Body"][0].mean(0) for t in (11, 12))
        self.assertAlmostEqual(np.linalg.norm((b-a)[:2]), .0250371619)
