import unittest
import numpy as np

from scripts.walking_support_working import footprint, clearance


class SupportGeometry(unittest.TestCase):
    def test_foot_handoffs(self):
        pads = np.array([[1,1],[1,-1],[-1,1],[-1,-1]],float)
        self.assertAlmostEqual(clearance(footprint(pads), [0,0]), 1.)
        for i, tip in enumerate(pads):
            triangle = footprint(np.delete(pads, i, axis=0))
            self.assertEqual(len(triangle), 3)
            self.assertAlmostEqual(clearance(triangle, [0,0]), 0.)
            self.assertLess(clearance(triangle, tip), 0.)
            self.assertGreater(clearance(triangle, -tip/2), 0.)

    def test_degenerate_support(self):
        for points in ([], [[1,2]], [[1,2],[2,2],[2,2],[3,2]]):
            self.assertIsNone(clearance(footprint(points), [0,0]))
