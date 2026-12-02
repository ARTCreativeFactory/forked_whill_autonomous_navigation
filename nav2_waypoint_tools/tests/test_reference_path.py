import math
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))

from reference_path import reference_segment, verify_static_path, same


class ReferencePathTest(unittest.TestCase):

    def test_interpolation(self):
        start = (0.0, 0.0, 0.0)
        target = (1.0, 0.0, 0.0)
        points = reference_segment(start, target, 0.10)

        self.assertEqual(points[0], start)
        self.assertEqual(points[-1], target)
        self.assertEqual(len(points), 11)

    def test_diagonal(self):
        points = reference_segment(
            (0.0, 0.0, 0.0),
            (1.0, 1.0, math.pi/4),
            0.10,
        )

        self.assertAlmostEqual(points[1][2], math.pi/4)

        for a, b in zip(points, points[1:]):
            self.assertLessEqual(
                math.hypot(b[0]-a[0], b[1]-a[1]),
                0.10 + 1e-9,
            )

    def test_same_position(self):
        pose = (1.0, 2.0, 0.0)
        self.assertEqual(reference_segment(pose, pose), [pose])

    def test_orientation_change(self):
        start = (1.0, 2.0, 0.0)
        target = (1.0, 2.0, math.pi/2)

        self.assertEqual(
            reference_segment(start, target),
            [start, target],
        )

    def test_invalid_resolution(self):
        for resolution in (0.0, -0.1, math.nan, math.inf):
            with self.assertRaises(ValueError):
                reference_segment(
                    (0.0, 0.0, 0.0),
                    (1.0, 0.0, 0.0),
                    resolution,
                )

    def test_nonfinite_pose(self):
        with self.assertRaises(ValueError):
            reference_segment(
                (math.nan, 0.0, 0.0),
                (1.0, 0.0, 0.0),
            )

    def test_static_clearance(self):
        calls = []

        def check(x, y, yaw, footprint, clearance, unknown):
            calls.append((x, unknown))
            return True, ''

        segments = {
            'wp001': [(0.0, 0.0, 0.0), (1.0, 0.0, 0.0)]
        }

        grid = SimpleNamespace(
            resolution=0.1,
            clearance_check=check,
        )

        verify_static_path(segments, grid, (), 0.05)

        self.assertTrue(all(unknown for _, unknown in calls))
        self.assertTrue(any(0.0 < x < 1.0 for x, _ in calls))

    def test_static_unknown_midpoint(self):
        def check(x, y, yaw, footprint, clearance, unknown):
            return not (0.4 < x < 0.6 and unknown), 'unknown'

        segments = {
            'wp001': [(0.0, 0.0, 0.0), (1.0, 0.0, 0.0)]
        }

        grid = SimpleNamespace(
            resolution=0.1,
            clearance_check=check,
        )

        with self.assertRaisesRegex(ValueError, 'unsafe between poses'):
            verify_static_path(segments, grid, (), 0.05)

    def test_parameter_comparison(self):
        self.assertTrue(same(0.009999999776482582, 0.01))
        self.assertFalse(same(0.011, 0.01))
        self.assertFalse(same(1, True))


if __name__ == '__main__':
    unittest.main()