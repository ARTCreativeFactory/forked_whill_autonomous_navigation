import math
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from route_recovery import join_paths, may_skip, observed_goal_blocked, planar_transform, remaining_path


class RouteRecoveryTest(unittest.TestCase):
    def setUp(self):
        self.w = SimpleNamespace(skippable=True, orientation_required=False, wait_for_input=False, speed_limit_mps=None)
        self.points = [(i/10, 0.0, 0.0) for i in range(21)]

    def test_skip_optional_blocked(self):
        self.assertTrue(may_skip(self.w, 0, 3, True))
        self.assertFalse(may_skip(self.w, 0, 3, False))

    def test_protected_points(self):
        for key, value in [('skippable', False), ('orientation_required', True), ('wait_for_input', True), ('speed_limit_mps', 0.1)]:
            w = SimpleNamespace(**{**vars(self.w), key: value})
            self.assertFalse(may_skip(w, 0, 3, True))

    def test_skip_limit(self):
        self.assertFalse(may_skip(self.w, 3, 3, True))
        self.assertFalse(may_skip(self.w, 0, 0, True))

    def test_suffix_no_new_points(self):
        self.assertEqual(remaining_path(self.points, (1.0, 0.2, 0.0)), self.points[10:])

    def test_offset_rejected(self):
        with self.assertRaisesRegex(RuntimeError, 'too far'):
            remaining_path(self.points, (1.0, 0.7, 0.0))

    def test_crossing_rejected(self):
        points = self.points + [(1.0, 0.0, math.pi)]
        with self.assertRaisesRegex(RuntimeError, 'Ambiguous'):
            remaining_path(points, (1.0, 0.0, 0.0))

    def test_join_keeps_original_order_and_goal(self):
        following = [(2.0, 0.0, 0.0), (2.1, 0.0, 0.0), (2.2, 0.0, 0.0)]
        self.assertEqual(join_paths(self.points[10:], following), self.points[10:]+following[1:])

    def test_join_keeps_rotation_and_rejects_gap(self):
        following = [(2.0, 0.0, 1.0), (2.1, 0.0, 1.0)]
        self.assertEqual(join_paths(self.points, following), self.points+following)
        with self.assertRaisesRegex(RuntimeError, 'discontinuous'):
            join_paths(self.points, [(2.1, 0.0, 0.0), (2.2, 0.0, 0.0)])

    def test_transform(self):
        actual = planar_transform((1.0, 0.0, 0.0), (2.0, 3.0), math.pi/2)
        for a, b in zip(actual, (2.0, 4.0, math.pi/2)):
            self.assertAlmostEqual(a, b)

    def test_only_positive_obstacle_evidence(self):
        free = SimpleNamespace(clearance_check=lambda *a: (True, ''))
        target = (0.0, 0.0, 0.0)
        for reason, expected in [('車体または追加余裕が障害物に接触', True), ('車体または追加余裕が地図範囲外', False), ('車体または追加余裕が未知領域に接触', False)]:
            blocked = SimpleNamespace(clearance_check=lambda *a: (False, reason))
            self.assertEqual(observed_goal_blocked(free, blocked, target, target, (), 0.05), expected)
            self.assertFalse(observed_goal_blocked(blocked, blocked, target, target, (), 0.05))
        self.assertFalse(observed_goal_blocked(free, free, target, target, (), 0.05))

    def test_nonfinite_pose_rejected(self):
        with self.assertRaises(RuntimeError):
            remaining_path(self.points, (float('nan'), 0.0, 0.0))


if __name__ == '__main__':
    unittest.main()
