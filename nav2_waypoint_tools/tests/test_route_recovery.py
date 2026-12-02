import math
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from route_recovery import may_skip, observed_goal_blocked, planar_transform
from mission_route import Progress, Section, append_path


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
        progress = Progress(Section(self.points, []), tolerance=0.15)
        for x in (0.0, 0.2, 0.4, 0.6, 0.8, 1.05):
            progress.update((x, 0.2, 0.0))
        self.assertEqual(progress.suffix(), self.points[10:])
        self.assertEqual(self.points, [(i/10, 0.0, 0.0) for i in range(21)])

    def test_offset_rejected(self):
        progress = Progress(Section(self.points, []), tolerance=0.15, max_offset=0.5)
        for y in (0.0, 0.2, 0.4):
            progress.update((0.0, y, 0.0))
        with self.assertRaisesRegex(RuntimeError, 'off reference'):
            progress.update((0.0, 0.7, 0.0))

    def test_crossing_does_not_jump_to_later_segment(self):
        points = self.points + [(1.0, 0.0, math.pi)]
        progress = Progress(Section(points, []), tolerance=0.15)
        for x in (0.0, 0.2, 0.4, 0.6, 0.8, 1.0):
            progress.update((x, 0.0, 0.0))
        self.assertAlmostEqual(progress.arc, 1.0)
        self.assertIn((2.0, 0.0, 0.0), progress.suffix())
        self.assertEqual(progress.suffix()[-1], (1.0, 0.0, math.pi))

    def test_join_keeps_original_order_and_goal(self):
        following = [(2.0, 0.0, 0.0), (2.1, 0.0, 0.0), (2.2, 0.0, 0.0)]
        joined = self.points[10:]
        append_path(joined, following)
        self.assertEqual(joined, self.points[10:]+following[1:])

    def test_join_keeps_rotation_and_rejects_gap(self):
        following = [(2.0, 0.0, 1.0), (2.1, 0.0, 1.0)]
        joined = list(self.points)
        append_path(joined, following)
        self.assertEqual(joined, self.points+following)
        disconnected = list(self.points)
        with self.assertRaisesRegex(ValueError, 'Discontinuous'):
            append_path(disconnected, [(2.1, 0.0, 0.0), (2.2, 0.0, 0.0)])
        self.assertEqual(disconnected, self.points)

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
        for value in (math.nan, math.inf, -math.inf):
            for axis in range(3):
                pose = [0.0, 0.0, 0.0]
                pose[axis] = value
                progress = Progress(Section(self.points, []), tolerance=0.15)
                with self.subTest(value=value, axis=axis):
                    with self.assertRaisesRegex(RuntimeError, 'Invalid progress pose'):
                        progress.update(pose)


if __name__ == '__main__':
    unittest.main()
