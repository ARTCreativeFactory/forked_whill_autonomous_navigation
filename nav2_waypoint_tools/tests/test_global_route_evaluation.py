import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from global_route_evaluation import evaluate_route, initial_rows, summarize
from waypoint_route_core import Route, Waypoint


class GlobalRouteTests(unittest.TestCase):
    def route(self):
        return Route(map_yaml='/tmp/map.yaml', waypoints=[
            Waypoint('wp1', 0.0, 0.0), Waypoint('wp2', 1.0, 0.0),
            Waypoint('wp3', 2.0, 0.0, skippable=False),
            Waypoint('wp4', 3.0, 0.0, skippable=False),
        ])

    def run_route(self, fail=(), unsafe=(), offset=0.0):
        route = self.route()
        rows, segments = initial_rows(route), []
        def plan(a, ya, b, yb):
            return dict(poses=[] if b.id in fail else [(a.x, a.y, ya), (b.x + offset, b.y, yb)],
                        wall_time_s=0.1, planner_time_s=0.05, reason='mock')
        evaluate_route(route, lambda w, yaw: (w.id not in unsafe, 'mock'), plan, rows, segments)
        return rows, segments, summarize(rows, segments, 0.01)

    def test_success(self):
        rows, segments, report = self.run_route()
        self.assertTrue(report['required_route_planned'])
        self.assertTrue(report['continuous_path_available'])
        self.assertTrue(report['all_waypoints_included'])
        self.assertAlmostEqual(report['segment_length_sum_m'], 3.0)
        self.assertEqual(len(segments), 3)

    def test_optional_failure_bypass(self):
        rows, segments, report = self.run_route(fail=('wp2',))
        self.assertEqual(rows[1]['status'], 'planner_skipped')
        self.assertEqual(segments[0]['from_id'], 'wp1')
        self.assertEqual(segments[0]['to_id'], 'wp3')
        self.assertTrue(report['required_route_planned'])
        self.assertFalse(report['all_waypoints_included'])

    def test_required_failure_diagnostic_only(self):
        rows, segments, report = self.run_route(fail=('wp3',))
        self.assertEqual(rows[2]['status'], 'planner_required_failed')
        self.assertEqual(segments[-1]['section'], 2)
        self.assertEqual(segments[-1]['from_id'], 'wp3')
        self.assertFalse(report['required_route_planned'])
        self.assertFalse(report['continuous_path_available'])

    def test_static_optional_failure(self):
        rows, segments, report = self.run_route(unsafe=('wp2',))
        self.assertEqual(rows[1]['status'], 'static_skipped')
        self.assertTrue(report['required_route_planned'])
        self.assertEqual(report['attempted_segments'], 2)

    def test_static_required_failure(self):
        rows, segments, report = self.run_route(unsafe=('wp3',))
        self.assertEqual(rows[2]['status'], 'static_required_failed')
        self.assertEqual(rows[3]['status'], 'diagnostic_anchor')
        self.assertFalse(report['required_route_planned'])

    def test_seam(self):
        _, _, report = self.run_route(offset=0.03)
        self.assertTrue(report['required_route_planned'])
        self.assertFalse(report['continuous_path_available'])
        self.assertAlmostEqual(report['max_same_section_seam_m'], 0.03)

    def test_timeout_leaves_partial_results(self):
        route = self.route()
        rows, segments = initial_rows(route), []
        def plan(a, ya, b, yb):
            if b.id == 'wp3':
                raise TimeoutError('mock timeout')
            return dict(poses=[(a.x, a.y, ya), (b.x, b.y, yb)], wall_time_s=0.1)
        with self.assertRaises(TimeoutError):
            evaluate_route(route, lambda w, yaw: (True, ''), plan, rows, segments)
        report = summarize(rows, segments, 0.01, 'mock timeout')
        self.assertEqual(len(segments), 1)
        self.assertEqual(rows[2]['status'], 'planning')
        self.assertEqual(rows[3]['status'], 'not_evaluated')
        self.assertFalse(report['required_route_planned'])


if __name__ == '__main__':
    unittest.main()
