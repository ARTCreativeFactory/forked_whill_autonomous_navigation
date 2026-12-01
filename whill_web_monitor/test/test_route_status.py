import tempfile
import time
import unittest
from pathlib import Path

import yaml
from whill_web_monitor.core import load_route
from whill_web_monitor.route_fingerprint import route_fingerprint
from whill_web_monitor.state import MonitorState


def points():
    return [{'id': 'wp001', 'x': 0., 'y': 1., 'skippable': False,
             'wait_time_sec': 5., 'speed_limit_mps': .15},
            {'id': 'wp002', 'x': 2., 'y': 3., 'skippable': False}]


def status(rows, seq=1, phase='waiting', mission_id='a'):
    return {'schema_version': 1, 'mission_id': mission_id, 'sequence': seq,
            'route_hash': route_fingerprint(rows), 'phase': phase, 'total': len(rows),
            'reached': 1, 'skipped': 0, 'current': 'wp001', 'next': 'wp002',
            'wait_time_sec': 5., 'wait_remaining_sec': 3., 'speed_limit_mps': .25}


class RouteStatusTests(unittest.TestCase):
    def test_version2_and_large_route(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            file = root/'route.yaml'
            rows = points() + [{'id': f'wp{i:03d}', 'x': float(i), 'y': 0.} for i in range(3, 468)]
            data = {'version': 2, 'frame_id': 'map', 'map_yaml': str(root/'map.yaml'), 'waypoints': rows}
            file.write_text(yaml.safe_dump(data))
            route = load_route(file, root/'map.yaml')
            self.assertEqual(len(route), 467)
            self.assertEqual(route[0]['wait_time_sec'], 5.)
            self.assertEqual(route[0]['speed_limit_mps'], .15)
            self.assertEqual(route_fingerprint(rows), route_fingerprint(route))
            rows[0]['skippable'] = True
            file.write_text(yaml.safe_dump(data))
            with self.assertRaises(ValueError):
                load_route(file, root/'map.yaml')

    def test_mid_mission_and_freshness(self):
        rows = points()
        monitor = MonitorState(rows, timeout_sec=1)
        self.assertTrue(monitor.route_status(status(rows, 10)))
        mission = monitor.snapshot()['mission']
        self.assertEqual(mission['phase'], 'waiting')
        self.assertEqual(mission['current'], 'wp001')
        self.assertEqual(mission['next'], 'wp002')
        self.assertEqual(mission['wait_remaining_sec'], 3.)
        self.assertEqual(mission['source'], 'live')
        self.assertFalse(monitor.route_status(status(rows, 9)))
        monitor.stamps['route_status'] = time.monotonic()-2
        mission = monitor.snapshot()['mission']
        self.assertEqual(mission['phase'], 'unknown')
        self.assertIsNone(mission['wait_remaining_sec'])
        self.assertIsNone(mission['current'])

    def test_mismatch_and_terminal(self):
        rows = points()
        monitor = MonitorState(rows, timeout_sec=1)
        wrong = points()
        wrong[0]['x'] = 9.
        self.assertTrue(monitor.route_status(status(wrong)))
        self.assertFalse(monitor.snapshot()['mission']['route_match'])
        self.assertIsNone(monitor.snapshot()['mission']['current'])
        self.assertTrue(monitor.route_status(status(rows, 1, 'aborted', 'b')))
        self.assertFalse(monitor.route_status(status(wrong, 2, mission_id='a')))
        monitor.stamps['route_status'] -= 2
        result = monitor.snapshot()['mission']
        self.assertEqual(result['source'], 'last_terminal')
        self.assertEqual(result['phase'], 'aborted')

    def test_watchdog_stale_and_invalid(self):
        monitor = MonitorState(points(), timeout_sec=1)
        data = {'schema_version': 1, 'route_hold': True, 'route_valid': True,
                'localization_valid': True, 'command_valid': False, 'inhibited': True,
                'route_speed_limit_mps': .15, 'forward_limit_mps': .15, 'reverse_limit_mps': .1,
                'output_linear_mps': 0., 'output_angular_rps': 0.}
        self.assertTrue(monitor.velocity_command_status(data))
        self.assertTrue(monitor.snapshot()['velocity_command']['route_hold'])
        self.assertFalse(monitor.velocity_command_status(dict(data, output_linear_mps=float('nan'))))
        monitor.stamps['velocity_command'] -= 2
        self.assertIsNone(monitor.snapshot()['velocity_command'])

    def test_legacy_event_is_not_progress(self):
        monitor = MonitorState([])
        self.assertTrue(monitor.waypoint_event({'mission_id':'legacy','sequence':1,'event':'started'}))
        self.assertEqual(monitor.snapshot()['mission']['source'], 'unavailable')
        self.assertIsNone(monitor.snapshot()['mission']['current'])


if __name__ == '__main__':
    unittest.main()
