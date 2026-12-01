import json
import io
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from whill_web_monitor.http_server import MonitorHandler
from whill_web_monitor.performance import parse_performance
from whill_web_monitor.state import MonitorState


def performance_payload():
    return {
        'stamp_utc': '2026-11-25T00:00:00.000+00:00',
        'system': {'cpu_pct': 32.5, 'max_core_pct': 91.0,
                   'memory_pct': 45.2, 'memory_used_gib': 7.25},
        'processes': {
            'controller_server': {'count': 1, 'cpu_pct': 125.5, 'rss_mib': 80.0},
            'planner_server': {'count': 0, 'cpu_pct': None, 'rss_mib': None},
        },
        'topics': {
            'cmd_vel_nav': {'rate_hz': 20.0, 'max_gap_ms': 60.5, 'age_ms': 12.0},
            'odom_nav': {'rate_hz': None, 'max_gap_ms': None, 'age_ms': None},
        },
    }


class PerformanceTests(unittest.TestCase):
    def test_publisher_payload_preserves_measurements(self):
        payload = performance_payload()
        result = parse_performance(json.dumps(payload))
        self.assertEqual(result['system'], payload['system'])
        self.assertEqual(result['topics'], payload['topics'])
        self.assertEqual(result['processes']['controller_server'],
                         payload['processes']['controller_server'])
        self.assertEqual(result['processes']['planner_server']['count'], 0)
        self.assertIsNone(result['processes']['fast_lio2']['count'])

    def test_invalid_envelopes_are_rejected(self):
        for payload in ('invalid', 'null', '[]', '{}',
                        '{"system": [], "processes": {}, "topics": {}}'):
            with self.subTest(payload=payload), self.assertRaises(ValueError):
                parse_performance(payload)

    def test_invalid_values_are_json_safe_and_do_not_become_zero(self):
        payload = performance_payload()
        payload['system'].update(cpu_pct=float('nan'), max_core_pct=101,
                                 memory_pct=True, memory_used_gib=-1)
        payload['processes']['controller_server'].update(cpu_pct=float('inf'), rss_mib='bad')
        payload['processes']['planner_server'].update(cpu_pct=10, rss_mib=50)
        payload['processes']['fast_lio2'] = {'count': True, 'cpu_pct': 20}
        payload['processes']['bt_navigator'] = []
        payload['topics']['odom_nav'] = {'rate_hz': '10', 'max_gap_ms': -2, 'age_ms': False}
        result = parse_performance(json.dumps(payload))
        self.assertTrue(all(value is None for value in result['system'].values()))
        self.assertIsNone(result['processes']['controller_server']['cpu_pct'])
        self.assertIsNone(result['processes']['controller_server']['rss_mib'])
        self.assertIsNone(result['processes']['planner_server']['cpu_pct'])
        self.assertIsNone(result['processes']['fast_lio2']['count'])
        self.assertTrue(all(value is None for value in result['topics']['odom_nav'].values()))
        json.dumps(result, allow_nan=False)

    def test_performance_timeout_is_independent_and_recovers(self):
        state = MonitorState([], timeout_sec=3)
        sample = parse_performance(json.dumps(performance_payload()))
        self.assertEqual(state.snapshot()['performance_status'], 'waiting')
        self.assertIsNone(state.snapshot()['performance'])
        with patch('whill_web_monitor.state.time.monotonic', return_value=100):
            state.put('performance', sample)
            self.assertEqual(state.snapshot()['performance'], sample)
            self.assertEqual(state.snapshot()['performance_status'], 'ok')
        with patch('whill_web_monitor.state.time.monotonic', return_value=104):
            state.put('system', {'ready': True})
            snapshot = state.snapshot()
            self.assertIsNone(snapshot['performance'])
            self.assertEqual(snapshot['performance_status'], 'lost')
            self.assertTrue(snapshot['system_ready'])
            state.put('performance', sample)
            self.assertEqual(state.snapshot()['performance_status'], 'ok')

    def test_sse_serializes_performance_and_clears_expired_measurements(self):
        state = MonitorState([])
        payload = performance_payload()
        payload['system']['cpu_pct'] = float('nan')
        sample = parse_performance(json.dumps(payload))
        state.put('performance', sample)
        for expired in (False, True):
            with self.subTest(expired=expired):
                if expired:
                    state.stamps['performance'] -= 10
                handler = object.__new__(MonitorHandler)
                handler.server = SimpleNamespace(
                    state=state, stream_period=0.5,
                    client_limit=threading.BoundedSemaphore(1),
                    stopping=Mock(is_set=Mock(side_effect=[False, True])))
                handler._headers = Mock()
                handler.wfile = io.BytesIO()
                handler._events()
                lines = handler.wfile.getvalue().splitlines()
                event = next(line for line in lines if line.startswith(b'data: '))
                data = json.loads(event[len(b'data: '):])
                self.assertEqual(data['performance'], None if expired else sample)
                self.assertEqual(data['performance_status'], 'lost' if expired else 'ok')
                self.assertNotIn(b'NaN', event)
                handler._headers.assert_called_once_with(200, 'text/event-stream; charset=utf-8')
                self.assertTrue(handler.server.client_limit.acquire(blocking=False))


if __name__ == '__main__':
    unittest.main()
