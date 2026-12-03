import pathlib
import sys
from types import SimpleNamespace
from types import ModuleType
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / 'scripts'))

# The workspace interface package may not have been rebuilt yet.  These tests
# exercise ROS-independent client state and do not instantiate interface types.
messages = ModuleType('navigation_interfaces.msg')
services = ModuleType('navigation_interfaces.srv')
for name in ('StopControlCommand', 'StopEvent', 'StopTarget'):
    setattr(messages, name, type(name, (), {}))
for name in ('AuthorizeStop', 'ConfirmStopResume'):
    setattr(services, name, type(name, (), {}))
sys.modules['navigation_interfaces.msg'] = messages
sys.modules['navigation_interfaces.srv'] = services

from road_stop_client import RoadStopClient, command_expiry  # noqa: E402


class RoadStopClientStateTest(unittest.TestCase):
    def test_command_expiry_includes_source_age(self):
        self.assertAlmostEqual(
            command_expiry(10.0, 0.49, 0.5), 10.01
        )
        with self.assertRaisesRegex(RuntimeError, 'stale'):
            command_expiry(10.0, 0.5, 0.5)

    def test_confirmed_event_cannot_reactivate(self):
        event = SimpleNamespace(event_id='stop001')
        client = RoadStopClient.__new__(RoadStopClient)
        client.events = SimpleNamespace(
            for_waypoint=lambda waypoint_id: event
            if waypoint_id == 'wp001' else None
        )
        client.completed_event_ids = set()
        self.assertIs(client.event_for_waypoint('wp001'), event)
        client.completed_event_ids.add('stop001')
        self.assertIsNone(client.event_for_waypoint('wp001'))

    def test_expired_command_is_rechecked(self):
        client = RoadStopClient.__new__(RoadStopClient)
        client.fault = None
        client.command_expires_at = 9.0
        from unittest.mock import patch
        with patch('road_stop_client.time.monotonic', return_value=10.0):
            with self.assertRaisesRegex(RuntimeError, 'timed out'):
                client._validate_command()


if __name__ == '__main__':
    unittest.main()
