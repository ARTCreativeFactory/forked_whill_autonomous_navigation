import sys
from pathlib import Path
from types import SimpleNamespace
import unittest
import math

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))

from mission_route import sections  # noqa: E402
from road_stop_events import (  # noqa: E402
    CommandSequenceGuard,
    SustainedFault,
    is_operator_release_key,
    load_road_stop_events,
)


def waypoint(name, x, skippable=False):
    return SimpleNamespace(
        id=name,
        x=x,
        y=0.0,
        skippable=skippable,
        wait_time_sec=0.0,
        orientation_required=False,
        speed_limit_mps=None,
    )


class RoadStopEventsTest(unittest.TestCase):
    def setUp(self):
        self.directory = Path(self._testMethodName)
        self.directory.mkdir()
        self.map_file = (self.directory / 'map.yaml').resolve()
        self.map_file.write_text('image: map.pgm\n', encoding='utf-8')
        self.route = SimpleNamespace(waypoints=[
            waypoint('wp001', 0.0),
            waypoint('wp002', 1.0),
            waypoint('wp003', 2.0),
        ])

    def tearDown(self):
        for path in self.directory.iterdir():
            path.unlink()
        self.directory.rmdir()

    def write_events(self, **changes):
        event = {
            'id': 'stop001',
            'type': 'stop_line',
            'waypoint_id': 'wp002',
            'section_id': 'section001',
            'boundary_position': {'x': 1.8, 'y': 0.0, 'z': 0.0},
            'target_position': {'x': 1.0, 'y': 0.0, 'z': 0.0},
            'activation_distance': 5.0,
        }
        event.update(changes)
        document = {
            'version': 1,
            'frame_id': 'map',
            'map_yaml': str(self.map_file),
            'events': [event],
        }
        output = self.directory / 'stops.yaml'
        output.write_text(yaml.safe_dump(document), encoding='utf-8')
        return output

    def test_load_and_split_section(self):
        config = load_road_stop_events(
            self.write_events(), self.route, self.map_file
        )
        self.assertEqual(config.events[0].sequence, 1)
        paths = {
            'wp001': [(0.0, 0.0, 0.0)],
            'wp002': [(0.0, 0.0, 0.0), (1.0, 0.0, 0.0)],
            'wp003': [(1.0, 0.0, 0.0), (2.0, 0.0, 0.0)],
        }
        mission = sections(
            self.route.waypoints, paths, config.waypoint_ids
        )
        self.assertEqual(
            [[mark.id for mark, _index in section.marks]
             for section in mission],
            [['wp001', 'wp002'], ['wp003']],
        )

    def test_reject_optional_or_moved_target(self):
        self.route.waypoints[1].skippable = True
        with self.assertRaisesRegex(ValueError, 'non-skippable'):
            load_road_stop_events(
                self.write_events(), self.route, self.map_file
            )
        self.route.waypoints[1].skippable = False
        with self.assertRaisesRegex(ValueError, 'must match'):
            load_road_stop_events(
                self.write_events(
                    target_position={'x': 1.02, 'y': 0.0, 'z': 0.0}
                ),
                self.route,
                self.map_file,
            )

    def test_command_sequence_guard(self):
        guard = CommandSequenceGuard(0.5)
        self.assertTrue(guard.accept(
            'mission', 'stop001', 10, 1_100_000_000, 1_200_000_000,
            'mission', 'stop001', 1_000_000_000,
        ))
        with self.assertRaisesRegex(RuntimeError, 'regressed'):
            guard.accept(
                'mission', 'stop001', 10,
                1_200_000_000, 1_300_000_000,
                'mission', 'stop001', 1_000_000_000,
            )
        with self.assertRaisesRegex(RuntimeError, 'identity'):
            CommandSequenceGuard().accept(
                'other', 'stop001', 1,
                1_100_000_000, 1_200_000_000,
                'mission', 'stop001', 1_000_000_000,
            )
        fresh = CommandSequenceGuard()
        self.assertFalse(fresh.accept(
            'old', 'old', 1, 900_000_000, 1_100_000_000,
            'mission', 'stop001', 1_000_000_000,
        ))
        with self.assertRaisesRegex(RuntimeError, 'stale'):
            fresh.accept(
                'mission', 'stop001', 2,
                1_100_000_000, 1_700_000_001,
                'mission', 'stop001', 1_000_000_000,
            )

    def test_temporary_operator_release_key_is_space_only(self):
        self.assertTrue(is_operator_release_key(b' '))
        for value in (b'g', b'\n', b'\x1b', b'', ' '):
            with self.subTest(value=value):
                self.assertFalse(is_operator_release_key(value))

    def test_wheel_fault_becomes_sustained_and_recovers(self):
        fault = SustainedFault(5.0)
        self.assertEqual(fault.update(True, now=10.0), (False, False))
        self.assertEqual(fault.update(True, now=14.999), (False, False))
        self.assertEqual(fault.update(True, now=15.0), (True, False))
        self.assertEqual(fault.update(True, now=20.0), (False, False))
        self.assertEqual(fault.update(False, now=20.1), (False, True))
        self.assertEqual(fault.update(False, now=20.2), (False, False))

    def test_wheel_fault_grace_must_be_positive(self):
        for value in (0.0, -1.0, math.inf, math.nan):
            with self.subTest(value=value), self.assertRaises(ValueError):
                SustainedFault(value)


if __name__ == '__main__':
    unittest.main()
