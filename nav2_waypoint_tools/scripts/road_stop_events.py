"""Strict, ROS-independent mandatory road-stop event configuration."""
from dataclasses import dataclass
from pathlib import Path
import math
import time
import re

import yaml


_ID = re.compile(r'^[A-Za-z][A-Za-z0-9_-]{0,63}$')
EVENT_TYPES = {
    'stop_line': 1,
    'crosswalk_entry': 2,
    'road_crossing_entry': 3,
}


def is_operator_release_key(value):
    """Temporary operator binding; replace after the assigned review."""
    return value == b' '


class SustainedFault:
    """Track a continuous fault without turning transient loss into release."""

    def __init__(self, grace_sec):
        if not math.isfinite(grace_sec) or grace_sec <= 0.0:
            raise ValueError('Fault grace must be finite and positive')
        self.grace_sec = grace_sec
        self.since = None
        self.sustained = False

    def update(self, failed, now=None):
        now = time.monotonic() if now is None else now
        if not failed:
            recovered = self.since is not None
            self.since = None
            self.sustained = False
            return False, recovered
        if self.since is None:
            self.since = now
        newly_sustained = (
            not self.sustained and now - self.since >= self.grace_sec
        )
        self.sustained = self.sustained or newly_sustained
        return newly_sustained, False


def _point(value, field):
    if not isinstance(value, dict) or not set(value) <= {'x', 'y', 'z'}:
        raise ValueError(f'{field}: expected x/y/z point')
    if 'x' not in value or 'y' not in value:
        raise ValueError(f'{field}: x and y are required')
    result = tuple(value.get(axis, 0.0) for axis in ('x', 'y', 'z'))
    if any(type(item) not in (int, float) for item in result):
        raise ValueError(f'{field}: coordinates must be numeric')
    result = tuple(float(item) for item in result)
    if not all(math.isfinite(item) for item in result):
        raise ValueError(f'{field}: coordinates must be finite')
    return result


@dataclass(frozen=True)
class RoadStopEvent:
    event_id: str
    sequence: int
    event_type: int
    waypoint_id: str
    section_id: str
    boundary_position: tuple
    target_position: tuple
    activation_distance: float


@dataclass(frozen=True)
class RoadStopEvents:
    frame_id: str
    map_yaml: str
    events: tuple

    @property
    def waypoint_ids(self):
        return frozenset(event.waypoint_id for event in self.events)

    def for_waypoint(self, waypoint_id):
        return next(
            (event for event in self.events
             if event.waypoint_id == waypoint_id),
            None,
        )


class CommandSequenceGuard:
    """Reject stale, mismatched, replayed, or regressed controller commands."""

    def __init__(self, timeout_sec=0.5):
        if not math.isfinite(timeout_sec) or timeout_sec <= 0.0:
            raise ValueError('Invalid road-stop command timeout')
        self.timeout_ns = int(timeout_sec * 1e9)
        self.last_sequence = None

    def accept(self, mission_id, event_id, sequence, stamp_ns, now_ns,
               expected_mission_id, expected_event_id, activated_ns):
        if stamp_ns < activated_ns:
            return False
        if mission_id != expected_mission_id or event_id != expected_event_id:
            raise RuntimeError('Road-stop command identity mismatch')
        if (type(sequence) is not int or sequence < 0
                or type(stamp_ns) is not int or stamp_ns <= 0
                or now_ns < stamp_ns
                or now_ns - stamp_ns > self.timeout_ns):
            raise RuntimeError('Road-stop command is invalid or stale')
        if self.last_sequence is not None and sequence <= self.last_sequence:
            raise RuntimeError('Road-stop controller sequence regressed')
        self.last_sequence = sequence
        return True


def load_road_stop_events(file, route, expected_map_yaml):
    path = Path(file).expanduser().resolve(strict=True)
    with path.open('r', encoding='utf-8') as stream:
        data = yaml.safe_load(stream)
    if (not isinstance(data, dict)
            or set(data) != {'version', 'frame_id', 'map_yaml', 'events'}
            or data['version'] != 1
            or data['frame_id'] != 'map'
            or not isinstance(data['events'], list)):
        raise ValueError('Expected strict road-stop event version 1 document')
    actual_map = Path(data['map_yaml']).expanduser().resolve()
    expected_map = Path(expected_map_yaml).expanduser().resolve()
    if actual_map != expected_map:
        raise ValueError(
            f'Road-stop map mismatch: {actual_map} != {expected_map}'
        )

    waypoints = {waypoint.id: waypoint for waypoint in route.waypoints}
    event_ids, waypoint_ids, events = set(), set(), []
    allowed = {
        'id', 'type', 'waypoint_id', 'section_id',
        'boundary_position', 'target_position', 'activation_distance',
    }
    for sequence, row in enumerate(data['events'], start=1):
        if not isinstance(row, dict) or set(row) != allowed:
            raise ValueError('Invalid road-stop event record')
        event_id = row['id']
        waypoint_id = row['waypoint_id']
        section_id = row['section_id']
        if not all(
            isinstance(value, str) and _ID.fullmatch(value)
            for value in (event_id, waypoint_id, section_id)
        ):
            raise ValueError('Invalid road-stop event identifier')
        if event_id in event_ids or waypoint_id in waypoint_ids:
            raise ValueError('Duplicate road-stop event or waypoint')
        if row['type'] not in EVENT_TYPES:
            raise ValueError(f'{event_id}: unsupported event type')
        if waypoint_id not in waypoints:
            raise ValueError(f'{event_id}: unknown waypoint {waypoint_id}')
        waypoint = waypoints[waypoint_id]
        if waypoint.skippable:
            raise ValueError(
                f'{event_id}: mandatory stop waypoint must be non-skippable'
            )
        boundary = _point(row['boundary_position'], 'boundary_position')
        target = _point(row['target_position'], 'target_position')
        if math.hypot(target[0] - waypoint.x, target[1] - waypoint.y) > 0.01:
            raise ValueError(
                f'{event_id}: target must match its waypoint within 0.01 m'
            )
        activation = row['activation_distance']
        if (type(activation) not in (int, float)
                or not math.isfinite(activation)
                or not 0.25 <= activation <= 20.0):
            raise ValueError(f'{event_id}: invalid activation distance')
        events.append(RoadStopEvent(
            event_id=event_id,
            sequence=sequence,
            event_type=EVENT_TYPES[row['type']],
            waypoint_id=waypoint_id,
            section_id=section_id,
            boundary_position=boundary,
            target_position=target,
            activation_distance=float(activation),
        ))
        event_ids.add(event_id)
        waypoint_ids.add(waypoint_id)
    return RoadStopEvents('map', str(expected_map), tuple(events))
