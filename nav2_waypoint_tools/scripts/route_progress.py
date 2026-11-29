"""Read-only route telemetry. No control commands are issued here."""
import hashlib
import json
import time


def route_fingerprint(waypoints):
    rows = []
    for w in waypoints:
        row = dict(w) if isinstance(w, dict) else vars(w)
        rows.append({
            'id': row['id'], 'x': float(row['x']), 'y': float(row['y']),
            'skippable': row.get('skippable', True),
            'yaw': None if row.get('yaw') is None else float(row['yaw']),
            'orientation_required': row.get('orientation_required', False),
            'wait_time_sec': float(row.get('wait_time_sec', 0.0)),
            'speed_limit_mps': None if row.get('speed_limit_mps') is None else float(row['speed_limit_mps']),
            'description': row.get('description', ''),
        })
    encoded = json.dumps(rows, sort_keys=True, ensure_ascii=False, separators=(',', ':'), allow_nan=False)
    return hashlib.sha256(encoded.encode('utf-8')).hexdigest()


class RouteProgress:
    def __init__(self, mission_id, waypoints):
        self.mission_id = mission_id
        self.ids = [w.id for w in waypoints]
        self.points = {w.id: w for w in waypoints}
        self.route_hash = route_fingerprint(waypoints)
        self.phase = 'preflight'
        self.current = None
        self.reached = set()
        self.skipped = set()
        self.wait_deadline = None
        self.speed_limit = None
        self.reason = None
        self.sequence = 0

    def set_phase(self, phase, waypoint_id=None, wait_deadline=None):
        self.phase = phase
        if waypoint_id is not None:
            self.current = waypoint_id
        self.wait_deadline = wait_deadline

    def event(self, event, waypoint_id=None, reason=None):
        if waypoint_id is not None:
            self.current = waypoint_id
        if event == 'reached':
            self.reached.add(waypoint_id)
        elif event == 'skipped':
            self.skipped.add(waypoint_id)
        elif event == 'speed_changed':
            self.speed_limit = float(reason)
        phases = {'started': 'planning', 'reached': 'at_waypoint', 'skipped': 'planning',
                  'retrying': 'retrying', 'waiting': 'waiting', 'wait_completed': 'at_waypoint',
                  'speed_changed': 'at_waypoint', 'completed': 'completed',
                  'aborted': 'aborted', 'safety_warning': 'safety_warning'}
        self.set_phase(phases[event])
        if event == 'completed':
            self.current = None
        self.reason = str(reason)[:200] if event in ('aborted', 'safety_warning') and reason is not None else None

    def snapshot(self):
        self.sequence += 1
        index = self.ids.index(self.current) + 1 if self.current in self.points else 0
        point = self.points.get(self.current)
        remaining = None if self.wait_deadline is None else max(0.0, self.wait_deadline - time.monotonic())
        return {'schema_version': 1, 'mission_id': self.mission_id, 'sequence': self.sequence,
                'route_hash': self.route_hash, 'phase': self.phase, 'total': len(self.ids),
                'reached': len(self.reached), 'skipped': len(self.skipped), 'current': self.current,
                'next': self.ids[index] if index < len(self.ids) and self.phase not in ('completed', 'aborted', 'safety_warning') else None,
                'wait_time_sec': point.wait_time_sec if point is not None else None,
                'wait_remaining_sec': remaining, 'speed_limit_mps': self.speed_limit,
                'reason': self.reason}
