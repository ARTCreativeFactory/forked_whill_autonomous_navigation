"""Thread-safe monitor state with explicit freshness and event sequencing."""
from copy import deepcopy
import math
import threading
import time

from .route_fingerprint import route_fingerprint


class MonitorState:
    def __init__(self, route, timeout_sec=3.0):
        self._lock = threading.RLock()
        self.timeout = float(timeout_sec)
        self.route = route
        self.values = {}
        self.stamps = {}
        self.mission_id = None
        self.mission_seq = -1
        self.route_hash = route_fingerprint(route) if route and all('x' in w and 'y' in w for w in route) else None
        self.route_ids = {w['id'] for w in route}
        self.route_status_id = None
        self.route_status_seq = -1
        self.retired_status_ids = set()

    def _initial_mission(self):
        return {'phase': 'unknown', 'total': None, 'reached': None,
                'skipped': None, 'current': None, 'next': None, 'reason': None}

    def put(self, key, value):
        with self._lock:
            self.values[key] = deepcopy(value)
            self.stamps[key] = time.monotonic()

    def waypoint_event(self, data):
        if not isinstance(data, dict):
            return False
        mission_id, seq, event = data.get('mission_id'), data.get('sequence'), data.get('event')
        if (not isinstance(mission_id, str) or not mission_id or type(seq) is not int
                or seq < 1 or not isinstance(event, str)):
            return False
        with self._lock:
            if mission_id == self.mission_id and seq <= self.mission_seq:
                return False
            self.mission_id, self.mission_seq = mission_id, seq
            self.put('waypoint_event', {'mission_id': mission_id, 'sequence': seq, 'event': event,
                     **{k: data.get(k) for k in ('waypoint_id', 'reason')
                        if isinstance(data.get(k), str)}})
            return True

    def route_status(self, data):
        phases = {'preflight', 'planning', 'navigating', 'retrying',
                  'aligning', 'stopping', 'safe_hold',
                  'at_waypoint', 'waiting', 'applying_speed', 'finalizing',
                  'completed', 'aborted', 'safety_warning'}
        if not isinstance(data, dict) or data.get('schema_version') != 2:
            return False
        mission_id, seq, phase = data.get('mission_id'), data.get('sequence'), data.get('phase')
        total, reached, skipped = (data.get(k) for k in ('total', 'reached', 'skipped'))
        digest = data.get('route_hash')
        if (not isinstance(mission_id, str) or not 0 < len(mission_id) <= 128
                or type(seq) is not int or seq < 1 or not isinstance(phase, str) or phase not in phases
                or any(type(v) is not int or v < 0 for v in (total, reached, skipped))
                or total > 1000 or reached + skipped > total
                or not isinstance(digest, str) or len(digest) != 64
                or any(c not in '0123456789abcdef' for c in digest)):
            return False
        safe = {'phase': phase, 'total': total, 'reached': reached, 'skipped': skipped,
                'mission_id': mission_id, 'sequence': seq, 'route_hash': digest}
        for key in ('current', 'next', 'reason'):
            value = data.get(key)
            if value is not None and (not isinstance(value, str) or len(value) > (200 if key == 'reason' else 48)):
                return False
            safe[key] = value
        wait = data.get('wait_for_input')
        if wait is not None and type(wait) is not bool:
            return False
        safe['wait_for_input'] = wait
        speed = data.get('speed_limit_mps')
        if speed is not None and (
                type(speed) not in (float, int)
                or not math.isfinite(speed) or speed < 0):
            return False
        safe['speed_limit_mps'] = speed
        safe['route_match'] = None if not self.route_hash else digest == self.route_hash
        if safe['route_match'] and (total != len(self.route) or any(safe[k] is not None and safe[k] not in self.route_ids for k in ('current', 'next'))):
            safe['route_match'] = False
        with self._lock:
            if mission_id in self.retired_status_ids:
                return False
            if mission_id == self.route_status_id and seq <= self.route_status_seq:
                return False
            if mission_id != self.route_status_id:
                if self.route_status_id is not None:
                    self.retired_status_ids.add(self.route_status_id)
                    for key in ('saved_global_route', 'saved_global_segment'):
                        self.values.pop(key, None)
                        self.stamps.pop(key, None)
                self.route_status_id = mission_id
            self.route_status_seq = seq
            self.put('route_status', safe)
        return True

    def velocity_command_status(self, data):
        if not isinstance(data, dict) or data.get('schema_version') != 1:
            return False
        bool_keys = ('route_hold', 'route_valid', 'localization_valid', 'command_valid', 'inhibited')
        number_keys = ('route_speed_limit_mps', 'forward_limit_mps', 'reverse_limit_mps', 'output_linear_mps', 'output_angular_rps')
        if any(type(data.get(k)) is not bool for k in bool_keys):
            return False
        if any(type(data.get(k)) not in (int, float) or not math.isfinite(data[k]) for k in number_keys):
            return False
        if any(data[k] < 0 for k in number_keys[:3]):
            return False
        result = {k: data[k] for k in (*bool_keys, *number_keys)}
        result['safety_latched'] = data.get('safety_latched') if type(data.get('safety_latched')) is bool else None
        result['route_session'] = data.get('route_session') if isinstance(data.get('route_session'), str) else None
        result['route_sequence'] = data.get('route_sequence') if type(data.get('route_sequence')) is int else None
        self.put('velocity_command', result)
        return True

    def mission_snapshot(self, now):
        # Caller holds the lock. Only the runner's periodic status defines progress.
        status = self.values.get('route_status')
        if status is None:
            result = self._initial_mission()
            result['source'] = 'unavailable'
            result['route_match'] = None
            return result
        result = deepcopy(status)
        age = now - self.stamps['route_status']
        result['source'] = 'live' if age <= self.timeout else 'lost'
        if result['route_match'] is False:
            result.update(current=None, next=None)
        if age > self.timeout:
            if result['phase'] in ('completed', 'aborted', 'safety_warning'):
                result['source'] = 'last_terminal'
            else:
                result.update(phase='unknown', total=None, reached=None, skipped=None, reason=None)
            result.update(current=None, next=None, wait_for_input=None, speed_limit_mps=None)
        return result

    def snapshot(self):
        with self._lock:
            now = time.monotonic()
            def recent(key):
                if key not in self.values or now - self.stamps.get(key, -1e10) > self.timeout:
                    return None
                return deepcopy(self.values[key])

            status = recent('system')
            performance = recent('performance')
            whill = {'state': 'unknown'}
            localization = {'state': 'unknown'}
            nav2 = {'state': 'unknown'}
            sensors = {name: 'unknown' for name in
                       ('ouster', 'urg_front', 'urg_left', 'urg_right', 'ouster_obstacles', 'ouster_clearing', 'odom')}
            if status:
                for name, value in status.get('feeds', {}).items():
                    if name in sensors and value in ('ok', 'waiting', 'lost'):
                        sensors[name] = value
                if status.get('whill'):
                    whill = {**whill, **status['whill']}
                if status.get('localization'):
                    localization = status['localization']
                nav2 = status.get('nav2', nav2)
            mission = self.mission_snapshot(now)
            # Saved paths are event-like, not periodic. Show last received path only
            # while runner telemetry is live; they have no mission ID in NavPath.
            live = mission['source'] == 'live' and mission['phase'] not in ('completed', 'aborted', 'safety_warning')
            return {
                'timestamp': time.time(),
                'health': recent('health'),
                'safety': recent('safety'),
                'waypoint_event': recent('waypoint_event'),
                'saved_global_route': deepcopy(self.values.get('saved_global_route', [])) if live else [],
                'saved_global_segment': deepcopy(self.values.get('saved_global_segment', [])) if live else [],
                'system_ready': status.get('ready') if status else None,
                'whill': whill,
                'localization': localization,
                'nav2': nav2,
                'sensors': sensors,
                'pose': recent('pose'),
                'velocity': recent('velocity'),
                'plan': recent('plan') or [],
                'costmap': recent('costmap'),
                'mission': mission,
                'speed_limit': recent('speed_limit'),
                'velocity_command': recent('velocity_command'),
                'status_available': status is not None,
                'performance': performance,
                'performance_status': ('ok' if performance is not None else
                                       'lost' if 'performance' in self.stamps else 'waiting'),
            }


def finite_float(value):
    try:
        number = float(value)
    except (TypeError, ValueError, OverflowError):
        return None
    return number if math.isfinite(number) else None
