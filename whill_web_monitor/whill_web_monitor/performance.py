"""Validate the lightweight /system/performance JSON for browser delivery."""
import json

from .state import finite_float


PROCESS_NAMES = (
    'controller_server', 'planner_server', 'bt_navigator', 'fast_lio2',
    'lidar_localization', 'ouster_driver', 'ouster_obstacle_filter',
    'urg_front_obstacle_filter', 'urg_side_obstacle_filter', 'velocity_command_manager',
    'ekf_filter_node', 'wheel_odometry', 'imu_filter', 'waypoint_route_runner',
)


def parse_performance(payload):
    data = json.loads(payload)
    if not isinstance(data, dict) or not all(
            isinstance(data.get(key), dict) for key in ('system', 'processes', 'topics')):
        raise ValueError('Expected system, processes and topics objects')

    def number(value, maximum=None):
        if type(value) not in (int, float):
            return None
        value = finite_float(value)
        if value is None or value < 0 or (maximum is not None and value > maximum):
            return None
        return value

    system = data['system']
    result = {
        'system': {key: number(system.get(key), 100 if key.endswith('_pct') else None)
                   for key in ('cpu_pct', 'max_core_pct', 'memory_pct', 'memory_used_gib')},
        'processes': {},
        'topics': {},
    }
    for name in PROCESS_NAMES:
        proc = data['processes'].get(name)
        proc = proc if isinstance(proc, dict) else {}
        count = proc.get('count')
        count = count if type(count) is int and count >= 0 else None
        result['processes'][name] = {
            'count': count,
            # Process CPU may exceed 100% when multiple cores are in use.
            'cpu_pct': number(proc.get('cpu_pct')) if count else None,
            'rss_mib': number(proc.get('rss_mib')) if count else None,
        }
    states = {'ok', 'waiting', 'lost', 'warning', 'inactive', 'disabled', 'event', 'conditional', 'unavailable', 'missing'}
    for name, topic in list(data['topics'].items())[:128]:
        if not isinstance(name, str) or not 0 < len(name) <= 160 or not isinstance(topic, dict):
            continue
        row = {key: number(topic.get(key)) for key in ('rate_hz', 'max_gap_ms', 'age_ms')}
        for key in ('delay_ms', 'max_delay_ms'):
            if key in topic:
                value = topic[key]
                row[key] = finite_float(value) if type(value) in (int, float) else None
        for key in ('stamp_age_ms', 'expected_hz', 'timeout_sec'):
            if key in topic:
                row[key] = number(topic[key])
        for key in ('topic', 'group', 'source'):
            value = topic.get(key)
            if isinstance(value, str) and 0 < len(value) <= 160:
                row[key] = value
        if 'state' in topic:
            state = topic['state']
            row['state'] = state if isinstance(state, str) and state in states else 'unavailable'
        result['topics'][name] = row
    return result
