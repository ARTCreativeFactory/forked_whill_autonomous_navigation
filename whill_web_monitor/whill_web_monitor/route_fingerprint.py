"""Read-only route telemetry. No control commands are issued here."""
import hashlib
import json


def route_fingerprint(waypoints):
    rows = []
    for w in waypoints:
        row = dict(w) if isinstance(w, dict) else vars(w)
        rows.append({
            'id': row['id'],
            'x': float(row['x']),
            'y': float(row['y']),
            'skippable': row.get('skippable', True),
            'yaw': None if row.get('yaw') is None else float(row['yaw']),
            'orientation_required': row.get('orientation_required', False),
            'wait_for_input': row.get('wait_for_input', False),
            'wait_for_input': row.get('wait_for_input', row.get('wait_time_sec', 0.0) > 0.0),
            'speed_limit_mps': None if row.get('speed_limit_mps') is None else float(row['speed_limit_mps']),
            'description': row.get('description', ''),
        })
    encoded = json.dumps(rows, sort_keys=True, ensure_ascii=False, separators=(',', ':'), allow_nan=False)
    return hashlib.sha256(encoded.encode('utf-8')).hexdigest()

