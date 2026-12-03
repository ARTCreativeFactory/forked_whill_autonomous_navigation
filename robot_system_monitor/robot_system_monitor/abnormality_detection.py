import math

NSEC_PER_SEC = 1_000_000_000


def finite_values(*values):
    return all(math.isfinite(value) for value in values)


def timestamp_age_sec(stamp_ns, now_ns):
    return (now_ns - stamp_ns) / NSEC_PER_SEC


def timestamp_failure_reason(stamp_ns, now_ns, timeout, previous_stamp_ns=None):
    if stamp_ns <= 0:
        return f'invalid timestamp (stamp_ns={stamp_ns})'
    if previous_stamp_ns is not None and stamp_ns <= previous_stamp_ns:
        return (
            f'timestamp did not advance '
            f'(stamp_ns={stamp_ns}, previous_ns={previous_stamp_ns})'
        )
    age = timestamp_age_sec(stamp_ns, now_ns)
    if not 0.0 <= age <= timeout:
        return f'source timestamp outside freshness window (age={age:.3f}s, limit={timeout:.3f}s)'
    return None


def reception_failure_reason(last_received, now, timeout):
    if last_received is None:
        return 'not received'
    age = now - last_received
    if not 0.0 <= age <= timeout:
        return f'reception stale (age={age:.3f}s, limit={timeout:.3f}s)'
    return None


def pose_failure_reason(pose, stamp_ns, now_ns, timeout):
    if not finite_values(*pose):
        return f'nonfinite robot pose: {pose}'
    return timestamp_failure_reason(stamp_ns, now_ns, timeout)


def diagnostic_level(status):
    level = status.level
    return int.from_bytes(level, 'little') if isinstance(level, bytes) else level


def alignment_status_failure_reason(status):
    values = {item.key: item.value for item in status.values}
    if (diagnostic_level(status) == 0
            and status.message == 'ok'
            and values.get('has_converged') == 'true'
            and values.get('map_received') == 'true'
            and values.get('initialpose_received') == 'true'):
        return None
    return (
        f'level={diagnostic_level(status)}, message={status.message!r}, '
        f'has_converged={values.get("has_converged", "missing")}, '
        f'map_received={values.get("map_received", "missing")}, '
        f'initialpose_received={values.get("initialpose_received", "missing")}'
    )


def localization_failure_reasons(last_received, last_stamp, valid, invalid_reason,
                                 now, now_ns, timeout):
    if last_received is None or last_stamp is None:
        return ['localization: /alignment_status alignment not received']
    reasons = [
        reception_failure_reason(last_received, now, timeout),
        timestamp_failure_reason(last_stamp, now_ns, timeout),
    ]
    if not valid:
        reasons.append(invalid_reason)
    return [f'localization: {reason}' for reason in reasons if reason is not None]


def costmap_geometry_failure_reason(msg, check_origin=True):
    m = msg.metadata
    cell_count = m.size_x * m.size_y
    if (msg.header.frame_id != 'odom'
            or not 0 < cell_count <= 2_000_000
            or len(msg.data) != cell_count):
        return 'invalid local costmap geometry'
    if check_origin:
        p, q = m.origin.position, m.origin.orientation
        if (not math.isfinite(m.resolution) or m.resolution <= 0
                or not finite_values(p.x, p.y, q.x, q.y, q.z, q.w)
                or max(abs(q.x), abs(q.y), abs(q.z), abs(abs(q.w)-1)) > 1e-5):
            return 'invalid local costmap origin or resolution'
    return None


def costmap_failure_reasons(msg, received, stamp_ns, now, now_ns,
                            timeout, check_origin=True):
    reason = costmap_geometry_failure_reason(msg, check_origin)
    if reason is not None:
        return [reason]
    reasons = [
        reception_failure_reason(received, now, timeout),
        timestamp_failure_reason(stamp_ns, now_ns, timeout),
    ]
    return [f'local costmap: {reason}' for reason in reasons if reason is not None]


def source_age_warning_reason(name, stamp_ns, now_ns, warning_age):
    if stamp_ns is None:
        return None
    age = timestamp_age_sec(stamp_ns, now_ns)
    if 0.0 <= age <= warning_age:
        return None
    return (
        f'{name}: source age warning '
        f'(age={age:.3f}s, limit={warning_age:.3f}s)'
    )


def progress_pose_failure_reason(pose):
    if not finite_values(*pose):
        return 'Invalid progress pose'
    return None


def pose_jump_failure_reason(travel, max_jump):
    if not math.isfinite(travel) or travel > max_jump:
        return f'Progress pose jump: {travel:.3f} m (limit={max_jump:.3f} m)'
    return None


def reference_offset_failure_reason(offset, max_offset):
    if not math.isfinite(offset) or offset > max_offset:
        return f'Progress off reference: {offset:.3f} m (limit={max_offset:.3f} m)'
    return None


def recovery_offset_failure_reason(offset, max_offset):
    if not math.isfinite(offset) or offset > max_offset:
        return (
            f'recovery pose too far from remaining reference '
            f'(offset={offset:.3f} m, limit={max_offset:.3f} m)'
        )
    return None


def waypoint_speed_failure_reason(speed, limit, tolerance):
    if not math.isfinite(speed) or speed > limit + tolerance:
        return (
            f'actual speed exceeds waypoint limit '
            f'(speed={speed:.3f} m/s, limit={limit:.3f} m/s, '
            f'tolerance={tolerance:.3f} m/s)'
        )
    return None


def recovery_attempt_failure_reason(attempts, max_attempts):
    if attempts >= max_attempts:
        return f'recovery attempts exhausted ({attempts}/{max_attempts})'
    return None