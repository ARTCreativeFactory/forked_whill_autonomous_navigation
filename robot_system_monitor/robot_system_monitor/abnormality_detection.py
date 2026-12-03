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


def urg_failure_reasons(statuses, last_received, now, timeout):
    if last_received is None:
        return ['URG: /urg_obstacle_filter/status not received']
    reasons = []
    reason = reception_failure_reason(last_received, now, timeout)
    if reason is not None:
        reasons.append(f'URG: {reason}')
    for side in ('left', 'right'):
        status = statuses.get(side)
        if status is None:
            reasons.append(f'URG {side}: diagnostic missing')
        elif diagnostic_level(status) != 0:
            reasons.append(
                f'URG {side}: level={diagnostic_level(status)}, '
                f'message={status.message!r}'
            )
    return reasons


def imu_failure_reason(msg, frame, require_orientation=False,
                       orientation_norm_tolerance=0.05):
    g, a, q = msg.angular_velocity, msg.linear_acceleration, msg.orientation
    if msg.header.frame_id != frame:
        return f'unexpected frame {msg.header.frame_id!r}'
    if not finite_values(g.x, g.y, g.z, a.x, a.y, a.z):
        return 'nonfinite IMU measurement'
    for cov in (msg.angular_velocity_covariance, msg.linear_acceleration_covariance):
        if not finite_values(*cov) or any(cov[i] < 0 for i in (0, 4, 8)):
            return 'gyro or acceleration covariance invalid/unavailable'
    if require_orientation:
        norm = math.sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w)
        if (not math.isfinite(norm)
                or abs(norm - 1.0) > orientation_norm_tolerance
                or not all(math.isfinite(msg.orientation_covariance[i])
                           and msg.orientation_covariance[i] > 0 for i in (0, 4, 8))):
            return 'invalid orientation or orientation covariance'
    return None


def wheel_twist_failure_reason(msg):
    t = msg.twist.twist
    if msg.header.frame_id != 'odom' or msg.child_frame_id != 'base_link':
        return 'unexpected odometry frames'
    if not finite_values(t.linear.x, t.linear.y, t.angular.z):
        return 'nonfinite wheel twist'
    if not all(math.isfinite(msg.twist.covariance[i])
               and msg.twist.covariance[i] > 0 for i in (0, 7, 35)):
        return 'invalid wheel twist covariance'
    return None


def wheel_diagnostic_timestamp_failure_reason(
        statuses, stamp, previous_stamp, now_ns, timeout):
    if len(statuses) != 1:
        return f'invalid diagnostic count: {len(statuses)}'
    # Preserve the existing diagnostic timestamp policy.
    if previous_stamp is not None and stamp < previous_stamp:
        return (
            f'diagnostic timestamp moved backwards '
            f'(stamp_ns={stamp}, previous_ns={previous_stamp})'
        )
    return timestamp_failure_reason(stamp, now_ns, timeout)


def wheel_diagnostic_failure_reason(status, timeout, require_pose):
    values = {item.key: item.value for item in status.values}
    try:
        ages = float(values['input_age_sec']), float(values['valid_age_sec'])
        valid_ages = all(math.isfinite(a) and 0 <= a <= timeout for a in ages)
    except (ValueError, KeyError, TypeError):
        valid_ages = False
    level = diagnostic_level(status)
    pose_ok = level == 0 and values.get('pose_valid') == 'true'
    pose_only_warn = (
        not require_pose
        and level == 1
        and values.get('pose_valid') == 'false'
        and status.message == 'twist valid; integrated pose lost across a gap'
    )
    valid = (
        (pose_ok or pose_only_warn)
        and valid_ages
        and all(values.get(k) == 'true'
                for k in ('calibration_confirmed', 'twist_valid'))
        and values.get('power_on') == '1'
        and values.get('error') == '0'
    )
    return None if valid else f'level={level}, {status.message}; {values}'


def odometry_failure_reason(child_frame, values, stamp, previous_stamp):
    if child_frame != 'base_link' or not finite_values(*values) or stamp <= 0:
        return (
            f'invalid /odom_nav (child_frame_id={child_frame!r}, '
            f'stamp_ns={stamp}, velocity={values})'
        )
    if previous_stamp is not None and stamp <= previous_stamp:
        return (
            f'/odom_nav timestamp did not advance '
            f'(stamp_ns={stamp}, previous_ns={previous_stamp})'
        )
    return None


def odometry_freshness_failure_reasons(last_received, last_stamp,
                                       invalid_reason, now, now_ns, timeout):
    if last_received is None or last_stamp is None:
        return [f'odometry: {invalid_reason}']
    reasons = [
        reception_failure_reason(last_received, now, timeout),
        timestamp_failure_reason(last_stamp, now_ns, timeout),
    ]
    return [f'odometry: /odom_nav {r}' for r in reasons if r is not None]


def odometry_is_stationary(linear_speed, angular_speed, stamp_ns, now_ns,
                           timeout, linear_threshold, angular_threshold):
    return (
        timestamp_failure_reason(stamp_ns, now_ns, timeout) is None
        and finite_values(linear_speed, angular_speed)
        and linear_speed <= linear_threshold
        and angular_speed <= angular_threshold
    )


def whill_state_failure_reason(power_on, error, left_speed, right_speed):
    if power_on != 1 or error != 0:
        return f'WHILL power/error: {power_on}/{error}'
    if not finite_values(left_speed, right_speed):
        return 'Invalid WHILL motor speed'
    return None


def whill_freshness_failure_reasons(last_received, invalid_reason, now, timeout):
    if last_received is None:
        return [f'WHILL: {invalid_reason}']
    reason = reception_failure_reason(last_received, now, timeout)
    return [f'WHILL: {reason}'] if reason is not None else []


def whill_is_stationary(left_speed, right_speed, threshold):
    return (
        finite_values(left_speed, right_speed)
        and max(abs(left_speed), abs(right_speed)) <= threshold
    )


def stationary_duration_confirmed(stationary_since, last_time, stable_time):
    return (
        stationary_since is not None
        and last_time is not None
        and last_time - stationary_since >= stable_time
    )


def velocity_command_failure_reason(msg, axis_tolerance=1e-6):
    values = (
        msg.linear.x, msg.linear.y, msg.linear.z,
        msg.angular.x, msg.angular.y, msg.angular.z,
    )
    if not finite_values(*values):
        return 'non-finite command'
    unsupported = (
        msg.linear.y, msg.linear.z,
        msg.angular.x, msg.angular.y,
    )
    if any(abs(v) > axis_tolerance for v in unsupported):
        return 'unsupported command axis'
    return None


def velocity_command_is_valid(command, last_received, now, timeout):
    return (
        command is not None
        and reception_failure_reason(last_received, now, timeout) is None
    )


def speed_limit_is_valid(value, maximum=None):
    return (
        type(value) is float
        and math.isfinite(value)
        and value > 0.0
        and (maximum is None or value <= maximum)
    )


def route_session_is_valid(route_update, session, sequence, now, timeout):
    if route_update is None:
        return False
    received_session, received_sequence, received_at = route_update
    return (
        received_session == session
        and received_sequence == sequence
        and reception_failure_reason(received_at, now, timeout) is None
    )


def route_session_failure_reason(session, sequence):
    if not isinstance(session, str) or not session or len(session) > 64:
        return 'Invalid route session'
    if type(sequence) is not int or sequence < 0:
        return 'Invalid route sequence'
    return None


def motion_is_inhibited(hold, route_valid, safety_valid, command_valid):
    return hold or not route_valid or not safety_valid or not command_valid


def velocity_status_failure_reason(data):
    if not isinstance(data, dict) or data.get('schema_version') != 1:
        return 'unknown status schema'
    keys = (
        'route_hold',
        'route_valid',
        'command_valid',
        'localization_valid',
        'safety_latched',
        'inhibited',
    )
    for key in keys:
        if type(data.get(key)) is not bool:
            return f'invalid {key}'
    return None


def released_route_safety_latched(status, hold, release_sequence, session):
    return (
        isinstance(status, dict)
        and not hold
        and release_sequence is not None
        and status.get('route_session') == session
        and type(status.get('route_sequence')) is int
        and status['route_sequence'] >= release_sequence
        and status.get('route_hold') is False
        and status.get('safety_latched') is True
    )


def service_response_failure_reason(response):
    if response is None:
        return 'Watchdog returned no response'
    if not response.result.successful:
        return response.result.reason
    return None


def service_response_timeout_reason(sent_at, now, timeout):
    if reception_failure_reason(sent_at, now, timeout) is not None:
        return 'Watchdog response timeout'
    return None