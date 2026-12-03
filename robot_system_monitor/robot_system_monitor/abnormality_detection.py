import math
from collections import deque
from dataclasses import dataclass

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


@dataclass(frozen=True)
class GateAssessment:
    reasons: tuple
    warnings: tuple = ()


@dataclass(frozen=True)
class SafetyDecision:
    reasons: tuple
    fault_generation: int
    warnings: tuple = ()

    @property
    def permitted(self):
        return not self.reasons

    @property
    def state(self):
        return 'unsafe' if self.reasons else 'degraded' if self.warnings else 'normal'


class SafetyPolicy:
    def __init__(self, gates):
        self.gates = tuple(gates)
        if not self.gates:
            raise ValueError('At least one safety gate is required')
        self.generation = 0
        self.was_permitted = True

    def evaluate(self):
        assessments = [gate.assess() if callable(getattr(gate, 'assess', None))
                       else GateAssessment(tuple(gate.failure_reasons())) for gate in self.gates]
        reasons = tuple(reason for item in assessments for reason in item.reasons)
        warnings = tuple(warning for item in assessments for warning in item.warnings)
        permitted = not reasons
        if self.was_permitted and not permitted:
            self.generation += 1
        self.was_permitted = permitted
        return SafetyDecision(reasons, self.generation, warnings)


@dataclass(frozen=True)
class BridgeLimits:
    max_age_sec: float
    max_distance_m: float
    max_rotation_rad: float
    max_xy_std_m: float
    max_yaw_std_rad: float

    def __post_init__(self):
        if not all(math.isfinite(x) and x > 0 for x in vars(self).values()):
            raise ValueError('All enabled bridge limits must be finite and positive')
        if self.max_age_sec > 60.0:
            raise ValueError('Bridge history supports at most 60 seconds')


@dataclass(frozen=True)
class OdomSample:
    stamp_ns: int
    received: float
    xyz: tuple
    quat: tuple
    xy_std: float
    yaw_std: float


class OdomHistory:
    def __init__(self, limits, max_gap=0.2):
        self.limits = limits
        self.max_gap = max_gap
        self.samples = deque(maxlen=5000)

    def clear(self):
        self.samples.clear()

    def add(self, sample):
        values = (*sample.xyz, *sample.quat, sample.received, sample.xy_std, sample.yaw_std)
        norm = math.hypot(*sample.quat)
        if (sample.stamp_ns <= 0 or not all(math.isfinite(v) for v in values)
                or abs(norm - 1.0) > 0.02 or min(sample.xy_std, sample.yaw_std) <= 0):
            self.clear()
            return False
        if self.samples:
            last = self.samples[-1]
            dt = (sample.stamp_ns - last.stamp_ns) * 1e-9
            dr = sample.received - last.received
            if not 0 < dt <= self.max_gap or not 0 <= dr <= self.max_gap:
                self.clear()
        self.samples.append(sample)
        cutoff = sample.stamp_ns - int((self.limits.max_age_sec + self.max_gap) * 1e9)
        while len(self.samples) > 1 and self.samples[1].stamp_ns < cutoff:
            self.samples.popleft()
        return True

    def check(self, anchor_ns, now_ns, now):
        """Use all segments from the sample preceding the anchor (conservative overlap)."""
        samples = list(self.samples)
        if not samples or not samples[0].stamp_ns <= anchor_ns <= samples[-1].stamp_ns:
            return ['bridge: no continuous odometry history covering last fresh match']
        latest = samples[-1]
        if (not 0 <= (now_ns - latest.stamp_ns) * 1e-9 <= self.max_gap
                or not 0 <= now - latest.received <= self.max_gap):
            return ['bridge: recent odometry sample unavailable']
        start = max(i for i, s in enumerate(samples) if s.stamp_ns <= anchor_ns)
        used = samples[start:]
        if any(s.xy_std > self.limits.max_xy_std_m or s.yaw_std > self.limits.max_yaw_std_rad for s in used):
            return ['bridge: odometry covariance budget exceeded']
        distance, rotation = 0.0, 0.0
        for a, b in zip(used, used[1:]):
            distance += math.dist(a.xyz, b.xyz)
            dot = abs(sum(x*y for x, y in zip(a.quat, b.quat))) / (math.hypot(*a.quat)*math.hypot(*b.quat))
            rotation += 2.0 * math.acos(min(1.0, dot))
        reasons = []
        if distance > self.limits.max_distance_m:
            reasons.append(f'bridge: accumulated distance {distance:.3f} m exceeds budget')
        if rotation > self.limits.max_rotation_rad:
            reasons.append(f'bridge: accumulated rotation {rotation:.3f} rad exceeds budget')
        return reasons


def age_reasons(anchor_ns, anchor_monotonic, anchor_age, now_ns, now, limits):
    source_age = (now_ns - anchor_ns) * 1e-9
    elapsed = now - anchor_monotonic
    if not 0 <= source_age <= limits.max_age_sec or not 0 <= elapsed or anchor_age + elapsed > limits.max_age_sec:
        return ['bridge: last fresh localization exceeds time budget or clock invalid']
    return []


def parse_safety_heartbeat(statuses, expected_name, stamp, now_ns,
                           timeout, previous_token, previous_sequence,
                           mode, require_ekf_3d):

    if len(statuses) != 1 or statuses[0].name != expected_name:
        raise ValueError('unexpected safety status')

    status = statuses[0]
    values = {v.key: v.value for v in status.values}

    reason = timestamp_failure_reason(stamp, now_ns, timeout)
    if reason is not None:
        raise ValueError(f'stale safety heartbeat stamp: {reason}')

    epoch = values['epoch']
    generation = int(values['fault_generation'])
    sequence = int(values['sequence'])

    if not epoch or generation < 0 or sequence < 0:
        raise ValueError('invalid safety heartbeat identity')

    token = (epoch, generation)

    if previous_token is not None and epoch == previous_token[0]:
        if sequence <= previous_sequence or generation < previous_token[1]:
            raise ValueError('replayed safety heartbeat')

    if mode is not None and values['localization_mode'] != mode:
        raise ValueError('localization mode mismatch')

    if require_ekf_3d and values['ekf_3d'] != 'true':
        raise ValueError('3-D EKF monitoring is not enabled')

    level = diagnostic_level(status)
    permitted = level == 0 and status.message == 'ok'

    state = values.get(
        'safety_state', 'normal' if permitted else 'unsafe',
    )

    if state not in ('normal', 'degraded', 'unsafe') or permitted != (state != 'unsafe'):
        raise ValueError('inconsistent safety state')

    error = None if permitted else status.message or 'unhealthy'

    return state, token, sequence, level, error


def safety_heartbeat_failure_reasons(error, received, stamp,
                                     now, now_ns, timeout):
    reasons = []

    if error:
        reasons.append(f'safety: {error}')

    if received is None or stamp is None:
        return reasons or ['safety: heartbeat not received']

    checks = [
        reception_failure_reason(received, now, timeout),
        timestamp_failure_reason(stamp, now_ns, timeout),
    ]

    reasons.extend(f'safety: {r}' for r in checks if r is not None)

    return reasons


def bridge_alignment_failure_reason(statuses, stamp,
                                    reset_stamp, previous_stamp):
    count = sum(
        s.name == 'lidar_localization_ros2/alignment'
        for s in statuses
    )

    if (count != 1
            or stamp is None
            or stamp <= reset_stamp
            or (previous_stamp is not None and stamp <= previous_stamp)):
        return 'invalid or non-advancing alignment timestamp/status'

    return None


def bridge_odometry_failure_reason(msg, stamp, now_ns, max_gap):
    cov = msg.pose.covariance

    xx, xy, yx, yy, yaw = cov[0], cov[1], cov[6], cov[7], cov[35]

    if msg.header.frame_id != 'odom' or msg.child_frame_id != 'base_link':
        return 'bridge: unexpected odometry frames'

    reason = timestamp_failure_reason(stamp, now_ns, max_gap)
    if reason is not None:
        return f'bridge: {reason}'

    if (not finite_values(*cov)
            or min(xx, yy, yaw) <= 0
            or abs(xy - yx) > 1e-8
            or xy*xy > xx*yy):
        return 'bridge: invalid odometry covariance'

    return None


def bridge_tf_failure_reason(tf, stamp, now_ns, timeout,
                             quaternion_tolerance=0.02):
    p, q = tf.transform.translation, tf.transform.rotation

    reason = timestamp_failure_reason(stamp, now_ns, timeout)
    if reason is not None:
        return reason

    if (not finite_values(p.x, p.y, p.z, q.x, q.y, q.z, q.w)
            or abs(math.hypot(q.x, q.y, q.z, q.w) - 1.0) > quaternion_tolerance):
        return 'invalid transform geometry'

    return None


def bridge_anchor_is_valid(valid, anchor, last_stamp, last_received,
                           now, now_ns):
    return (
        valid
        and anchor is not None
        and last_stamp is not None
        and 0 < last_stamp <= now_ns
        and last_received is not None
        and now >= last_received
    )