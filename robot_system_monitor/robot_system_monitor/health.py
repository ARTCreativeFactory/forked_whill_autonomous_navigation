#!/usr/bin/env python3
import math
import time
from .abnormality_detection import (
    timestamp_failure_reason,
    reception_failure_reason,
    diagnostic_level,
    alignment_status_failure_reason,
    localization_failure_reasons,
    urg_failure_reasons,
    imu_failure_reason,
    wheel_twist_failure_reason,
    wheel_diagnostic_timestamp_failure_reason,
    wheel_diagnostic_failure_reason,
    odometry_failure_reason,
    odometry_freshness_failure_reasons,
    odometry_is_stationary,
    whill_state_failure_reason,
    whill_freshness_failure_reasons,
    whill_is_stationary,
    stationary_duration_confirmed,
)
from diagnostic_msgs.msg import DiagnosticArray
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from whill_msgs.msg import ModelCr2State
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from rclpy.time import Time


def require_healthy(gate, context):
    reasons = gate.failure_reasons()
    if reasons:
        raise RuntimeError(f'{context}: {"; ".join(reasons)}')


class UrgHealthGate:
    """Prevent continuing when either processed vertical URG is stale/bad."""

    def __init__(self, node, timeout=1.5):
        self.last_at = None
        self.statuses = {}
        self.timeout = timeout
        self.subscription = node.create_subscription(
            DiagnosticArray, '/urg_obstacle_filter/status', self.callback, 10)

    def callback(self, msg):
        self.last_at = time.monotonic()
        self.statuses = {
            status.name.rsplit('/', 1)[-1]: status
            for status in msg.status
            if status.name in ('urg_obstacle_filter/left', 'urg_obstacle_filter/right')
        }

    def failure_reasons(self):
        if self.last_at is None:
            return ['URG: /urg_obstacle_filter/status not received']
        reasons = []
        age = time.monotonic() - self.last_at
        if age > self.timeout:
            reasons.append(f'URG: diagnostics stale (age={age:.3f}s, limit={self.timeout:.3f}s)')
        for side in ('left', 'right'):
            status = self.statuses.get(side)
            if status is None:
                reasons.append(f'URG {side}: diagnostic missing')
            elif diagnostic_level(status) != 0:
                reasons.append(f'URG {side}: level={diagnostic_level(status)}, message={status.message!r}')
        return reasons

    def healthy(self):
        return not self.failure_reasons()


class LocalizationHealthGate:
    def __init__(self, node, timeout=1.5):
        self.node, self.timeout = node, timeout
        self.last_received = self.last_stamp = None
        self.valid = False
        self.invalid_reason = 'alignment not received'
        self.subscription = node.create_subscription(
            DiagnosticArray, '/alignment_status', self.callback, 1)

    def callback(self, msg):
        for status in msg.status:
            if status.name != 'lidar_localization_ros2/alignment':
                continue
            reason = alignment_status_failure_reason(status)
            self.valid = reason is None
            self.invalid_reason = reason or ''
            self.last_received = time.monotonic()
            self.last_stamp = Time.from_msg(msg.header.stamp).nanoseconds
            return

    def failure_reasons(self):
        return urg_failure_reasons(
            self.statuses,
            self.last_at,
            time.monotonic(),
            self.timeout,
        )

    def healthy(self):
        return not self.failure_reasons()


class StampedInputGate:
    """Check reception, source time, monotonicity and message content."""

    def __init__(self, node, message_type, topic, validator, timeout=0.2, *, qos=qos_profile_sensor_data):
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError('Input timeout must be finite and positive')
        self.node, self.topic, self.validator, self.timeout = node, topic, validator, timeout
        self.last_received = self.last_stamp = None
        self.invalid_reason = 'not received'
        self.subscription = node.create_subscription(
            message_type, topic, self.callback, qos)

    def callback(self, msg):
        now = time.monotonic()
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        now_ns = self.node.get_clock().now().nanoseconds
        reason = self.validator(msg)
        timestamp_reason = timestamp_failure_reason(
            stamp, now_ns, self.timeout, self.last_stamp,
        )
        if timestamp_reason is not None:
            reason = timestamp_reason
        if reason is not None:
            self.invalid_reason = reason
            self.last_received = None
            return
        self.last_stamp, self.last_received = stamp, now
        self.invalid_reason = None

    def failure_reasons(self):
        if self.last_received is None or self.last_stamp is None:
            return [f'{self.topic}: {self.invalid_reason}']
        reasons = [
            reception_failure_reason(
                self.last_received, time.monotonic(), self.timeout,
            ),
            timestamp_failure_reason(
                self.last_stamp,
                self.node.get_clock().now().nanoseconds,
                self.timeout,
            ),
        ]
        return [f'{self.topic}: {reason}' for reason in reasons if reason is not None]

    def healthy(self):
        return not self.failure_reasons()


class ImuHealthGate(StampedInputGate):
    def __init__(self, node, topic='/ouster/imu', timeout=0.2,
                 frame='os_imu', require_orientation=False,
                 orientation_norm_tolerance=0.05):
        def validate(msg):
            return imu_failure_reason(
                msg,
                frame,
                require_orientation,
                orientation_norm_tolerance,
            )
        super().__init__(node, Imu, topic, validate, timeout)


class WheelOdometryHealthGate:
    """Require fresh wheel twist; optionally require valid integrated pose."""

    def __init__(self, node, timeout=0.20, diagnostic_timeout=0.30, *, require_pose=True):
        if not math.isfinite(diagnostic_timeout) or diagnostic_timeout <= 0:
            raise ValueError('Diagnostic timeout must be finite and positive')
        self.node = node
        self.require_pose = require_pose
        self.timeout, self.diagnostic_timeout = timeout, diagnostic_timeout
        self.last_received = self.last_stamp = None
        self.invalid_reason = 'diagnostics not received'
        self.odom = StampedInputGate(node, Odometry, '/wheel_odom', validate, timeout)
        self.subscription = node.create_subscription(
            DiagnosticArray, '/wheel_odometry/diagnostics', self.callback, 10)

    def callback(self, msg):
        statuses = [s for s in msg.status if s.name == 'whill_wheel_odometry/input']
        if not statuses:
            return
        self.last_received = time.monotonic()
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        now_ns = self.node.get_clock().now().nanoseconds
        reason = wheel_diagnostic_timestamp_failure_reason(
            statuses,
            stamp,
            self.last_stamp,
            now_ns,
            self.diagnostic_timeout,
        )
        if reason is not None:
            self.invalid_reason = reason
            return
        self.last_stamp = stamp
        self.invalid_reason = wheel_diagnostic_failure_reason(
            statuses[0],
            self.timeout,
            self.require_pose,
        )

    def failure_reasons(self):
        reasons = self.odom.failure_reasons()
        prefix = '/wheel_odometry/diagnostics'
        if self.last_received is None or self.last_stamp is None:
            return reasons + [f'{prefix}: {self.invalid_reason}']
        checks = [
            reception_failure_reason(
                self.last_received, time.monotonic(),
                self.diagnostic_timeout,
            ),
            timestamp_failure_reason(
                self.last_stamp,
                self.node.get_clock().now().nanoseconds,
                self.diagnostic_timeout,
            ),
            self.invalid_reason,
        ]
        reasons.extend(f'{prefix}: {r}' for r in checks if r is not None)
        return reasons

    def healthy(self):
        return not self.failure_reasons()


class RobotMotionMonitor:
    def __init__(self, node, timeout=0.5, linear_threshold=0.02,
                 angular_threshold=0.05, stable_time=0.5):
        self.node = node
        self.timeout = timeout
        self.linear_threshold, self.angular_threshold = linear_threshold, angular_threshold
        self.stable_time = stable_time
        self.last_received = self.last_stamp = self.stationary_since = None
        self.linear_speed = self.angular_speed = math.inf
        self.invalid_reason = '/odom_nav not received'
        self.subscription = node.create_subscription(
            Odometry, '/odom_nav', self.callback, qos_profile_sensor_data)

    def callback(self, msg):
        now = time.monotonic()
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        twist = msg.twist.twist
        values = (twist.linear.x, twist.linear.y, twist.linear.z,
                  twist.angular.x, twist.angular.y, twist.angular.z)
        reason = odometry_failure_reason(
            msg.child_frame_id,
            values,
            stamp,
            self.last_stamp,
        )
        if reason is not None:
            self.stationary_since = self.last_received = None
            self.invalid_reason = reason
            return
        if reception_failure_reason(self.last_received, now, self.timeout) is not None:
            self.stationary_since = None
        if self.last_stamp is not None and stamp <= self.last_stamp:
            self.stationary_since = self.last_received = None
            self.invalid_reason = f'/odom_nav timestamp did not advance (stamp_ns={stamp}, previous_ns={self.last_stamp})'
            return
        if self.last_received is None or now - self.last_received > self.timeout:
            self.stationary_since = None
        self.last_stamp, self.last_received, self.invalid_reason = stamp, now, None
        self.linear_speed = math.hypot(*values[:3])
        self.angular_speed = math.hypot(*values[3:])
        stationary = odometry_is_stationary(
            self.linear_speed,
            self.angular_speed,
            stamp,
            self.node.get_clock().now().nanoseconds,
            self.timeout,
            self.linear_threshold,
            self.angular_threshold,
        )
        if stationary:
            if self.stationary_since is None:
                self.stationary_since = now
        else:
            self.stationary_since = None

    def failure_reasons(self):
        return odometry_freshness_failure_reasons(
            self.last_received,
            self.last_stamp,
            self.invalid_reason,
            time.monotonic(),
            self.node.get_clock().now().nanoseconds,
            self.timeout,
        )

    def healthy(self):
        return not self.failure_reasons()

    def reset_stop_confirmation(self):
        self.stationary_since = None

    def stopped(self):
        return self.healthy() and stationary_duration_confirmed(
            self.stationary_since,
            time.monotonic(),
            self.stable_time,
        )


class WhillMotionMonitor:
    def __init__(self, node, timeout=0.2,
                 motor_speed_threshold_kmh=0.072, stable_time=0.5):
        self.node = node
        self.timeout = float(timeout)
        self.motor_speed_threshold_kmh = float(motor_speed_threshold_kmh)
        self.stable_time = float(stable_time)
        if not all(math.isfinite(v) and v > 0.0 for v in
                   (self.timeout, self.stable_time)):
            raise ValueError('Invalid WHILL motion monitoring timing')
        if (not math.isfinite(self.motor_speed_threshold_kmh)
                or self.motor_speed_threshold_kmh < 0.0):
            raise ValueError('Invalid motor speed threshold')
        self.last_received = None
        self.stationary_since = None
        self.left_motor_speed = math.inf
        self.right_motor_speed = math.inf
        self.invalid_reason = 'WHILL state not received'
        self.subscription = node.create_subscription(
            ModelCr2State,
            '/whill/states/model_cr2',
            self.callback,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
        )

    def callback(self, msg):
        now = time.monotonic()
        previous_received = self.last_received
        self.left_motor_speed = float(msg.left_motor_speed)
        self.right_motor_speed = float(msg.right_motor_speed)
        reason = whill_state_failure_reason(
            msg.power_on,
            msg.error,
            self.left_motor_speed,
            self.right_motor_speed,
        )
        if reason is not None:
            self.invalidate(reason)
            return
        if reception_failure_reason(previous_received, now, self.timeout) is not None:
            self.stationary_since = None
        self.last_received = now
        self.invalid_reason = None
        stationary = whill_is_stationary(
            self.left_motor_speed,
            self.right_motor_speed,
            self.motor_speed_threshold_kmh,
        )
        if stationary:
            if self.stationary_since is None:
                self.stationary_since = now
        else:
            self.stationary_since = None

    def invalidate(self, reason):
        self.last_received = None
        self.stationary_since = None
        self.invalid_reason = reason

    def failure_reasons(self):
        return whill_freshness_failure_reasons(
            self.last_received,
            self.invalid_reason,
            time.monotonic(),
            self.timeout,
        )

    def healthy(self):
        return not self.failure_reasons()

    def reset_stop_confirmation(self):
        self.stationary_since = None

    def stable_elapsed(self):
        if (self.stationary_since is None
                or self.last_received is None):
            return 0.0

        return self.last_received - self.stationary_since

    def stopped(self):
        return self.healthy() and stationary_duration_confirmed(
            self.stationary_since,
            self.last_received,
            self.stable_time,
        )


class WhillRouteMotionMonitor(RobotMotionMonitor):
    def __init__(self, node, timeout=0.5,
                 linear_threshold=0.02, angular_threshold=0.05,
                 stable_time=0.5, whill_timeout=0.2,
                 motor_speed_threshold_kmh=0.072):
        super().__init__(
            node,
            timeout=timeout,
            linear_threshold=linear_threshold,
            angular_threshold=angular_threshold,
            stable_time=stable_time,
        )
        self.whill = WhillMotionMonitor(
            node,
            timeout=whill_timeout,
            motor_speed_threshold_kmh=motor_speed_threshold_kmh,
            stable_time=stable_time,
        )
        
    def failure_reasons(self):
        return super().failure_reasons() + self.whill.failure_reasons()

    def reset_stop_confirmation(self):
        super().reset_stop_confirmation()
        self.whill.reset_stop_confirmation()

    def stopped(self):
        return self.healthy() and self.whill.stopped()


class RouteHealthGate:
    def __init__(self, urg_gate, localization_gate, motion, watchdog, extra_gates=()):
        self.urg_gate, self.localization_gate = urg_gate, localization_gate
        self.motion, self.watchdog = motion, watchdog
        self.extra_gates = tuple(extra_gates)

    def healthy(self):
        return not self.failure_reasons()

    def failure_reasons(self):
        reasons = []
        for gate in (self.urg_gate, self.localization_gate, self.motion, *self.extra_gates):
            reasons.extend(gate.failure_reasons())
        if not self.watchdog.active:
            reasons.append('watchdog: inactive')
        if self.watchdog.fault is not None:
            reasons.append(f'watchdog: {self.watchdog.fault}')
        return reasons


def localization_input_gates(node, mode, *, require_filtered_imu=False,
                             imu_timeout=0.2, wheel_timeout=0.2,
                             wheel_diagnostic_timeout=0.3, filtered_imu_timeout=0.2):
    """Explicitly select checks; do not infer mode from topic discovery."""
    if mode not in ('slam', 'ekf'):
        raise ValueError(f'Unsupported localization mode: {mode!r}')
    gates = [ImuHealthGate(node, timeout=imu_timeout)]
    if mode == 'ekf':
        # Both bundled EKF configurations fuse wheel twist, not integrated pose.
        gates.append(WheelOdometryHealthGate(node, timeout=wheel_timeout,
                                             diagnostic_timeout=wheel_diagnostic_timeout, require_pose=False))
        if require_filtered_imu:
            gates.append(ImuHealthGate(node, topic='/imu/data', timeout=filtered_imu_timeout,
                                       require_orientation=True))
    elif require_filtered_imu:
        raise ValueError('Filtered IMU monitoring is only configured for EKF')
    return tuple(gates)
