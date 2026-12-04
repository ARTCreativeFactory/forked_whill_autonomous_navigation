#!/usr/bin/env python3
"""Read-only diagnostics aggregation. No control topic or service is written."""
import math
import time
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from rclpy.time import Time
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from robot_system_monitor.abnormality_detection import diagnostic_level
from robot_system_monitor.timing_parameters import declare_required_float
from robot_system_monitor.velocity_command_health import VelocityCommandHealth


class SystemHealthMonitor(Node):
    def __init__(self):
        super().__init__('system_health_monitor')
        mode = self.declare_parameter('localization_mode', 'slam').value
        if mode not in ('slam', 'ekf'):
            raise ValueError('Invalid localization mode')
        self.warning_age = declare_required_float(self, 'localization_warning_age_sec')
        self.receive_timeout = declare_required_float(self, 'diagnostic_receive_timeout_sec')
        command_timeout = declare_required_float(self, 'velocity_command_warning_timeout_sec')
        status_timeout = declare_required_float(self, 'velocity_manager_status_timeout_sec')
        axis_tolerance = declare_required_float(self, 'unsupported_velocity_axis_tolerance', allow_zero=True)
        self.velocity_health = VelocityCommandHealth(
            self,
            command_timeout=command_timeout,
            status_timeout=status_timeout,
            axis_tolerance=axis_tolerance,
        )
        self.latest = {}
        self.topics = ['/alignment_status', '/urg_obstacle_filter/status']
        if mode == 'ekf':
            self.topics.append('/wheel_odometry/diagnostics')
        qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                         reliability=ReliabilityPolicy.BEST_EFFORT)
        self.subscriptions_ = [self.create_subscription(DiagnosticArray, topic,
            lambda msg, name=topic: self.receive(name, msg), qos) for topic in self.topics]
        self.publisher = self.create_publisher(DiagnosticArray, '/system/health', 1)
        self.clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(0.2, self.publish_health, clock=self.clock)

    def receive(self, topic, msg):
        self.latest[topic] = (time.monotonic(), msg)

    def report(self, topic, now, now_ns):
        name = 'system_health_monitor' + topic
        if topic not in self.latest:
            return DiagnosticStatus(name=name, level=DiagnosticStatus.STALE, message='not received')
        received, msg = self.latest[topic]
        receive_age = now - received
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        source_age = (now_ns - stamp) * 1e-9
        expected = {
            '/alignment_status': {'lidar_localization_ros2/alignment'},
            '/urg_obstacle_filter/status': {'urg_obstacle_filter/left', 'urg_obstacle_filter/right'},
            '/wheel_odometry/diagnostics': {'whill_wheel_odometry/input'},
        }[topic]
        upstream = [s for s in msg.status if s.name in expected]
        reasons = []
        level = max((diagnostic_level(s) for s in upstream), default=DiagnosticStatus.STALE)
        missing = expected - {s.name for s in upstream}
        if missing:
            level = DiagnosticStatus.STALE
            reasons.append('missing diagnostics: ' + ', '.join(sorted(missing)))
        if receive_age > self.receive_timeout:
            level = DiagnosticStatus.STALE
            reasons.append('diagnostic reception stale')
        if topic == '/alignment_status' and (stamp <= 0 or source_age < 0 or source_age > self.warning_age):
            level = max(level, DiagnosticStatus.WARN)
            reasons.append('localization observation age warning')
        if level != DiagnosticStatus.OK and upstream:
            reasons.extend(s.message for s in upstream if diagnostic_level(s) != DiagnosticStatus.OK)
        values = {'receive_age_sec': f'{receive_age:.3f}',
                  'source_stamp_ns': str(stamp),
                  'source_age_sec': f'{source_age:.3f}' if stamp > 0 else 'unavailable'}
        for status in upstream:
            for value in status.values:
                values[f'{status.name}/{value.key}'] = value.value
        return DiagnosticStatus(name=name, level=level,
            message='; '.join(reasons) if reasons else ('ok' if level == DiagnosticStatus.OK else 'upstream diagnostic not OK'),
            values=[KeyValue(key=k, value=v) for k, v in values.items()])

    def publish_health(self):
        stamp = self.get_clock().now()
        now = time.monotonic()
        msg = DiagnosticArray(status=[self.report(topic, now, stamp.nanoseconds) for topic in self.topics])
        msg.status.extend(self.velocity_health.report(now))
        msg.header.stamp = stamp.to_msg()
        self.publisher.publish(msg)


def main():
    rclpy.init()
    node = None
    try:
        node = SystemHealthMonitor()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
