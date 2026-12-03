#!/usr/bin/env python3
"""Independent navigation-health evaluation; never publishes velocity."""
import math
import time
import uuid
import rclpy
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from rclpy.time import Time
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from nav2_msgs.msg import Costmap
from sensor_msgs.msg import PointCloud2
from robot_system_monitor.health import (UrgHealthGate, RobotMotionMonitor, WhillMotionMonitor, StampedInputGate, localization_input_gates,)
from robot_system_monitor.safety_client import TOPIC, STATUS, safety_qos
from robot_system_monitor.safety_policy import SafetyPolicy, GateAssessment
from robot_system_monitor.timing_parameters import declare_seconds
from robot_system_monitor.localization_safety import LocalizationSafetyGate, BridgeLimits


class CostmapHealthGate:
    def __init__(self, node, timeout=0.8):
        self.node, self.timeout, self.latest = node, timeout, None
        self.subscription = node.create_subscription(
            Costmap, '/local_costmap/costmap_raw', self.callback, safety_qos())

    def callback(self, msg):
        self.latest = (time.monotonic(), msg)

    def failure_reasons(self):
        if self.latest is None:
            return ['local costmap not received']
        received, msg = self.latest
        m = msg.metadata
        p, q = m.origin.position, m.origin.orientation
        if (msg.header.frame_id != 'odom' or not 0 < m.size_x*m.size_y <= 2_000_000
                or len(msg.data) != m.size_x*m.size_y or not math.isfinite(m.resolution)
                or m.resolution <= 0 or not all(math.isfinite(v) for v in (p.x, p.y, q.x, q.y, q.z, q.w))
                or max(abs(q.x), abs(q.y), abs(q.z), abs(abs(q.w)-1)) > 1e-5):
            return ['invalid local costmap geometry']
        source_age = (self.node.get_clock().now().nanoseconds - Time.from_msg(msg.header.stamp).nanoseconds) * 1e-9
        if time.monotonic()-received > self.timeout or not 0 <= source_age <= self.timeout:
            return [f'local costmap stale (source={source_age:.3f}s)']
        return []


class SourceAgeWarningGate:
    def __init__(self, node, name, get_stamp, warning_age, stop_on_warning):
        self.node = node
        self.name = name
        self.get_stamp = get_stamp
        self.warning_age = warning_age
        self.stop_on_warning = stop_on_warning

    def assess(self):
        stamp = self.get_stamp()
        if stamp is None:
            return GateAssessment(())
        age = (self.node.get_clock().now().nanoseconds - stamp) * 1e-9
        if 0 <= age <= self.warning_age:
            return GateAssessment(())
        reason = f'{self.name}: source age warning ({age:.3f}s)'
        if self.stop_on_warning:
            return GateAssessment((reason,))
        return GateAssessment((), (reason,))


class NavigationSafetyController(Node):
    def __init__(self):
        super().__init__('navigation_safety_controller')
        self.mode = self.declare_parameter('localization_mode', 'slam').value
        self.ekf_3d = self.declare_parameter('ekf_3d', self.mode == 'ekf').value
        self.epoch, self.sequence = uuid.uuid4().hex, 0
        self.last_reasons = None
        self.last_state = None
        sensor_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                                reliability=ReliabilityPolicy.BEST_EFFORT)
        urg_diagnostic_timeout = declare_seconds(self, 'urg_diagnostic_timeout_sec', 1.5)
        odom_timeout = declare_seconds(self, 'odom_timeout_sec', 0.5)
        whill_state_timeout = declare_seconds(self, 'whill_state_timeout_sec', 0.2)
        imu_timeout = declare_seconds(self, 'imu_timeout_sec', 0.2)
        wheel_odom_timeout = declare_seconds(self, 'wheel_odom_timeout_sec', 0.2)
        wheel_diagnostic_timeout = declare_seconds(self, 'wheel_diagnostic_timeout_sec', 0.3)
        filtered_imu_timeout = declare_seconds(self, 'filtered_imu_timeout_sec', 0.2)
        obstacle_timeout = declare_seconds(self, 'obstacle_timeout_sec', 0.8)
        costmap_timeout = declare_seconds(self, 'costmap_timeout_sec', 0.8)
        bridge_odom_max_gap = declare_seconds(self, 'bridge_odom_max_gap_sec', 0.2)
        bridge_tf_timeout = declare_seconds(self, 'bridge_tf_timeout_sec', 0.5)
        obstacles = tuple(StampedInputGate(self, PointCloud2, topic,
            lambda msg, frame=frame: None if msg.header.frame_id == frame else 'unexpected obstacle frame',
            timeout=obstacle_timeout, qos=sensor_qos) for topic, frame in (
                ('/ouster/obstacles', 'os_lidar'), ('/urg_front/obstacles', 'laser_front'),
                ('/urg_left/obstacles', 'base_footprint'), ('/urg_right/obstacles', 'base_footprint')))
        localization_timeout = float(self.declare_parameter('localization_stop_timeout_sec', 1.5).value)
        if not math.isfinite(localization_timeout) or localization_timeout <= 0:
            raise ValueError('Invalid localization stop timeout')
        bridge_enabled = self.declare_parameter('allow_ekf_localization_bridge', False).value
        budget_values = [float(self.declare_parameter(name, 0.0).value) for name in (
            'bridge_max_age_sec', 'bridge_max_distance_m', 'bridge_max_rotation_rad',
            'bridge_max_xy_std_m', 'bridge_max_yaw_std_rad')]
        limits = None
        if bridge_enabled:
            if self.mode != 'ekf':
                raise ValueError('Localization bridge is restricted to EKF mode')
            limits = BridgeLimits(*budget_values)
            if limits.max_age_sec <= localization_timeout:
                raise ValueError('Bridge age must exceed the strict localization timeout')
        self.policy = SafetyPolicy((
            localization = LocalizationSafetyGate(
                self, localization_timeout, limits,
                bridge_odom_max_gap=bridge_odom_max_gap,
                bridge_tf_timeout=bridge_tf_timeout,
            )
            odometry = RobotMotionMonitor(self, timeout=odom_timeout)
            costmap = CostmapHealthGate(self, timeout=costmap_timeout)
            input_gates = localization_input_gates(
                self, self.mode, require_filtered_imu=self.ekf_3d,
                imu_timeout=imu_timeout,
                wheel_timeout=wheel_odom_timeout,
                wheel_diagnostic_timeout=wheel_diagnostic_timeout,
                filtered_imu_timeout=filtered_imu_timeout,
            )
            def warning_gate(group, name, get_stamp, default_age, hard_timeout):
                age = declare_seconds(
                    self, f'{group}_warning_age_sec', default_age,
                )
                stop = self.declare_parameter(
                    f'stop_on_{group}_warning', False,
                ).value
                if age >= hard_timeout:
                    raise ValueError(
                        f'{group}: warning age must be below safety timeout'
                    )
                return SourceAgeWarningGate(
                    self, name, get_stamp, age, stop,
                )
            localization_warning = warning_gate(
                'localization', '/alignment_status',
                lambda: localization.last_stamp,
                0.3, localization_timeout,
            )
            odometry_warning = warning_gate(
                'odometry', '/odom_nav',
                lambda: odometry.last_stamp,
                0.35, odom_timeout,
            )
            obstacle_warning_age = declare_seconds(
                self, 'obstacle_warning_age_sec', 0.4,
            )
            stop_on_obstacle_warning = self.declare_parameter(
                'stop_on_obstacle_warning', False,
            ).value
            if obstacle_warning_age >= obstacle_timeout:
                raise ValueError('Invalid obstacle warning age')
            obstacle_warnings = tuple(
                SourceAgeWarningGate(
                    self, gate.topic,
                    lambda gate=gate: gate.last_stamp,
                    obstacle_warning_age, stop_on_obstacle_warning,
                )
                for gate in obstacles
            )
            costmap_warning = warning_gate(
                'costmap', '/local_costmap/costmap_raw',
                lambda: Time.from_msg(
                    costmap.latest[1].header.stamp
                ).nanoseconds if costmap.latest is not None else None,
                0.65, costmap_timeout,
            )
            self.policy = SafetyPolicy((
                localization,
                UrgHealthGate(self, timeout=urg_diagnostic_timeout),
                odometry,
                WhillMotionMonitor(self, timeout=whill_state_timeout),
                *input_gates,
                *obstacles,
                costmap,
                localization_warning,
                odometry_warning,
                *obstacle_warnings,
                costmap_warning,
            ))
        self.publisher = self.create_publisher(DiagnosticArray, TOPIC, safety_qos())
        self.clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(0.05, self.publish_health, clock=self.clock)

    def publish_health(self):
        decision = self.policy.evaluate()
        reasons = decision.reasons
        healthy = decision.permitted
        self.sequence += 1
        if decision.state != self.last_state:
            if decision.state == 'degraded':
                self.get_logger().warning('Navigation health warning: ' + '; '.join(decision.warnings))
            elif decision.state == 'normal' and self.last_state == 'degraded':
                self.get_logger().info('Navigation health restored')
            self.last_state = decision.state
        if reasons != self.last_reasons:
            if healthy:
                self.get_logger().info('Navigation safety healthy')
            elif self.last_reasons is None or not self.last_reasons:
                self.get_logger().warning('; '.join(reasons))
            self.last_reasons = reasons
        status = DiagnosticStatus(name=STATUS, hardware_id='whill_navigation',
            level=DiagnosticStatus.OK if healthy else DiagnosticStatus.ERROR,
            message='ok' if healthy else '; '.join(reasons),
            values=[KeyValue(key=k, value=str(v)) for k, v in {
                'epoch': self.epoch, 'fault_generation': decision.fault_generation, 'sequence': self.sequence,
                'localization_mode': self.mode, 'ekf_3d': str(self.ekf_3d).lower(),
                'safety_state': decision.state, 'warnings': '; '.join(decision.warnings)}.items()])
        msg = DiagnosticArray(status=[status])
        msg.header.stamp = self.get_clock().now().to_msg()
        self.publisher.publish(msg)


def main():
    rclpy.init()
    node = None
    try:
        node = NavigationSafetyController()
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
