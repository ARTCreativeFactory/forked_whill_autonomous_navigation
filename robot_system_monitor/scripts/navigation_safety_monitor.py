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

from navigation_safety.health import (LocalizationHealthGate, UrgHealthGate,
    RobotMotionMonitor, StampedInputGate, localization_input_gates)
from navigation_safety.client import TOPIC, STATUS, safety_qos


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


class NavigationSafetyMonitor(Node):
    def __init__(self):
        super().__init__('navigation_safety_monitor')
        self.mode = self.declare_parameter('localization_mode', 'slam').value
        self.ekf_3d = self.declare_parameter('ekf_3d', self.mode == 'ekf').value
        self.epoch, self.generation, self.sequence = uuid.uuid4().hex, 0, 0
        self.was_healthy = True
        self.last_reasons = None
        sensor_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                                reliability=ReliabilityPolicy.BEST_EFFORT)
        obstacles = tuple(StampedInputGate(self, PointCloud2, topic,
            lambda msg, frame=frame: None if msg.header.frame_id == frame else 'unexpected obstacle frame',
            timeout=0.8, qos=sensor_qos) for topic, frame in (
                ('/ouster/obstacles', 'os_lidar'), ('/urg_front/obstacles', 'laser_front'),
                ('/urg_left/obstacles', 'base_footprint'), ('/urg_right/obstacles', 'base_footprint')))
        self.gates = (LocalizationHealthGate(self), UrgHealthGate(self), RobotMotionMonitor(self),
                      *localization_input_gates(self, self.mode, require_filtered_imu=self.ekf_3d),
                      *obstacles, CostmapHealthGate(self))
        self.publisher = self.create_publisher(DiagnosticArray, TOPIC, safety_qos())
        self.clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(0.05, self.publish_health, clock=self.clock)

    def publish_health(self):
        reasons = [reason for gate in self.gates for reason in gate.failure_reasons()]
        healthy = not reasons
        if self.was_healthy and not healthy:
            self.generation += 1
        self.was_healthy = healthy
        self.sequence += 1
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
                'epoch': self.epoch, 'fault_generation': self.generation, 'sequence': self.sequence,
                'localization_mode': self.mode, 'ekf_3d': str(self.ekf_3d).lower()}.items()])
        msg = DiagnosticArray(status=[status])
        msg.header.stamp = self.get_clock().now().to_msg()
        self.publisher.publish(msg)


def main():
    rclpy.init()
    node = None
    try:
        node = NavigationSafetyMonitor()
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
