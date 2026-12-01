"""ROS 2 adapter for the read-only WHILL monitoring server."""
import json
import math
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from tf2_ros import Buffer, TransformListener, TransformException
from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import Odometry, OccupancyGrid, Path as NavPath
from std_msgs.msg import String
from nav2_msgs.msg import SpeedLimit
from diagnostic_msgs.msg import DiagnosticArray

from .core import load_map, load_route, serialize_costmap, sample_path
from .state import MonitorState, finite_float
from .telemetry import diagnostic_rows
from .performance import parse_performance
from .http_server import MonitorHTTPServer


class WebMonitor(Node):
    def __init__(self):
        super().__init__('web_monitor')
        defaults = {
            'map_yaml': '', 'route_yaml': '', 'bind_address': '127.0.0.1',
            'port': 8765, 'pose_rate_hz': 2.0, 'stream_rate_hz': 2.0,
            'costmap_rate_hz': 1.0, 'enable_costmap': False,
            'data_timeout_sec': 3.0, 'max_web_clients': 4,
            'plan_topic': '/plan', 'local_costmap_topic': '/local_costmap/costmap',
        }
        for name, default in defaults.items():
            self.declare_parameter(name, default)
        param = lambda name: self.get_parameter(name).value
        map_yaml = str(param('map_yaml'))
        if not map_yaml:
            raise ValueError('map_yaml must be specified')
        pose_rate = float(param('pose_rate_hz'))
        stream_rate = float(param('stream_rate_hz'))
        costmap_rate = float(param('costmap_rate_hz'))
        timeout = float(param('data_timeout_sec'))
        port, max_clients = int(param('port')), int(param('max_web_clients'))
        if not (0 < pose_rate <= 10 and 0 < stream_rate <= 5 and 0 < costmap_rate <= 5
                and 1 <= timeout <= 30 and 1024 <= port <= 65535 and 1 <= max_clients <= 8):
            raise ValueError('Invalid web monitor rate/timeout/port/client settings')
        self.assets = load_map(map_yaml)
        self.route = load_route(str(param('route_yaml')), map_yaml)
        self.state = MonitorState(self.route, timeout)
        self.costmap_period = 1.0 / costmap_rate
        self.costmap_last = 0.0
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.last_tf_stamp = None
        self.last_tf_advanced = 0.0
        status_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        path_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                              durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.monitor_subscriptions = [
            self.create_subscription(DiagnosticArray, '/system/health', self.on_health, status_qos),
            self.create_subscription(DiagnosticArray, '/navigation/safety_status', self.on_safety_status, status_qos),
            self.create_subscription(NavPath, '/saved_global_route', self.on_saved_global_route, path_qos),
            self.create_subscription(NavPath, '/saved_global_segment', self.on_saved_global_segment, path_qos),
            self.create_subscription(String, '/system/status', self.on_system, status_qos),
            self.create_subscription(String, '/system/performance', self.on_performance, status_qos),
            self.create_subscription(String, '/navigation/waypoint_event', self.on_waypoint, status_qos),
            self.create_subscription(String, '/navigation/route_status', self.on_route_status, status_qos),
            self.create_subscription(String, '/navigation/velocity_command_status', self.on_velocity_command_status, status_qos),
            self.create_subscription(SpeedLimit, '/speed_limit', self.on_speed_limit, status_qos),
            self.create_subscription(Odometry, '/odom_nav', self.on_odom, status_qos),
            self.create_subscription(NavPath, str(param('plan_topic')), self.on_plan, status_qos),
        ]
        if bool(param('enable_costmap')):
            # Costmap is an optional small (6m x 6m) grid; never subscribe to raw point clouds.
            self.monitor_subscriptions.append(self.create_subscription(
                OccupancyGrid, str(param('local_costmap_topic')), self.on_costmap,
                QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                           durability=DurabilityPolicy.VOLATILE)))
        self.pose_timer = self.create_timer(1.0 / pose_rate, self.poll_pose)
        web_dir = get_package_share_directory('whill_web_monitor') + '/web'
        self.http = MonitorHTTPServer((str(param('bind_address')), port), self.state,
                                      self.assets, self.route, web_dir, stream_rate, max_clients)
        self.http_thread = threading.Thread(target=self.http.serve_forever, daemon=True)
        self.http_thread.start()
        self.get_logger().info(f'Web monitor: http://{param("bind_address")}:{port}/ (read-only)')
        if str(param('bind_address')) in ('0.0.0.0', '::'):
            self.get_logger().warning('Web monitor exposed on ALL interfaces: use trusted Wi-Fi or firewall/Tailscale ACL')

    def on_system(self, msg):
        try:
            data = json.loads(msg.data)
            if not isinstance(data, dict) or data.get('version') != 1:
                return
            feeds = data.get('feeds', {})
            if not isinstance(feeds, dict):
                return
            allowed = ('ok', 'lost', 'waiting')
            safe = {'ready': data.get('ready') if type(data.get('ready')) is bool else None,
                    'feeds': {str(k): v for k, v in feeds.items()
                              if isinstance(k, str) and v in allowed}}
            for category in ('whill', 'localization', 'nav2'):
                entry = data.get(category)
                if isinstance(entry, dict):
                    status = entry.get('state', 'unknown')
                    if status not in ('ok', 'active', 'error', 'warning', 'unknown'):
                        status = 'unknown'
                    safe[category] = {'state': status}
                    if category == 'whill':
                        safe[category]['power_on'] = entry.get('power_on') if type(entry.get('power_on')) is bool else None
                        safe[category]['error'] = entry.get('error') if type(entry.get('error')) is int else None
                    if category == 'localization':
                        safe[category]['detail'] = str(entry.get('detail', ''))[:100]
            self.state.put('system', safe)
        except (ValueError, TypeError):
            self.get_logger().warning('Invalid /system/status JSON', throttle_duration_sec=5.0)

    def on_performance(self, msg):
        try:
            self.state.put('performance', parse_performance(msg.data))
        except (ValueError, TypeError):
            self.get_logger().warning('Invalid /system/performance JSON', throttle_duration_sec=5.0)

    def on_waypoint(self, msg):
        try:
            data = json.loads(msg.data)
            if isinstance(data, dict):
                self.state.waypoint_event(data)
        except (TypeError, ValueError):
            pass

    def on_route_status(self, msg):
        try:
            self.state.route_status(json.loads(msg.data))
        except (TypeError, ValueError, OverflowError):
            self.get_logger().warning('Invalid route status', throttle_duration_sec=5.0)

    def on_velocity_command_status(self, msg):
        try:
            self.state.velocity_command_status(json.loads(msg.data))
        except (TypeError, ValueError, OverflowError):
            self.get_logger().warning('Invalid velocity command status', throttle_duration_sec=5.0)

    def on_speed_limit(self, msg):
        value = finite_float(msg.speed_limit)
        if value is not None and value >= 0 and (not msg.percentage or value <= 100):
            self.state.put('speed_limit', {'value': value, 'percentage': bool(msg.percentage)})
        else:
            self.state.put('speed_limit', None)

    def on_health(self, msg):
        self.state.put('health', diagnostic_rows(msg))

    def on_safety_status(self, msg):
        self.state.put('safety', diagnostic_rows(msg))

    def on_saved_global_route(self, msg):
        self.state.put('saved_global_route', sample_path(msg))

    def on_saved_global_segment(self, msg):
        self.state.put('saved_global_segment', sample_path(msg))

    def on_odom(self, msg):
        linear = finite_float(msg.twist.twist.linear.x)
        angular = finite_float(msg.twist.twist.angular.z)
        if linear is not None and angular is not None:
            self.state.put('velocity', {'linear_mps': round(linear, 3),
                                        'angular_rps': round(angular, 3)})

    def on_plan(self, msg):
        self.state.put('plan', sample_path(msg))

    def on_costmap(self, msg):
        now = time.monotonic()
        if now - self.costmap_last < self.costmap_period:
            return
        self.costmap_last = now
        try:
            payload = serialize_costmap(msg)
            if msg.header.frame_id != 'map':
                # Local Costmap normally uses odom. Convert only its origin into map;
                # no per-cell conversion is needed because the grid is rigid.
                transform = self.tf_buffer.lookup_transform('map', msg.header.frame_id, Time())
                t = transform.transform.translation
                q = transform.transform.rotation
                angle = math.atan2(2 * (q.w * q.z + q.x * q.y),
                                   1 - 2 * (q.y * q.y + q.z * q.z))
                x, y, yaw = payload['origin']
                payload['origin'] = [t.x + x * math.cos(angle) - y * math.sin(angle),
                                     t.y + x * math.sin(angle) + y * math.cos(angle),
                                     yaw + angle]
                payload['frame_id'] = 'map'
            self.state.put('costmap', payload)
        except (ValueError, OverflowError, TransformException) as error:
            self.get_logger().warning(f'Costmap unavailable: {error}', throttle_duration_sec=5.0)

    def poll_pose(self):
        try:
            transform = self.tf_buffer.lookup_transform('map', 'base_link', Time())
        except TransformException:
            return
        stamp = (transform.header.stamp.sec, transform.header.stamp.nanosec)
        now = time.monotonic()
        if stamp != self.last_tf_stamp:
            self.last_tf_stamp = stamp
            self.last_tf_advanced = now
        if now - self.last_tf_advanced > self.state.timeout:
            return
        pos = transform.transform.translation
        q = transform.transform.rotation
        x, y = finite_float(pos.x), finite_float(pos.y)
        yaw = finite_float(math.atan2(2 * (q.w * q.z + q.x * q.y),
                                      1 - 2 * (q.y * q.y + q.z * q.z)))
        if x is not None and y is not None and yaw is not None:
            self.state.put('pose', {'x': round(x, 3), 'y': round(y, 3),
                                    'yaw': round(yaw, 4)})

    def close(self):
        self.http.shutdown()
        self.http.server_close()
        self.http_thread.join(timeout=3.0)


def main():
    rclpy.init()
    node = None
    try:
        node = WebMonitor()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
