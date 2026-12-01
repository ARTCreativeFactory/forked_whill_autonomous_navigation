"""Aggregate read-only topic metrics from existing subscriptions and lightweight taps."""
from dataclasses import replace
import json
import time

from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, OccupancyGrid, Path
from nav2_msgs.msg import SpeedLimit
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import Imu, LaserScan, PointCloud2
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from whill_msgs.msg import ModelCr2State

from .topic_metrics import Spec, TopicMetrics, applies, classify, numeric, observe, METRICS, TERMINAL

TYPES = {cls.__name__: cls for cls in (DiagnosticArray, Twist, Odometry, OccupancyGrid,
         Path, SpeedLimit, Imu, LaserScan, PointCloud2, String, ModelCr2State)}
# Default spec list is generated alongside the YAML by apply_update.py.
from .topic_defaults import DEFAULT_SPECS


class TopicMonitor:
    def __init__(self, node):
        self.node = node
        self.specs = {}
        self.stats = {}
        self.subscriptions = []
        self.shared = {}
        self.shared_time = None
        self.started = time.monotonic()
        self.route_phase = None
        self.route_time = None
        self.phase_since = None
        self.route_id = None
        self.route_seq = -1
        self.route_retired = set()
        mode = node.declare_parameter('localization_mode', 'slam').value
        if mode not in ('slam','ekf'):
            raise ValueError('localization_mode must be slam or ekf')
        ekf3d = node.declare_parameter('ekf_3d', True).value
        heavy = node.declare_parameter('enable_heavy_topics', False).value
        rows = node.declare_parameter('topic_specs', DEFAULT_SPECS).value
        if len(rows) > 128:
            raise ValueError('Too many monitored topics')
        self.mode, self.ekf3d, self.heavy = mode, ekf3d, heavy
        self.shared_timeout = float(node.declare_parameter('shared_metrics_timeout_sec', 3.0).value)
        if not 0 < self.shared_timeout <= 60:
            raise ValueError('Invalid shared metrics timeout')
        self.alias = {}
        dynamic_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        static_qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                               durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for row in rows:
            spec = Spec.parse(row)
            original = spec.name
            if original == '/cmd_vel_nav':
                spec = replace(spec, name=node.get_parameter('cmd_vel_topic').value)
            elif original == '/odom_nav':
                spec = replace(spec, name=node.get_parameter('odom_topic').value)
                if mode == 'ekf' and spec.expected == 0:
                    spec = replace(spec, expected=50.0)
            if spec.name in self.specs:
                raise ValueError(f'Duplicate topic: {spec.name}')
            if spec.source != 'tf' and (spec.msg_type not in TYPES or not spec.name.startswith('/')):
                raise ValueError(f'Invalid topic/type: {spec.name}')
            self.specs[spec.name] = spec
            self.alias[spec.name] = original[1:] if original in ('/cmd_vel_nav','/odom_nav') else spec.name
            if not applies(spec, mode, ekf3d) or spec.source == 'shared' or (spec.source == 'heavy' and not heavy):
                continue
            self.stats[spec.name] = TopicMetrics()
            if spec.source != 'tf':
                self.subscriptions.append(node.create_subscription(TYPES[spec.msg_type], spec.name,
                    lambda msg, name=spec.name: self.on_topic(name, msg), dynamic_qos))
        self.subscriptions.append(node.create_subscription(String, '/system/status', self.on_shared, dynamic_qos))
        if any(s.source == 'tf' for s in self.specs.values()):
            self.subscriptions.append(node.create_subscription(TFMessage, '/tf', lambda msg: self.on_tf(msg, False), dynamic_qos))
            self.subscriptions.append(node.create_subscription(TFMessage, '/tf_static', lambda msg: self.on_tf(msg, True), static_qos))

    def on_topic(self, name, msg):
        observe(self.node, self.stats[name], msg)
        if name != '/navigation/route_status':
            return
        try:
            data = json.loads(msg.data)
            mission, seq, phase = data['mission_id'], data['sequence'], data['phase']
            if (data.get('schema_version') != 1 or not isinstance(mission, str) or type(seq) is not int or seq < 1
                    or phase not in {'preflight','planning','navigating','retrying','aligning','stopping','at_waypoint',
                                     'waiting','applying_speed','finalizing',*TERMINAL}):
                return
            if mission in self.route_retired or (mission == self.route_id and seq <= self.route_seq):
                return
            if self.route_id is not None and mission != self.route_id:
                self.route_retired.add(self.route_id)
            now = time.monotonic()
            if mission != self.route_id or phase != self.route_phase:
                self.phase_since = now
            self.route_id, self.route_seq, self.route_phase = mission, seq, phase
            self.route_time = now
        except (ValueError, TypeError, KeyError):
            return

    def on_shared(self, msg):
        try:
            data = json.loads(msg.data)['topic_metrics']
            if not isinstance(data, dict):
                return
            safe = {}
            for name, row in data.items():
                if name in self.specs and self.specs[name].source == 'shared' and isinstance(row, dict):
                    safe[name] = {k: numeric(row.get(k), signed=k in ('delay_ms','max_delay_ms')) for k in (*METRICS,'stamp_age_ms')}
            self.shared, self.shared_time = safe, time.monotonic()
        except (ValueError, TypeError, KeyError):
            return

    def on_tf(self, msg, static):
        now = time.monotonic()
        for transform in msg.transforms:
            key = f'{transform.header.frame_id} -> {transform.child_frame_id}'
            spec = self.specs.get(key)
            if key not in self.stats or spec.source != 'tf' or (spec.activation == 'static') != static:
                continue
            if static:
                self.stats[key].receive(now)
            else:
                observe(self.node, self.stats[key], transform, now)

    def snapshot(self, now, window):
        result = {}
        route_fresh = self.route_time is not None and now-self.route_time <= 3.0
        route_seen = self.route_time is not None
        for name, spec in self.specs.items():
            row = {k: None for k in (*METRICS,'stamp_age_ms')}
            available = True
            if not applies(spec, self.mode, self.ekf3d):
                state = 'inactive'
            elif spec.source == 'heavy' and not self.heavy:
                state = 'disabled'
            else:
                if spec.source == 'shared':
                    available = self.shared_time is not None and now-self.shared_time <= self.shared_timeout and name in self.shared
                    if available:
                        row.update(self.shared[name])
                else:
                    row.update(self.stats[name].snapshot(now, window))
                # For the route status itself keep detecting loss after a nonterminal phase.
                phase_known = route_seen if name == '/navigation/route_status' else route_fresh
                state = classify(spec, row, self.route_phase, phase_known, available)
                if name == '/navigation/route_status' and route_seen and not route_fresh and self.route_phase not in TERMINAL:
                    state = 'lost'
                if state == 'waiting' and row['age_ms'] is None:
                    if spec.activation in ('always','static') and now-self.started > max(5.0, spec.timeout):
                        state = 'missing'
                    elif spec.activation in ('moving','route') and self.phase_since is not None and now-self.phase_since > spec.timeout:
                        state = 'missing'
                if spec.activation == 'static':
                    row.update(rate_hz=None,max_gap_ms=None,age_ms=None,delay_ms=None,max_delay_ms=None,stamp_age_ms=None)
                if state in ('lost','unavailable'):
                    row.update(rate_hz=None,max_gap_ms=None,delay_ms=None,max_delay_ms=None)
            result[self.alias[name]] = {**row,'topic':name,'group':spec.group,'source':spec.source,
                                         'state':state,'expected_hz':spec.expected or None,'timeout_sec':spec.timeout}
        return result
