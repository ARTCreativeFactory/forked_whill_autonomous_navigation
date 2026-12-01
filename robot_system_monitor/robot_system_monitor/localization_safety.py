"""Allow only bounded EKF bridging for freshness-only localization faults."""
import math
import time

from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener, TransformException

from .bridge_budget import BridgeLimits, OdomHistory, OdomSample, age_reasons
from .health import LocalizationHealthGate
from .safety_policy import GateAssessment


class LocalizationSafetyGate(LocalizationHealthGate):
    def __init__(self, node, timeout, limits=None, *, bridge_odom_max_gap=0.2, bridge_tf_timeout=0.5):
        self.bridge_tf_timeout = bridge_tf_timeout
        self.limits = limits
        self.anchor = None
        self.reset_stamp = 0
        super().__init__(node, timeout=timeout)
        if limits is not None:
            self.history = OdomHistory(limits, max_gap=bridge_odom_max_gap)
            qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                             reliability=ReliabilityPolicy.BEST_EFFORT)
            self.odom_sub = node.create_subscription(Odometry, '/odom_nav', self.on_odom, qos)
            self.initialpose_sub = node.create_subscription(
                PoseWithCovarianceStamped, '/initialpose', self.on_initialpose, 10)
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, node, spin_thread=False)

    def on_initialpose(self, msg):
        self.anchor = None
        self.history.clear()
        self.reset_stamp = self.node.get_clock().now().nanoseconds
        self.valid = False
        self.invalid_reason = 'new initial pose; fresh match required'

    def callback(self, msg):
        previous = self.last_stamp
        if not any(s.name == 'lidar_localization_ros2/alignment' for s in msg.status):
            return
        super().callback(msg)
        if self.limits is None:
            return
        if (sum(s.name == 'lidar_localization_ros2/alignment' for s in msg.status) != 1
                or self.last_stamp <= self.reset_stamp
                or (previous is not None and self.last_stamp <= previous)):
            self.valid = False
            self.invalid_reason = 'invalid or non-advancing alignment timestamp/status'
            # Keep a high-water mark on reordered observations.
            if previous is not None:
                self.last_stamp = max(previous, self.last_stamp)
        if not self.valid:
            self.anchor = None

    def on_odom(self, msg):
        now, now_ns = time.monotonic(), self.node.get_clock().now().nanoseconds
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        p, q, cov = msg.pose.pose.position, msg.pose.pose.orientation, msg.pose.covariance
        # Trace of the horizontal covariance is a conservative proxy for maximum
        # horizontal variance when that 2x2 covariance is valid.
        xx, xy, yx, yy, yaw = cov[0], cov[1], cov[6], cov[7], cov[35]
        if (msg.header.frame_id != 'odom' or msg.child_frame_id != 'base_link'
                or not 0 <= (now_ns-stamp)*1e-9 <= self.history.max_gap
                or not all(math.isfinite(v) for v in cov)
                or min(xx, yy, yaw) <= 0 or abs(xy-yx) > 1e-8
                or xy*xy > xx*yy):
            self.history.clear()
            self.anchor = None
            return
        sample = OdomSample(stamp, now, (p.x, p.y, p.z), (q.x, q.y, q.z, q.w),
                            math.sqrt(xx+yy), math.sqrt(yaw))
        if not self.history.add(sample):
            self.anchor = None

    def tf_reasons(self, now_ns):
        for target, source in (('map', 'odom'), ('map', 'base_link')):
            try:
                tf = self.tf_buffer.lookup_transform(target, source, Time())
            except TransformException:
                return [f'bridge: {target}->{source} unavailable']
            p, q = tf.transform.translation, tf.transform.rotation
            age = (now_ns-Time.from_msg(tf.header.stamp).nanoseconds)*1e-9
            if (not 0 <= age <= self.bridge_tf_timeout or not all(math.isfinite(v) for v in (p.x,p.y,p.z,q.x,q.y,q.z,q.w))
                    or abs(math.hypot(q.x,q.y,q.z,q.w)-1.0) > 0.02):
                return [f'bridge: {target}->{source} stale or invalid']
        return []

    def assess(self):
        reasons = tuple(super().failure_reasons())
        if self.limits is None:
            return GateAssessment(reasons)
        now, now_ns = time.monotonic(), self.node.get_clock().now().nanoseconds
        # A fresh, successful observation is the only way to renew the anchor.
        if not reasons:
            if self.anchor is None or self.last_stamp > self.anchor[0]:
                age = (now_ns-self.last_stamp)*1e-9
                if 0 <= age <= self.timeout:
                    self.anchor = (self.last_stamp, now, age)
            return GateAssessment(())
        # Never demote a failed match, missing initialization, invalid clock,
        # or missing initial fresh anchor to a warning.
        if (not self.valid or self.anchor is None or self.last_stamp is None
                or self.last_stamp <= 0 or self.last_stamp > now_ns
                or self.last_received is None or now < self.last_received):
            return GateAssessment(reasons)
        stamp, received, age = self.anchor
        failures = age_reasons(stamp, received, age, now_ns, now, self.limits)
        failures += self.history.check(stamp, now_ns, now)
        failures += self.tf_reasons(now_ns)
        if failures:
            return GateAssessment(reasons + tuple(failures))
        return GateAssessment((), reasons)

    def failure_reasons(self):
        return list(self.assess().reasons)
