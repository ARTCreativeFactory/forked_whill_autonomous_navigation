"""Allow only bounded EKF bridging for freshness-only localization faults."""
import math
import time
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener, TransformException
from .health import LocalizationHealthGate
from .abnormality_detection import (
    BridgeLimits,
    OdomHistory,
    OdomSample,
    age_reasons,
    GateAssessment,
    timestamp_age_sec,
    bridge_alignment_failure_reason,
    bridge_odometry_failure_reason,
    bridge_tf_failure_reason,
    bridge_anchor_is_valid,
)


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
        reason = bridge_alignment_failure_reason(
            msg.status,
            self.last_stamp,
            self.reset_stamp,
            previous,
        )
        if reason is not None:
            self.valid = False
            self.invalid_reason = reason
            if previous is not None:
                self.last_stamp = max(previous, self.last_stamp)
        if not self.valid:
            self.anchor = None

    def on_odom(self, msg):
        now = time.monotonic()
        now_ns = self.node.get_clock().now().nanoseconds
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        reason = bridge_odometry_failure_reason(
            msg, stamp, now_ns, self.history.max_gap,
        )
        if reason is not None:
            self.history.clear()
            self.anchor = None
            return
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        cov = msg.pose.covariance
        sample = OdomSample(
            stamp,
            now,
            (p.x, p.y, p.z),
            (q.x, q.y, q.z, q.w),
            math.sqrt(cov[0] + cov[7]),
            math.sqrt(cov[35]),
        )
        if not self.history.add(sample):
            self.anchor = None

    def tf_reasons(self, now_ns):
        for target, source in (('map', 'odom'), ('map', 'base_link')):
            try:
                tf = self.tf_buffer.lookup_transform(target, source, Time())
            except TransformException:
                return [f'bridge: {target}->{source} unavailable']
            reason = bridge_tf_failure_reason(
                tf,
                Time.from_msg(tf.header.stamp).nanoseconds,
                now_ns,
                self.bridge_tf_timeout,
            )
            if reason is not None:
                return [f'bridge: {target}->{source}: {reason}']
        return []

    def assess(self):
        reasons = tuple(super().failure_reasons())
        if self.limits is None:
            return GateAssessment(reasons)

        now = time.monotonic()
        now_ns = self.node.get_clock().now().nanoseconds

        # Renew the anchor only from a fresh, successful localization result.
        if not reasons:
            if self.anchor is None or self.last_stamp > self.anchor[0]:
                age = timestamp_age_sec(self.last_stamp, now_ns)
                if 0 <= age <= self.timeout:
                    self.anchor = (self.last_stamp, now, age)
            return GateAssessment(())

        if not bridge_anchor_is_valid(
                self.valid,
                self.anchor,
                self.last_stamp,
                self.last_received,
                now,
                now_ns):
            return GateAssessment(reasons)

        stamp, received, age = self.anchor

        failures = age_reasons(
            stamp, received, age, now_ns, now, self.limits,
        )
        failures += self.history.check(stamp, now_ns, now)
        failures += self.tf_reasons(now_ns)

        if failures:
            return GateAssessment(reasons + tuple(failures))

        return GateAssessment((), reasons)

    def failure_reasons(self):
        return list(self.assess().reasons)
