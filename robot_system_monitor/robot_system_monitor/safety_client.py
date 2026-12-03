"""Fail-closed safety heartbeat consumer, shared by Runner and Watchdog."""
import math
import time
from .abnormality_detection import (
    parse_safety_heartbeat,
    safety_heartbeat_failure_reasons,
)
from diagnostic_msgs.msg import DiagnosticArray
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from rclpy.time import Time

TOPIC = '/navigation/safety_status'
STATUS = 'navigation_safety_monitor/health'


def safety_qos():
    return QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                      reliability=ReliabilityPolicy.RELIABLE)


class SafetyClient:
    def __init__(self, node, timeout=0.5, *, mode=None, require_ekf_3d=False):
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError('Invalid safety heartbeat timeout')
        self.node, self.timeout = node, timeout
        self.mode, self.require_ekf_3d = mode, require_ekf_3d
        self.received = self.stamp = self.token = self.sequence = None
        self.error = 'safety heartbeat not received'
        self.state = None
        self.armed = False
        self.latched = False
        self.subscription = node.create_subscription(
            DiagnosticArray, TOPIC, self.callback, safety_qos())

    def callback(self, msg):
        # Detect a local reception gap even if the next heartbeat is healthy.
        if self.armed and self.raw_reasons():
            self.latched = True
        try:
            stamp = Time.from_msg(msg.header.stamp).nanoseconds
            state, token, sequence, level, error = parse_safety_heartbeat(
                msg.status,
                STATUS,
                stamp,
                self.node.get_clock().now().nanoseconds,
                self.timeout,
                self.token,
                self.sequence,
                self.mode,
                self.require_ekf_3d,
            )
            self.state = state
            if self.armed and (token != self.token or level != 0):
                self.latched = True
            self.received, self.stamp = time.monotonic(), stamp
            self.token, self.sequence = token, sequence
            self.error = error
            if self.armed and self.error:
                self.latched = True
        except (KeyError, ValueError, TypeError, OverflowError) as error:
            self.error = str(error)
            if self.armed:
                self.latched = True

    def raw_reasons(self):
        return safety_heartbeat_failure_reasons(
            self.error,
            self.received,
            self.stamp,
            time.monotonic(),
            self.node.get_clock().now().nanoseconds,
            self.timeout,
        )

    def failure_reasons(self):
        reasons = self.raw_reasons()
        if self.armed and reasons:
            self.latched = True
        if self.latched:
            reasons.append('safety: fault latched; explicit release required')
        return reasons

    def healthy(self):
        return not self.failure_reasons()

    def normal(self):
        return self.state == 'normal' and not self.raw_reasons()

    def acknowledge(self):
        # Call only after a deliberate, stopped release/initialization.
        reasons = self.raw_reasons()
        if reasons:
            raise RuntimeError('; '.join(reasons))
        if not self.normal():
            raise RuntimeError('Fresh normal localization required to arm or acknowledge safety')
        self.armed, self.latched = True, False
