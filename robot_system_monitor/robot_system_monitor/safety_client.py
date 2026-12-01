"""Fail-closed safety heartbeat consumer, shared by Runner and Watchdog."""
import math
import time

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
            if len(msg.status) != 1 or msg.status[0].name != STATUS:
                raise ValueError('unexpected safety status')
            status = msg.status[0]
            values = {v.key: v.value for v in status.values}
            stamp = Time.from_msg(msg.header.stamp).nanoseconds
            age = (self.node.get_clock().now().nanoseconds - stamp) * 1e-9
            if stamp <= 0 or not 0 <= age <= self.timeout:
                raise ValueError('stale safety heartbeat stamp')
            epoch, generation = values['epoch'], int(values['fault_generation'])
            sequence = int(values['sequence'])
            if not epoch or generation < 0 or sequence < 0:
                raise ValueError('invalid safety heartbeat identity')
            token = (epoch, generation)
            if self.token is not None and epoch == self.token[0]:
                if sequence <= self.sequence or generation < self.token[1]:
                    raise ValueError('replayed safety heartbeat')
            if self.mode is not None and values['localization_mode'] != self.mode:
                raise ValueError('localization mode mismatch')
            if self.require_ekf_3d and values['ekf_3d'] != 'true':
                raise ValueError('3-D EKF monitoring is not enabled')
            level = status.level
            if isinstance(level, bytes):
                level = int.from_bytes(level, 'little')
            permitted = level == 0 and status.message == 'ok'
            state = values.get('safety_state', 'normal' if permitted else 'unsafe')
            if state not in ('normal', 'degraded', 'unsafe') or permitted != (state != 'unsafe'):
                raise ValueError('inconsistent safety state')
            self.state = state
            if self.armed and (token != self.token or level != 0):
                self.latched = True
            self.received, self.stamp = time.monotonic(), stamp
            self.token, self.sequence = token, sequence
            self.error = None if level == 0 and status.message == 'ok' else status.message or 'unhealthy'
            if self.armed and self.error:
                self.latched = True
        except (KeyError, ValueError, TypeError, OverflowError) as error:
            self.error = str(error)
            if self.armed:
                self.latched = True

    def raw_reasons(self):
        reasons = []
        if self.error:
            reasons.append('safety: ' + self.error)
        if self.received is None or self.stamp is None:
            return reasons or ['safety: heartbeat not received']
        age = time.monotonic() - self.received
        source_age = (self.node.get_clock().now().nanoseconds - self.stamp) * 1e-9
        if age > self.timeout or not 0 <= source_age <= self.timeout:
            reasons.append(f'safety: heartbeat stale (receive={age:.3f}s, source={source_age:.3f}s)')
        return reasons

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
