"""Read-only command and route diagnostics. Never issues motion permission."""
import json
import math
import time
from diagnostic_msgs.msg import DiagnosticStatus, KeyValue
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from .abnormality_detection import (
    velocity_command_failure_reason,
    velocity_status_failure_reason,
    reception_failure_reason,
)


class VelocityCommandHealth:
    def __init__(self, node, command_timeout, status_timeout, *, axis_tolerance):
        if not all(math.isfinite(v) and v > 0 for v in (command_timeout, status_timeout)):
            raise ValueError('Invalid command-monitor timeout')
        self.command_timeout = command_timeout
        self.status_timeout = status_timeout
        self.axis_tolerance = axis_tolerance
        self.command_at = self.status_at = None
        self.command_error = self.status_error = None
        self.status = None
        qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                         reliability=ReliabilityPolicy.BEST_EFFORT)
        self.command_sub = node.create_subscription(Twist, '/cmd_vel', self.on_command, qos)
        self.status_sub = node.create_subscription(String, '/navigation/velocity_command_status', self.on_status, qos)

    def on_command(self, msg):
        self.command_at = time.monotonic()
        self.command_error = velocity_command_failure_reason(msg, self.axis_tolerance)

    def on_status(self, msg):
        self.status_at = time.monotonic()
        try:
            data = json.loads(msg.data)
            reason = velocity_status_failure_reason(data)
            if reason is not None:
                raise ValueError(reason)
            self.status, self.status_error = data, None
        except (TypeError, ValueError) as error:
            self.status, self.status_error = None, str(error)

    def report(self, now):
        def diagnostic(name, level, message, values):
            return DiagnosticStatus(name='system_health_monitor/' + name, level=level, message=message,
                values=[KeyValue(key=k, value=str(v)) for k, v in values.items()])

        OK, WARN, ERROR, STALE = (DiagnosticStatus.OK, DiagnosticStatus.WARN,
                                  DiagnosticStatus.ERROR, DiagnosticStatus.STALE)
        age = None if self.command_at is None else now - self.command_at
        status_age = None if self.status_at is None else now - self.status_at
        status_stale = reception_failure_reason(
            self.status_at, now, self.status_timeout,
        ) is not None
        command_stale = reception_failure_reason(
            self.command_at, now, self.command_timeout,
        ) is not None
        if status_stale:
            return [
                diagnostic(
                    'velocity_command', STALE,
                    'manager status unavailable or stale',
                    {'status_age_sec': status_age},
                ),
                diagnostic(
                    'route_control', STALE,
                    'manager status unavailable or stale',
                    {'status_age_sec': status_age},
                ),
            ]
        if self.status_error or self.status is None:
            return [
                diagnostic(
                    'velocity_command', ERROR,
                    self.status_error or 'invalid manager status',
                    {},
                ),
                diagnostic(
                    'route_control', ERROR,
                    'invalid manager status',
                    {},
                ),
            ]
        data = self.status
        hold = data['route_hold']
        route_valid, safety_valid = data['route_valid'], data['localization_valid']
        requested = not hold and route_valid and safety_valid
        if self.command_error and not command_stale:
            command_level, command_message = ERROR, self.command_error
        elif not requested:
            command_level, command_message = OK, 'command not required (hold or inhibited)'
        elif command_stale:
            command_level, command_message = STALE, 'velocity command not received or stale'
        elif not data['command_valid']:
            command_level, command_message = WARN, 'manager has no accepted command'
        else:
            command_level, command_message = OK, 'ok'
        if not hold and not route_valid:
            route_level, route_message = ERROR, 'route control invalid or expired while released'
        else:
            route_level, route_message = OK, 'hold' if hold else 'ok'
        # Safety inhibition is observable but never fed back into the safety policy.
        if data['safety_latched'] or not safety_valid:
            route_level = max(route_level, WARN)
            route_message += '; navigation safety inhibited'
        return [diagnostic('velocity_command', command_level, command_message,
                           {'receive_age_sec': age, 'command_valid': data['command_valid'], 'inhibited': data['inhibited']}),
                diagnostic('route_control', route_level, route_message,
                           {'route_hold': hold, 'route_valid': route_valid, 'safety_valid': safety_valid,
                            'safety_latched': data['safety_latched'], 'status_age_sec': status_age})]
