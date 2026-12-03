"""ROS adapter for fail-closed mandatory road-stop Runner integration."""
import math
import os
import select
import sys
import termios
import time
import tty

import rclpy
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from rclpy.time import Time

from navigation_interfaces.msg import StopControlCommand, StopEvent, StopTarget
from navigation_interfaces.srv import AuthorizeStop, ConfirmStopResume

from road_stop_events import (
    CommandSequenceGuard,
    SustainedFault,
    is_operator_release_key,
)
from route_timing import timing


def _qos(transient=False):
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=(DurabilityPolicy.TRANSIENT_LOCAL
                    if transient else DurabilityPolicy.VOLATILE),
    )


def command_expiry(received_monotonic, source_age, timeout):
    values = received_monotonic, source_age, timeout
    if (not all(math.isfinite(value) for value in values)
            or received_monotonic < 0.0 or source_age < 0.0
            or timeout <= 0.0 or source_age >= timeout):
        raise RuntimeError('Road-stop command is stale')
    return received_monotonic + timeout - source_age


class RoadStopHold(RuntimeError):
    pass


class RoadStopClient:
    HEARTBEAT_PERIOD = 0.5
    COMMAND_TIMEOUT = 0.5

    def __init__(self, node, mission_id, events):
        self.node = node
        self.mission_id = mission_id
        self.events = events
        self.active_event = None
        self.completed_event_ids = set()
        self.activated_ns = None
        self.command_expires_at = None
        self.latest_speed_limit = None
        self.hold_required = False
        self.resume_authorized = False
        self.fault = None
        self.guard = CommandSequenceGuard(self.COMMAND_TIMEOUT)
        self.whill_fault = SustainedFault(
            timing(node, 'whill_fault_grace_sec')
        )
        self.publisher = node.create_publisher(
            StopTarget, '/road_stop/target', _qos(transient=True)
        )
        self.command_subscription = node.create_subscription(
            StopControlCommand,
            '/road_stop/control_command',
            self._on_command,
            _qos(),
        )
        self.event_subscription = node.create_subscription(
            StopEvent, '/road_stop/event', self._on_event, _qos()
        )
        self.confirm_client = node.create_client(
            ConfirmStopResume, '/road_stop/confirm_resume'
        )
        self.authorize_client = node.create_client(
            AuthorizeStop, '/road_stop/resume'
        )
        self.timer = node.create_timer(
            self.HEARTBEAT_PERIOD, self._heartbeat
        )

    def event_for_waypoint(self, waypoint_id):
        event = self.events.for_waypoint(waypoint_id)
        if event is not None and event.event_id in self.completed_event_ids:
            return None
        return event

    def activate_if_due(self, event, remaining_distance):
        if (event is None or self.active_event is not None
                or event.event_id in self.completed_event_ids):
            return
        if remaining_distance > event.activation_distance:
            return
        if not math.isfinite(remaining_distance) or remaining_distance < 0.0:
            raise RuntimeError('Invalid distance to mandatory road stop')
        self.active_event = event
        self.activated_ns = self.node.get_clock().now().nanoseconds
        self.command_expires_at = time.monotonic() + self.COMMAND_TIMEOUT
        self.latest_speed_limit = None
        self.hold_required = False
        self.resume_authorized = False
        self.fault = None
        self.guard.last_sequence = None
        self.whill_fault.update(False)
        self._publish_target()

    def _publish_target(self):
        if self.active_event is None:
            return
        event = self.active_event
        message = StopTarget()
        message.header.stamp = self.node.get_clock().now().to_msg()
        message.header.frame_id = self.events.frame_id
        message.mission_id = self.mission_id
        message.event_id = event.event_id
        message.sequence = event.sequence
        message.event_type = event.event_type
        message.waypoint_id = event.waypoint_id
        message.section_id = event.section_id
        for output, values in (
            (message.boundary_position, event.boundary_position),
            (message.target_position, event.target_position),
        ):
            output.x, output.y, output.z = values
        message.activation_distance = event.activation_distance
        self.publisher.publish(message)

    def _heartbeat(self):
        if self.active_event is not None:
            self._publish_target()

    def _on_command(self, message):
        if self.active_event is None:
            return
        try:
            stamp_ns = Time.from_msg(message.header.stamp).nanoseconds
            now_ns = self.node.get_clock().now().nanoseconds
            accepted = self.guard.accept(
                message.mission_id,
                message.event_id,
                int(message.sequence),
                stamp_ns,
                now_ns,
                self.mission_id,
                self.active_event.event_id,
                self.activated_ns,
            )
            if not accepted:
                return
            speed = float(message.speed_limit_mps)
            if (not math.isfinite(speed) or speed < 0.0
                    or (speed == 0.0 and not message.hold_required)):
                raise RuntimeError('Invalid road-stop speed command')
            if message.cancel_required:
                raise RuntimeError(
                    message.reason or 'Road-stop controller requested cancel'
                )
            source_age = (now_ns - stamp_ns) * 1e-9
            self.latest_speed_limit = speed
            self.hold_required = bool(message.hold_required)
            self.command_expires_at = command_expiry(
                time.monotonic(), source_age, self.COMMAND_TIMEOUT
            )
        except Exception as error:
            self.fault = str(error)

    def _on_event(self, message):
        if self.active_event is None:
            return
        stamp_ns = Time.from_msg(message.header.stamp).nanoseconds
        if stamp_ns < self.activated_ns:
            return
        if (message.mission_id != self.mission_id
                or message.event_id != self.active_event.event_id):
            return
        self.resume_authorized = (
            message.state == message.STATE_RESUME_AUTHORIZED
        )

    def _validate_command(self):
        if self.fault is not None:
            raise RuntimeError(self.fault)
        if (self.command_expires_at is None
                or time.monotonic() > self.command_expires_at):
            raise RuntimeError('Road-stop control command timed out')

    def poll(self, nominal_limit):
        if self.active_event is None:
            return None
        self._validate_command()
        if self.hold_required:
            raise RoadStopHold('Mandatory road stop requested hold')
        if self.latest_speed_limit is None:
            return nominal_limit
        return min(float(nominal_limit), self.latest_speed_limit)

    def _release_reasons(self, gate, motion, manager):
        reasons = list(motion.whill.failure_reasons())
        if not motion.whill.stopped():
            reasons.append('WHILL motor stop is not stable')
        reasons.extend(gate.safety.raw_reasons())
        for reason in motion.failure_reasons():
            if reason not in reasons:
                reasons.append(reason)
        if not manager.hold:
            reasons.append('route HOLD is not active')
        return reasons

    def wait_for_resume(self, nav, gate, motion, manager, wait_stopped,
                        timeout=None):
        if self.active_event is None:
            raise RuntimeError('No active mandatory road stop')
        if not sys.stdin.isatty():
            raise RuntimeError(
                'Mandatory road-stop release requires an interactive terminal'
            )
        manager.set_hold(True)
        # Navigation safety intentionally becomes unhealthy when WHILL
        # feedback is lost.  Retain HOLD and wait for recovery here instead of
        # using the generic wait_stopped helper, which aborts on that fault.
        # Release checks below remain fail-closed.
        motion.reset_stop_confirmation()
        deadline = None if timeout is None else time.monotonic() + timeout
        descriptor = sys.stdin.fileno()
        original_settings = termios.tcgetattr(descriptor)
        authorization_requested = False
        print(
            f'{self.active_event.event_id}: stopped; '
            'press SPACE once to request release',
            flush=True,
        )
        try:
            tty.setcbreak(descriptor)
            termios.tcflush(descriptor, termios.TCIFLUSH)
            while rclpy.ok():
                rclpy.spin_once(nav, timeout_sec=0.05)
                manager.assert_healthy()
                self._validate_command()
                if not manager.hold:
                    raise RuntimeError('Mandatory road-stop HOLD was lost')

                whill_reasons = motion.whill.failure_reasons()
                newly_sustained, recovered = self.whill_fault.update(
                    bool(whill_reasons)
                )
                if whill_reasons:
                    authorization_requested = False
                    self.resume_authorized = False
                    if newly_sustained:
                        self.node.get_logger().error(
                            'WHILL state fault persisted for '
                            f'{self.whill_fault.grace_sec:.1f}s; '
                            'retaining mandatory road-stop HOLD: '
                            + '; '.join(whill_reasons)
                        )
                elif recovered:
                    motion.reset_stop_confirmation()
                    self.node.get_logger().info(
                        'WHILL state recovered; restarting stop '
                        'stability confirmation'
                    )

                readable, _, _ = select.select(
                    [descriptor], [], [], 0.0
                )
                if readable:
                    key = os.read(descriptor, 1)
                    if not key:
                        raise RuntimeError('Operator terminal disconnected')
                    if (is_operator_release_key(key)
                            and not authorization_requested):
                        reasons = self._release_reasons(
                            gate, motion, manager
                        )
                        if reasons:
                            self.node.get_logger().warning(
                                'Ignoring road-stop release key: '
                                + '; '.join(reasons)
                            )
                        else:
                            gate.safety.acknowledge()
                            if gate.healthy():
                                self.resume_authorized = False
                                self._request_authorization(nav)
                                authorization_requested = True
                            else:
                                self.node.get_logger().warning(
                                    'Ignoring road-stop release key: '
                                    + '; '.join(gate.failure_reasons())
                                )
                if (authorization_requested and self.resume_authorized
                        and not self._release_reasons(
                            gate, motion, manager
                        )):
                    break
                if deadline is not None and time.monotonic() >= deadline:
                    raise RuntimeError('Mandatory road-stop resume timed out')
        finally:
            termios.tcsetattr(
                descriptor, termios.TCSANOW, original_settings
            )

        self._confirm_resume(nav, gate, motion, manager)

    def _confirm_resume(self, nav, gate, motion, manager):
        if not rclpy.ok():
            raise RuntimeError('ROS shutdown during mandatory stop wait')
        self._validate_command()
        reasons = self._release_reasons(gate, motion, manager)
        if reasons:
            raise RuntimeError(
                'Road-stop conditions changed before confirmation: '
                + '; '.join(reasons)
            )
        if not self.confirm_client.wait_for_service(timeout_sec=3.0):
            raise RuntimeError('Road-stop confirmation service unavailable')
        event = self.active_event
        request = ConfirmStopResume.Request()
        request.mission_id = self.mission_id
        request.event_id = event.event_id
        future = self.confirm_client.call_async(request)
        rclpy.spin_until_future_complete(nav, future, timeout_sec=3.0)
        self._validate_command()
        reasons = self._release_reasons(gate, motion, manager)
        if reasons:
            raise RuntimeError(
                'Road-stop conditions changed during confirmation: '
                + '; '.join(reasons)
            )
        if (not future.done() or future.result() is None
                or not future.result().confirmed):
            raise RuntimeError('Road-stop resume confirmation rejected')
        if self.active_event is not event:
            raise RuntimeError('Road-stop event changed during confirmation')
        self.completed_event_ids.add(event.event_id)
        self.active_event = None
        self.activated_ns = None
        self.command_expires_at = None
        self.latest_speed_limit = None
        self.hold_required = False
        self.resume_authorized = False

    def _request_authorization(self, nav):
        self._validate_command()
        if not self.authorize_client.wait_for_service(timeout_sec=3.0):
            raise RuntimeError('Road-stop authorization service unavailable')
        event = self.active_event
        request = AuthorizeStop.Request()
        request.mission_id = self.mission_id
        request.event_id = event.event_id
        future = self.authorize_client.call_async(request)
        rclpy.spin_until_future_complete(nav, future, timeout_sec=3.0)
        self._validate_command()
        if self.active_event is not event:
            raise RuntimeError('Road-stop event changed during authorization')
        if (not future.done() or future.result() is None
                or not future.result().authorized):
            reason = (
                future.result().reason
                if future.done() and future.result() is not None
                else 'no response'
            )
            raise RuntimeError(
                f'Road-stop release authorization rejected: {reason}'
            )

    def close(self):
        self.timer.cancel()
        self.active_event = None
