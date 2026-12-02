"""ROS adapter for fail-closed mandatory road-stop Runner integration."""
import math
import time

import rclpy
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from rclpy.time import Time

from navigation_interfaces.msg import StopControlCommand, StopEvent, StopTarget
from navigation_interfaces.srv import ConfirmStopResume

from road_stop_events import CommandSequenceGuard


def _qos(transient=False):
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=(DurabilityPolicy.TRANSIENT_LOCAL
                    if transient else DurabilityPolicy.VOLATILE),
    )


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
        self.activated_ns = None
        self.last_command_received = None
        self.latest_speed_limit = None
        self.hold_required = False
        self.resume_authorized = False
        self.fault = None
        self.guard = CommandSequenceGuard(self.COMMAND_TIMEOUT)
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
        self.timer = node.create_timer(
            self.HEARTBEAT_PERIOD, self._heartbeat
        )

    def event_for_waypoint(self, waypoint_id):
        return self.events.for_waypoint(waypoint_id)

    def activate_if_due(self, event, remaining_distance):
        if event is None or self.active_event is not None:
            return
        if remaining_distance > event.activation_distance:
            return
        if not math.isfinite(remaining_distance) or remaining_distance < 0.0:
            raise RuntimeError('Invalid distance to mandatory road stop')
        self.active_event = event
        self.activated_ns = self.node.get_clock().now().nanoseconds
        self.last_command_received = time.monotonic()
        self.latest_speed_limit = None
        self.hold_required = False
        self.resume_authorized = False
        self.fault = None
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
            accepted = self.guard.accept(
                message.mission_id,
                message.event_id,
                int(message.sequence),
                stamp_ns,
                self.node.get_clock().now().nanoseconds,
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
            self.latest_speed_limit = speed
            self.hold_required = bool(message.hold_required)
            self.last_command_received = time.monotonic()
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

    def poll(self, nominal_limit):
        if self.active_event is None:
            return None
        if self.fault is not None:
            raise RuntimeError(self.fault)
        if (time.monotonic() - self.last_command_received
                > self.COMMAND_TIMEOUT):
            raise RuntimeError('Road-stop control command timed out')
        if self.hold_required:
            raise RoadStopHold('Mandatory road stop requested hold')
        if self.latest_speed_limit is None:
            return nominal_limit
        return min(float(nominal_limit), self.latest_speed_limit)

    def wait_for_resume(self, nav, gate, motion, manager, wait_stopped,
                        timeout=None):
        if self.active_event is None:
            raise RuntimeError('No active mandatory road stop')
        manager.set_hold(True)
        wait_stopped(nav, gate, motion)
        deadline = None if timeout is None else time.monotonic() + timeout
        while rclpy.ok():
            rclpy.spin_once(nav, timeout_sec=0.05)
            manager.assert_healthy()
            if not gate.healthy():
                raise RuntimeError(
                    'Health failure during mandatory stop wait: '
                    + '; '.join(gate.failure_reasons())
                )
            if self.fault is not None:
                raise RuntimeError(self.fault)
            if (time.monotonic() - self.last_command_received
                    > self.COMMAND_TIMEOUT):
                raise RuntimeError('Road-stop control command timed out')
            if not motion.stopped():
                raise RuntimeError('Robot moved during mandatory stop wait')
            if self.resume_authorized:
                break
            if deadline is not None and time.monotonic() >= deadline:
                raise RuntimeError('Mandatory road-stop resume timed out')
        if not rclpy.ok():
            raise RuntimeError('ROS shutdown during mandatory stop wait')
        if not self.confirm_client.wait_for_service(timeout_sec=3.0):
            raise RuntimeError('Road-stop confirmation service unavailable')
        request = ConfirmStopResume.Request()
        request.mission_id = self.mission_id
        request.event_id = self.active_event.event_id
        future = self.confirm_client.call_async(request)
        rclpy.spin_until_future_complete(nav, future, timeout_sec=3.0)
        if (not future.done() or future.result() is None
                or not future.result().confirmed):
            raise RuntimeError('Road-stop resume confirmation rejected')
        self.active_event = None
        self.activated_ns = None
        self.latest_speed_limit = None
        self.hold_required = False
        self.resume_authorized = False

    def close(self):
        self.timer.cancel()
        self.active_event = None
