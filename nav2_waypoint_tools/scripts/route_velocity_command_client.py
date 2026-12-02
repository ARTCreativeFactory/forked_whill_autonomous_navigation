#!/usr/bin/env python3

import json
import math
import time
import uuid

import rclpy
from route_timing import timing
from rclpy.clock import Clock, ClockType
from rclpy.parameter import Parameter
from rcl_interfaces.srv import SetParametersAtomically
from std_msgs.msg import String
from std_srvs.srv import Trigger

from rcl_interfaces.srv import SetParametersAtomically
from nav2_msgs.msg import SpeedLimit
from std_msgs.msg import String
from std_srvs.srv import Trigger


class VelocityCommandClient:

    def __init__(self, node, initial_limit,
                 update_period=0.1, response_timeout=0.5,
                 publish_nav2_limit=False):

        self.node = node
        self.session = uuid.uuid4().hex
        self.sequence = -1

        self.speed_limit = float(initial_limit)
        self.hold = True

        self.speed_publisher = (
            node.create_publisher(SpeedLimit, '/speed_limit', 10)
            if publish_nav2_limit else None
        )

        self.active = False
        self.updating = False
        self.fault = None
        self.safety_latched = False
        self.release_sequence = None
        self.status_subscription = node.create_subscription(
            String, '/navigation/velocity_command_status', self.on_status, 10)

        self.response_timeout = response_timeout
        self.pending = None
        self.sent_at = None
        self.timer = None

        if not math.isfinite(self.speed_limit) or self.speed_limit <= 0.0:
            raise ValueError('Invalid initial speed limit')

        self.client = node.create_client(
            SetParametersAtomically,
            '/velocity_command_manager/set_parameters_atomically',
        )

        self.clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.update_period = update_period

    def publish_speed_limit(self):
        if self.speed_publisher is None:
            return
        msg = SpeedLimit()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.percentage = False
        msg.speed_limit = self.speed_limit
        self.speed_publisher.publish(msg)

    def on_status(self, msg):
        try:
            status = json.loads(msg.data)
            if (not self.hold and self.release_sequence is not None
                    and status.get('route_session') == self.session
                    and type(status.get('route_sequence')) is int
                    and status['route_sequence'] >= self.release_sequence
                    and status.get('route_hold') is False
                    and status.get('safety_latched') is True):
                self.safety_latched = True
        except (ValueError, TypeError, AttributeError):
            pass

    def acknowledge_safety(self):
        if not self.active or not self.hold:
            raise RuntimeError('Safety acknowledgement requires active hold')
        client = self.node.create_client(Trigger, '/velocity_command_manager/acknowledge_safety')
        try:
            if not client.wait_for_service(timeout_sec=timing(self.node, 'manager_ack_service_timeout_sec')):
                raise RuntimeError('Watchdog safety acknowledgement service unavailable')
            future = client.call_async(Trigger.Request())
            rclpy.spin_until_future_complete(self.node, future, timeout_sec=timing(self.node, 'manager_ack_response_timeout_sec'))
            if not future.done() or future.result() is None or not future.result().success:
                raise RuntimeError('Watchdog rejected or did not confirm safety acknowledgement')
            self.assert_healthy()
        finally:
            self.node.destroy_client(client)

    def _send(self):
        if self.pending is not None:
            raise RuntimeError('Previous watchdog request is pending')

        if self.fault is not None:
            raise RuntimeError(self.fault)

        self.sequence += 1

        request = SetParametersAtomically.Request()
        request.parameters = [
            Parameter('route_session', value=self.session).to_parameter_msg(),
            Parameter('route_sequence', value=self.sequence).to_parameter_msg(),
            Parameter('route_speed_limit', value=self.speed_limit).to_parameter_msg(),
            Parameter('route_hold', value=self.hold).to_parameter_msg(),
        ]

        self.sent_at = time.monotonic()
        try:
            self.pending = self.client.call_async(request)
        except Exception as error:
            self.fault = f'Watchdog request failed: {error}'
            raise RuntimeError(self.fault) from error

    def _poll(self):
        if self.pending is None:
            return

        if time.monotonic() - self.sent_at > self.response_timeout:
            self.fault = 'Watchdog response timeout'
            self.pending = None
            return

        if self.pending.done():
            try:
                response = self.pending.result()

                if response is None:
                    self.fault = 'Watchdog returned no response'
                elif not response.result.successful:
                    self.fault = response.result.reason

            except Exception as error:
                self.fault = f'Watchdog communication failed: {error}'

            self.pending = None

    def _wait_response(self):
        while rclpy.ok() and self.pending is not None:
            rclpy.spin_once(self.node, timeout_sec=0.02)
            self._poll()

        if not rclpy.ok():
            raise RuntimeError('ROS shutdown during watchdog request')

        self.assert_healthy()

    def _tick(self):
        if not self.active or self.updating:
            return
        self._poll()
        if self.fault is not None:
            return
        try:
            self.publish_speed_limit()
            if self.pending is None:
                self._send()
        except Exception as error:
            self.fault = str(error)

    def assert_healthy(self):
        if self.fault is not None:
            raise RuntimeError(self.fault)

    def start(self):
        if self.active or self.sequence != -1:
            raise RuntimeError('Watchdog session already started')

        if not self.client.wait_for_service(timeout_sec=timing(self.node, 'manager_service_wait_timeout_sec')):
            raise RuntimeError('Watchdog service unavailable')

        # New sessions always start with a stop hold
        self.hold = True
        self._send()
        self._wait_response()

        self.active = True
        self.timer = self.node.create_timer(
            self.update_period,
            self._tick,
            clock=self.clock,
        )
        self.publish_speed_limit()

    def set_state(self, *, speed_limit=None, hold=None):
        if not self.active:
            raise RuntimeError('Watchdog session is not active')
        self.assert_healthy()
        self.updating = True
        try:
            self._wait_response()
            if speed_limit is not None:
                value = float(speed_limit)
                if not math.isfinite(value) or value <= 0.0:
                    raise ValueError('Invalid route speed limit')
                self.speed_limit = value
            if hold is not None:
                if type(hold) is not bool:
                    raise ValueError('hold must be boolean')
                if hold != self.hold:
                    self.safety_latched = False
                    self.release_sequence = None if hold else self.sequence + 1
                self.hold = hold
            self._send()
            self._wait_response()
            if speed_limit is not None:
                self.publish_speed_limit()
        finally:
            self.updating = False

    def set_hold(self, hold):
        self.set_state(hold=hold)

    def set_speed_limit(self, speed_limit):
        self.set_state(speed_limit=speed_limit)

    def stop_updates(self):
        self.active = False

        if self.timer is not None:
            self.timer.cancel()

    def close(self):
        try:
            if self.active:
                self.set_hold(True)
        finally:
            self.stop_updates()
