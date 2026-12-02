"""Minimal Nav2 action client for continuous waypoint missions."""

import time

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import FollowPath, Spin

from route_timing import timing


class RouteNavigator(Node):

    def __init__(self, node_name='waypoint_route_runner'):
        super().__init__(node_name)

        self.follow_path_client = ActionClient(
            self, FollowPath, '/follow_path',
        )
        self.spin_client = ActionClient(
            self, Spin, '/spin',
        )

        self.goal_handle = None
        self.result_future = None
        self.goal_uncertain = False

    def wait_until_active(self):
        nodes = (
            '/map_server',
            '/controller_server',
            '/behavior_server',
            '/velocity_smoother',
        )

        deadline = time.monotonic() + timing(
            self, 'nav2_startup_timeout_sec',
        )

        for name in nodes:
            client = self.create_client(
                GetState, name + '/get_state',
            )

            try:
                while rclpy.ok() and time.monotonic() < deadline:
                    remaining = deadline - time.monotonic()

                    if not client.wait_for_service(
                            timeout_sec=max(0.0, min(0.2, remaining))):
                        continue

                    future = client.call_async(GetState.Request())

                    remaining = max(0.0, deadline - time.monotonic())
                    rclpy.spin_until_future_complete(
                        self, future,
                        timeout_sec=min(1.0, remaining),
                    )

                    if not future.done():
                        client.remove_pending_request(future)
                        continue

                    response = future.result()

                    if (response is not None
                            and response.current_state.id == State.PRIMARY_STATE_ACTIVE):
                        self.get_logger().info(f'{name}: active')
                        break

                    rclpy.spin_once(self, timeout_sec=0.05)
                else:
                    raise RuntimeError(f'{name}: lifecycle startup timeout')

            finally:
                self.destroy_client(client)

    def send_goal(self, client, goal):
        if self.goal_uncertain:
            raise RuntimeError(
                'Previous goal state uncertain; reset Nav2 before retry',
            )

        if self.result_future is not None:
            if not self.result_future.done():
                raise RuntimeError('Previous navigation goal is still active')
            self.result_status()

        deadline = time.monotonic() + timing(
            self, 'action_server_timeout_sec',
        )

        while not client.server_is_ready():
            if not rclpy.ok() or time.monotonic() >= deadline:
                raise RuntimeError('Navigation action server unavailable')

            rclpy.spin_once(self, timeout_sec=0.05)

        self.goal_handle = None
        self.result_future = None
        self.goal_uncertain = True

        future = client.send_goal_async(goal)

        rclpy.spin_until_future_complete(
            self, future,
            timeout_sec=timing(self, 'action_accept_timeout_sec'),
        )

        if not future.done():
            raise RuntimeError(
                'Action acceptance timeout; goal state uncertain',
            )

        self.goal_handle = future.result()

        if self.goal_handle is None:
            raise RuntimeError('Navigation goal response unavailable')

        if not self.goal_handle.accepted:
            self.goal_uncertain = False
            raise RuntimeError('Navigation goal rejected')

        self.result_future = self.goal_handle.get_result_async()
        self.goal_uncertain = False

    def send_path(self, path, goal_checker_id):
        goal = FollowPath.Goal(
            path=path,
            controller_id='FollowPath',
            goal_checker_id=goal_checker_id,
        )

        self.send_goal(self.follow_path_client, goal)

    def send_spin(self, spin_dist, time_allowance):
        goal = Spin.Goal()
        goal.target_yaw = float(spin_dist)
        goal.time_allowance = Duration(sec=int(time_allowance))

        self.send_goal(self.spin_client, goal)

    def task_complete(self):
        if self.goal_uncertain or self.result_future is None:
            raise RuntimeError('Navigation task state unavailable')

        rclpy.spin_once(self, timeout_sec=0.05)
        return self.result_future.done()

    def result_status(self):
        if (self.goal_uncertain or self.result_future is None
                or not self.result_future.done()):
            raise RuntimeError('Navigation result unavailable')

        response = self.result_future.result()

        terminal_states = (
            GoalStatus.STATUS_SUCCEEDED,
            GoalStatus.STATUS_CANCELED,
            GoalStatus.STATUS_ABORTED,
        )

        if response is None or response.status not in terminal_states:
            raise RuntimeError('Invalid navigation result')

        return response.status

    def cancel_and_confirm(self, timeout=None):
        if self.goal_uncertain:
            return False

        if self.goal_handle is None or self.result_future is None:
            return False

        if timeout is None:
            timeout = timing(self, 'cancel_confirmation_timeout_sec')

        if self.result_future.done():
            self.result_status()
            return True

        deadline = time.monotonic() + timeout
        cancel_future = self.goal_handle.cancel_goal_async()

        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)

            if self.result_future.done():
                self.result_status()
                return True

            if cancel_future.done():
                response = cancel_future.result()

                if response is None or not response.goals_canceling:
                    return False

                break

        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)

            if self.result_future.done():
                self.result_status()
                return True

        return False