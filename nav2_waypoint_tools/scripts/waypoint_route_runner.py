#!/usr/bin/env python3
"""Validate a saved waypoint route; issue Nav2 actions only with --execute.

Ordered intermediate visits; stop/yaw/final points terminate FollowPath.
No forced motion on load.
"""
import argparse
import json
import uuid
from datetime import datetime, timezone
import math
from pathlib import Path
import sys
import time

import rclpy
from rclpy.utilities import remove_ros_args
from route_timing import declare_route_timing, timing
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from std_msgs.msg import String
from rclpy.duration import Duration
from rclpy.clock import Clock, ClockType
from route_progress import RouteProgress
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener
import yaml

from trajectory_waypoint_navigator import load_grid_map, load_footprint
from waypoint_route_core import load_route, route_heading, filter_unsafe_route
from saved_global_route import load_saved_route, make_path, verify_live_configuration, send_path, digest
from route_recovery import RouteRecovery, planar_transform
from route_velocity_command_client import VelocityCommandClient
from robot_system_monitor.health import RobotMotionMonitor, UrgHealthGate, require_healthy
from robot_system_monitor.safety_client import SafetyClient
from mission_execution import execute_mission
from mission_route import protected
from types import SimpleNamespace

from nav2_msgs.msg import SpeedLimit


class WaypointEventPublisher:
    """Publish one structured announcement event per route state transition."""

    def __init__(self, node, waypoints):
        self.node = node
        self.publisher = node.create_publisher(String, '/navigation/waypoint_event', 10)
        self.mission_id = uuid.uuid4().hex
        self.sequence = 0
        self.progress = RouteProgress(self.mission_id, waypoints)
        self.status_publisher = node.create_publisher(String, '/navigation/route_status', 10)
        self.status_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.status_timer = node.create_timer(0.5, self.publish_status, clock=self.status_clock)

    def publish_status(self):
        try:
            data = json.dumps(self.progress.snapshot(), ensure_ascii=False, allow_nan=False)
            self.status_publisher.publish(String(data=data))
        except Exception as error:
            self.node.get_logger().warning(f'Route telemetry unavailable: {error}', throttle_duration_sec=5.0)

    def set_phase(self, phase, waypoint_id=None, wait_deadline=None):
        try:
            self.progress.set_phase(phase, waypoint_id, wait_deadline)
            self.publish_status()
        except Exception as error:
            self.node.get_logger().warning(f'Route telemetry unavailable: {error}', throttle_duration_sec=5.0)

    def send(self, event, waypoint_id=None, reason=None):
        self.sequence += 1
        data = {'mission_id': self.mission_id, 'sequence': self.sequence, 'event': event}
        if waypoint_id is not None:
            data['waypoint_id'] = waypoint_id
        if reason is not None:
            data['reason'] = str(reason)
        try:
            self.progress.event(event, waypoint_id, reason)
            if not rclpy.ok(context=self.node.context):
                return
            self.publisher.publish(String(data=json.dumps(data, ensure_ascii=False)))
            self.publish_status()
        except Exception as error:
            print(f'Route telemetry unavailable: {error}', file=sys.stderr)

    def flush(self):
        # Prevent final completed/aborted events being lost at publisher shutdown.
        try:
            event_acked = self.publisher.wait_for_all_acked(Duration(seconds=0.5))
            status_acked = self.status_publisher.wait_for_all_acked(Duration(seconds=0.5))
            return event_acked and status_acked
        except Exception:
            return False

class RouteSpeedPublisher:

    def __init__(self, nav, initial_limit):
        self.nav = nav
        self.limit = float(initial_limit)
        self.publisher = nav.create_publisher(
            SpeedLimit, '/speed_limit', 10
        )

        # Periodically reapply the current speed limit
        self.timer = nav.create_timer(0.1, self.publish)

    def set_limit(self, value):
        self.limit = float(value)
        self.publish()

    def publish(self):
        msg = SpeedLimit()
        msg.header.stamp = self.nav.get_clock().now().to_msg()
        msg.percentage = False
        msg.speed_limit = self.limit

        self.publisher.publish(msg)

def yaw_quaternion(yaw):
    return math.sin(yaw / 2), math.cos(yaw / 2)


def make_pose(nav, w, yaw):
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = nav.get_clock().now().to_msg()
    pose.pose.position.x = w.x
    pose.pose.position.y = w.y
    pose.pose.orientation.z, pose.pose.orientation.w = yaw_quaternion(yaw)
    return pose


def wait_for_gate(nav, gate, max_wait=None):
    if max_wait is None:
        max_wait = timing(nav, 'startup_health_timeout_sec')
    deadline = time.monotonic() + max_wait
    while time.monotonic() < deadline:
        rclpy.spin_once(nav, timeout_sec=0.1)
        safety = getattr(gate, 'safety', None)
        if gate.healthy() and (safety is None or safety.normal()):
            return
    require_healthy(gate, 'Route startup health check timed out')
    raise RuntimeError('Route startup requires normal safety state')

def wait_stopped(nav, gate, motion, timeout=None):
    if timeout is None:
        timeout = timing(nav, 'stop_confirmation_timeout_sec')
    motion.reset_stop_confirmation()
    deadline = time.monotonic() + timeout

    while rclpy.ok() and time.monotonic() < deadline:
        rclpy.spin_once(nav, timeout_sec=0.05)

        require_healthy(gate, 'Health check failed while stopping')

        if motion.stopped():
            return

    raise RuntimeError('Robot stop could not be confirmed')


def verify_control_point(nav, tf_buffer, waypoint, tolerance):
    transform = tf_buffer.lookup_transform(
        'map', 'base_link', Time(),
    )

    stamp = Time.from_msg(transform.header.stamp)
    age = (nav.get_clock().now() - stamp).nanoseconds * 1e-9

    if not 0.0 <= age <= timing(nav, 'control_point_tf_timeout_sec'):
        raise RuntimeError('Robot transform is stale')

    pos = transform.transform.translation
    error = math.hypot(
        pos.x - waypoint.x, pos.y - waypoint.y,
    )

    if not math.isfinite(error) or error > tolerance:
        raise RuntimeError(
            f'{waypoint.id}: position error {error:.3f} m '
            f'exceeds tolerance {tolerance:.3f} m'
        )


def wait_at_waypoint(nav, gate, motion, tf_buffer, waypoint, tolerance, events=None):
    deadline = time.monotonic() + waypoint.wait_time_sec
    if events is not None:
        events.set_phase('waiting', waypoint.id, wait_deadline=deadline)

    while rclpy.ok():
        rclpy.spin_once(nav, timeout_sec=0.05)

        require_healthy(gate, 'Health check failed during waypoint wait')

        if not motion.stopped():
            raise RuntimeError('Robot moved during waypoint wait')

        verify_control_point(nav, tf_buffer, waypoint, tolerance)

        if time.monotonic() >= deadline:
            return

    raise RuntimeError('ROS shutdown during waypoint wait')


def cancel_and_confirm(nav, timeout=None):
    """Request cancellation and wait for a terminal result within timeout."""
    if timeout is None:
        timeout = timing(nav, 'cancel_confirmation_timeout_sec')
    goal_handle = getattr(nav, 'goal_handle', None)
    result_future = getattr(nav, 'result_future', None)

    if goal_handle is None or result_future is None:
        return False

    if result_future.done():
        nav.isTaskComplete()
        return True

    deadline = time.monotonic() + timeout
    try:
        cancel_future = goal_handle.cancel_goal_async()
    except Exception as error:
        nav.get_logger().error(f'Cancel request failed: {error}')
        return False

    accepted = False
    while rclpy.ok() and time.monotonic() < deadline:
        remaining = max(0.0, deadline - time.monotonic())
        rclpy.spin_once(nav, timeout_sec=min(0.1, remaining))

        if result_future.done():
            nav.isTaskComplete()
            return True

        if cancel_future.done():
            try:
                response = cancel_future.result()
                accepted = bool(response and response.goals_canceling)
            except Exception as error:
                nav.get_logger().error(f'Cancel response failed: {error}')
                return False
            break

    if not accepted:
        return False

    while rclpy.ok() and time.monotonic() < deadline:
        remaining = max(0.0, deadline - time.monotonic())
        rclpy.spin_once(nav, timeout_sec=min(0.1, remaining))

        if result_future.done():
            nav.isTaskComplete()
            return True

    return False


def abort_motion(nav, watchdog):
    hold_confirmed = True
    canceled = True
    if watchdog is not None:
        try:
            watchdog.close()
        except Exception as error:
            hold_confirmed = False
            nav.get_logger().error(
                f'Watchdog hold request failed: {error}'
            )
        finally:
            watchdog.stop_updates()
    future = getattr(nav, 'result_future', None)
    if future is not None and not future.done():
        try:
            canceled = cancel_and_confirm(nav)
        except Exception as error:
            canceled = False
            nav.get_logger().error(
                f'Navigation cancellation failed: {error}'
            )
    return hold_confirmed and canceled


def release_for_task(nav, gate, watchdog):
    require_healthy(gate, 'Health check failed before motion')
    if watchdog is not None:
        future = getattr(nav, 'result_future', None)
        if future is None:
            raise RuntimeError('Navigation task has no result future')
        if not future.done():
            watchdog.set_hold(False)


class RouteSafetyGate:
    def __init__(self, safety, motion, watchdog):
        self.safety, self.motion, self.watchdog = safety, motion, watchdog

    def failure_reasons(self):
        reasons = self.safety.failure_reasons() + self.motion.failure_reasons()
        if not self.watchdog.active:
            reasons.append('watchdog: inactive')
        if self.watchdog.fault is not None:
            reasons.append(f'watchdog: {self.watchdog.fault}')
        return reasons

    def healthy(self):
        return not self.failure_reasons()


class SafetyPause(RuntimeError):
    pass


def wait_for_safety_resume(nav, gate, motion, watchdog, events, reason, timeout=120.0):
    """Cancel the active goal and retain hold until a deliberate resume request."""
    from std_srvs.srv import Trigger
    watchdog.set_hold(True)
    if not cancel_and_confirm(nav):
        raise RuntimeError('Safety pause: action cancellation not confirmed')
    motion.reset_stop_confirmation()
    events.set_phase('safe_hold')
    nav.get_logger().warning(f'SAFE HOLD: {reason}; resume service requires healthy inputs and confirmed stop')
    ready_since = ready_token = None
    requested = False
    requested_token = None
    deadline = time.monotonic() + timeout

    def ready():
        return (watchdog.active and watchdog.hold and watchdog.fault is None
                and motion.stopped() and gate.safety.normal())

    def request_resume(_request, response):
        nonlocal requested, requested_token
        if (ready_since is None or time.monotonic() - ready_since < timing(nav, 'resume_ready_stable_time_sec')
                or ready_token != gate.safety.token or not ready()):
            response.success = False
            response.message = 'Not ready: hold, healthy sensors and confirmed stop required'
        else:
            requested, requested_token = True, gate.safety.token
            response.success = True
            response.message = 'Resume requested; remaining path and footprint will be checked'
        return response

    service = nav.create_service(Trigger, '/navigation/resume', request_resume)
    try:
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(nav, timeout_sec=0.05)
            watchdog.assert_healthy()
            if not ready():
                ready_since, ready_token, requested = None, None, False
                continue
            if ready_since is None or ready_token != gate.safety.token:
                ready_since, ready_token, requested = time.monotonic(), gate.safety.token, False
            if requested and requested_token == gate.safety.token:
                watchdog.acknowledge_safety()
                if not ready() or requested_token != gate.safety.token:
                    ready_since, ready_token, requested = None, None, False
                    continue
                gate.safety.acknowledge()
                require_healthy(gate, 'Safety resume validation failed')
                return
            if requested:
                ready_since, ready_token, requested = None, None, False
        raise RuntimeError('Safety pause: resume timed out; stopped')
    finally:
        nav.destroy_service(service)


def wait_nav_task(nav, gate, timeout, watchdog=None, *, allow_safety_pause=False, on_progress=None):
    started = time.monotonic()
    while rclpy.ok():
        completed = nav.isTaskComplete()
        if allow_safety_pause:
            safety_reasons = gate.safety.failure_reasons()
            if watchdog.safety_latched:
                safety_reasons.append('watchdog: safety fault latched')
            if safety_reasons:
                raise SafetyPause('; '.join(safety_reasons))
        require_healthy(gate, 'Route health check failed during navigation')
        if on_progress is not None and not completed:
            on_progress()
        if completed:
            if watchdog is not None:
                watchdog.set_hold(True)
            return (
                'succeeded'
                if nav.getResult() == TaskResult.SUCCEEDED
                else 'failed'
            )
        if time.monotonic() - started > timeout:
            if watchdog is not None:
                watchdog.set_hold(True)
            if not cancel_and_confirm(nav):
                raise RuntimeError('Goal timeout: cancellation not confirmed')
            return 'timeout'
    raise RuntimeError('ROS shutdown during navigation')


def robot_yaw(tf_buffer, lookup_timeout=0.4):
    transform = tf_buffer.lookup_transform('map', 'base_link', Time(), timeout=Duration(seconds=lookup_timeout))
    q = transform.transform.rotation
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def normalized_angle(value):
    return (value + math.pi) % (2 * math.pi) - math.pi


def ensure_heading(nav, tf_buffer, gate, target_yaw, tolerance, timeout, watchdog=None):
    current = robot_yaw(tf_buffer, timing(nav, 'yaw_tf_lookup_timeout_sec'))
    delta = normalized_angle(target_yaw - current)
    if abs(delta) <= tolerance:
        return True
    require_healthy(gate, 'Health check failed before yaw alignment')
    if not nav.spin(
            spin_dist=delta, time_allowance=math.ceil(timeout)):
        return False
    release_for_task(nav, gate, watchdog)
    if wait_nav_task(nav, gate, timeout, watchdog) != 'succeeded':
        return False
    return abs(
        normalized_angle(target_yaw - robot_yaw(tf_buffer, timing(nav, 'yaw_tf_lookup_timeout_sec')))
    ) <= tolerance


def check_current_footprint(guard, gate, motion, watchdog):
    """Check the actual padded footprint without additional route clearance."""
    guard.check_hold(gate, motion, watchdog)
    local_grid, translation, map_yaw = guard.snapshot(gate, motion, watchdog)
    current = guard.current_pose()
    local_pose = planar_transform(current, translation, map_yaw)
    safe, reason = local_grid.clearance_check(
        *local_pose, guard.footprint, 0.0, True
    )
    if not safe:
        raise RuntimeError(
            f'Current footprint unsafe in local costmap at '
            f'({current[0]:.3f}, {current[1]:.3f}): {reason}'
        )
    guard.check_hold(gate, motion, watchdog)
    return current


def check_position_goal_checker(params_file):
    with Path(params_file).open('r', encoding='utf-8') as stream:
        data = yaml.safe_load(stream)
    params = data['controller_server']['ros__parameters']
    checker_names = params['goal_checker_plugins']
    if len(checker_names) != 1 or params[checker_names[0]]['plugin'] != 'nav2_controller::PositionGoalChecker':
        raise ValueError('Execution requires controller_server PositionGoalChecker for yaw-free waypoints')
    return params


def parse_args():
    parser = argparse.ArgumentParser(description='Safe map-based waypoint route execution')
    parser.add_argument('--route', type=Path, required=True, help='Saved YAML route')
    parser.add_argument('--map-yaml', type=Path, required=True, help='Static occupancy map YAML')
    parser.add_argument('--nav2-params', type=Path, required=True, help='Nav2 parameters YAML')
    parser.add_argument('--clearance', type=float, default=0.05, help='Additional robot footprint clearance [m]')
    parser.add_argument('--plan-preview', action='store_true', help='Ask Nav2 Planner for each segment, no motion')
    parser.add_argument('--global-route-dir', type=Path, help='Complete evaluated route directory (report.yaml, path.csv)')
    parser.add_argument('--start-yaw-tolerance-deg', type=float, default=45.0, help='Deprecated; no initial heading restriction')
    parser.add_argument('--enable-route-recovery', action='store_true', help='Retry and skip blocked optional goals with MPPI only')
    parser.add_argument('--recovery-wait', type=float, default=5.0, help='Wait between obstacle checks [s]')
    parser.add_argument('--recovery-attempts', type=int, default=2, help='Maximum recovery attempts per target')
    parser.add_argument('--max-consecutive-skips', type=int, default=3)
    parser.add_argument('--recovery-max-offset', type=float, default=0.50, help='Maximum live pose offset from saved reference [m]')
    parser.add_argument('--execute', action='store_true', help='Actually send navigation or FollowPath and Spin goals')
    parser.add_argument('--route-control', action='store_true', help='Enable attributed route control with watchdog')
    parser.add_argument('--initial-speed-limit', type=float, default=0.25, help='Initial route speed limit [m/s]')
    parser.add_argument('--control-point-tolerance', type=float, default=0.25, help='Position tolerance for attributed waypoints [m]')
    parser.add_argument('--max-goal-time', type=float, default=120.0, help='Per FollowPath section timeout [s]')
    parser.add_argument('--safety-resume-timeout', type=float, default=120.0, help='Explicit resume wait after a safety pause [s]')
    parser.add_argument('--max-retries', type=int, default=1, help='Deprecated compatibility option; use --recovery-attempts')
    parser.add_argument('--yaw-tolerance-deg', type=float, default=15.0, help='Required terminal yaw tolerance [deg]')
    parser.add_argument('--results-file', type=Path, help='Execution result log YAML')
    parser.add_argument('--localization-mode', choices=['slam', 'ekf'], default='slam', help='Localization method used by bringup')
    parser.add_argument('--ekf-3d', action='store_true', help='Require filtered IMU orientation for 3-D EKF')
    args = parser.parse_args(remove_ros_args(args=sys.argv)[1:])
    if not math.isfinite(args.safety_resume_timeout) or not 1 <= args.safety_resume_timeout <= 600:
        parser.error('Invalid safety resume timeout')
    if args.max_goal_time <= 0 or not math.isfinite(args.max_goal_time) or args.max_retries < 0 or args.max_retries > 5:
        parser.error('Invalid goal timeout or retry count')
    if args.clearance < 0 or not math.isfinite(args.clearance):
        parser.error('Invalid clearance')
    if not 0.0 < args.yaw_tolerance_deg <= 180:
        parser.error('Invalid yaw tolerance')
    if args.enable_route_recovery and (not args.execute or not args.route_control):
        parser.error('Recovery requires execution with --route-control')
    if args.execute and not args.route_control:
        parser.error('Continuous mission execution requires --route-control')
    if (not math.isfinite(args.recovery_wait) or not 0.5 <= args.recovery_wait <= 60
            or not 1 <= args.recovery_attempts <= 5 or not 0 <= args.max_consecutive_skips <= 10
            or not math.isfinite(args.recovery_max_offset) or not 0 < args.recovery_max_offset <= 0.50):
        parser.error('Invalid recovery bounds')
    if args.global_route_dir is not None:
        if args.plan_preview:
            parser.error('--global-route-dir and --plan-preview are mutually exclusive')
        if args.execute and not args.route_control:
            parser.error('Saved route execution requires --route-control')
    if args.route_control and not args.execute:
        parser.error('--route-control requires --execute')
    if args.plan_preview and args.execute:
        parser.error('--plan-preview and --execute are mutually exclusive')
    if (not math.isfinite(args.initial_speed_limit)
            or args.initial_speed_limit <= 0.0):
        parser.error('Invalid initial speed limit')
    if (not math.isfinite(args.control_point_tolerance)
            or args.control_point_tolerance <= 0.0):
        parser.error('Invalid control point tolerance')
    if args.ekf_3d and args.localization_mode != 'ekf':
        parser.error('--ekf-3d requires --localization-mode ekf')
    if args.execute and args.localization_mode == 'ekf' and not args.route_control:
        parser.error('EKF navigation requires --route-control')
    return args


def main():
    args = parse_args()
    map_file = args.map_yaml.expanduser().resolve()
    params_file = args.nav2_params.expanduser().resolve()
    route = load_route(args.route, str(map_file))
    route.validate(require_goals=True)
    grid = load_grid_map(map_file)
    footprint = load_footprint(params_file)
    filtered, skipped = filter_unsafe_route(route, grid, footprint, args.clearance)
    if any(protected(w) and w.id in {entry['id'] for entry in skipped} for w in route.waypoints):
        raise ValueError('Static filtering excluded a protected waypoint')
    saved = None
    saved_metadata = None
    if args.global_route_dir is not None:
        if skipped:
            raise ValueError('A saved route cannot skip newly unsafe waypoints; regenerate the plan')
        directory = args.global_route_dir.expanduser().resolve(strict=True)
        saved = load_saved_route(directory, route)
        log = (args.results_file or args.route.expanduser().with_suffix('.results.yaml')).expanduser().resolve()
        if args.execute and (log.exists() or log.is_relative_to(directory) or log in {map_file, grid.image_path.resolve(), params_file, args.route.expanduser().resolve()}):
            raise ValueError('Choose a new --results-file outside the planning directory')
        saved_metadata = {'directory': str(directory), 'report_sha256': digest(directory / 'report.yaml'),
                          'path_sha256': digest(directory / 'path.csv')}
        print(f'Saved route validated: {len(saved)} segments; no runtime global replanning')
    print(f'Route: {len(route.waypoints)} points; map-safe: {len(filtered.waypoints)}; skipped: {len(skipped)}')
    for entry in skipped:
        print(f'  SKIP {entry["id"]}: {entry["reason"]}')
    for i, wp in enumerate(filtered.waypoints):
        speed = 'inherit' if wp.speed_limit_mps is None else f'{wp.speed_limit_mps:.2f} m/s'
        print(f'  {i+1}. {wp.id}: ({wp.x:.2f},{wp.y:.2f}), '
              f'required={not wp.skippable}, yaw_required={wp.orientation_required}, '
              f'wait={wp.wait_time_sec:g} s, speed={speed}')
    if not args.plan_preview and not args.execute:
        if saved is not None:
            print('SAVED ROUTE CHECK ONLY: no ROS actions or motion commands sent')
        else:
            print('OFFLINE PREVIEW ONLY. Add --plan-preview to query Nav2, --execute to move the robot.')
        return 0
    if args.execute:
        controller_params = check_position_goal_checker(params_file)
        has_attributes = any(
            w.wait_time_sec > 0.0 or w.speed_limit_mps is not None
            for w in route.waypoints
        )
        if has_attributes and not args.route_control:
            raise RuntimeError(
                'Attributed route requires --route-control'
            )
        if args.route_control:
            checker = controller_params['goal_checker_plugins'][0]
            xy_tolerance = float(
                controller_params[checker]['xy_goal_tolerance']
            )
            if not 0.0 < xy_tolerance <= args.control_point_tolerance:
                raise RuntimeError(
                    'Goal checker tolerance exceeds control point tolerance'
                )
            max_speed = float(
                controller_params['FollowPath']['vx_max']
            )
            if not 0.0 < args.initial_speed_limit <= max_speed:
                raise RuntimeError('Initial speed exceeds MPPI limit')
            for w in route.waypoints:
                if (w.speed_limit_mps is not None
                        and w.speed_limit_mps > max_speed):
                    raise RuntimeError(
                        f'{w.id}: speed exceeds MPPI limit'
                    )
    rclpy.init()
    nav = BasicNavigator(node_name='waypoint_route_runner')
    try:
        declare_route_timing(nav)
    except Exception:
        nav.destroy_node()
        rclpy.shutdown()
        raise
    events = WaypointEventPublisher(nav, route.waypoints) if args.execute else None
    safety = SafetyClient(nav, timeout=timing(nav, 'safety_heartbeat_timeout_sec'),
                          mode=args.localization_mode, require_ekf_3d=args.ekf_3d) if args.route_control else None
    gate = safety if safety is not None else (UrgHealthGate(nav, timeout=timing(nav, 'urg_diagnostic_timeout_sec')) if args.execute else None)
    tf_buffer = Buffer() if args.execute else None
    tf_listener = TransformListener(tf_buffer, nav, spin_thread=False) if args.execute else None
    watchdog = None
    speed_publisher = None
    motion = None
    results = [{'id': s['id'], 'status': 'skipped', 'reason': s['reason']} for s in skipped]
    preflight_skips = {entry['id']: entry for entry in results}
    try:
        if events is not None:
            events.publish_status()
        if args.execute:
            nav.waitUntilNav2Active(navigator='controller_server', localizer='map_server')
            verify_live_configuration(nav, map_file, params_file)
            wait_for_gate(nav, gate)
        else:
            nav.waitUntilNav2Active(navigator='planner_server', localizer='map_server')
        # Preflight all map-safe segments. If an optional segment is not plannable,
        # remove its target and plan the next segment from the last accepted pose.
        accepted = []
        previous = None
        start_index = 0
        if saved is not None or args.execute:
            accepted = [(w, make_pose(nav, w, route_heading(filtered, i)))
                        for i, w in enumerate(filtered.waypoints)]
            start_index = len(filtered.waypoints)  # execution plans once later, while held
        elif not args.execute:
            first = filtered.waypoints[0]
            previous = make_pose(nav, first, route_heading(filtered, 0))
            accepted.append((first, previous))
            start_index = 1
        for i in range(start_index, len(filtered.waypoints)):
            w = filtered.waypoints[i]
            pose = make_pose(nav, w, route_heading(filtered, i))
            print(f'[{i+1}/{len(filtered.waypoints)}] Planning to {w.id}...', flush=True)
            planned = nav.getPath(previous if previous is not None else pose, pose, use_start=(previous is not None))
            if planned is None or not planned.poses:
                if not w.skippable:
                    raise RuntimeError(f'No valid plan to required waypoint {w.id}; mission aborted')
                entry = {'id': w.id, 'status': 'skipped', 'reason': 'preflight_planner'}
                results.append(entry)
                preflight_skips[w.id] = entry
                print(f'SKIP {w.id}: planner returned no path')
                continue
            accepted.append((w, pose))
            previous = pose
        if not accepted or accepted[-1][0].skippable:
            raise RuntimeError('No reachable required final goal')
        print(f'Preflight complete: {len(accepted)} candidate waypoints')
        if not args.execute:
            print('PLAN PREVIEW ONLY: no movement commands sent')
            return 0
        if args.route_control:
            watchdog = VelocityCommandClient(
                nav, initial_limit=args.initial_speed_limit,
                response_timeout=timing(nav, 'manager_response_timeout_sec'),
            )
            watchdog.start()
            motion = RobotMotionMonitor(nav, timeout=timing(nav, 'odom_timeout_sec'),
                                        stable_time=timing(nav, 'stop_stable_time_sec'))
            gate = RouteSafetyGate(safety, motion, watchdog)
            speed_publisher = RouteSpeedPublisher(
                nav, args.initial_speed_limit,
            )
            speed_publisher.publish()
            events.progress.speed_limit = args.initial_speed_limit
            events.publish_status()
            wait_for_gate(nav, gate)
            wait_stopped(nav, gate, motion)

        connection_guard = RouteRecovery(nav, tf_buffer, grid, footprint, args.clearance, args)
        wait_for_gate(nav, gate)
        wait_stopped(nav, gate, motion)
        safety.acknowledge()
        helpers = SimpleNamespace(
            make_pose=make_pose, wait_stopped=wait_stopped,
            check_current_footprint=check_current_footprint, release_for_task=release_for_task,
            wait_nav_task=wait_nav_task, wait_for_safety_resume=wait_for_safety_resume,
            cancel_and_confirm=cancel_and_confirm, verify_control_point=verify_control_point,
            wait_at_waypoint=wait_at_waypoint, ensure_heading=ensure_heading,
            SafetyPause=SafetyPause, TaskResult=TaskResult,
        )
        execute_mission(nav, gate, motion, watchdog, speed_publisher, events,
                        connection_guard, filtered, saved, args, controller_params,
                        results, preflight_skips, tf_buffer, helpers)
        events.set_phase('finalizing')
        if watchdog is not None:
            watchdog.set_hold(True)
            wait_stopped(nav, gate, motion)
            watchdog.close()
        events.send('completed')
        print('Mission complete; required goal reached.')
        return 0
    except KeyboardInterrupt:
        print('Interrupted; stopping navigation', file=sys.stderr)
        stopped = not args.execute or abort_motion(nav, watchdog)
        if events is not None:
            events.send(
                'aborted' if stopped else 'safety_warning',
                reason='keyboard_interrupt',
            )
        if not stopped:
            print(
                'WARNING: stop hold or cancellation not confirmed',
                file=sys.stderr,
            )
        return 130
    except Exception as error:
        stopped = not args.execute or abort_motion(nav, watchdog)
        if events is not None:
            events.send(
                'aborted' if stopped else 'safety_warning',
                reason=error,
            )
        print(f'ABORTED: {error}', file=sys.stderr)
        results.append({
            'id': 'mission',
            'status': 'aborted',
            'reason': str(error),
        })
        return 1
    finally:
        if watchdog is not None:
            watchdog.stop_updates()
        if events is not None:
            events.flush()
        if args.execute:
            log = args.results_file or args.route.expanduser().with_suffix('.results.yaml')
            report = {'timestamp_utc': datetime.now(timezone.utc).isoformat(),
                      'route': str(args.route), 'results': results}
            if saved_metadata is not None:
                report['saved_global_route'] = saved_metadata
            log = Path(log).expanduser().resolve()
            # Result file must never overwrite route or source map.
            if log not in {args.route.expanduser().resolve(), map_file}:
                log.parent.mkdir(parents=True, exist_ok=True)
                with log.open('w', encoding='utf-8') as file:
                    yaml.safe_dump(report, file, sort_keys=False, allow_unicode=True)
        nav.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
