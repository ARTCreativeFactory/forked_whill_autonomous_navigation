#!/usr/bin/env python3
"""Plan and evaluate a waypoint route without any motion-capable ROS actions."""
import argparse
import csv
from datetime import datetime, timezone
import hashlib
import math
from pathlib import Path
import sys
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Point, PoseStamped
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import ComputePathToPose
from nav_msgs.msg import Path as NavPath
from rcl_interfaces.srv import GetParameters
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from visualization_msgs.msg import Marker, MarkerArray
import yaml

from global_route_evaluation import evaluate_route, initial_rows, summarize
from trajectory_waypoint_navigator import load_grid_map, load_footprint
from waypoint_route_core import load_route


def finite_nonnegative(value):
    number = float(value)
    if not math.isfinite(number) or number < 0:
        raise argparse.ArgumentTypeError('Expected a finite nonnegative value')
    return number


def positive(value):
    number = finite_nonnegative(value)
    if number == 0:
        raise argparse.ArgumentTypeError('Expected a positive value')
    return number


def sha256(path):
    digest = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b''):
            digest.update(chunk)
    return digest.hexdigest()


def make_pose(node, x, y, yaw):
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = node.get_clock().now().to_msg()
    pose.pose.position.x, pose.pose.position.y = float(x), float(y)
    pose.pose.orientation.z, pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return pose


def read_pose(pose):
    p, q = pose.pose.position, pose.pose.orientation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    values = (p.x, p.y, yaw)
    if not all(math.isfinite(v) for v in values):
        raise ValueError('Planner returned nonfinite pose')
    return values


class GlobalPlanner(Node):
    def __init__(self, args):
        super().__init__('global_route_planner')
        self.args = args
        self.client = ActionClient(self, ComputePathToPose, '/compute_path_to_pose')
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.path_pub = self.create_publisher(NavPath, '/global_route', qos)
        self.marker_pub = self.create_publisher(MarkerArray, '/global_route_markers', qos)

    def await_future(self, future, timeout, label):
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        if not future.done():
            raise TimeoutError(f'Timeout: {label}')
        return future.result()

    def wait_active(self, node_name):
        client = self.create_client(GetState, f'{node_name}/get_state')
        deadline = time.monotonic() + self.args.server_timeout
        try:
            while rclpy.ok() and time.monotonic() < deadline:
                remaining = deadline - time.monotonic()
                if not client.wait_for_service(timeout_sec=min(1.0, remaining)):
                    continue
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    break
                result = self.await_future(client.call_async(GetState.Request()), remaining, node_name)
                if result.current_state.id == State.PRIMARY_STATE_ACTIVE:
                    return
                time.sleep(0.2)
            raise TimeoutError(f'Lifecycle node not active: {node_name}')
        finally:
            self.destroy_client(client)

    def parameters(self, node_name, names):
        client = self.create_client(GetParameters, f'{node_name}/get_parameters')
        try:
            if not client.wait_for_service(timeout_sec=self.args.server_timeout):
                raise TimeoutError(f'Parameter service unavailable: {node_name}')
            req = GetParameters.Request(names=names)
            response = self.await_future(client.call_async(req), self.args.server_timeout, node_name)
            fields = {1: 'bool_value', 2: 'integer_value', 3: 'double_value', 4: 'string_value',
                      5: 'byte_array_value', 6: 'bool_array_value', 7: 'integer_array_value',
                      8: 'double_array_value', 9: 'string_array_value'}
            return {name: getattr(value, fields[value.type]) if value.type in fields else None
                    for name, value in zip(names, response.values)}
        finally:
            self.destroy_client(client)

    def verify_configuration(self, map_file, config):
        actual_map = self.parameters('/map_server', ['yaml_filename'])['yaml_filename']
        if not actual_map or Path(actual_map).expanduser().resolve() != map_file:
            raise ValueError(f'Map server map differs from requested map: {actual_map}')
        planner_cfg = config['planner_server']['ros__parameters']
        costmap_cfg = config['global_costmap']['global_costmap']['ros__parameters']
        local_cfg = config['local_costmap']['local_costmap']['ros__parameters']
        if yaml.safe_load(str(local_cfg['footprint'])) != yaml.safe_load(str(costmap_cfg['footprint'])):
            raise ValueError('Local and global footprints differ; resolve before evaluation')
        if float(local_cfg.get('footprint_padding', 0.01)) != float(costmap_cfg.get('footprint_padding', 0.01)):
            raise ValueError('Local and global footprint padding differ')
        expected_planner = {'planner_plugins': planner_cfg['planner_plugins']}
        expected_planner.update({f'GridBased.{key}': value for key, value in planner_cfg['GridBased'].items()
                                 if key != 'lattice_filepath'})
        live_planner = self.parameters('/planner_server', [*expected_planner, 'GridBased.lattice_filepath'])
        expected_costmap = {key: costmap_cfg[key] for key in ('global_frame', 'robot_base_frame',
                             'rolling_window', 'track_unknown_space', 'resolution', 'footprint', 'plugins')}
        expected_costmap['footprint_padding'] = costmap_cfg.get('footprint_padding', 0.01)
        for layer in ('static_layer', 'inflation_layer'):
            expected_costmap.update({f'{layer}.{key}': value for key, value in costmap_cfg[layer].items()})
        live_costmap = self.parameters('/global_costmap/global_costmap', list(expected_costmap))
        for expected, actual in ((expected_planner, live_planner), (expected_costmap, live_costmap)):
            for key, value in expected.items():
                live_value = actual.get(key)
                if type(value) is float and type(live_value) is float:
                    matches = math.isclose(live_value, value, rel_tol=1e-7, abs_tol=1e-9)
                else:
                    matches = type(live_value) is type(value) and live_value == value
                if not matches:
                    raise ValueError(f'Live parameter differs: {key}: {live_value!r} != {value!r}')
        lattice = Path(live_planner['GridBased.lattice_filepath']).resolve(strict=True)
        # Record the effective file rather than the (possibly PC-specific) YAML path.
        return {'planner': live_planner, 'global_costmap': live_costmap,
                'lattice_file': str(lattice), 'lattice_sha256': sha256(lattice)}

    def plan(self, start, start_yaw, goal, goal_yaw):
        print(f'Planning {start.id} -> {goal.id}', flush=True)
        request = ComputePathToPose.Goal()
        request.start = make_pose(self, start.x, start.y, start_yaw)
        request.goal = make_pose(self, goal.x, goal.y, goal_yaw)
        request.use_start, request.planner_id = True, 'GridBased'
        before = time.monotonic()
        handle = None
        try:
            handle = self.await_future(self.client.send_goal_async(request), self.args.server_timeout, 'goal acceptance')
            if not handle.accepted:
                raise RuntimeError('Planner rejected the action; stopping evaluation')
            response = self.await_future(handle.get_result_async(), self.args.segment_timeout, 'planning result')
        except (TimeoutError, KeyboardInterrupt):
            if handle is not None and handle.accepted and rclpy.ok():
                try:
                    self.await_future(handle.cancel_goal_async(), 2.0, 'cancel request')
                except Exception as exc:
                    self.get_logger().warning(f'Cancel not confirmed: {exc}')
            # Do not submit further requests: an old planning request may still run.
            raise
        elapsed = time.monotonic() - before
        if response.status not in (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_ABORTED):
            raise RuntimeError(f'Unexpected planner action status: {response.status}')
        result = response.result
        ok = response.status == GoalStatus.STATUS_SUCCEEDED and bool(result.path.poses)
        if ok and result.path.header.frame_id != 'map':
            raise ValueError(f'Unexpected path frame: {result.path.header.frame_id}')
        poses = [read_pose(p) for p in result.path.poses] if ok else []
        duration = result.planning_time
        return dict(poses=poses, action_status=int(response.status), wall_time_s=elapsed,
                    planner_time_s=duration.sec + duration.nanosec * 1e-9 if ok else None,
                    reason='' if ok else 'planner returned no successful path')

    def publish(self, rows, segments, summary):
        markers = MarkerArray()
        clear = Marker(action=Marker.DELETEALL)
        clear.header.frame_id = 'map'
        markers.markers.append(clear)
        stamp = self.get_clock().now().to_msg()
        for i, segment in enumerate(segments):
            marker = Marker()
            marker.header.frame_id, marker.header.stamp = 'map', stamp
            marker.ns, marker.id, marker.type, marker.action = 'segments', i, Marker.LINE_STRIP, Marker.ADD
            marker.pose.orientation.w, marker.scale.x, marker.color.a = 1.0, 0.10, 1.0
            marker.color.g = 0.85
            if segment['section'] != 1 or not summary['required_route_planned']:
                marker.color.r = 0.95  # diagnostic / incomplete route
                marker.color.g = 0.65
            marker.points = [Point(x=x, y=y, z=0.08) for x, y, _ in segment['poses']]
            markers.markers.append(marker)
        for i, row in enumerate(rows):
            if row['status'] in ('planned', 'anchor'):
                continue
            marker = Marker()
            marker.header.frame_id, marker.header.stamp = 'map', stamp
            marker.ns, marker.id, marker.type, marker.action = 'unreached_waypoints', i, Marker.SPHERE, Marker.ADD
            marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = row['x'], row['y'], 0.25
            marker.pose.orientation.w = 1.0
            marker.scale.x = marker.scale.y = marker.scale.z = 0.35
            marker.color.a, marker.color.r = 1.0, 1.0
            marker.color.g = 0.1 if row['required'] else 0.75
            markers.markers.append(marker)
        self.marker_pub.publish(markers)
        path = NavPath()
        path.header.frame_id, path.header.stamp = 'map', stamp
        if summary['continuous_path_available']:
            path.poses = [make_pose(self, x, y, yaw) for s in segments for x, y, yaw in s['poses']]
        self.path_pub.publish(path)  # empty means no valid combined path


def write_csv(path, fields, rows):
    with path.open('x', encoding='utf-8', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=fields, extrasaction='ignore')
        writer.writeheader()
        writer.writerows(rows)


def save_report(directory, report, rows, segments):
    fields = ['id', 'x', 'y', 'required', 'orientation_required', 'wait_time_sec', 'speed_limit_mps',
              'description', 'status', 'reason', 'from_id', 'section', 'requested_yaw_rad', 'action_status',
              'wall_time_s', 'planner_time_s', 'length_m', 'pose_count', 'endpoint_error_m', 'endpoint_yaw_error_deg']
    write_csv(directory / 'segments.csv', fields, rows)
    points = (dict(section=s['section'], from_id=s['from_id'], to_id=s['to_id'], index=i,
                   x=x, y=y, yaw_rad=yaw) for s in segments for i, (x, y, yaw) in enumerate(s['poses']))
    write_csv(directory / 'path.csv', ['section', 'from_id', 'to_id', 'index', 'x', 'y', 'yaw_rad'], points)
    with (directory / 'report.yaml').open('x', encoding='utf-8') as stream:
        yaml.safe_dump({**report, 'waypoints': rows}, stream, sort_keys=False, allow_unicode=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--route', type=Path, required=True)
    parser.add_argument('--map-yaml', type=Path, required=True)
    parser.add_argument('--nav2-params', type=Path, required=True)
    parser.add_argument('--output-dir', type=Path, required=True, help='New directory; must not exist')
    parser.add_argument('--clearance', type=finite_nonnegative, default=0.05)
    parser.add_argument('--server-timeout', type=positive, default=30.0)
    parser.add_argument('--segment-timeout', type=positive, default=20.0)
    parser.add_argument('--seam-tolerance', type=finite_nonnegative, default=0.01)
    parser.add_argument('--hold', action='store_true', help='Keep RViz topics available until Ctrl+C')
    args = parser.parse_args()
    directory = args.output_dir.expanduser().resolve()
    directory.mkdir(parents=True, exist_ok=False)  # no existing result or source is overwritten
    rows, segments, node, error = [], [], None, None
    report = {'timestamp_utc': datetime.now(timezone.utc).isoformat(), 'frame_id': 'map',
              'route': str(args.route.expanduser().resolve()), 'map_yaml': str(args.map_yaml.expanduser().resolve()),
              'nav2_params': str(args.nav2_params.expanduser().resolve()), 'clearance_m': args.clearance,
              'scope': 'static map, nominal waypoint poses; not an execution guarantee'}
    initialized = False
    interrupted = False
    try:
        map_file, params_file = Path(report['map_yaml']), Path(report['nav2_params'])
        route = load_route(Path(report['route']), str(map_file))
        route.validate(require_goals=True)
        if len(route.waypoints) < 2:
            raise ValueError('At least two waypoints are needed')
        rows = initial_rows(route)
        grid = load_grid_map(map_file)
        footprint = load_footprint(params_file)
        config = yaml.safe_load(params_file.read_text())
        report.update(map_image=str(grid.image_path), map_resolution_m=grid.resolution)
        report['inputs_sha256'] = {
            key: sha256(report[key]) for key in ('route', 'map_yaml', 'map_image', 'nav2_params')
        }
        rclpy.init()
        initialized = True
        node = GlobalPlanner(args)
        node.wait_active('/map_server')
        node.wait_active('/planner_server')
        if not node.client.wait_for_server(timeout_sec=args.server_timeout):
            raise TimeoutError('Planner action server unavailable')
        report['effective_configuration'] = node.verify_configuration(map_file, config)
        evaluate_route(route, lambda w, yaw: grid.clearance_check(w.x, w.y, yaw, footprint, args.clearance, True),
                       node.plan, rows, segments)
    except KeyboardInterrupt:
        error, interrupted = 'Interrupted by user', True
    except Exception as exc:
        error = str(exc)
        print(f'Evaluation stopped: {error}', file=sys.stderr)
    try:
        summary = summarize(rows, segments, args.seam_tolerance, error)
        report.update(error=error, summary=summary)
        save_report(directory, report, rows, segments)
        print(yaml.safe_dump(summary, sort_keys=False, allow_unicode=True), flush=True)
        print(f'Results: {directory}', flush=True)
        if node is not None and rclpy.ok() and not interrupted:
            node.publish(rows, segments, summary)
            if args.hold and (not error or segments):
                print('RViz topics available; Ctrl+C to exit.', flush=True)
                try:
                    rclpy.spin(node)
                except (KeyboardInterrupt, ExternalShutdownException):
                    pass
    finally:
        if node is not None:
            node.destroy_node()
        if initialized and rclpy.ok():
            rclpy.shutdown()
    return 130 if interrupted else (0 if summary['required_route_planned'] else 1)


if __name__ == '__main__':
    raise SystemExit(main())
