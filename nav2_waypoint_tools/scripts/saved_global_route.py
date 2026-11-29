"""Load an evaluated, complete static route; never generate or command motion here."""
import csv
import hashlib
import math
from pathlib import Path

import yaml


def digest(path):
    h = hashlib.sha256()
    with Path(path).expanduser().open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            h.update(block)
    return h.hexdigest()


def distance(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def load_saved_route(directory, route, route_file, map_file, image_file, params_file):
    """Version 1: complete original waypoint order only, no skipped or diagnostic sections."""
    directory = Path(directory).resolve(strict=True)
    report = yaml.safe_load((directory / 'report.yaml').read_text(encoding='utf-8'))
    summary = report['summary']
    points = route.waypoints
    if len(points) < 2 or report.get('frame_id') != 'map' or report.get('error') is not None:
        raise ValueError('Invalid or interrupted planning report')
    if not all(summary.get(k) is True for k in ('required_route_planned', 'all_waypoints_included', 'continuous_path_available')):
        raise ValueError('Saved route must include all waypoints in one continuous section')
    n = len(points)
    if (summary.get('waypoint_count') != n or summary.get('attempted_segments') != n-1
            or summary.get('successful_segments') != n-1 or summary.get('failed_attempts') != 0
            or summary.get('skipped_ids') != [] or summary.get('failed_or_unreached_required_ids') != []):
        raise ValueError('Report segment counts or status do not match the route')
    for key, path in (('route', route_file), ('map_yaml', map_file), ('map_image', image_file), ('nav2_params', params_file)):
        if report['inputs_sha256'].get(key) != digest(path):
            raise ValueError(f'Input changed since planning: {key}')
    # The original evaluator records the actual motion primitive file used.
    effective = report['effective_configuration']
    if effective['lattice_sha256'] != digest(effective['lattice_file']):
        raise ValueError('Lattice changed since planning')
    report_rows = report['waypoints']
    if len(report_rows) != n:
        raise ValueError('Report waypoint count differs')
    for i, (w, row) in enumerate(zip(points, report_rows)):
        expected = dict(id=w.id, x=w.x, y=w.y, required=not w.skippable,
                        orientation_required=w.orientation_required, wait_time_sec=w.wait_time_sec,
                        speed_limit_mps=w.speed_limit_mps, status='anchor' if i == 0 else 'planned')
        if any(row.get(k) != v for k, v in expected.items()):
            raise ValueError(f'Report waypoint differs: {w.id}')
        if i and (row.get('from_id') != points[i-1].id or row.get('section') != 1):
            raise ValueError(f'Report section differs: {w.id}')
    segments = {w.id: [] for w in points[1:]}
    i = 1
    with (directory / 'path.csv').open(encoding='utf-8', newline='') as stream:
        for row in csv.DictReader(stream):
            if i >= n:
                raise ValueError('Unexpected extra segment')
            if row['to_id'] != points[i].id:
                if not segments[points[i].id] or i+1 >= n or row['to_id'] != points[i+1].id:
                    raise ValueError('CSV segment order differs')
                i += 1
            target = points[i]
            poses = segments[target.id]
            if (int(row['section']) != 1 or row['from_id'] != points[i-1].id
                    or int(row['index']) != len(poses)):
                raise ValueError(f'Invalid CSV segment or index: {target.id}')
            pose = tuple(float(row[k]) for k in ('x', 'y', 'yaw_rad'))
            if not all(math.isfinite(v) for v in pose):
                raise ValueError('Nonfinite path pose')
            poses.append(pose)
    previous = None
    for j, w in enumerate(points[1:], 1):
        poses = segments[w.id]
        start = points[j-1]
        if len(poses) < 2 or len(poses) != report_rows[j].get('pose_count'):
            raise ValueError(f'Missing or degenerate path: {w.id}')
        if distance(poses[0], (start.x, start.y)) > 0.10 or distance(poses[-1], (w.x, w.y)) > 0.10:
            raise ValueError(f'Path endpoints differ from waypoint: {w.id}')
        if previous is not None and distance(previous, poses[0]) > 0.01:
            raise ValueError(f'Path seam is discontinuous: {w.id}')
        length = sum(distance(a, b) for a, b in zip(poses, poses[1:]))
        if not math.isclose(length, float(report_rows[j]['length_m']), rel_tol=1e-7, abs_tol=1e-6):
            raise ValueError(f'Path length differs from report: {w.id}')
        previous = poses[-1]
    return segments


def verify_static_path(segments, grid, footprint, clearance):
    """Conservative sampled swept-footprint screening, including inter-segment yaw changes."""
    step = grid.resolution / 2.0
    angle_step = math.radians(5.0)
    if not math.isfinite(step) or step <= 0:
        raise ValueError('Invalid map resolution')
    previous = None
    for target, poses in segments.items():
        for pose in poses:
            a = previous if previous is not None else pose
            delta = math.atan2(math.sin(pose[2]-a[2]), math.cos(pose[2]-a[2]))
            count = max(1, math.ceil(distance(a, pose)/step), math.ceil(abs(delta)/angle_step))
            # Verify endpoint before interpolation to reject out-of-map corrupt data.
            safe, reason = grid.clearance_check(*pose, footprint, clearance, True)
            if not safe:
                raise ValueError(f'{target}: saved path unsafe at ({pose[0]:.3f}, {pose[1]:.3f}): {reason}')
            for i in range(1, count):
                t = i/count
                sample = (a[0]+t*(pose[0]-a[0]), a[1]+t*(pose[1]-a[1]), a[2]+t*delta)
                safe, reason = grid.clearance_check(*sample, footprint, clearance, True)
                if not safe:
                    raise ValueError(f'{target}: saved path unsafe between poses at ({sample[0]:.3f}, {sample[1]:.3f}): {reason}')
            previous = pose


def make_path(node, poses):
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Path as NavPath
    path = NavPath()
    path.header.frame_id = 'map'
    path.header.stamp = node.get_clock().now().to_msg()
    for x, y, yaw in poses:
        p = PoseStamped()
        p.header = path.header
        p.pose.position.x, p.pose.position.y = x, y
        p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
        path.poses.append(p)
    return path


def parameters(node, name, keys):
    import rclpy
    from rcl_interfaces.srv import GetParameters
    client = node.create_client(GetParameters, name + '/get_parameters')
    try:
        if not client.wait_for_service(timeout_sec=5.0):
            raise RuntimeError(f'Parameter service unavailable: {name}')
        future = client.call_async(GetParameters.Request(names=list(keys)))
        rclpy.spin_until_future_complete(node, future, timeout_sec=5.0)
        if not future.done() or future.result() is None:
            raise RuntimeError(f'Parameter response unavailable: {name}')
        fields = {1: 'bool_value', 2: 'integer_value', 3: 'double_value', 4: 'string_value', 9: 'string_array_value'}
        return {key: getattr(value, fields[value.type]) if value.type in fields else None
                for key, value in zip(keys, future.result().values)}
    finally:
        node.destroy_client(client)


def same(actual, expected):
    if type(expected) is float and type(actual) is float:
        return math.isclose(actual, expected, rel_tol=1e-7, abs_tol=1e-9)
    return type(actual) is type(expected) and actual == expected


def verify_live_configuration(node, map_file, params_file):
    """Check selected controller, map, local costmap and watchdog parameters before motion."""
    config = yaml.safe_load(Path(params_file).read_text(encoding='utf-8'))
    local = config['local_costmap']['local_costmap']['ros__parameters']
    ctl = config['controller_server']['ros__parameters']
    checker = ctl['goal_checker_plugins'][0]
    actual_map = parameters(node, '/map_server', ['yaml_filename']).get('yaml_filename')
    if not actual_map or Path(actual_map).resolve() != Path(map_file).resolve():
        raise ValueError('Live map server points to a different map')
    expected_local = {k: local[k] for k in ('global_frame', 'robot_base_frame', 'rolling_window', 'resolution', 'footprint', 'plugins')}
    expected_local['footprint_padding'] = float(local.get('footprint_padding', 0.01))
    if 'static_layer' not in local['plugins'] or 'ouster_layer' not in local['plugins'] or not all(k in local['plugins'] for k in ('urg_front_layer', 'urg_left_layer', 'urg_right_layer')):
        raise ValueError('Required static and sensor costmap layers missing')
    for layer in ('static_layer', 'ouster_layer', 'urg_front_layer', 'urg_left_layer', 'urg_right_layer'):
        expected_local[f'{layer}.enabled'] = True
    expected_ctl = {k: ctl[k] for k in ('controller_plugins', 'goal_checker_plugins', 'odom_topic', 'speed_limit_topic')}
    expected_ctl.update({f'{checker}.plugin': ctl[checker]['plugin'], f'{checker}.xy_goal_tolerance': float(ctl[checker]['xy_goal_tolerance']),
                         'FollowPath.plugin': ctl['FollowPath']['plugin'], 'FollowPath.vx_max': float(ctl['FollowPath']['vx_max']),
                         'FollowPath.CostCritic.enabled': True, 'FollowPath.CostCritic.consider_footprint': True})
    for name, expected in (('/local_costmap/local_costmap', expected_local), ('/controller_server', expected_ctl),
                           ('/cmd_vel_watchdog', {'require_route_control': True, 'route_hold': True})):
        actual = parameters(node, name, expected)
        for key, value in expected.items():
            if not same(actual.get(key), value):
                raise ValueError(f'Live {name}: {key}: {actual.get(key)!r} != {value!r}')


def send_path(node, path, goal_checker_id):
    """Bound the action acceptance wait. Caller must keep watchdog on hold."""
    import rclpy
    from nav2_msgs.action import FollowPath
    client = node.follow_path_client  # Humble BasicNavigator action client
    node.goal_handle = node.result_future = None
    if not client.wait_for_server(timeout_sec=5.0):
        raise RuntimeError('FollowPath action unavailable')
    goal = FollowPath.Goal(path=path, controller_id='FollowPath', goal_checker_id=goal_checker_id)
    future = client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, future, timeout_sec=5.0)
    if not future.done():
        raise RuntimeError('FollowPath acceptance timeout; keep robot stopped and reset Nav2 before retry')
    node.goal_handle = future.result()
    if node.goal_handle is None or not node.goal_handle.accepted:
        raise RuntimeError('FollowPath goal rejected')
    node.result_future = node.goal_handle.get_result_async()
