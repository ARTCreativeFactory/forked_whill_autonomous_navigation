import math
from pathlib import Path

import yaml

from route_timing import timing


def distance(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def reference_segment(start, target, resolution=0.10):
    if not math.isfinite(resolution) or resolution <= 0.0:
        raise ValueError('Invalid reference resolution')
    if not all(math.isfinite(v) for v in (*start, *target)):
        raise ValueError('Invalid reference pose')
    x, y, yaw = start
    tx, ty, tyaw = target
    dx, dy = tx - x, ty - y
    length = math.hypot(dx, dy)
    if length <= 1e-9:
        return [start] if start == target else [start, target]
    count = max(1, math.ceil(length / resolution))
    if count > 20000:
        raise RuntimeError('Reference segment too long')
    heading = math.atan2(dy, dx)
    points = [start]
    for i in range(1, count):
        t = i / count
        points.append((x + dx*t, y + dy*t, heading))
    points.append(target)
    return points


def verify_static_path(segments, grid, footprint, clearance, *, on_sample=None):
    """Conservative sampled swept-footprint screening, including inter-segment yaw changes."""
    step = grid.resolution / 2.0
    angle_step = math.radians(5.0)
    if not math.isfinite(step) or step <= 0:
        raise ValueError('Invalid map resolution')
    previous = None
    for target, poses in segments.items():
        for pose in poses:
            if on_sample is not None:
                on_sample()
            a = previous if previous is not None else pose
            delta = math.atan2(math.sin(pose[2]-a[2]), math.cos(pose[2]-a[2]))
            count = max(1, math.ceil(distance(a, pose)/step), math.ceil(abs(delta)/angle_step))
            # Verify endpoint before interpolation to reject out-of-map corrupt data.
            safe, reason = grid.clearance_check(*pose, footprint, clearance, True)
            if not safe:
                raise ValueError(f'{target}: reference path unsafe at ({pose[0]:.3f}, {pose[1]:.3f}): {reason}')
            for i in range(1, count):
                if on_sample is not None:
                    on_sample()
                t = i/count
                sample = (a[0]+t*(pose[0]-a[0]), a[1]+t*(pose[1]-a[1]), a[2]+t*delta)
                safe, reason = grid.clearance_check(*sample, footprint, clearance, True)
                if not safe:
                    raise ValueError(f'{target}: reference path unsafe between poses at ({sample[0]:.3f}, {sample[1]:.3f}): {reason}')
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
        if not client.wait_for_service(timeout_sec=timing(node, 'parameter_service_timeout_sec')):
            raise RuntimeError(f'Parameter service unavailable: {name}')
        future = client.call_async(GetParameters.Request(names=list(keys)))
        rclpy.spin_until_future_complete(node, future, timeout_sec=timing(node, 'parameter_response_timeout_sec'))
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
                           ('/velocity_command_manager', {'require_route_control': True, 'route_hold': True, 'safety_timeout_sec': 0.5})):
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
    if not client.wait_for_server(timeout_sec=timing(node, 'follow_path_server_timeout_sec')):
        raise RuntimeError('FollowPath action unavailable')
    goal = FollowPath.Goal(path=path, controller_id='FollowPath', goal_checker_id=goal_checker_id)
    future = client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, future, timeout_sec=timing(node, 'follow_path_accept_timeout_sec'))
    if not future.done():
        raise RuntimeError('FollowPath acceptance timeout; keep robot stopped and reset Nav2 before retry')
    node.goal_handle = future.result()
    if node.goal_handle is None or not node.goal_handle.accepted:
        raise RuntimeError('FollowPath goal rejected')
    node.result_future = node.goal_handle.get_result_async()
