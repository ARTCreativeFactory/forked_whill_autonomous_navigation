"""Runner timing configuration shared by its helper modules."""
DEFAULTS = {
    'safety_heartbeat_timeout_sec': 0.5,
    'odom_timeout_sec': 5.0,
    'whill_state_timeout_sec': 0.2,
    'stop_stable_time_sec': 0.5,
    'startup_health_timeout_sec': 10.0,
    'stop_confirmation_timeout_sec': 5.0,
    'cancel_confirmation_timeout_sec': 5.0,
    'control_point_tf_timeout_sec': 0.5,
    'resume_ready_stable_time_sec': 0.5,
    'yaw_alignment_timeout_sec': 30.0,
    'yaw_tf_lookup_timeout_sec': 0.4,
    'recovery_costmap_timeout_sec': 0.8,
    'recovery_pose_tf_timeout_sec': 0.5,
    'recovery_snapshot_timeout_sec': 3.0,
    'manager_response_timeout_sec': 0.5,
    'manager_service_wait_timeout_sec': 3.0,
    'manager_ack_service_timeout_sec': 0.2,
    'manager_ack_response_timeout_sec': 0.5,
    'parameter_service_timeout_sec': 5.0,
    'parameter_response_timeout_sec': 5.0,
    'nav2_startup_timeout_sec': 30.0,
    'action_server_timeout_sec': 5.0,
    'action_accept_timeout_sec': 5.0,
}

DISTANCE_DEFAULTS = {
    'progress_max_offset_m': 1.0,
    'progress_max_jump_m': 0.5,
}


def declare_route_timing(node):
    from robot_system_monitor.timing_parameters import declare_seconds
    from rcl_interfaces.msg import ParameterDescriptor
    import math
    node.route_timing = {
        name: declare_seconds(node, name, default)
        for name, default in DEFAULTS.items()
    }
    node.route_limits = {}
    for name, default in DISTANCE_DEFAULTS.items():
        value = node.declare_parameter(
            name,
            default,
            ParameterDescriptor(
                description='Startup-only distance threshold [m]',
                read_only=True,
            ),
        ).value
        if type(value) not in (int, float) or not math.isfinite(value) or value <= 0.0:
            raise ValueError(f'{name} must be finite and positive')
        node.route_limits[name] = float(value)


def timing(node, name):
    return getattr(node, 'route_timing', DEFAULTS)[name]


def route_limit(node, name):
    return getattr(node, 'route_limits', DISTANCE_DEFAULTS)[name]
