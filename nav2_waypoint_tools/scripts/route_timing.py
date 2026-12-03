"""Runner timing configuration shared by its helper modules."""
DEFAULTS = {
    'safety_heartbeat_timeout_sec': 0.5,
    'odom_timeout_sec': 0.5,
    'whill_state_timeout_sec': 0.2,
    'whill_fault_grace_sec': 5.0,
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


def declare_route_timing(node):
    from robot_system_monitor.timing_parameters import declare_seconds
    node.route_timing = {name: declare_seconds(node, name, default) for name, default in DEFAULTS.items()}


def timing(node, name):
    return getattr(node, 'route_timing', DEFAULTS)[name]
