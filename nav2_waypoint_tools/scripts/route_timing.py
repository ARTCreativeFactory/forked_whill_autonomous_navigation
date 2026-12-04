"""Runner parameter access without duplicated numeric defaults."""

from robot_system_monitor.timing_parameters import declare_required_float, declare_required_int


TIMING_NAMES = (
    'safety_heartbeat_timeout_sec',
    'odom_timeout_sec',
    'whill_state_timeout_sec',
    'stop_stable_time_sec',
    'startup_health_timeout_sec',
    'stop_confirmation_timeout_sec',
    'cancel_confirmation_timeout_sec',
    'control_point_tf_timeout_sec',
    'resume_ready_stable_time_sec',
    'yaw_alignment_timeout_sec',
    'yaw_tf_lookup_timeout_sec',
    'recovery_costmap_timeout_sec',
    'recovery_pose_tf_timeout_sec',
    'recovery_snapshot_timeout_sec',
    'manager_response_timeout_sec',
    'manager_service_wait_timeout_sec',
    'manager_ack_service_timeout_sec',
    'manager_ack_response_timeout_sec',
    'parameter_service_timeout_sec',
    'parameter_response_timeout_sec',
    'nav2_startup_timeout_sec',
    'action_server_timeout_sec',
    'action_accept_timeout_sec',
)

LIMIT_NAMES = (
    'progress_max_offset_m',
    'progress_max_jump_m',
    'recovery_max_offset_m',
    'stop_linear_speed_threshold_mps',
    'stop_angular_speed_threshold_radps',
    'stop_motor_speed_threshold_kmh',
)

COUNT_NAMES = (
    'recovery_attempts',
    'max_consecutive_skips',
)


def declare_route_timing(node):
    node.route_timing = {
        name: declare_required_float(node, name)
        for name in TIMING_NAMES
    }
    node.route_limits = {
        name: declare_required_float(
            node, name, allow_zero=name.startswith('stop_'),
        )
        for name in LIMIT_NAMES
    }
    node.route_limits['recovery_attempts'] = declare_required_int(
        node, 'recovery_attempts', minimum=1, maximum=10,
    )
    node.route_limits['max_consecutive_skips'] = declare_required_int(
        node, 'max_consecutive_skips', minimum=0, maximum=30,
    )
    if node.route_limits['recovery_max_offset_m'] > 5.0:
        raise ValueError('Recovery offset exceeds supported maximum')


def timing(node, name):
    return node.route_timing[name]


def route_limit(node, name):
    return node.route_limits[name]