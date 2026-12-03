from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import (LaunchConfiguration, PathJoinSubstitution)
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue

def generate_launch_description():

    # =========================================================
    # System Status Announcer
    # =========================================================
    system_status_announcer = Node(
        package='robot_system_monitor',
        executable='system_status_announcer.py',
        name='system_status_announcer',
        output='screen',
        parameters=[
            LaunchConfiguration('announcer_params_file'),
            {
                'enable_speech': ParameterValue(
                    LaunchConfiguration('enable_voice_announcements'),
                    value_type=bool,
                ),
                'use_sim_time': ParameterValue(
                    LaunchConfiguration('use_sim_time'),
                    value_type=bool,
                ),
            },
        ],
    )

    # =========================================================
    # Web Monitor
    # =========================================================
    web_monitor = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('whill_web_monitor'),
                'launch',
                'web_monitor.launch.py',
            ])
        ),
        condition=IfCondition(LaunchConfiguration('enable_web_monitor')),
        launch_arguments={
            'map_yaml': LaunchConfiguration('prior_2d_map'),
            'route_yaml': LaunchConfiguration('web_monitor_route_yaml'),
            'bind_address': LaunchConfiguration('web_monitor_bind_address'),
            'port': LaunchConfiguration('web_monitor_port'),
            'enable_costmap': LaunchConfiguration('web_monitor_enable_costmap'),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }.items(),
    )

    # =========================================================
    # WHILL Driver
    # =========================================================
    whill_driver = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('whill_bringup'),
                'launch',
                'whill_launch.py',
            ])
        ),
    )

    # =========================================================
    # Static TF
    # =========================================================
    static_tf = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('whill_nav2_bringup'),
                'launch',
                'components',
                'static_tf.launch.py',
            ])
        )
    )

    # =========================================================
    # Ouster OS2-64
    # =========================================================
    os2_64 = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('whill_nav2_bringup'),
                'launch',
                'components',
                'os2_64.launch.py',
            ])
        ),
        launch_arguments={
            'os2_64_params_file': LaunchConfiguration('os2_64_params_file'),
        }.items(),
    )

    # =========================================================
    # Hokuyo URG
    # =========================================================
    urg = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('whill_nav2_bringup'),
                'launch',
                'components',
                'urg.launch.py',
            ])
        ),
        launch_arguments={
            'urg_params_file': LaunchConfiguration('urg_params_file'),
        }.items(),
    )

    # =========================================================
    # Obstacle Filters
    # =========================================================
    ouster_obstacle_filter = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('lidar_obstacle_filter'),
                'launch',
                'ouster_obstacle_filter.launch.py',
            ])
        ),
        launch_arguments={
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }.items(),
    )

    urg_front_obstacle_filter = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('lidar_obstacle_filter'),
                'launch',
                'urg_front_obstacle_filter.launch.py',
            ])
        ),
        launch_arguments={
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }.items(),
    )

    urg_side_obstacle_filter = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('lidar_obstacle_filter'),
                'launch',
                'urg_side_obstacle_filter.launch.py',
            ])
        ),
        launch_arguments={
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }.items(),
    )

    # =========================================================
    # Localization
    # =========================================================
    localization = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('whill_nav2_bringup'),
                'launch',
                'components',
                'localization.launch.py',
            ])
        ),
        launch_arguments={
            'localization_mode': LaunchConfiguration('localization_mode'),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'prior_3d_map': LaunchConfiguration('prior_3d_map'),
            'wheel_odom_params_file': LaunchConfiguration('wheel_odom_params_file'),
        }.items(),
    )

    # =========================================================
    # 速度監視
    # =========================================================
    system_health_monitor = Node(
        package='robot_system_monitor',
        executable='system_health_monitor.py',
        name='system_health_monitor',
        output='screen',
        parameters=[LaunchConfiguration('system_health_params_file'), {
            'localization_mode': LaunchConfiguration('localization_mode'),
            'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
        }],
    )

    navigation_safety_controller = Node(
        package='robot_system_monitor',
        executable='navigation_safety_controller.py',
        name='navigation_safety_controller',
        output='screen',
        parameters=[LaunchConfiguration('navigation_safety_params_file'), {
            'localization_mode': LaunchConfiguration('localization_mode'),
            'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
        }],
    )

    velocity_command_manager = Node(
        package='velocity_command_manager',
        executable='velocity_command_manager.py',
        name='velocity_command_manager',
        output='screen',
        parameters=[LaunchConfiguration('velocity_command_manager_params_file'), {
            'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
        }],
    )

    # =========================================================
    # System Performance Monitor (observation only)
    # =========================================================
    system_performance_monitor = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('robot_system_monitor'),
                'launch',
                'system_performance_monitor.launch.py',
            ])
        ),
        condition=IfCondition(LaunchConfiguration('enable_performance_monitor')),
        launch_arguments={
            'monitor_params_file': LaunchConfiguration('performance_monitor_params_file'),
            'localization_mode': LaunchConfiguration('localization_mode'),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }.items(),
    )
    
    # =========================================================
    # Nav2
    # =========================================================
    nav2 = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('whill_nav2_bringup'),
                'launch',
                'components',
                'whill_nav2.launch.py',
            ])
        ),
        launch_arguments={
            'params_file': LaunchConfiguration('nav2_params_file'),
            'prior_2d_map': LaunchConfiguration('prior_2d_map'),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }.items(),
    )

    # =========================================================
    # Visualization
    # =========================================================
    visualization = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('whill_nav2_bringup'),
                'launch',
                'components',
                'visualization.launch.py',
            ])
        ),
        launch_arguments={
            'use_rviz': LaunchConfiguration('use_rviz'),
        }.items(),
    )

    # =========================================================
    # Launch
    # =========================================================
    return LaunchDescription([
        DeclareLaunchArgument('enable_web_monitor', default_value='false'),
        DeclareLaunchArgument('web_monitor_route_yaml', default_value=''),
        DeclareLaunchArgument('web_monitor_bind_address', default_value='127.0.0.1'),
        DeclareLaunchArgument('web_monitor_port', default_value='8765'),
        DeclareLaunchArgument('web_monitor_enable_costmap', default_value='false'),

        DeclareLaunchArgument(
            'enable_voice_announcements',
            default_value='true',
            description='Enable voice status announcements',
        ),

        DeclareLaunchArgument(
            'announcer_params_file',
            default_value=PathJoinSubstitution([
                FindPackageShare('robot_system_monitor'),
                'config',
                'system_status_announcer.yaml',
            ]),
            description='System status announcer parameter file',
        ),

        DeclareLaunchArgument(
            'os2_64_params_file',
            default_value=PathJoinSubstitution([
                FindPackageShare('whill_nav2_bringup'),
                'config',
                'os2_64_params.yaml',
            ]),
            description='OS2-64 parameter YAML file',
        ),

        DeclareLaunchArgument(
            'urg_params_file',
            default_value=PathJoinSubstitution([
                FindPackageShare('whill_nav2_bringup'),
                'config',
                'urg_params.yaml',
            ]),
            description='URG parameter YAML file',
        ),

        DeclareLaunchArgument(
            'nav2_params_file',
            default_value=PathJoinSubstitution([
                FindPackageShare('whill_nav2_bringup'),
                'config',
                'nav2_params.yaml',
            ]),
            description='Nav2 parameter YAML file',
        ),

        DeclareLaunchArgument(
            'system_health_params_file',
            default_value=PathJoinSubstitution([
                FindPackageShare('robot_system_monitor'), 'config', 'system_health_params.yaml',
            ]),
            description='Observation-only health monitor parameters',
        ),
        DeclareLaunchArgument(
            'navigation_safety_params_file',
            default_value=PathJoinSubstitution([
                FindPackageShare('robot_system_monitor'), 'config', 'navigation_safety_params.yaml',
            ]),
            description='Navigation safety controller parameters',
        ),

        DeclareLaunchArgument(
            'velocity_command_manager_params_file',
            default_value=PathJoinSubstitution([
                FindPackageShare('velocity_command_manager'),
                'config',
                'velocity_command_manager_params.yaml',
            ]),
            description='CmdVel Watchdog parameter YAML file',
        ),

        DeclareLaunchArgument(
            'enable_performance_monitor',
            default_value='true',
            description='Enable lightweight CPU and ROS-rate monitoring',
        ),
        DeclareLaunchArgument(
            'performance_monitor_params_file',
            default_value=PathJoinSubstitution([
                FindPackageShare('robot_system_monitor'),
                'config',
                'system_performance_monitor.yaml',
            ]),
            description='Performance monitor parameter YAML file',
        ),

        DeclareLaunchArgument(
            'use_rviz',
            default_value='true',
            description='Launch RViz',
        ),

        DeclareLaunchArgument(
            'prior_2d_map',
            description='Absolute path to 2D occupancy grid map YAML',
        ),
        
        DeclareLaunchArgument(
            'prior_3d_map',
            description='Absolute path to prior 3D point cloud map',
        ),

        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation clock',
        ),

        DeclareLaunchArgument(
            'localization_mode',
            default_value='slam',
            choices=['slam', 'ekf'],
            description='Local odometry estimation method',
        ),

        DeclareLaunchArgument(
            'wheel_odom_params_file',
            default_value=PathJoinSubstitution([
                FindPackageShare('whill_wheel_odometry'),
                'config',
                'wheel_odometry.yaml',
            ]),
            description='Wheel odometry parameter YAML file',
        ),

        system_status_announcer,
        web_monitor,

        whill_driver,
        static_tf,
        os2_64,
        urg,

        TimerAction(period=5.0, actions=[
            localization,
        ]),

        TimerAction(period=10.0, actions=[
            ouster_obstacle_filter,
            urg_front_obstacle_filter,
            urg_side_obstacle_filter,
            system_health_monitor,
            navigation_safety_controller,
            velocity_command_manager,
            system_performance_monitor,
            nav2,
        ]),

        TimerAction(period=13.0, actions=[
            visualization,
        ]),
    ])
