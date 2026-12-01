from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config = PathJoinSubstitution([
        FindPackageShare('whill_web_monitor'), 'config', 'web_monitor.yaml',
    ])
    return LaunchDescription([
        DeclareLaunchArgument('map_yaml', description='Absolute map.yaml path'),
        DeclareLaunchArgument('route_yaml', default_value='', description='Optional waypoint YAML path'),
        DeclareLaunchArgument('bind_address', default_value='127.0.0.1',
                              description='Local bind address; use trusted LAN or Tailscale IP'),
        DeclareLaunchArgument('port', default_value='8765'),
        DeclareLaunchArgument('enable_costmap', default_value='false'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(package='whill_web_monitor', executable='web_monitor', name='web_monitor',
             output='screen', parameters=[config, {
                 'map_yaml': LaunchConfiguration('map_yaml'),
                 'route_yaml': LaunchConfiguration('route_yaml'),
                 'bind_address': LaunchConfiguration('bind_address'),
                 'port': ParameterValue(LaunchConfiguration('port'), value_type=int),
                 'enable_costmap': ParameterValue(LaunchConfiguration('enable_costmap'), value_type=bool),
                 'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
             }]),
    ])
