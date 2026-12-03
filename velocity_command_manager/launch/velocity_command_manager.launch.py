from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'abnormality_params_file',
            default_value=PathJoinSubstitution([FindPackageShare('robot_system_monitor'), 'config', 'abnormality_params.yaml']),
        ),
        Node(
            package='velocity_command_manager',
            executable='velocity_command_manager.py',
            name='velocity_command_manager',
            output='screen',
            parameters=[
                PathJoinSubstitution([FindPackageShare('velocity_command_manager'), 'config', 'velocity_command_manager_params.yaml']),
                LaunchConfiguration('abnormality_params_file'),
            ],
        ),
    ])
