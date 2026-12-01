from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='velocity_command_manager',
            executable='velocity_command_manager.py',
            name='velocity_command_manager',
            output='screen',
            parameters=[
                PathJoinSubstitution([
                    FindPackageShare('velocity_command_manager'),
                    'config',
                    'velocity_command_manager_params.yaml',
                ]),
            ],
        ),
    ])
