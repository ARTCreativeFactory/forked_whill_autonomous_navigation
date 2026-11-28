from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    implementation = LaunchConfiguration('urg_front_filter_impl')
    use_cpp = PythonExpression(["'", implementation, "' == 'cpp'"])
    parameters = [
        PathJoinSubstitution([
            FindPackageShare('lidar_obstacle_filter'),
            'config',
            'obstacle_filter_params.yaml',
        ]),
        {'use_sim_time': ParameterValue(use_sim_time, value_type=bool)},
    ]
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument(
            'urg_front_filter_impl', default_value='python',
            choices=['python', 'cpp'],
        ),
        Node(
            package='lidar_obstacle_filter',
            executable='urg_front_obstacle_filter.py',
            name='urg_front_obstacle_filter',
            output='screen',
            parameters=parameters,
            condition=UnlessCondition(use_cpp),
        ),
        Node(
            package='lidar_obstacle_filter',
            executable='urg_front_obstacle_filter_cpp',
            name='urg_front_obstacle_filter',
            output='screen',
            parameters=parameters,
            condition=IfCondition(use_cpp),
        ),
    ])
