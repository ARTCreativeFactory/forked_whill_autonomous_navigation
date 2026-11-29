"""Start only the static-map planner, with no velocity command producers."""
import json
import math
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml


def setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    share = Path(get_package_share_directory('whill_nav2_bringup'))
    map_file = Path(arg('prior_2d_map')).expanduser().resolve(strict=True)
    params_file = Path(arg('params_file')).expanduser().resolve(strict=True)
    map_config = yaml.safe_load(map_file.read_text())
    config = yaml.safe_load(params_file.read_text())
    resolution = float(map_config['resolution'])
    if not math.isfinite(resolution) or resolution <= 0.0:
        raise ValueError('Invalid map resolution')
    if not math.isclose(float(map_config['origin'][2]), 0.0, abs_tol=1e-9):
        raise ValueError('Rotated occupancy maps are not supported by this launch')
    costmap = config['global_costmap']['global_costmap']['ros__parameters']
    planner = config['planner_server']['ros__parameters']
    if costmap['global_frame'] != 'map' or costmap['robot_base_frame'] != 'base_link':
        raise ValueError('Expected map and base_link frames')
    if costmap.get('rolling_window', False) or set(costmap['plugins']) != {'static_layer', 'inflation_layer'}:
        raise ValueError('Expected a static global costmap with inflation only')
    if not math.isclose(float(costmap['resolution']), resolution, abs_tol=1e-9):
        raise ValueError('Map and global costmap resolutions differ; adjust params_file')
    if planner['planner_plugins'] != ['GridBased']:
        raise ValueError('Expected exactly the GridBased planner')
    grid = planner['GridBased']
    if grid['plugin'] != 'nav2_smac_planner/SmacPlannerLattice':
        raise ValueError('Expected SmacPlannerLattice (Humble plugin name)')
    # Preserve the execution lattice whenever accessible. Only fall back to the
    # installed copy with the same basename, never silently choose another model.
    requested = arg('lattice_file')
    lattice = Path(requested or grid['lattice_filepath']).expanduser()
    if not lattice.is_absolute():
        lattice = params_file.parent / lattice
    if not lattice.is_file() and not requested:
        lattice = share / 'config' / 'lattice' / lattice.name
    lattice = lattice.resolve(strict=True)
    metadata = json.loads(lattice.read_text())['lattice_metadata']
    if not math.isclose(float(metadata['grid_resolution']), resolution, abs_tol=1e-9):
        raise ValueError('Lattice resolution differs from map resolution')
    if metadata['motion_model'] != 'diff':
        raise ValueError('Expected a differential-drive lattice')
    x, y, yaw = (float(arg(key)) for key in ('initial_x', 'initial_y', 'initial_yaw'))
    if not all(math.isfinite(v) for v in (x, y, yaw)):
        raise ValueError('Initial pose must be finite')
    configured_params = RewrittenYaml(
        source_file=str(params_file), root_key='',
        param_rewrites={'use_sim_time': 'false', 'lattice_filepath': str(lattice)},
        convert_types=True,
    )
    return [
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='offline_planning_tf',
            output='screen',
            arguments=[
                '--x', str(x), '--y', str(y), '--z', '0',
                '--yaw', str(yaw), '--pitch', '0', '--roll', '0',
                '--frame-id', 'map',
                '--child-frame-id', 'base_link']),
        Node(
            package='nav2_map_server',
            executable='map_server',
            name='map_server',
            output='screen',
            parameters=[{
                'yaml_filename': str(map_file),
                'use_sim_time': False}]),
        Node(
            package='nav2_planner',
            executable='planner_server', 
            name='planner_server',
            output='screen',
            parameters=[
                ParameterFile(configured_params, allow_substs=True)]),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_global_planning',
            output='screen',
            parameters=[{
                'autostart': True,
                'use_sim_time': False,
                'node_names': ['map_server', 'planner_server']}]),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2_global_planning',
            output='screen',
            arguments=['-d', str(share / 'rviz' / 'global_planning.rviz')],
            condition=IfCondition(LaunchConfiguration('use_rviz'))),
    ]


def generate_launch_description():
    share = Path(get_package_share_directory('whill_nav2_bringup'))
    return LaunchDescription([
        DeclareLaunchArgument('prior_2d_map', description='Absolute occupancy map YAML path'),
        DeclareLaunchArgument('params_file', default_value=str(share / 'config' / 'nav2_params.yaml')),
        DeclareLaunchArgument('lattice_file', default_value='', description='Optional explicit lattice override'),
        DeclareLaunchArgument('initial_x', default_value='0.0'),
        DeclareLaunchArgument('initial_y', default_value='0.0'),
        DeclareLaunchArgument('initial_yaw', default_value='0.0'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        OpaqueFunction(function=setup),
    ])
