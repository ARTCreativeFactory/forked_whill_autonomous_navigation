cmake_minimum_required(VERSION 3.8)
project(nav2_waypoint_tools)

find_package(ament_cmake REQUIRED)

install(DIRECTORY
  launch
  config
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/trajectory_to_waypoints.py
  scripts/waypoint_editor.py
  scripts/waypoint_route_runner.py
  scripts/global_route_planner.py
  DESTINATION lib/${PROJECT_NAME}
)

install(FILES
  scripts/map_geometry.py
  scripts/waypoint_route_core.py
  scripts/global_route_evaluation.py
  scripts/saved_global_route.py
  scripts/route_recovery.py
  scripts/route_velocity_command_client.py
  scripts/route_progress.py
  scripts/route_timing.py
  scripts/mission_route.py
  scripts/mission_execution.py
  scripts/road_stop_events.py
  scripts/road_stop_client.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
