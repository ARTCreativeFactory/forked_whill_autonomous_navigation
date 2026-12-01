cmake_minimum_required(VERSION 3.8)
project(robot_system_monitor)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_python_install_package(navigation_safety)

install(DIRECTORY
  launch
  config
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/system_status_announcer.py
  scripts/system_performance_monitor.py
  scripts/navigation_safety_monitor.py
  DESTINATION lib/${PROJECT_NAME}
)

install(FILES
  scripts/topic_metrics.py
  scripts/topic_monitor.py
  scripts/topic_defaults.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
