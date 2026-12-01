cmake_minimum_required(VERSION 3.8)
project(velocity_command_manager)

find_package(ament_cmake REQUIRED)

install(DIRECTORY
  launch
  config
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/velocity_command_manager.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
