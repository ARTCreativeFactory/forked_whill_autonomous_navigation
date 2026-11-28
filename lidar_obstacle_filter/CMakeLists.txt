cmake_minimum_required(VERSION 3.8)
project(lidar_obstacle_filter)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

add_library(ouster_filter_core src/ouster_filter_core.cpp)
target_compile_features(ouster_filter_core PUBLIC cxx_std_17)
target_include_directories(ouster_filter_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(ouster_filter_core sensor_msgs)

add_library(urg_filter_core src/urg_filter_core.cpp)
target_compile_features(urg_filter_core PUBLIC cxx_std_17)
target_include_directories(urg_filter_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(urg_filter_core sensor_msgs)

add_executable(ouster_obstacle_filter_cpp src/ouster_obstacle_filter.cpp)
target_compile_features(ouster_obstacle_filter_cpp PUBLIC cxx_std_17)
target_link_libraries(ouster_obstacle_filter_cpp ouster_filter_core)
ament_target_dependencies(ouster_obstacle_filter_cpp rclcpp sensor_msgs)

add_executable(urg_front_obstacle_filter_cpp src/urg_front_obstacle_filter.cpp)
target_compile_features(urg_front_obstacle_filter_cpp PUBLIC cxx_std_17)
target_link_libraries(urg_front_obstacle_filter_cpp urg_filter_core)
ament_target_dependencies(urg_front_obstacle_filter_cpp rclcpp sensor_msgs)

add_executable(urg_side_obstacle_filter_cpp src/urg_side_obstacle_filter.cpp)
target_compile_features(urg_side_obstacle_filter_cpp PUBLIC cxx_std_17)
target_link_libraries(urg_side_obstacle_filter_cpp urg_filter_core)
ament_target_dependencies(
  urg_side_obstacle_filter_cpp rclcpp sensor_msgs diagnostic_msgs tf2_ros)

install(DIRECTORY
  launch
  config
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/ouster_obstacle_filter.py
  scripts/urg_front_obstacle_filter.py
  scripts/urg_side_obstacle_filter.py
  DESTINATION lib/${PROJECT_NAME}
)

install(FILES
  scripts/ouster_filter_core.py
  scripts/urg_ground_geometry.py
  DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS
  ouster_filter_core urg_filter_core
  ouster_obstacle_filter_cpp
  urg_front_obstacle_filter_cpp
  urg_side_obstacle_filter_cpp
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_ouster_filter_core test/test_ouster_filter_core.cpp)
  target_link_libraries(test_ouster_filter_core ouster_filter_core)
  ament_target_dependencies(test_ouster_filter_core sensor_msgs)

  ament_add_gtest(test_urg_filter_core test/test_urg_filter_core.cpp)
  target_link_libraries(test_urg_filter_core urg_filter_core)
  ament_target_dependencies(test_urg_filter_core sensor_msgs)
endif()

ament_export_include_directories(include)
ament_export_libraries(ouster_filter_core urg_filter_core)
ament_export_dependencies(sensor_msgs)

ament_package()
