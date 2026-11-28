cmake_minimum_required(VERSION 3.8)
project(whill_nav2_bringup)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2_ros REQUIRED)

add_library(odom_to_base_link_core src/odom_to_base_link_core.cpp)
target_compile_features(odom_to_base_link_core PUBLIC cxx_std_17)
target_include_directories(odom_to_base_link_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(odom_to_base_link_core Eigen3::Eigen)

add_executable(odom_to_base_link_cpp src/odom_to_base_link.cpp)
target_compile_features(odom_to_base_link_cpp PUBLIC cxx_std_17)
target_link_libraries(odom_to_base_link_cpp odom_to_base_link_core)
ament_target_dependencies(odom_to_base_link_cpp geometry_msgs nav_msgs rclcpp tf2_ros)

install(DIRECTORY
  launch
  config
  rviz
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/odom_to_base_link.py
  DESTINATION lib/${PROJECT_NAME}
)

install(FILES
  DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS odom_to_base_link_core odom_to_base_link_cpp
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_odom_to_base_link_core test/test_odom_to_base_link_core.cpp)
  target_link_libraries(test_odom_to_base_link_core odom_to_base_link_core Eigen3::Eigen)
endif()

ament_export_include_directories(include)
ament_export_libraries(odom_to_base_link_core)
ament_export_dependencies(Eigen3)

ament_package()
