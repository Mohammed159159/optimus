cmake_minimum_required(VERSION 3.8)
project(optimus_estimation)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(robot_localization REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

add_executable(sensor_covariance_node
  src/sensor_covariance_node.cpp
)
target_include_directories(sensor_covariance_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(sensor_covariance_node
  nav_msgs
  rclcpp
  sensor_msgs
)

add_executable(wheel_odom_estimator_node
  src/wheel_odom_estimator_node.cpp
)
target_include_directories(wheel_odom_estimator_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(wheel_odom_estimator_node
  geometry_msgs
  nav_msgs
  rclcpp
  robot_localization
  tf2_ros
)

add_executable(joint_state_odom_node
  src/joint_state_odom_node.cpp
)
target_include_directories(joint_state_odom_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(joint_state_odom_node
  nav_msgs
  rclcpp
  sensor_msgs
)

add_executable(imu_frame_node
  src/imu_frame_node.cpp
)
target_include_directories(imu_frame_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(imu_frame_node
  geometry_msgs
  rclcpp
  sensor_msgs
  tf2_ros
)

install(TARGETS
  imu_frame_node
  joint_state_odom_node
  sensor_covariance_node
  wheel_odom_estimator_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  include/
  DESTINATION include
)

install(DIRECTORY
  config
  launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_estimation_core test/test_estimation_core.cpp)
  target_include_directories(test_estimation_core PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
  )

  ament_add_gtest(test_hardware_adapters test/test_hardware_adapters.cpp)
  target_include_directories(test_hardware_adapters PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
  )
endif()

ament_package()
