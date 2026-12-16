cmake_minimum_required(VERSION 3.8)
project(optimus_simulation)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

install(PROGRAMS
  scripts/mock_trajectory_node.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME mock_trajectory_node
)

install(PROGRAMS
  scripts/mock_environment_node.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME mock_environment_node
)

install(PROGRAMS
  scripts/mock_controller_node.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME mock_controller_node
)

install(PROGRAMS
  scripts/gt_odom_shim_node.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME gt_odom_shim_node
)

install(PROGRAMS
  scripts/l3_trace_node.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME l3_trace_node
)

install(PROGRAMS
  scripts/l3_estimation_verifier_node.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME l3_estimation_verifier_node
)

install(PROGRAMS
  scripts/mujoco_sim_node.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME mujoco_sim_node
)

install(PROGRAMS
  scripts/mujoco_sim_core.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  config
  worlds
  launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_mujoco_sim_core test/test_mujoco_sim_core.py)
endif()

ament_package()
