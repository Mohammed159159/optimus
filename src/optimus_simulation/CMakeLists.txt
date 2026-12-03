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

install(DIRECTORY
  config
  worlds
  launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
