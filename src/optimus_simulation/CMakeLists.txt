cmake_minimum_required(VERSION 3.8)
project(optimus_simulation)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS
  scripts/sim_evaluator_node.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME sim_evaluator_node
)

install(PROGRAMS
  scripts/sim_hud_node.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME sim_hud_node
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
  ament_add_pytest_test(test_evaluator_core test/test_evaluator_core.py)
endif()

ament_package()
