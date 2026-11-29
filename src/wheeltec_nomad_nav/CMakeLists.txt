cmake_minimum_required(VERSION 3.8)
project(wheeltec_nomad_nav)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS
  scripts/nomad_dataset_validator
  scripts/nomad_finalize_mapping_session
  scripts/nomad_topology_exporter
  scripts/nomad_trajectory_collector
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config docs launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
