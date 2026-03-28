cmake_minimum_required(VERSION 3.5)
project(task4_navigation)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find dependencies
foreach(PACKAGE
  ament_cmake
  ament_cmake_python
  rclcpp
  rclpy
  geometry_msgs
  nav_msgs
  visualization_msgs
  tf2
  tf2_ros)

  find_package(${PACKAGE} REQUIRED)
endforeach()

# ---- C++ executable: pure_pursuit_node ----
add_executable(pure_pursuit_node src/pure_pursuit_node.cpp)
ament_target_dependencies(pure_pursuit_node
  rclcpp
  geometry_msgs
  nav_msgs
  visualization_msgs
  tf2
  tf2_ros
)
install(TARGETS pure_pursuit_node
  DESTINATION lib/${PROJECT_NAME})

# ---- Python executable: coverage_path_generator ----
install(PROGRAMS
  scripts/coverage_path_generator.py
  DESTINATION lib/${PROJECT_NAME})

# ---- Install launch and config files ----
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
