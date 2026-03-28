# CMakeLists.txt
cmake_minimum_required(VERSION 3.8)
project(scan_matching_skeleton)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(Eigen3 REQUIRED)

include_directories(include)

add_executable(scan_matcher
  src/scan_match.cpp
  src/correspond.cpp
  src/transform.cpp
  src/visualization.cpp
)

ament_target_dependencies(scan_matcher
  rclcpp
  sensor_msgs
  geometry_msgs
  visualization_msgs
  std_msgs
  tf2
  tf2_ros
)

target_link_libraries(scan_matcher
  Eigen3::Eigen
)

install(TARGETS scan_matcher
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include/
)

ament_package()