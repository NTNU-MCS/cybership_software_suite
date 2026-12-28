cmake_minimum_required(VERSION 3.10)
project(cybership_mocap)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(rclcpp REQUIRED)
find_package(ament_cmake REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(mocap4r2_interfaces REQUIRED)
find_package(nav_msgs REQUIRED)

include_directories(
  include
)


add_library(cybership_mocap STATIC
  src/cybership_mocap.cpp
)
target_link_libraries(cybership_mocap
  ${rclcpp_TARGETS}
  ${tf2_TARGETS}
  ${tf2_ros_TARGETS}
  ${sensor_msgs_TARGETS}
  ${std_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  ${mocap4r2_interfaces_TARGETS}
  ${nav_msgs_TARGETS}
)

add_executable(cybership_mocap_node
  src/cybership_mocap_node.cpp
)

target_link_libraries(cybership_mocap_node
  ${rclcpp_TARGETS}
  ${tf2_TARGETS}
  ${tf2_ros_TARGETS}
  ${sensor_msgs_TARGETS}
  ${std_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  ${mocap4r2_interfaces_TARGETS}
  ${nav_msgs_TARGETS}
)
target_link_libraries(cybership_mocap_node
  cybership_mocap
)
install(
  DIRECTORY
    launch
    param
  DESTINATION
    share/${PROJECT_NAME}
)

install(
  TARGETS
    cybership_mocap
    cybership_mocap_node
  DESTINATION
    lib/${PROJECT_NAME}
)

ament_package()
