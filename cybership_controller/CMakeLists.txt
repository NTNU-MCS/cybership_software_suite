cmake_minimum_required(VERSION 3.10)
project(cybership_controller)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclpy REQUIRED)
find_package(generate_parameter_library REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(cybership_interfaces REQUIRED)

ament_python_install_package(${PROJECT_NAME}
    PACKAGE_DIR src/${PROJECT_NAME}
)

foreach(node position_controller thrust_allocation velocity_controller)
  generate_parameter_module(${node}_parameters params/${node}.yaml)
endforeach()

# Install all nodes
file(GLOB NODE_SCRIPTS "${CMAKE_CURRENT_SOURCE_DIR}/nodes/*.py")
install(
  PROGRAMS
    ${NODE_SCRIPTS}
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY
    launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_config test/test_config.py)
  ament_add_pytest_test(test_fill_wrench test/test_fill_wrench.py)
  ament_add_pytest_test(test_pose_pid test/test_pose_pid.py)
  ament_add_pytest_test(test_reference_filter test/test_reference_filter.py)
endif()

ament_package()
