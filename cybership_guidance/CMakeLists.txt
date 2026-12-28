cmake_minimum_required(VERSION 3.10)
project(cybership_guidance)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(generate_parameter_library REQUIRED)

ament_python_install_package(${PROJECT_NAME}
  PACKAGE_DIR src/${PROJECT_NAME}
)

foreach(node los_guidance straight_line_guidance)
  generate_parameter_module(${node}_parameters params/${node}.yaml)
endforeach()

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
endif()

ament_package()
