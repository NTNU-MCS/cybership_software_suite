cmake_minimum_required(VERSION 3.10)
project(cybership_missions)

find_package(ament_cmake REQUIRED)

file(GLOB NODE_SCRIPTS "${CMAKE_CURRENT_SOURCE_DIR}/nodes/*.py")
install(
  PROGRAMS
    ${NODE_SCRIPTS}
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
