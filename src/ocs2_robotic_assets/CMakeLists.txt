cmake_minimum_required(VERSION 3.8)
project(ocs2_robotic_assets)

find_package(ament_cmake REQUIRED)

configure_file(
  "${PROJECT_SOURCE_DIR}/include/${PROJECT_NAME}/package_path.h.in"
  "${CMAKE_CURRENT_BINARY_DIR}/include/${PROJECT_NAME}/package_path.h" @ONLY
)

install(DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/include/${PROJECT_NAME}/"
  DESTINATION include/${PROJECT_NAME}
)

install(DIRECTORY resources
  DESTINATION share/${PROJECT_NAME}
)

ament_export_include_directories(include)

ament_package()
