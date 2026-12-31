cmake_minimum_required(VERSION 3.8)
project(horus_common)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)

# Header-only: the executor (horus_common/executor.hpp) and the wait for a shutdown (shutdown.hpp).
add_library(horus_common INTERFACE)
target_include_directories(horus_common INTERFACE
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include>")
ament_target_dependencies(horus_common INTERFACE rclcpp)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS horus_common EXPORT export_horus_common)
ament_export_targets(export_horus_common HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_dependencies(rclcpp)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_executor test/test_executor.cpp)
  target_link_libraries(test_executor horus_common)
endif()

install(FILES cmake/horus_version.cmake DESTINATION share/${PROJECT_NAME}/cmake)

# Installs cmake/horus_package.cmake into the package config so downstream packages get the
# horus_package() macro via find_package(horus_common).
ament_package(CONFIG_EXTRAS "cmake/horus_package.cmake")
