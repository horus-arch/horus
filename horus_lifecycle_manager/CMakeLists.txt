cmake_minimum_required(VERSION 3.16)
project(horus_lifecycle_manager)

find_package(ament_cmake REQUIRED)
find_package(horus_common REQUIRED)
horus_package()

find_package(diagnostic_msgs REQUIRED)
find_package(generate_parameter_library REQUIRED)
find_package(horus_msgs REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)

generate_parameter_library(lifecycle_manager_parameters parameters/lifecycle_manager_parameters.yaml)

add_library(horus_lifecycle_manager SHARED src/lifecycle_manager.cpp)
target_include_directories(horus_lifecycle_manager PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>")
target_link_libraries(horus_lifecycle_manager PUBLIC lifecycle_manager_parameters)
ament_target_dependencies(horus_lifecycle_manager PUBLIC
  diagnostic_msgs horus_msgs lifecycle_msgs rclcpp rclcpp_components)
horus_register_node(horus_lifecycle_manager
  PLUGIN "horus_lifecycle_manager::LifecycleManager"
  EXECUTABLE lifecycle_manager)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS horus_lifecycle_manager lifecycle_manager_parameters
  EXPORT export_horus_lifecycle_manager
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
ament_export_targets(export_horus_lifecycle_manager HAS_LIBRARY_TARGET)
ament_export_dependencies(
  diagnostic_msgs generate_parameter_library horus_msgs lifecycle_msgs rclcpp rclcpp_components)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  # Isolated: other tests that run at the same time do not see these nodes.
  find_package(ament_cmake_ros REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(test/test_lifecycle_manager.py
    RUNNER "${ament_cmake_ros_DIR}/run_test_isolated.py"
    TIMEOUT 180)
endif()

ament_package()
