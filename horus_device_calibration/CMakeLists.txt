cmake_minimum_required(VERSION 3.16)
project(horus_device_calibration)

find_package(ament_cmake REQUIRED)
find_package(horus_common REQUIRED)
horus_package()

find_package(control_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(filters REQUIRED)
find_package(generate_parameter_library REQUIRED)
find_package(horus_calibration_core REQUIRED)
find_package(horus_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)

generate_parameter_library(calibration_node_parameters parameters/calibration_node_parameters.yaml)
generate_parameter_library(zero_parameters parameters/zero_parameters.yaml)
generate_parameter_library(range_parameters parameters/range_parameters.yaml)

add_library(horus_device_calibration SHARED src/calibration_node.cpp src/controller_settings.cpp
  src/subject_limits_writer.cpp)
target_include_directories(horus_device_calibration PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>")
target_link_libraries(horus_device_calibration PUBLIC calibration_node_parameters)
ament_target_dependencies(horus_device_calibration PUBLIC
  control_msgs diagnostic_msgs horus_calibration_core horus_msgs pluginlib rcl_interfaces rclcpp rclcpp_components
  rclcpp_lifecycle)

# The calibrations are a library of their own: pluginlib cannot load a plugin from the library of the node
# that asks for it.
add_library(horus_device_calibrations SHARED plugins/range.cpp plugins/zero.cpp)
target_include_directories(horus_device_calibrations PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>")
target_link_libraries(horus_device_calibrations PUBLIC range_parameters zero_parameters)
ament_target_dependencies(horus_device_calibrations PUBLIC
  horus_calibration_core pluginlib rclcpp_lifecycle)

# The filter that applies a result inside the control loop: loaded by a controller, not by the node.
add_library(horus_device_filters SHARED plugins/offset.cpp)
target_include_directories(horus_device_filters PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>")
ament_target_dependencies(horus_device_filters PUBLIC filters pluginlib rclcpp)

horus_register_node(horus_device_calibration
  PLUGIN "horus_device_calibration::CalibrationNode"
  EXECUTABLE calibration)
pluginlib_export_plugin_description_file(horus_calibration_core horus_device_calibration_plugins.xml)
pluginlib_export_plugin_description_file(filters horus_device_filters.xml)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS horus_device_calibration horus_device_calibrations horus_device_filters
  calibration_node_parameters range_parameters zero_parameters
  EXPORT export_horus_device_calibration
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
ament_export_targets(export_horus_device_calibration HAS_LIBRARY_TARGET)
ament_export_dependencies(
  control_msgs diagnostic_msgs filters generate_parameter_library horus_calibration_core horus_msgs pluginlib
  rcl_interfaces rclcpp rclcpp_components rclcpp_lifecycle)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_zero test/test_zero.cpp)
  target_link_libraries(test_zero horus_device_calibrations)
  ament_add_gtest(test_joined_limits test/test_joined_limits.cpp)
  target_link_libraries(test_joined_limits horus_device_calibration)
  ament_add_gtest(test_range test/test_range.cpp)
  target_link_libraries(test_range horus_device_calibrations)

  # Isolated: other tests that run at the same time do not see this device.
  find_package(ament_cmake_ros REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  ament_add_ros_isolated_gtest(test_controller_settings test/test_controller_settings.cpp)
  target_link_libraries(test_controller_settings horus_device_calibration horus_common::horus_common)
  ament_add_ros_isolated_gtest(test_errors test/test_errors.cpp)
  target_link_libraries(test_errors horus_device_calibration)
  foreach(name test_body_limits test_calibration_node test_calibration_controller test_typed_values
      test_subject_limit)
    add_launch_test(test/${name}.py
      RUNNER "${ament_cmake_ros_DIR}/run_test_isolated.py"
      TIMEOUT 120)
  endforeach()
endif()

ament_package()
