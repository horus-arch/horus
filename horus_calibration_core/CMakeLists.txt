cmake_minimum_required(VERSION 3.16)
project(horus_calibration_core)

find_package(ament_cmake REQUIRED)
find_package(horus_common REQUIRED)
horus_package()

find_package(generate_parameter_library REQUIRED)
find_package(horus_msgs REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(rosbag2_cpp REQUIRED)
find_package(rosbag2_storage REQUIRED)
find_package(std_srvs REQUIRED)
find_package(yaml_cpp_vendor REQUIRED)
find_package(yaml-cpp REQUIRED)

generate_parameter_library(calibration_host_parameters parameters/calibration_host_parameters.yaml)
generate_parameter_library(typed_parameters parameters/typed_parameters.yaml)

add_library(horus_calibration_core SHARED src/calibration_host.cpp src/raw_messages.cpp src/calibration_storage.cpp)
target_include_directories(horus_calibration_core PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>")
target_link_libraries(horus_calibration_core
  PUBLIC yaml-cpp
  PRIVATE
    calibration_host_parameters horus_common::horus_common rosbag2_cpp::rosbag2_cpp rosbag2_storage::rosbag2_storage)
ament_target_dependencies(horus_calibration_core PUBLIC
  horus_msgs lifecycle_msgs pluginlib rclcpp rclcpp_action rclcpp_lifecycle std_srvs)

# The calibrations of this package are a library of their own: pluginlib loads them by name.
add_library(horus_calibrations SHARED plugins/typed.cpp)
target_link_libraries(horus_calibrations PUBLIC horus_calibration_core PRIVATE typed_parameters)
pluginlib_export_plugin_description_file(horus_calibration_core horus_calibration_core_plugins.xml)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS horus_calibration_core horus_calibrations calibration_host_parameters typed_parameters
  EXPORT export_horus_calibration_core
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
ament_export_targets(export_horus_calibration_core HAS_LIBRARY_TARGET)
ament_export_dependencies(
  generate_parameter_library horus_msgs lifecycle_msgs pluginlib rclcpp rclcpp_action rclcpp_lifecycle
  std_srvs yaml_cpp_vendor yaml-cpp)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_raw_messages test/test_raw_messages.cpp)
  target_link_libraries(test_raw_messages horus_calibration_core rosbag2_cpp::rosbag2_cpp)
  ament_add_gtest(test_calibration_storage test/test_calibration_storage.cpp)
  target_link_libraries(test_calibration_storage horus_calibration_core)
  ament_add_gtest(test_typed test/test_typed.cpp)
  target_link_libraries(test_typed horus_calibrations)

  # Isolated: other tests that run at the same time do not see this node.
  find_package(ament_cmake_ros REQUIRED)
  ament_add_ros_isolated_gtest(test_calibration_host test/test_calibration_host.cpp)
  target_link_libraries(test_calibration_host
    horus_calibration_core horus_common::horus_common rosbag2_cpp::rosbag2_cpp)
endif()

ament_package()
