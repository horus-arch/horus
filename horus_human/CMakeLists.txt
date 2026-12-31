cmake_minimum_required(VERSION 3.16)
project(horus_human)

find_package(ament_cmake REQUIRED)
find_package(horus_common REQUIRED)
horus_package()

find_package(diagnostic_msgs REQUIRED)
find_package(generate_parameter_library REQUIRED)
find_package(horus_calibration_core REQUIRED)
find_package(human_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

generate_parameter_library(emg_mvc_parameters parameters/emg_mvc_parameters.yaml)
generate_parameter_library(emg_node_parameters parameters/emg_node_parameters.yaml)
generate_parameter_library(imu_node_parameters parameters/imu_node_parameters.yaml)
generate_parameter_library(imu_static_pose_parameters parameters/imu_static_pose_parameters.yaml)

add_library(horus_human SHARED
  src/emg_node.cpp src/envelope.cpp src/imu_node.cpp)
target_include_directories(horus_human PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>")
target_link_libraries(horus_human PUBLIC emg_node_parameters imu_node_parameters)
ament_target_dependencies(horus_human PUBLIC
  diagnostic_msgs horus_calibration_core human_msgs pluginlib rclcpp rclcpp_components rclcpp_lifecycle)

# The calibrations are a library of their own: pluginlib cannot load a plugin from the library of the node
# that asks for it.
add_library(horus_human_calibrations SHARED
  plugins/emg_mvc.cpp plugins/imu_static_pose.cpp)
target_include_directories(horus_human_calibrations PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>")
target_link_libraries(horus_human_calibrations PUBLIC
  emg_mvc_parameters imu_static_pose_parameters)
ament_target_dependencies(horus_human_calibrations PUBLIC
  horus_calibration_core human_msgs pluginlib rclcpp_lifecycle tf2 tf2_ros)
horus_register_node(horus_human
  PLUGIN "horus_human::EmgNode"
  EXECUTABLE emg)
horus_register_node(horus_human
  PLUGIN "horus_human::ImuNode"
  EXECUTABLE imu)
pluginlib_export_plugin_description_file(horus_calibration_core horus_human_plugins.xml)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS horus_human horus_human_calibrations
  emg_mvc_parameters emg_node_parameters imu_node_parameters imu_static_pose_parameters
  EXPORT export_horus_human
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
ament_export_targets(export_horus_human HAS_LIBRARY_TARGET)
ament_export_dependencies(
  diagnostic_msgs generate_parameter_library horus_calibration_core human_msgs pluginlib rclcpp
  rclcpp_components rclcpp_lifecycle tf2 tf2_ros)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_emg_mvc test/test_emg_mvc.cpp)
  target_link_libraries(test_emg_mvc horus_human_calibrations)
  ament_add_gtest(test_imu_static_pose test/test_imu_static_pose.cpp)
  target_link_libraries(test_imu_static_pose horus_human_calibrations)
  ament_add_gtest(test_envelope test/test_envelope.cpp)
  target_link_libraries(test_envelope horus_human)

  # Isolated: other tests that run at the same time do not see this sensor.
  find_package(ament_cmake_ros REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  ament_add_ros_isolated_gtest(test_errors test/test_errors.cpp)
  target_link_libraries(test_errors horus_human)
  foreach(name test_emg_node test_imu_node)
    add_launch_test(test/${name}.py
      RUNNER "${ament_cmake_ros_DIR}/run_test_isolated.py"
      TIMEOUT 120)
  endforeach()
endif()

ament_package()
