cmake_minimum_required(VERSION 3.16)
project(horus_estimators)

find_package(ament_cmake REQUIRED)
find_package(horus_common REQUIRED)
horus_package()

find_package(diagnostic_msgs REQUIRED)
find_package(generate_parameter_library REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(human_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(urdf REQUIRED)

generate_parameter_library(body_pose_node_parameters parameters/body_pose_node_parameters.yaml)
generate_parameter_library(joint_angles_node_parameters parameters/joint_angles_node_parameters.yaml)
generate_parameter_library(no_level_parameters parameters/no_level_parameters.yaml)
generate_parameter_library(segment_difference_parameters parameters/segment_difference_parameters.yaml)

# The nodes. Each one loads its method as a plugin.
add_library(horus_estimators SHARED src/body_pose_node.cpp src/joint_angles_node.cpp)
target_include_directories(horus_estimators PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>")
target_link_libraries(horus_estimators PUBLIC body_pose_node_parameters joint_angles_node_parameters)
ament_target_dependencies(horus_estimators PUBLIC
  diagnostic_msgs geometry_msgs human_msgs pluginlib rclcpp rclcpp_components rclcpp_lifecycle
  sensor_msgs std_msgs tf2_msgs urdf)
horus_register_node(horus_estimators
  PLUGIN "horus_estimators::BodyPoseNode"
  EXECUTABLE body_pose)
horus_register_node(horus_estimators
  PLUGIN "horus_estimators::JointAnglesNode"
  EXECUTABLE joint_angles)

# The methods are a library of their own: pluginlib cannot load a plugin from the library of the node that
# asks for it.
add_library(horus_estimators_methods SHARED
  plugins/joint_rotation.cpp plugins/no_level.cpp plugins/segment_difference.cpp)
target_include_directories(horus_estimators_methods PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>")
target_link_libraries(horus_estimators_methods PUBLIC
  no_level_parameters segment_difference_parameters)
ament_target_dependencies(horus_estimators_methods PUBLIC
  geometry_msgs human_msgs pluginlib rclcpp rclcpp_lifecycle tf2 urdf)
pluginlib_export_plugin_description_file(horus_estimators horus_estimators_plugins.xml)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS horus_estimators horus_estimators_methods
  body_pose_node_parameters joint_angles_node_parameters no_level_parameters segment_difference_parameters
  EXPORT export_horus_estimators
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
ament_export_targets(export_horus_estimators HAS_LIBRARY_TARGET)
ament_export_dependencies(
  diagnostic_msgs generate_parameter_library geometry_msgs human_msgs pluginlib rclcpp
  rclcpp_components rclcpp_lifecycle sensor_msgs std_msgs tf2 tf2_msgs urdf)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_joint_rotation test/test_joint_rotation.cpp)
  target_include_directories(test_joint_rotation PRIVATE plugins)
  target_link_libraries(test_joint_rotation horus_estimators_methods)

  # Isolated: other tests that run at the same time do not see this node.
  find_package(ament_cmake_ros REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  ament_add_ros_isolated_gtest(test_errors test/test_errors.cpp)
  target_link_libraries(test_errors horus_estimators)
  foreach(name test_body_pose test_joint_angles)
    add_launch_test(test/${name}.py
      RUNNER "${ament_cmake_ros_DIR}/run_test_isolated.py"
      TIMEOUT 120)
  endforeach()
endif()

ament_package()
