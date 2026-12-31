cmake_minimum_required(VERSION 3.16)
project(horus_sim)

find_package(ament_cmake REQUIRED)
find_package(horus_common REQUIRED)
horus_package()

find_package(diagnostic_msgs REQUIRED)
find_package(generate_parameter_library REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(human_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)

# The driver of the devices with hw:=loopback. With hw:=mujoco it is the one of mujoco_ros2_control.
add_library(horus_sim_loopback SHARED src/loopback_system.cpp)
target_include_directories(horus_sim_loopback PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>")
target_link_libraries(horus_sim_loopback PUBLIC hardware_interface::mock_components)
ament_target_dependencies(horus_sim_loopback PUBLIC hardware_interface pluginlib rclcpp rclcpp_lifecycle)
pluginlib_export_plugin_description_file(hardware_interface horus_sim_plugins.xml)

# The sensors on the person.
generate_parameter_library(emg_sensor_parameters parameters/emg_sensor_parameters.yaml)
generate_parameter_library(imu_sensor_parameters parameters/imu_sensor_parameters.yaml)
generate_parameter_library(insole_sensor_parameters parameters/insole_sensor_parameters.yaml)
generate_parameter_library(suit_sensor_parameters parameters/suit_sensor_parameters.yaml)

add_library(horus_sim_sensors SHARED
  src/emg_sensor.cpp src/imu_sensor.cpp src/insole_sensor.cpp src/sensor_node.cpp src/suit_sensor.cpp)
target_include_directories(horus_sim_sensors PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>")
target_link_libraries(horus_sim_sensors PUBLIC
  emg_sensor_parameters imu_sensor_parameters insole_sensor_parameters suit_sensor_parameters)
ament_target_dependencies(horus_sim_sensors PUBLIC
  diagnostic_msgs geometry_msgs horus_common human_msgs rclcpp rclcpp_components rclcpp_lifecycle
  sensor_msgs std_srvs tf2)
# Each sensor is a program of its own, and `person` runs three in one: all but the suit.
horus_register_node(horus_sim_sensors PLUGIN "horus_sim::EmgSensor" EXECUTABLE emg)
horus_register_node(horus_sim_sensors PLUGIN "horus_sim::ImuSensor" EXECUTABLE imus)
horus_register_node(horus_sim_sensors PLUGIN "horus_sim::InsoleSensor" EXECUTABLE insoles)
horus_register_node(horus_sim_sensors PLUGIN "horus_sim::SuitSensor" EXECUTABLE suit)

add_executable(person src/person.cpp)
target_link_libraries(person horus_sim_sensors)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(DIRECTORY config launch meshes mujoco rviz urdf DESTINATION share/${PROJECT_NAME})
install(TARGETS horus_sim_loopback horus_sim_sensors
    emg_sensor_parameters imu_sensor_parameters insole_sensor_parameters suit_sensor_parameters
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS person RUNTIME DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  # Isolated: other tests that run at the same time do not see this robot.
  find_package(ament_cmake_ros REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  foreach(name test_arm test_exo test_mujoco)
    add_launch_test(test/${name}.py
      RUNNER "${ament_cmake_ros_DIR}/run_test_isolated.py"
      TIMEOUT 90)
  endforeach()
endif()

ament_package()
