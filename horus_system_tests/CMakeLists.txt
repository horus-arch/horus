cmake_minimum_required(VERSION 3.16)
project(horus_system_tests)

find_package(ament_cmake REQUIRED)
find_package(horus_common REQUIRED)
horus_package()

# The launcher does not offer these setups, because this package does not say that it has some. They are started by
# the path of their file.
install(DIRECTORY setups trees DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  # Isolated: other tests that run at the same time do not see this robot.
  find_package(ament_cmake_ros REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  foreach(setup demo mujoco)
    add_launch_test(test/test_system.py
      TARGET test_system_${setup}
      RUNNER "${ament_cmake_ros_DIR}/run_test_isolated.py"
      ARGS "base:=${setup}"
      TIMEOUT 360)
  endforeach()
  # The same with every joint in torque, and what is different then.
  foreach(name test_system test_torque)
    add_launch_test(test/${name}.py
      TARGET ${name}_in_torque
      RUNNER "${ament_cmake_ros_DIR}/run_test_isolated.py"
      ARGS "base:=torque"
      TIMEOUT 360)
  endforeach()
  foreach(name test_actuators test_calibration test_commander test_console test_no_joints test_page
      test_sensors_only test_session test_session_settings test_setups test_suit test_two_devices)
    add_launch_test(test/${name}.py
      TARGET ${name}
      RUNNER "${ament_cmake_ros_DIR}/run_test_isolated.py"
      TIMEOUT 240)
  endforeach()
  # `test_faults`: the hardware fails when it is told to, with hw:=loopback only.
  # `test_person`: the simulated person, whom the device moves through its straps, in MuJoCo.
  foreach(name test_faults test_person)
    add_launch_test(test/${name}.py
      TARGET ${name}
      RUNNER "${ament_cmake_ros_DIR}/run_test_isolated.py"
      TIMEOUT 180)
  endforeach()
  # The protocols of each demo, as it is shipped.
  foreach(setup demo demo_sim)
    add_launch_test(test/test_protocols.py
      TARGET test_protocols_of_${setup}
      RUNNER "${ament_cmake_ros_DIR}/run_test_isolated.py"
      ARGS "base:=${setup}"
      TIMEOUT 240)
  endforeach()
  # A device that `horus new` made.
  foreach(how position torque)
    add_launch_test(test/test_new_device.py
      TARGET test_new_device_in_${how}
      RUNNER "${ament_cmake_ros_DIR}/run_test_isolated.py"
      ARGS "how:=${how}"
      TIMEOUT 180)
  endforeach()
endif()

ament_package()
