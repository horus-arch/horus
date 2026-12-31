cmake_minimum_required(VERSION 3.16)
project(horus_launcher)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(generate_parameter_library REQUIRED)
find_package(horus_common REQUIRED)
horus_package()

generate_parameter_module(launcher_parameters parameters/launcher_parameters.yaml)
ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS scripts/launcher DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_setups test/test_setups.py)
  ament_add_pytest_test(test_check_running test/test_check_running.py)
  # Isolated: it does not hear a HORUS that runs on this computer.
  find_package(ament_cmake_ros REQUIRED)
  ament_add_pytest_test(test_launcher test/test_launcher.py
    RUNNER "${ament_cmake_ros_DIR}/run_test_isolated.py")
endif()

ament_package()
