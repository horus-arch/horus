cmake_minimum_required(VERSION 3.16)
project(horus_human_description)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(generate_parameter_library REQUIRED)
find_package(horus_common REQUIRED)
horus_package()

generate_parameter_module(human_model_parameters parameters/human_model_parameters.yaml)
generate_parameter_module(sensor_parameters parameters/sensor_parameters.yaml)
ament_python_install_package(${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/body scripts/human_model DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_scaling test/test_scaling.py)
  ament_add_pytest_test(test_subject_file test/test_subject_file.py)
  ament_add_pytest_test(test_body_model test/test_body_model.py)

  # Isolated: other tests that run at the same time do not see this node.
  find_package(ament_cmake_ros REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(test/test_human_model.py
    RUNNER "${ament_cmake_ros_DIR}/run_test_isolated.py"
    TIMEOUT 120)
endif()

ament_package()
