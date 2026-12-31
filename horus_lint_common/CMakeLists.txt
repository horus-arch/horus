cmake_minimum_required(VERSION 3.8)
project(horus_lint_common NONE)

find_package(ament_cmake_core REQUIRED)
find_package(ament_cmake_export_dependencies REQUIRED)

# A package that test_depends on horus_lint_common and calls ament_lint_auto_find_test_dependencies()
# finds these, and each registers its test (the way ament_lint_common works).
ament_export_dependencies(ament_cmake_lint_cmake ament_cmake_xmllint)

# The shared format config, also used by the pre-commit hooks in scripts/.
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

# The documentation check: horus_doxygen, registered with ament_lint_auto by the extras below.
install(PROGRAMS scripts/horus_doxygen DESTINATION share/${PROJECT_NAME}/scripts)
install(FILES cmake/horus_doxygen.cmake cmake/horus_doxygen_lint_hook.cmake
  DESTINATION share/${PROJECT_NAME}/cmake)

# A NONE project does not get BUILD_TESTING from ament_cmake, so declare it.
option(BUILD_TESTING "Build the tests" ON)
if(BUILD_TESTING)
  # The documentation check itself: documented code passes, each kind of gap fails.
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_horus_doxygen test/test_horus_doxygen.py)
endif()

ament_package(CONFIG_EXTRAS "cmake/horus_lint_common-extras.cmake")
