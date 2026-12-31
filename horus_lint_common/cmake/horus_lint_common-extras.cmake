# Registers the horus_doxygen test with ament_lint_auto (the way the ament linters register theirs).
find_package(ament_cmake_test QUIET REQUIRED)

include("${horus_lint_common_DIR}/horus_doxygen.cmake")

ament_register_extension("ament_lint_auto" "horus_lint_common" "horus_doxygen_lint_hook.cmake")
