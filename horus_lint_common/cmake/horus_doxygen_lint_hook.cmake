# Run by ament_lint_auto in every package that test-depends on horus_lint_common: checks the
# documentation of include/, plugins/ and src/. There is no opt-out: documentation is mandatory.
set(_horus_doxygen_dirs "")
foreach(_dir include plugins src)
  if(IS_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/${_dir}")
    list(APPEND _horus_doxygen_dirs "${CMAKE_CURRENT_SOURCE_DIR}/${_dir}")
  endif()
endforeach()
if(_horus_doxygen_dirs)
  message(STATUS "Added test 'horus_doxygen' to check the Doxygen comments of the C/C++ code")
  horus_doxygen(${_horus_doxygen_dirs})
endif()
