# Builds the page and its system check with npm, in the build folder, so that the source folder stays as it is.
#
#   cmake -DSOURCE=<the web folder> -DWORK=<a copy to build in> -DOUT=<where the results go> -DNPM=<npm>
#         -P build_page.cmake
#
# Results: ${OUT}/www (the page) and ${OUT}/page_check.cjs (the check that a system test runs with node).

# A fresh copy of the sources. The libraries stay: installing them takes long.
file(REMOVE_RECURSE "${WORK}/src" "${WORK}/test")
file(COPY "${SOURCE}/" DESTINATION "${WORK}" PATTERN "node_modules" EXCLUDE PATTERN "dist" EXCLUDE)

# Install the libraries when the list of them changed. This needs the internet.
file(SHA256 "${WORK}/package-lock.json" lock)
set(installed "")
if(EXISTS "${WORK}/node_modules/.horus_lock")
  file(READ "${WORK}/node_modules/.horus_lock" installed)
endif()
if(NOT installed STREQUAL lock)
  execute_process(COMMAND "${NPM}" ci --no-audit --no-fund --loglevel=error WORKING_DIRECTORY "${WORK}" RESULT_VARIABLE failed)
  if(failed)
    message(FATAL_ERROR "npm could not install the libraries of the page (it needs the internet)")
  endif()
  file(WRITE "${WORK}/node_modules/.horus_lock" "${lock}")
endif()

execute_process(
  COMMAND "${CMAKE_COMMAND}" -E env "HORUS_WEB_OUT=${OUT}/www" "${NPM}" run build
  WORKING_DIRECTORY "${WORK}" RESULT_VARIABLE failed)
if(failed)
  message(FATAL_ERROR "the page does not build")
endif()

execute_process(
  COMMAND "${NPM}" run bundle-check -- "--outfile=${OUT}/page_check.cjs"
  WORKING_DIRECTORY "${WORK}" RESULT_VARIABLE failed)
if(failed)
  message(FATAL_ERROR "the system check of the page does not build")
endif()
