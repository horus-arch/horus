# Writes which source a package is built from: its version, and the commit of its repository, with
# `-dirty` when files were changed after it. Run by horus_package() at every build.
#   cmake -DSOURCE=<folder of the package> -DFILE=<file to write> -P horus_version.cmake
file(STRINGS ${SOURCE}/package.xml version REGEX "<version>")
string(REGEX REPLACE ".*<version>(.*)</version>.*" "\\1" version "${version}")
execute_process(
  COMMAND git --no-optional-locks -C ${SOURCE} describe --always --dirty --abbrev=12 --exclude=*
  OUTPUT_VARIABLE commit
  RESULT_VARIABLE failed
  ERROR_QUIET
  OUTPUT_STRIP_TRAILING_WHITESPACE)
if(failed)
  set(commit "unknown")
endif()
file(WRITE ${FILE} "${version} ${commit}\n")
