# The commands of HORUS. `make` alone shows them. First, in the workspace: source install/setup.bash
# For one package: make test PACKAGE=horus_session

PACKAGE ?=
PACKAGES := $(or $(PACKAGE),$(notdir $(patsubst %/package.xml,%,$(wildcard */package.xml))))

# The workspace that is sourced. Another one: make test WS=~/my_ws
WS ?= $(abspath $(firstword $(subst :, ,$(COLCON_PREFIX_PATH)))/..)
# More options for cmake, for example: make build CMAKE_ARGS=-DCMAKE_BUILD_TYPE=Debug
CMAKE_ARGS ?=
JOBS ?= $(shell nproc)

LINT := horus_lint_common
# git still lists a file that is moved until the commit: only those that are there
files = $(wildcard $(shell git ls-files --cached --others --exclude-standard \
  $(foreach f,$(1),':(glob)$(if $(PACKAGE),**/$(PACKAGE)/)**/$(f)')))
CPP := $(call files,*.hpp *.cpp)
SOURCES := $(filter %.cpp,$(CPP))
PYTHON := $(call files,*.py)
empty :=
space := $(empty) $(empty)
comma := ,

.PHONY: help build test format check-format cppcheck tidy check workspace

help:  ## show this list
	@grep -hE '^[a-z-]+:.*##' $(MAKEFILE_LIST) | sed 's/:.*##/\t/' | expand -t 20

workspace:
	@test -d $(WS)/src || { echo "No workspace: source its install/setup.bash, or add WS=<folder>"; exit 1; }

build: workspace  ## build HORUS in the workspace
	cd $(WS) && colcon build --packages-up-to $(PACKAGES) \
	  --cmake-args -DBUILD_TESTING=ON $(CMAKE_ARGS)

test: build  ## run the tests, which need no device. All of them take long
	cd $(WS) && colcon test --packages-select $(PACKAGES)
	cd $(WS) && for p in $(PACKAGES); do colcon test-result --test-result-base build/$$p --verbose || exit 1; done

format:  ## correct the format of C++ and Python
	@$(if $(CPP),$(LINT)/scripts/horus_clang_format $(CPP))
	@$(if $(PYTHON),$(LINT)/scripts/horus_ruff $(PYTHON))

check-format:  ## look at the format, change nothing
	@$(if $(CPP),clang-format --dry-run --Werror $(CPP))
	@echo "clang-format: nothing to change in $(words $(CPP)) files"
	@$(if $(PYTHON),ruff check --config $(LINT)/config/ruff.toml $(PYTHON))
	@$(if $(PYTHON),ruff format --check --config $(LINT)/config/ruff.toml $(PYTHON))

# Without the two macros of ROS, cppcheck leaves out a file that uses them, and does not say it
cppcheck:  ## look for bugs in C++, quick
	@$(if $(SOURCES),cppcheck --quiet --error-exitcode=1 --std=c++17 --language=c++ --library=googletest \
	  --enable=warning$(comma)performance$(comma)portability --inline-suppr --suppress=missingIncludeSystem -j $(JOBS) \
	  '-DPLUGINLIB_EXPORT_CLASS(...)=' '-DRCLCPP_COMPONENTS_REGISTER_NODE(...)=' \
	  $(SOURCES))
	@echo "cppcheck: nothing found in $(words $(SOURCES)) files"

DATABASE = $(WS)/build$(if $(PACKAGE),/$(PACKAGE))
tidy: workspace  ## look for deeper bugs and wrong names in C++, slow. First: make build
	@$(if $(SOURCES),test -f $(DATABASE)/compile_commands.json || { echo "First: make build"; exit 1; })
	$(if $(SOURCES),run-clang-tidy -p $(DATABASE) -quiet -j $(JOBS) '/($(subst $(space),|,$(PACKAGES)))/(src|plugins)/',@echo "no C++ here")

check: check-format cppcheck test  ## everything but tidy: before a push
