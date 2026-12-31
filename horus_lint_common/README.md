# horus_lint_common

The checks of HORUS, in one package, so that no package carries its own copy, as Autoware does it with
`autoware_lint_common`. Only the checks need it: nothing of HORUS uses it while it runs. A driver that also works without
HORUS does not use it, and has the checks of its own repository.

## Use

### In colcon test

Through `ament_lint_auto`:

| Test | Checks |
|---|---|
| `horus_doxygen` | **every** class, function, member and constant in `include/`, `plugins/` and `src/` has its Doxygen comment, every parameter its `@param`, every return value its `@return`, every file its `@file` header (private members included) |
| `ament_cmake_lint_cmake` | CMakeLists |
| `ament_cmake_xmllint` | `package.xml`, launch and URDF XML |

`horus_doxygen` runs Doxygen with all its "undocumented" warnings on and fails on any of them
(`scripts/horus_doxygen`, also usable by hand: `horus_doxygen include plugins src`). There is no opt-out:
code arrives documented.

A package uses it with:

```cmake
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()
```

```xml
<test_depend>ament_lint_auto</test_depend>
<test_depend>horus_lint_common</test_depend>
```

### In pre-commit

Format and style, with the config in `config/`:

| Hook | Tool | Config |
|---|---|---|
| `horus-clang-format` | clang-format | `config/.clang-format` (that of ROS 2, with the includes sorted in its order: the file's own header, C, C++, the rest) |
| `horus-ruff` | ruff check + format, **docstrings required** (module, class, public function and method; tests exempt) | `config/ruff.toml` |

The hooks are published by the horus repo (`.pre-commit-hooks.yaml`), so another repository that is made for HORUS
can use them with no config files of its own:

```yaml
repos:
  - repo: https://github.com/horus-arch/horus
    rev: <tag or commit of horus>
    hooks:
      - id: horus-clang-format
      - id: horus-ruff
```

They need `clang-format` (version 18, Ubuntu 24.04's) and `ruff` on PATH:
`sudo apt install clang-format pipx` and `pipx install ruff==0.8.6`.

## Test

`test_horus_doxygen`: documented code passes, and code without a comment fails.
