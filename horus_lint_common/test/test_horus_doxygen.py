"""Tests of the horus_doxygen documentation check: it passes documented code and fails the rest."""

import pathlib
import shutil
import subprocess
import sys

import pytest

SCRIPT = pathlib.Path(__file__).resolve().parents[1] / 'scripts' / 'horus_doxygen'

DOCUMENTED = """/**
 * @file good.hpp
 * @brief A documented header.
 */

/** @brief Adds two numbers. */
class Adder
{
public:
  /**
   * @brief Add a and b.
   * @param a  first number.
   * @param b  second number.
   * @return the sum.
   */
  int add(int a, int b) const { return a + b + offset_; }

private:
  int offset_{0}; /**< added to every sum */
};
"""

CASES = {
    'no file header': DOCUMENTED.replace('@file good.hpp', 'good.hpp'),
    'undocumented class': DOCUMENTED.replace('/** @brief Adds two numbers. */\n', ''),
    'missing @param': DOCUMENTED.replace('   * @param b  second number.\n', ''),
    'missing @return': DOCUMENTED.replace('   * @return the sum.\n', ''),
    'undocumented private member': DOCUMENTED.replace(' /**< added to every sum */', ''),
}

pytestmark = pytest.mark.skipif(shutil.which('doxygen') is None, reason='doxygen not installed')


def run(tmp_path, source):
    """Write one header and run the check on its folder; return the exit code."""
    (tmp_path / 'good.hpp').write_text(source)
    return subprocess.run(
        [sys.executable, str(SCRIPT), str(tmp_path)], capture_output=True, text=True
    ).returncode


def test_documented_code_passes(tmp_path):
    assert run(tmp_path, DOCUMENTED) == 0


@pytest.mark.parametrize('case', sorted(CASES))
def test_undocumented_code_fails(tmp_path, case):
    assert run(tmp_path, CASES[case]) == 1, case
