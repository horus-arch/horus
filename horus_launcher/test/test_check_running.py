"""Whether a HORUS runs already, which a start asks before anything else."""

import os
import subprocess
import sys

from horus_launcher import check_running


def test_a_check_that_fails_does_not_say_that_one_runs():
    env = {**os.environ, 'ROS_DOMAIN_ID': 'no number'}
    command = [sys.executable, '-m', 'horus_launcher.check_running']
    code = subprocess.run(command, env=env, capture_output=True, check=False).returncode
    assert code not in (0, check_running.RUNS)
