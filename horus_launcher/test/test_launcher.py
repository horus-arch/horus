"""How the launcher ends a setup, with programs that only sleep in place of those of a setup."""

import os
import subprocess
import time

import pytest
import rclpy
from std_srvs.srv import Trigger

from horus_launcher import launcher, setups
from horus_msgs.msg import SetupState
from horus_msgs.srv import StartSetup

SLEEP = 'sleep 60 & sleep 60'  # two programs, and the shell that started them


@pytest.fixture(name='node')
def fixture_node(tmp_path, monkeypatch):
    """Make a function that starts a launcher, which knows the setup `study`."""
    (tmp_path / 'study.yaml').write_text('launch: horus_launcher/study.launch.py\n')
    monkeypatch.setattr(setups.Setup, 'command', lambda *_: ['sh', '-c', SLEEP])
    # a mark of its own: it must not find, and end, a setup that somebody runs on this computer
    monkeypatch.setattr(launcher, 'MARK', 'HORUS_LAUNCHER_TEST')
    folders = f'folders:=["{tmp_path}"]'
    rclpy.init(args=['--ros-args', '-p', folders, '-p', 'stop_timeout:=1.0'])
    made = []

    def make():
        made.append(launcher.LauncherNode())
        return made[-1]

    yield make
    for one in made:
        one.close()
        one.destroy_node()
    rclpy.shutdown()


def stopped(node):
    """Stop the setup, and give how it ended."""
    assert node.stop(Trigger.Request(), Trigger.Response()).message == ''
    end = time.monotonic() + 5.0
    while node.state.status == SetupState.STATUS_STOPPING and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    return node.state.status


def test_a_setup_that_is_stopped_is_gone(node):
    node = node()
    for _ in range(2):  # and the next one can start
        answer = node.start(StartSetup.Request(setup='study'), StartSetup.Response())
        assert answer.message == ''
        assert stopped(node) == SetupState.STATUS_NONE


def test_a_setup_that_a_launcher_before_left_is_found_and_stopped(node):
    subprocess.run(  # nobody of this test is its parent, as when a launcher died
        ['sh', '-c', f"setsid sh -c '{SLEEP}' &"],
        env={**os.environ, launcher.MARK: 'study'},
        check=True,
    )
    time.sleep(0.2)
    node = node()
    assert node.state.setup == 'study'
    assert 'stop it first' in node.start(StartSetup.Request(), StartSetup.Response()).message
    assert stopped(node) == SetupState.STATUS_NONE
