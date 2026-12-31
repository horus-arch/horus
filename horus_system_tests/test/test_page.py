"""The page of the operator on the whole system: its own code, through the bridge."""

from pathlib import Path
import shutil
import socket
import subprocess
import sys
import unittest
from urllib.request import urlopen

from ament_index_python.packages import get_package_share_directory

sys.path.insert(0, str(Path(__file__).parent))
import system  # noqa: E402


def free_port():
    """Return a port that nothing uses now: every test that runs at the same time needs its own."""
    with socket.socket() as probe:
        probe.bind(('127.0.0.1', 0))
        return probe.getsockname()[1]


WEB = free_port()
BRIDGE = free_port()
CHECK = Path(get_package_share_directory('horus_web')) / 'check' / 'page_check.cjs'


def generate_test_description():
    return system.describe(web='true', web_port=str(WEB), bridge_port=str(BRIDGE))


@unittest.skipUnless(CHECK.exists() and shutil.which('node'), 'the page was not built: no npm')
class TestPage(system.System):
    def setUp(self):
        """Wait for the supervisor only: it stays in INIT until the page connects."""
        type(self).page = False
        self.wait(lambda: self.mode is not None, 'it did not start', 40.0)

    def test_the_page_is_served(self):
        def page():
            try:
                with urlopen(f'http://127.0.0.1:{WEB}/', timeout=1.0) as answer:
                    return answer.read().decode()
            except OSError:
                return ''

        self.wait(lambda: '<div id="app">' in page(), 'the server does not give the page', 20.0)

    def test_the_page_operates_horus(self):
        """Switch, start, calibrate, move, finish a walk, stop and reset; then the page goes."""
        done = subprocess.run(
            ['node', str(CHECK), f'ws://127.0.0.1:{BRIDGE}'],
            capture_output=True,
            text=True,
            timeout=150,
            check=False,
        )
        self.assertEqual(done.returncode, 0, done.stdout + done.stderr)
        self.assertIn('ok     a slider moves its joint, and its target comes from', done.stdout)
        self.assertIn('ok     its light goes grey, and no other', done.stdout)
        self.assertIn('ok     it ends its step, and the protocol goes on', done.stdout)
        self.assertIn('ok     it is started again from its button', done.stdout)
        self.assertIn('without the page, HORUS stops', done.stdout)
        self.assertEqual(self.mode, 'EMERGENCY_STOP')
        self.assertIn('operator', self.state.reason)
