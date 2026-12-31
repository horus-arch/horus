"""The drivers of a setup and their buttons, as the session says them, without a running node."""

import yaml

from horus_session.session_node import drivers

ZERO = {'service': '/sensors/imus/zero', 'hint': 'Hold still', 'confirm': True}
PAIR = {'service': '/other/pair', 'hint': '', 'confirm': False}


def test_every_node_of_a_driver_has_its_own_buttons(tmp_path):
    """The file is the one that the launcher keeps: every key is there."""
    setup = tmp_path / 'exo.yaml'
    sensors = {
        'person': {'nodes': ['emg', 'imus'], 'lifecycle': True, 'buttons': {'Zero': ZERO}},
        'plain': {'nodes': [], 'lifecycle': False, 'buttons': {'Pair it': PAIR}},
    }
    setup.write_text(yaml.safe_dump({'sensors': sensors}, sort_keys=False))
    emg, imus, plain = drivers(str(setup))
    assert [one.node for one in (emg, imus, plain)] == [
        *('/sensors/emg', '/sensors/imus', '/sensors/plain'),
    ]
    assert [one.lifecycle for one in (emg, imus, plain)] == [True, True, False]
    assert not emg.buttons  # the service of the button is one of the other node
    (zero,), (pair,) = imus.buttons, plain.buttons
    assert (zero.name, zero.service, zero.hint, zero.confirm) == ('Zero', *ZERO.values())
    assert (pair.name, pair.service) == ('Pair it', '/other/pair')  # wherever its service is


def test_a_setup_that_says_none_has_none(tmp_path):
    """A setup with a launch file of its own gives the session no file."""
    assert drivers('') == []
    (tmp_path / 'bare.yaml').write_text('title: x\n')
    assert drivers(str(tmp_path / 'bare.yaml')) == []
