"""How the nodes are asked for their settings, also those that do not answer or change."""

from pathlib import Path
import sys
from types import SimpleNamespace

import pytest
from rcl_interfaces.msg import Parameter, ParameterEvent, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, GetParameterTypes, ListParameters
import yaml

sys.path.insert(0, str(Path(__file__).parent.parent))
from horus_session import node_settings as module  # noqa: E402
from horus_session.node_settings import AGAIN, PATIENCE, SOON, NodeSettings, written  # noqa: E402

EMG = '/human/emg'
TYPES = {bool: ParameterType.PARAMETER_BOOL, float: ParameterType.PARAMETER_DOUBLE}


class Client:
    """A service of a node. It answers at once, or never."""

    def __init__(self, node, service, there):
        self.node, self.service, self.there = node, service, there

    def service_is_ready(self):
        return self.there.ready

    def call_async(self, request):
        answer = getattr(self.there, self.service)(request)
        return SimpleNamespace(done=lambda: self.there.answers, result=lambda: answer)


class Peer:
    """A node that is asked: its settings, None for one without a value."""

    def __init__(self, **settings):
        self.settings, self.ready, self.answers = settings, True, True

    def list_parameters(self, _request):
        answer = ListParameters.Response()
        answer.result.names = list(self.settings)
        return answer

    def get_parameter_types(self, request):
        kinds = [TYPES.get(type(self.settings[name]), 0) for name in request.names]
        return GetParameterTypes.Response(types=kinds)

    def get_parameters(self, request):
        given = [self.settings[name] for name in request.names]
        if None in given:  # as a node of ROS does: no answer for all of them
            return GetParameters.Response()
        return GetParameters.Response(values=[double(value) for value in given])


class Node:
    """The node of the session: the nodes that it sees, and the clients that it has open."""

    def __init__(self):
        self.peers, self.lives, self.clients = {}, {}, []

    def get_publishers_info_by_topic(self, _topic):
        return [
            SimpleNamespace(
                node_namespace=name.rsplit('/', 1)[0] or '/',
                node_name=name.rsplit('/', 1)[1],
                endpoint_gid=[self.lives.get(name, 0)],
            )
            for name in self.peers
        ]

    def create_client(self, _kind, name):
        node, service = name.rsplit('/', 1)
        self.clients.append(Client(node, service, self.peers[node]))
        return self.clients[-1]

    def destroy_client(self, client):
        self.clients.remove(client)


def double(value):
    return ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=value)


@pytest.fixture
def clock(monkeypatch):
    """Give the time, which only the test moves."""
    now = SimpleNamespace(time=100.0)
    monkeypatch.setattr(module.time, 'monotonic', lambda: now.time)
    return now


@pytest.fixture
def settings(clock):
    """Give settings that see one node, before it was asked."""
    node = Node()
    node.peers = {EMG: Peer(window=0.1)}
    settings = NodeSettings(node, '', lambda _text: None)
    settings.look()
    return settings


def steps(settings, count=10):
    for _ in range(count):
        settings.step()


def asked(settings, tmp_path):
    """Give what a trial would get: the settings by node, and who did not answer."""
    silent = settings.write(tmp_path / 'parameters.yaml')
    return yaml.safe_load((tmp_path / 'parameters.yaml').read_text()), silent


def test_every_setting_that_has_a_value_is_there(settings, tmp_path):
    """One without a value makes a node answer nothing at all, so it is not asked for that."""
    settings.node.peers[EMG].settings['given_by_nobody'] = None
    assert asked(settings, tmp_path) == (None, [EMG])  # too early: the trial says it
    steps(settings)
    assert asked(settings, tmp_path) == ({EMG: {'ros__parameters': {'window': 0.1}}}, [])
    assert not settings.node.clients


def test_a_trial_that_starts_before_anybody_was_asked_says_who_is_missing(clock, tmp_path):
    node = Node()
    node.peers = {EMG: Peer(window=0.1)}
    assert asked(NodeSettings(node, '', lambda _text: None), tmp_path) == (None, [EMG])


def test_a_node_that_does_not_answer_is_asked_again_later(settings, clock, tmp_path):
    peer = settings.node.peers[EMG]
    peer.answers = False
    steps(settings)
    clock.time += PATIENCE
    steps(settings)
    assert not settings.node.clients and not settings.asked
    assert asked(settings, tmp_path) == (None, [EMG])
    peer.answers = True
    steps(settings)
    assert not settings.text  # not at once
    clock.time += AGAIN
    steps(settings)
    assert asked(settings, tmp_path)[1] == []


def test_a_setting_that_goes_away_in_between_is_no_answer(settings, clock):
    peer = settings.node.peers[EMG]
    peer.get_parameters = lambda _request: GetParameters.Response()
    steps(settings)
    assert not settings.text and EMG in settings.wanted
    del peer.get_parameters
    clock.time += SOON
    steps(settings)
    assert EMG in settings.text


def test_what_changes_and_who_goes(settings, tmp_path):
    steps(settings)
    event = ParameterEvent(
        node=EMG, changed_parameters=[Parameter(name='window', value=double(0.2))]
    )
    settings.on_event(event)
    assert settings.changed[EMG] == {'window': 0.2} and not settings.wanted
    settings.node.peers[EMG].settings['mvc.duration'] = 3.0  # it is configured
    settings.on_event(ParameterEvent(node=EMG, new_parameters=[Parameter(name='mvc.duration')]))
    steps(settings)
    assert 'mvc.duration: 3.0' in settings.text[EMG]
    settings.node.lives[EMG] = 1  # it started again
    settings.look()
    assert EMG in settings.wanted and EMG not in settings.changed
    settings.node.peers = {'/sensors/emg': Peer(level=1.0)}  # a driver is not asked
    settings.look()
    steps(settings)
    assert asked(settings, tmp_path) == (None, [])


def test_the_settings_of_a_setup(tmp_path):
    assert written('') == {} == written(str(tmp_path / 'setup.yaml'))
    (tmp_path / 'used').mkdir()
    content = {
        '/**': {'ros__parameters': {'devices': ['exo']}},
        '/devices/*/calibration': {'ros__parameters': {'calibrations': []}},
        EMG: {'ros__parameters': {'mvc': {'type': 'x', 'more': {'a/b': 1}}, 'source': '/y'}},
    }
    (tmp_path / 'used' / 'settings.yaml').write_text(yaml.safe_dump(content))
    assert written(str(tmp_path / 'setup.yaml')) == {
        EMG: {'mvc.type': 'x', 'mvc.more.a/b': 1, 'source': '/y'}
    }
