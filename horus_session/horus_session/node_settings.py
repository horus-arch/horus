"""What the nodes of HORUS are set to, for the trials.

The files of a setup have only what differs from a default. So the session asks every node of HORUS
for all its settings: when it appears, when it started again, and when it declares more of them, as
a lifecycle node does when it is configured. It asks only while no device may move, one node after
the other, and keeps each answer as text: the start of a trial only writes it.

A driver of a sensor is never asked: HORUS does not read the settings of one.
"""

from pathlib import Path
import time

from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import GetParameters, GetParameterTypes, ListParameters
from rclpy.parameter import parameter_value_to_python
import yaml

from horus_session.data_storage import beside

NODES = ('/horus/', '/human/', '/devices/')  # how the name of a node of HORUS begins
MANAGER = '/horus/lifecycle_manager'  # its settings have the names of the lifecycle nodes
EVENTS = '/parameter_events'  # every node publishes here, so it is seen here
MODEL = 'robot_description'  # a setting that is a file of the trial
PATIENCE = 3.0  # a node has this long to answer [s]
AGAIN = 10.0  # after this time a node that did not answer is asked again [s]
SOON = 1.0  # the same for one that is changing its state [s]
DONE = object()  # says that a question has its answer
Dumper = getattr(yaml, 'CSafeDumper', yaml.SafeDumper)  # the quick one, if it is there


def flat(settings, before=''):
    """Give settings by their full names: {mvc: {duration: 3.0}} becomes {mvc.duration: 3.0}."""
    found = {}
    for name, value in settings.items():
        if isinstance(value, dict):
            found.update(flat(value, f'{before}{name}.'))
        else:
            found[f'{before}{name}'] = value
    return found


def written(setup):
    """Give the settings that a setup has for single nodes: {node: {full name: value}}.

    They are in the file that the launcher keeps next to that of the setup. Those for several
    nodes, such as /**, are left out: not every node has them.
    """
    file = Path(setup).parent / 'used' / 'settings.yaml'
    if not setup or not file.is_file():
        return {}
    content = yaml.safe_load(file.read_text()) or {}
    return {
        node: flat(part.get('ros__parameters') or {})
        for node, part in content.items()
        if '*' not in node
    }


def plain(value):
    """Give the value of a setting as it can be written into a file."""
    value = parameter_value_to_python(value)
    return value if value is None or isinstance(value, bool | int | float | str) else list(value)


def answer(client, request):
    """Ask a service. Each `yield` waits for the next step, until the answer is there."""
    future = client.call_async(request)
    while not future.done():
        yield
    return future.result()


class NodeSettings:
    """Keeps the settings of every node of HORUS, and what was changed while the nodes run."""

    def __init__(self, node, setup, said):
        """Ask with this node. `said` gets, as text, each setting that is changed."""
        self.node = node
        self.said = said
        self.written = written(setup)
        self.lifecycle = self.written.get(MANAGER, {}).get('node_names', [])
        self.nodes = {}  # that run, by name: their publishers. A node that starts again has others
        self.wanted = {}  # by node that is asked next: not before this time [s]
        self.asked = {}  # by node: until when it can answer [s], and the question
        self.text = {}  # by node: its settings, as they are written into a trial
        self.unknown = {}  # by node: what the setup sets, and the node does not have
        self.changed = {}  # by node: the settings that were changed since it started

    def on_event(self, msg):
        """Remember a setting that is changed while its node runs."""
        changed = self.changed.setdefault(msg.node, {})
        for one in msg.new_parameters:  # the node starts again, with what the setup says
            changed.pop(one.name, None)
        if msg.new_parameters and msg.node in self.nodes:
            self.wanted[msg.node] = 0.0  # it has more settings than it said
        for one in msg.changed_parameters:
            if one.name != MODEL:
                changed[one.name] = plain(one.value)
                self.said(f'setting {one.name} of {msg.node}: {changed[one.name]}')

    def look(self):
        """Find the nodes that appeared, that started again, and that are gone."""
        nodes = {}
        for one in self.node.get_publishers_info_by_topic(EVENTS):
            name = f'{one.node_namespace.rstrip("/")}/{one.node_name}'
            if name.startswith(NODES):
                nodes.setdefault(name, set()).add(bytes(one.endpoint_gid))
        for name, publishers in nodes.items():
            if publishers - self.nodes.get(name, set()):
                self.wanted[name] = 0.0
        for name, publishers in self.nodes.items():
            if nodes.get(name, set()) - publishers or name not in nodes:
                self.changed.pop(name, None)  # it ended: the next one has what the setup says
        for by_node in (self.wanted, self.text, self.unknown):
            for name in by_node.keys() - nodes.keys():
                del by_node[name]
        self.nodes = nodes

    def step(self):
        """Go on asking, and begin with one more node. A step never waits for an answer."""
        now = time.monotonic()
        for name, (until, question) in list(self.asked.items()):
            if next(question, DONE) is not DONE:
                if now < until:
                    continue
                question.close()
                self.wanted.setdefault(name, now + AGAIN)
            del self.asked[name]
        due = (
            name for name, when in self.wanted.items() if now >= when and name not in self.asked
        )
        if name := next(due, ''):
            del self.wanted[name]
            self.asked[name] = now + PATIENCE, self.ask(name)

    def ask(self, name):
        """Ask a node for all its settings. Each `yield` waits for the next step."""
        kinds = {
            'list_parameters': ListParameters,
            'get_parameter_types': GetParameterTypes,
            'get_parameters': GetParameters,
        }
        if name in self.written and name in self.lifecycle:
            kinds['get_state'] = GetState
        clients = {
            service: self.node.create_client(kind, f'{name}/{service}')
            for service, kind in kinds.items()
        }
        try:
            yield
            while not all(client.service_is_ready() for client in clients.values()):
                yield
            state = State.PRIMARY_STATE_ACTIVE  # one without a lifecycle has all its settings
            if 'get_state' in clients:  # before the list: what it says then is true for the list
                state = yield from answer(clients['get_state'], GetState.Request())
                state = state.current_state.id
            listed = yield from answer(clients['list_parameters'], ListParameters.Request())
            names = [one for one in listed.result.names if one != MODEL]
            asked = GetParameterTypes.Request(names=names)
            types = (yield from answer(clients['get_parameter_types'], asked)).types
            # a node does not answer at all when one of them was declared and has no value
            given = [
                one
                for one, kind in zip(names, types, strict=False)
                if kind != ParameterType.PARAMETER_NOT_SET
            ]
            asked = GetParameters.Request(names=given)
            values = (yield from answer(clients['get_parameters'], asked)).values
        finally:
            for client in clients.values():
                self.node.destroy_client(client)
        if len(types) != len(names) or len(values) != len(given):
            self.wanted.setdefault(name, time.monotonic() + SOON)  # they changed in between
            return
        settings = {one: plain(value) for one, value in zip(given, values, strict=True)}
        self.text[name] = yaml.dump(
            {name: {'ros__parameters': settings}}, Dumper=Dumper, allow_unicode=True
        )
        # a node declares the settings of its plugins only when it is configured
        configured = state in (State.PRIMARY_STATE_INACTIVE, State.PRIMARY_STATE_ACTIVE)
        missing = self.written.get(name, {}).keys() - listed.result.names if configured else []
        self.unknown[name] = sorted(missing)
        if state == State.TRANSITION_STATE_CONFIGURING:
            self.wanted.setdefault(name, time.monotonic() + SOON)

    def problems(self):
        """Give the settings of the setup that no node has, as text."""
        return [
            f'{name} has no setting {one}'
            for name, settings in sorted(self.unknown.items())
            for one in settings
        ]

    def write(self, file):
        """Write what the nodes answered. Return the nodes whose answer is not complete."""
        self.look()  # one that has just appeared did not answer either
        with beside(file) as new:
            new.write_text(''.join(text for _, text in sorted(self.text.items())))
        return sorted({*self.wanted, *self.asked})
