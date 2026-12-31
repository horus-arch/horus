"""Start a setup: everything that its file says, without the page of the operator.

ros2 launch horus_launcher setup.launch.py setup:=demo

The launcher starts a setup with this file. By hand, `setup.launch.py` of horus_bringup also brings
the page. What a file can say is in the README there.
"""

import atexit
import shutil
import subprocess
import sys
from xml.etree import ElementTree

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    LogInfo,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
)
from launch_ros.actions import LifecycleNode, Node
from launch_ros.parameter_descriptions import ParameterValue
import xacro
import yaml

from horus_launcher import check_running, setup_snapshot, setups, subjects

# A node that dies is started again. A lifecycle node here only starts as a program: the lifecycle
# manager brings it up, in the order of the setup, and again after it died.
AGAIN = {'respawn': True, 'respawn_delay': 1.0}


def mentions(file, controller):
    """Whether a settings file has a part for a controller."""
    parts = yaml.safe_load(file.read_text()) or {}
    return any(part == '/**' or part.rsplit('/', 1)[-1] == controller for part in parts)


def refuse_a_second():
    """Raise when a HORUS runs: two of them would move the same devices."""
    code = subprocess.run(
        [sys.executable, '-m', 'horus_launcher.check_running'], check=False
    ).returncode
    if code == check_running.RUNS:
        raise RuntimeError('a HORUS runs already: stop it first')
    if code:
        raise RuntimeError('nobody could look whether a HORUS runs already: the reason is above')


def spawner(device):
    """Load the controllers of a device, one after the other, and start those that it starts.

    With the actuators off nothing can command the device: its safety controller waits for them,
    and the controllers that only measure start.
    """
    waits = [*device.load, *([] if device.power_at_start else [setups.SAFETY])]
    arguments = []
    for controller in [*device.start, *device.load]:
        arguments += ['--controller', controller]
        for file in device.controllers:
            if mentions(file, controller):
                arguments += ['--param-file', str(file)]
        if controller in waits:
            arguments += ['--inactive']
    return Node(
        package='controller_manager',
        executable='spawner',
        namespace=f'/devices/{device.name}',
        arguments=arguments,
    )


def actuators(description):
    """Give the hardware in a description that can have actuators, by name: not a sensor alone."""
    parts = ElementTree.fromstring(description).findall('ros2_control')  # noqa: S314, our own
    return [part.get('name') for part in parts if part.get('type') != 'sensor']


def driver_ended(device):
    """Say what it means that the program with the driver of a device ended."""

    def say(event, context):
        if context.is_shutdown:
            return None
        return LogInfo(
            msg=f'THE DRIVER OF {device.name} ENDED, with code {event.returncode}: its program '
            'ros2_control_node is gone. The rest goes on. Start the setup again to use the device'
        )

    return say


def device_nodes(device, settings, sim_time):
    """Start a device: its driver, its controllers, and what HORUS adds to every device."""
    namespace = f'/devices/{device.name}'
    description = xacro.process_file(str(device.description), mappings=device.arguments).toxml()
    power = {}
    if not device.power_at_start:  # connected: it measures
        power = {'hardware_components_initial_state': {'inactive': actuators(description)}}
    return [
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            namespace=namespace,
            parameters=[
                {'robot_description': ParameterValue(description, value_type=str)},
                sim_time,
            ],
        ),
        # With the driver. When it ends, the supervisor stops every device and says why. The rest
        # goes on, so that a trial is closed. It is not started again: nobody would expect it.
        Node(
            package=device.simulation or 'controller_manager',
            executable='ros2_control_node',
            namespace=namespace,
            parameters=[*map(str, device.controllers), sim_time, power],
            on_exit=driver_ended(device),
        ),
        spawner(device),
        LifecycleNode(
            package='horus_generator_server',
            executable='generator_server',
            name='generator_server',
            namespace=namespace,
            parameters=[*map(str, device.behaviors), settings, sim_time],
            **AGAIN,
        ),
        # What the device measures, calibrated for the subject.
        LifecycleNode(
            package='horus_device_calibration',
            executable='calibration',
            name='calibration',
            namespace=namespace,
            parameters=[settings, sim_time],
            output='screen',
            **AGAIN,
        ),
    ]


def sensor_nodes(sensor):
    """Start the drivers of what the person wears: one program, with one node or several.

    A driver gets the settings of its own file, and nothing of the settings of HORUS. One that is
    no lifecycle node starts to send by itself, and the lifecycle manager does not know it.
    """
    settings = [str(sensor.config)] if sensor.config else []
    if sensor.nodes:
        return Node(
            package=sensor.package,
            executable=sensor.executable,
            namespace='/sensors',
            parameters=settings,
            remappings=sensor.remap.items(),
            output='screen',
            **AGAIN,
        )
    kind = LifecycleNode if sensor.lifecycle else Node
    return kind(
        package=sensor.package,
        executable=sensor.executable,
        name=sensor.name,
        namespace='/sensors',
        parameters=settings,
        remappings=sensor.remap.items(),
        output='screen',
        **AGAIN,
    )


def human_nodes(human, parameters, settings):
    """Start the nodes about the person that the setup names."""
    nodes = []
    for name, node in human.items():
        kind = Node if name == 'model' else LifecycleNode
        nodes.append(
            kind(
                package=node.package,
                executable=node.executable,
                name=name,
                namespace='/human',
                parameters=[settings],
                remappings=node.remap.items(),
                output='screen',
                **AGAIN,
            )
        )
    if 'model' in human:
        # The frames of the body. It starts as the body of the table of proportions, and the model
        # node replaces it when a subject is selected.
        given = parameters.get('/human/model', {}).get('ros__parameters', {})
        look = [' --look ', given['look']] if given.get('look') else []
        body = Command([FindExecutable(name='ros2'), ' run horus_human_description body', *look])
        nodes.append(
            Node(
                package='robot_state_publisher',
                executable='robot_state_publisher',
                namespace='/human',
                parameters=[{'robot_description': ParameterValue(body, value_type=str)}],
                # every joint of the model, with zero for one that is not measured
                remappings=[('joint_states', 'joint_states_shown')],
                # its library warns that it leaves out the mass of the first link, the pelvis: it
                # is used for the frames only, which need no mass
                ros_arguments=['--log-level', 'kdl_parser:=error'],
            )
        )
    return nodes


def start(context):
    """Read the file of the setup, lay over it what the subject uses, and start what it says."""
    refuse_a_second()
    own = setups.get(LaunchConfiguration('setup').perform(context))
    setup, subject, others = subjects.choose(own, LaunchConfiguration('subject').perform(context))
    plan = setup.plan()
    subjects.select(setup, subject)
    changed = {name: value for name, value in setup.parts().items() if value != own.own[name]}
    kept, settings = setup_snapshot.write(setup, plan)
    atexit.register(shutil.rmtree, kept.parent, ignore_errors=True)
    settings = str(settings)
    sim_time = {'use_sim_time': plan.simulated}
    core = {'namespace': '/horus', 'parameters': [settings], 'output': 'screen', **AGAIN}
    return [
        *(
            LogInfo(msg=f'{setup.path}: it has settings of {node}, which it does not start')
            for node in plan.unused
        ),
        LogInfo(msg=f'{setup.name} starts for {subject or "no subject"}'),
        *(LogInfo(msg=f'{subject} uses {name}: {value}') for name, value in changed.items()),
        *(
            LogInfo(msg=f'{subject} uses {name}, which {setup.name} does not have')
            for name in others
        ),
        *(node for one in plan.devices for node in device_nodes(one, settings, sim_time)),
        *(sensor_nodes(sensor) for sensor in plan.sensors),
        *human_nodes(plan.human, plan.parameters, settings),
        # If it dies the devices stop. It starts again, and the operator resets.
        Node(
            package='horus_supervisor',
            executable='supervisor',
            name='supervisor',
            **{**core, 'parameters': [settings, sim_time]},
        ),
        # It records every trial. Nothing waits for it: without it the system runs, but keeps
        # nothing. If it dies it starts again, and closes the trial that it left open.
        # Each trial gets a copy of the setup and of everything that it uses.
        Node(
            package='horus_session',
            executable='session',
            name='session',
            **{**core, 'parameters': [settings, {'setup': str(kept)}]},
        ),
        # Brings the lifecycle nodes up in the order of the setup, one after the other. A node that
        # fails does not stop the others, and can be started again alone.
        Node(
            package='horus_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager',
            **core,
        ),
    ]


def generate_launch_description():
    """Declare the arguments, and start the setup."""
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'setup', description='A setup of an installed package by its name, or a file'
            ),
            DeclareLaunchArgument(
                'subject',
                default_value='',
                description='For whom it is started: the drivers get what this subject uses. '
                'Without it the one that was selected last, "none" for nobody',
            ),
            DeclareLaunchArgument(
                'discovery_range',
                default_value='LOCALHOST',
                choices=['LOCALHOST', 'SUBNET'],
                description='LOCALHOST: messages stay in this computer; SUBNET: also the network',
            ),
            # The middleware of HORUS (see horus_common): for everything that is started here.
            SetEnvironmentVariable('RMW_IMPLEMENTATION', 'rmw_cyclonedds_cpp'),
            SetEnvironmentVariable(
                'ROS_AUTOMATIC_DISCOVERY_RANGE', LaunchConfiguration('discovery_range')
            ),
            OpaqueFunction(function=start),
        ]
    )
