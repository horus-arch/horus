"""Run the simulated exoskeleton under /devices/exo.

ros2 launch horus_sim exo.launch.py rviz:=true     # follows every command
ros2 launch horus_sim exo.launch.py hw:=mujoco     # with physics
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, Shutdown
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import (
    AndSubstitution,
    Command,
    EqualsSubstitution,
    IfElseSubstitution,
    LaunchConfiguration,
    NotSubstitution,
    PathJoinSubstitution,
)
from launch_ros.actions import Node, PushROSNamespace
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Start the robot, its controllers and, if asked, RViz."""
    share = FindPackageShare('horus_sim')
    hw = LaunchConfiguration('hw')
    mujoco = EqualsSubstitution(hw, 'mujoco')
    stock = EqualsSubstitution(LaunchConfiguration('controller'), 'position_controller')
    description = Command(
        [
            'xacro ',
            PathJoinSubstitution([share, 'urdf', 'exo.urdf.xacro']),
            ' hw:=',
            hw,
            ' headless:=',
            LaunchConfiguration('headless'),
            ' person:=',
            LaunchConfiguration('person'),
        ]
    )
    sim_time = {'use_sim_time': ParameterValue(mujoco, value_type=bool)}
    controllers = PathJoinSubstitution([share, 'config', 'controllers.yaml'])

    def spawner(*arguments, config=controllers, condition=None):
        return Node(
            package='controller_manager',
            executable='spawner',
            arguments=[*arguments, '--param-file', config],
            condition=condition,
        )

    robot = GroupAction(
        [
            PushROSNamespace('/devices/exo'),
            Node(
                package='robot_state_publisher',
                executable='robot_state_publisher',
                parameters=[
                    {'robot_description': ParameterValue(description, value_type=str)},
                    sim_time,
                ],
            ),
            # MuJoCo has its own controller manager, which also runs the simulated clock.
            Node(
                package=IfElseSubstitution(mujoco, 'mujoco_ros2_control', 'controller_manager'),
                executable='ros2_control_node',
                parameters=[controllers, sim_time],
                on_exit=Shutdown(),
            ),
            spawner('joint_state_broadcaster'),
            spawner(
                LaunchConfiguration('controller'), config=LaunchConfiguration('controller_config')
            ),
            spawner('effort_controller', '--inactive', condition=IfCondition(stock)),
            # only loopback has the inertial sensor of the pelvis
            spawner('imu_broadcaster', condition=UnlessCondition(mujoco)),
            # only loopback has the interface that makes it fail
            spawner(
                'fault_injector',
                condition=IfCondition(
                    AndSubstitution(LaunchConfiguration('faults'), NotSubstitution(mujoco))
                ),
            ),
        ]
    )
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', PathJoinSubstitution([share, 'rviz', 'exo.rviz'])],
        condition=IfCondition(LaunchConfiguration('rviz')),
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument('hw', default_value='loopback', choices=['loopback', 'mujoco']),
            DeclareLaunchArgument('rviz', default_value='false', description='Show it in RViz'),
            DeclareLaunchArgument(
                'headless', default_value='false', description='MuJoCo without its window'
            ),
            DeclareLaunchArgument(
                'controller',
                default_value='position_controller',
                description='The controller that moves the robot',
            ),
            DeclareLaunchArgument(
                'controller_config', default_value=controllers, description='Its parameters'
            ),
            DeclareLaunchArgument(
                'person',
                default_value='false',
                description='Draw the person inside the exoskeleton',
            ),
            DeclareLaunchArgument(
                'faults',
                default_value='false',
                description='Let the robot fail on command, with hw:=loopback',
            ),
            robot,
            rviz,
        ]
    )
