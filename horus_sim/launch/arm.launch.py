"""Run the arm under /devices/arm.

ros2 launch horus_sim arm.launch.py
ros2 launch horus_sim arm.launch.py elbow:=false   # no joint, only the stimulation
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, Shutdown
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, PushROSNamespace
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Start the robot and its controllers."""
    share = FindPackageShare('horus_sim')
    xacro = PathJoinSubstitution([share, 'urdf', 'arm.urdf.xacro'])
    description = Command(['xacro ', xacro, ' elbow:=', LaunchConfiguration('elbow')])
    controllers = PathJoinSubstitution([share, 'config', 'arm_controllers.yaml'])

    def spawner(*arguments, config=controllers):
        return Node(
            package='controller_manager',
            executable='spawner',
            arguments=[*arguments, '--param-file', config],
        )

    robot = GroupAction(
        [
            PushROSNamespace('/devices/arm'),
            Node(
                package='robot_state_publisher',
                executable='robot_state_publisher',
                parameters=[{'robot_description': ParameterValue(description, value_type=str)}],
            ),
            Node(
                package='controller_manager',
                executable='ros2_control_node',
                parameters=[controllers],
                on_exit=Shutdown(),
            ),
            spawner('joint_state_broadcaster'),
            spawner(
                LaunchConfiguration('controller'), config=LaunchConfiguration('controller_config')
            ),
        ]
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'controller',
                default_value='position_controller',
                description='The controller that moves the robot',
            ),
            DeclareLaunchArgument(
                'controller_config', default_value=controllers, description='Its parameters'
            ),
            DeclareLaunchArgument(
                'elbow',
                default_value='true',
                description='false: the arm has no joint, only the stimulation channel',
            ),
            robot,
        ]
    )
