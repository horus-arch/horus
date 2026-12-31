"""Start HORUS without a setup: the launcher that starts one on request, and the page.

ros2 launch horus_bringup horus.launch.py
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Start the launcher and the page. The arguments of the page also work here."""
    # When it dies the setup goes on. It starts again, and finds the setup that it started.
    folders = ParameterValue(LaunchConfiguration('setups'), value_type=list[str])
    launcher = Node(
        package='horus_launcher',
        executable='launcher',
        name='launcher',
        namespace='/horus',
        parameters=[{'folders': folders}],
        output='screen',
        respawn=True,
        respawn_delay=1.0,
    )
    page = IncludeLaunchDescription(
        PathJoinSubstitution([FindPackageShare('horus_web'), 'launch', 'web.launch.py']),
        condition=IfCondition(LaunchConfiguration('web')),
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'discovery_range',
                default_value='LOCALHOST',
                choices=['LOCALHOST', 'SUBNET'],
                description='LOCALHOST: messages stay in this computer; SUBNET: also the network',
            ),
            # The middleware of HORUS (see horus_common): for the launcher, the page, the setups.
            SetEnvironmentVariable('RMW_IMPLEMENTATION', 'rmw_cyclonedds_cpp'),
            SetEnvironmentVariable(
                'ROS_AUTOMATIC_DISCOVERY_RANGE', LaunchConfiguration('discovery_range')
            ),
            DeclareLaunchArgument(
                'setups',
                default_value="['']",
                description='More folders with setup files, next to those of the packages',
            ),
            DeclareLaunchArgument(
                'web',
                default_value='true',
                choices=['true', 'false'],
                description='Start the page. Without it: the tool horus, or Python',
            ),
            launcher,
            page,
        ]
    )
