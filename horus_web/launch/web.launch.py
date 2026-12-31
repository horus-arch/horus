"""Start what the page of the operator needs: the bridge from the browser to ROS, and a web server.

ros2 launch horus_web web.launch.py
"""

from pathlib import Path

from ament_index_python.packages import get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    """Start the bridge and, when the page was built, the server that gives it to a browser."""
    address = LaunchConfiguration('web_address')
    port = LaunchConfiguration('web_port')
    bridge_port = LaunchConfiguration('bridge_port')
    prefix = Path(get_package_prefix('horus_web'))
    page = prefix / 'share' / 'horus_web' / 'www'
    # If it dies the page is cut off, which stops a device that moves when the supervisor has a
    # heartbeat_timeout. It starts again.
    bridge = Node(
        package='foxglove_bridge',
        executable='foxglove_bridge',
        name='bridge',
        namespace='/horus',
        parameters=[
            {
                'address': address,
                'port': ParameterValue(bridge_port, value_type=int),
                # an action is made of services and topics that ROS hides
                'include_hidden': True,
            }
        ],
        ros_arguments=['--log-level', 'warn'],  # it says every topic that appears
        respawn=True,
        respawn_delay=1.0,
    )
    if (page / 'index.html').exists():
        server = [
            ExecuteProcess(
                cmd=[str(prefix / 'lib' / 'horus_web' / 'page_server'), str(page), address, port],
                respawn=True,
                respawn_delay=1.0,
            ),
            LogInfo(msg=['The page of the operator is at http://localhost:', port]),
        ]
    else:
        server = [LogInfo(msg='There is no page of the operator: install npm and build horus_web')]
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'web_address',
                default_value='127.0.0.1',
                description='Who can open the page. 127.0.0.1: this computer; 0.0.0.0: everybody',
            ),
            DeclareLaunchArgument(
                'web_port', default_value='8080', description='Port of the page'
            ),
            DeclareLaunchArgument(
                'bridge_port',
                default_value='8765',
                description='Port of the bridge. Give another one to the page as ?bridge=<port>',
            ),
            bridge,
            *server,
        ]
    )
