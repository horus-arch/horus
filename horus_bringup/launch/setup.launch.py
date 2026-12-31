"""Start a setup, and the page of the operator.

ros2 launch horus_bringup setup.launch.py setup:=demo
ros2 launch horus_bringup setup.launch.py setup:=demo subject:=S01
ros2 launch horus_bringup setup.launch.py setup:=/path/of/my_setup.yaml web:=false

What a file can say is in the README of this package. horus_launcher reads it, and starts it.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Start the setup, then the page. The arguments of both also work here."""
    setup = IncludeLaunchDescription(
        PathJoinSubstitution([FindPackageShare('horus_launcher'), 'launch', 'setup.launch.py']),
        launch_arguments={'setup': LaunchConfiguration('setup')}.items(),
    )
    page = IncludeLaunchDescription(
        PathJoinSubstitution([FindPackageShare('horus_web'), 'launch', 'web.launch.py']),
        condition=IfCondition(LaunchConfiguration('web')),
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'setup', description='A setup of an installed package by its name, or a file'
            ),
            DeclareLaunchArgument(
                'web',
                default_value='true',
                choices=['true', 'false'],
                description='Start the page of the operator',
            ),
            setup,
            page,
        ]
    )
