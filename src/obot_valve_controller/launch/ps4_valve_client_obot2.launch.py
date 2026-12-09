"""Launch the PS4 client with the deployed OBot-2 button configuration."""

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    package = FindPackageShare('obot_valve_controller')
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                package, 'launch', 'ps4_valve_client.launch.py',
            ])),
            launch_arguments={
                'config': PathJoinSubstitution([
                    package, 'config', 'valve_controller_obot2.yaml',
                ]),
                'triangle_button': '-1',
            }.items(),
        ),
    ])
