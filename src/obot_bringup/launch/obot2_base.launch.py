"""Launch the operator-tested OBot-2 bringup profile."""

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([
                    FindPackageShare("obot_bringup"),
                    "launch",
                    "obot_base.launch.py",
                ])
            ),
            launch_arguments={
                "controllers_file": "obot2_controllers.yaml",
                "twist_mux_file": "twist_mux_obot2.yaml",
                "enable_cameras": "true",
                "enable_lidar": "true",
                "enable_valve_server": "true",
                "valve_config": PathJoinSubstitution([
                    FindPackageShare("obot_valve_controller"),
                    "config",
                    "valve_controller_obot2.yaml",
                ]),
            }.items(),
        ),
    ])
