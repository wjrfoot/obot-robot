from launch import LaunchDescription
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource

def generate_launch_description():
    package_share = FindPackageShare("obot_description")
    bringup_share = FindPackageShare("obot_bringup")

    xacro_file = PathJoinSubstitution(
        [package_share, "urdf", "obot.urdf.xacro"]
    )

    controllers_file = PathJoinSubstitution(
        [package_share, "config", LaunchConfiguration("controllers_file")]
    )

    robot_description = {
        "robot_description": ParameterValue(
            Command(["xacro ", xacro_file]),
            value_type=str,
        )
    }

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[robot_description],
    )

    controller_manager = Node(
        package="controller_manager",
        executable="ros2_control_node",
        name="controller_manager",
        output="screen",
        parameters=[robot_description, controllers_file],
    )

    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager",
            "/controller_manager",
        ],
        output="screen",
    )

    diff_drive_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "diff_drive_controller",
            "--controller-manager",
            "/controller_manager",
        ],
        output="screen",
    )

    cameras = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                bringup_share,
                "launch",
                "obot_cameras.launch.py",
            ])
        ),
        condition=IfCondition(LaunchConfiguration("enable_cameras")),
    )

    lidar = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                bringup_share,
                "launch",
                "obot_lidar.launch.py",
            ])
        ),
        condition=IfCondition(LaunchConfiguration("enable_lidar")),
    )

    twist_mux = Node(
        package="twist_mux",
        executable="twist_mux",
        name="twist_mux",
        output="screen",
        parameters=[
            PathJoinSubstitution([
                bringup_share,
                "config",
                LaunchConfiguration("twist_mux_file"),
            ])
        ],
        remappings=[
            ("cmd_vel_out", "/diff_drive_controller/cmd_vel"),
        ],
    )

    valve_server = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare("obot_valve_controller"),
                "launch",
                "valve_server.launch.py",
            ])
        ),
        condition=IfCondition(LaunchConfiguration("enable_valve_server")),
        launch_arguments={
            "config": LaunchConfiguration("valve_config"),
        }.items(),
    )

    path_recorder = Node(
        package="obot",
        executable="obot_path_recorder",
        name="obot_path_recorder",
        output="screen",
        parameters=[LaunchConfiguration("path_recorder_config")],
    )

    return LaunchDescription([
        DeclareLaunchArgument("controllers_file", default_value="obot_controllers.yaml"),
        DeclareLaunchArgument("twist_mux_file", default_value="twist_mux.yaml"),
        DeclareLaunchArgument("enable_cameras", default_value="false"),
        DeclareLaunchArgument("enable_lidar", default_value="false"),
        DeclareLaunchArgument("enable_valve_server", default_value="false"),
        DeclareLaunchArgument(
            "valve_config",
            default_value=PathJoinSubstitution([
                FindPackageShare("obot_valve_controller"),
                "config",
                "valve_controller.yaml",
            ]),
        ),
        DeclareLaunchArgument(
            "path_recorder_config",
            default_value=PathJoinSubstitution([
                bringup_share, "config", "path_recorder.yaml",
            ]),
            description="ROS parameters file for the odometry path recorder",
        ),
        robot_state_publisher,
        controller_manager,
        joint_state_broadcaster_spawner,
        diff_drive_controller_spawner,
        cameras,
        lidar,
        twist_mux,
        valve_server,
        path_recorder,
    ])
