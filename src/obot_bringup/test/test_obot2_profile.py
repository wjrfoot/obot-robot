"""Verify robot and development launch profiles without starting hardware."""

import importlib.util
from pathlib import Path

from launch import LaunchContext, LaunchService
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.utilities import perform_substitutions
from launch_ros.actions import Node
import pytest
import yaml


ROOT = Path(__file__).resolve().parents[3]
BRINGUP = ROOT / 'src/obot_bringup'
DESCRIPTION = ROOT / 'src/obot_description'


def load_launch(name):
    spec = importlib.util.spec_from_file_location(
        name, BRINGUP / 'launch' / f'{name}.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.mark.parametrize('robot', [False, True])
def test_base_profile_resolves_expected_launch_configuration(robot, monkeypatch):
    module = load_launch('obot_base')
    nodes = []
    original_node = module.Node

    def capture_node(*args, **kwargs):
        nodes.append(kwargs)
        return original_node(*args, **kwargs)

    monkeypatch.setattr(module, 'Node', capture_node)
    description = module.generate_launch_description()
    context = LaunchContext()
    for action in description.entities:
        if isinstance(action, DeclareLaunchArgument):
            context.launch_configurations[action.name] = perform_substitutions(
                context, action.default_value)

    if robot:
        profile = load_launch('obot2_base').generate_launch_description()
        include = next(
            e for e in profile.entities if isinstance(e, IncludeLaunchDescription))
        for name, value in include.launch_arguments:
            context.launch_configurations[name] = (
                value if isinstance(value, str) else value.perform(context))

    includes = [
        action for action in description.entities
        if isinstance(action, IncludeLaunchDescription)
    ]
    assert [action.condition.evaluate(context) for action in includes] == [
        robot, robot, robot]
    valve_args = dict(includes[2].launch_arguments)
    valve_path = valve_args['config'].perform(context)
    assert Path(valve_path).name == (
        'valve_controller_obot2.yaml' if robot else 'valve_controller.yaml')

    by_name = {node['name']: node for node in nodes if 'name' in node}
    controller_path = by_name['controller_manager']['parameters'][1].perform(context)
    mux_path = by_name['twist_mux']['parameters'][0].perform(context)
    assert Path(controller_path).name == (
        'obot2_controllers.yaml' if robot else 'obot_controllers.yaml')
    assert Path(mux_path).name == (
        'twist_mux_obot2.yaml' if robot else 'twist_mux.yaml')
    assert by_name['twist_mux']['remappings'] == [
        ('cmd_vel_out', '/diff_drive_controller/cmd_vel')]
    assert 'obot_path_recorder' in by_name


def test_robot_controller_and_mux_values():
    controllers = yaml.safe_load(
        (DESCRIPTION / 'config/obot2_controllers.yaml').read_text())
    generic = yaml.safe_load(
        (DESCRIPTION / 'config/obot_controllers.yaml').read_text())
    robot_params = controllers['diff_drive_controller']['ros__parameters']
    generic_params = generic['diff_drive_controller']['ros__parameters']
    assert robot_params['wheel_separation_multiplier'] == 0.961
    assert generic_params['wheel_separation_multiplier'] == 1.0
    generic_params['wheel_separation_multiplier'] = 0.961
    assert controllers == generic

    mux = yaml.safe_load(
        (BRINGUP / 'config/twist_mux_obot2.yaml').read_text())
    assert mux['twist_mux']['ros__parameters'] == {
        'topics': {
            'joystick': {
                'topic': '/cmd_vel_teleop', 'timeout': 0.5, 'priority': 100},
            'motion_test': {
                'topic': '/cmd_vel_test', 'timeout': 0.5, 'priority': 90},
            'navigation': {
                'topic': '/cmd_vel_nav', 'timeout': 0.5, 'priority': 10},
        },
    }


def test_robot_valve_configuration_and_client_launch():
    package = ROOT / 'src/obot_valve_controller'
    config = yaml.safe_load(
        (package / 'config/valve_controller_obot2.yaml').read_text())
    generic = yaml.safe_load(
        (package / 'config/valve_controller.yaml').read_text())
    assert config['valve_server'] == generic['valve_server']
    robot_client = config['ps4_valve_client']['ros__parameters']
    assert robot_client['triangle_button'] == -1
    generic['ps4_valve_client']['ros__parameters']['triangle_button'] = -1
    assert config == generic

    spec = importlib.util.spec_from_file_location(
        'ps4_obot2', package / 'launch/ps4_valve_client_obot2.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    include = next(
        action for action in module.generate_launch_description().entities
        if isinstance(action, IncludeLaunchDescription))
    args = dict(include.launch_arguments)
    assert args['triangle_button'] == '-1'
    assert Path(args['config'].perform(LaunchContext())).name == (
        'valve_controller_obot2.yaml')


def test_robot_service_profile_preserves_effective_overrides():
    units = ROOT / 'systemd/obot2'
    base = (units / 'obot.service').read_text()
    assert 'Requires=can0.service' in base
    assert 'After=network-online.target can0.service' in base
    assert 'ROS_DOMAIN_ID=5' in base
    assert 'obot2_base.launch.py' in base
    assert 'ExecStartPre=/bin/sleep 15' in (
        units / 'obot.service.d/override.conf').read_text()
    assert 'file:///home/pi/cyclonedds_obot.xml' in (
        units / 'obot.service.d/cyclonedds.conf').read_text()
    clickdrive = (units / 'obot-clickdrive.service.d/override.conf').read_text()
    assert 'ExecStart=\nExecStart=' in clickdrive
    assert '-p cmd_topic:=/cmd_vel_nav -p max_viewer_linear_speed:=1.0' in (
        clickdrive)
    can = (units / 'can0.service').read_text()
    assert 'can bitrate 1000000 restart-ms 100' in can


@pytest.mark.parametrize('robot', [False, True])
def test_launch_service_resolves_full_graph_without_starting_nodes(
        robot, monkeypatch):
    seen = []

    def capture_node(node, context):
        seen.append((
            node.node_package,
            node.node_executable,
            dict(context.launch_configurations),
        ))

    monkeypatch.setattr(Node, 'execute', capture_node)
    launch = LaunchService()
    module = load_launch('obot2_base' if robot else 'obot_base')
    launch.include_launch_description(module.generate_launch_description())
    assert launch.run() == 0

    executables = [(package, executable) for package, executable, _ in seen]
    assert executables.count(('usb_cam', 'usb_cam_node_exe')) == (2 if robot else 0)
    assert (('sllidar_ros2', 'sllidar_node') in executables) is robot
    assert (('obot_valve_controller', 'valve_server') in executables) is robot
    assert ('obot', 'obot_path_recorder') in executables
    mux_context = next(
        config for package, executable, config in seen
        if (package, executable) == ('twist_mux', 'twist_mux'))
    assert mux_context['twist_mux_file'] == (
        'twist_mux_obot2.yaml' if robot else 'twist_mux.yaml')
    assert mux_context['controllers_file'] == (
        'obot2_controllers.yaml' if robot else 'obot_controllers.yaml')
    if robot:
        valve_context = next(
            config for package, executable, config in seen
            if (package, executable) == ('obot_valve_controller', 'valve_server'))
        assert Path(valve_context['config']).name == 'valve_controller_obot2.yaml'
