"""Verify robot and development launch profiles without starting hardware."""

import importlib.util
from pathlib import Path

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.utilities import perform_substitutions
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
        context.launch_configurations.update(dict(include.launch_arguments))

    includes = [
        action for action in description.entities
        if isinstance(action, IncludeLaunchDescription)
    ]
    assert [action.condition.evaluate(context) for action in includes] == [
        robot, robot, robot]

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
