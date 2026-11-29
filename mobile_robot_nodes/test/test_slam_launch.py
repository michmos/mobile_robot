"""
Smoke tests for slam_launch.py and the slam argument of mobile_robot_launch.py.

Only the launch descriptions are built, no node is started.
"""

import importlib.util
import os
import tempfile

from launch import LaunchContext
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction)
from launch.utilities import perform_substitutions
from launch_ros.actions import LifecycleNode, Node
from launch_ros.utilities import evaluate_parameters
import pytest
import yaml

PACKAGE_DIR = os.path.join(
    os.path.dirname(os.path.abspath(__file__)), os.pardir)
LAUNCH_DIR = os.path.join(PACKAGE_DIR, 'launch')
CONFIG_DIR = os.path.join(PACKAGE_DIR, 'config')


def load_module(name, monkeypatch):
    spec = importlib.util.spec_from_file_location(
        name[:-3], os.path.join(LAUNCH_DIR, name))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    # read config/ from the source tree, not the install space
    monkeypatch.setattr(module, 'get_package_share_directory',
                        lambda package: PACKAGE_DIR)
    return module


@pytest.fixture
def slam_launch(monkeypatch):
    return load_module('slam_launch.py', monkeypatch)


@pytest.fixture
def robot_launch(tmp_path, monkeypatch):
    # the launch file writes the kinematics params to the system temp dir
    monkeypatch.setattr(tempfile, 'tempdir', str(tmp_path))
    return load_module('mobile_robot_launch.py', monkeypatch)


def declared_arguments(module):
    return [a for a in module.generate_launch_description().entities
            if isinstance(a, DeclareLaunchArgument)]


def declared_defaults(module):
    return {a.name: perform_substitutions(LaunchContext(), a.default_value)
            for a in declared_arguments(module)}


def run(module, **configurations):
    """Actions the launch file starts for the given launch arguments."""
    context = LaunchContext()
    context.launch_configurations.update(declared_defaults(module))
    context.launch_configurations.update(configurations)
    # validates the values against the declared choices
    for argument in declared_arguments(module):
        argument.execute(context)
    setup = next(a for a in module.generate_launch_description().entities
                 if isinstance(a, OpaqueFunction))
    return context, [a for a in setup.execute(context)
                     if a.condition is None or a.condition.evaluate(context)]


def slam_node(actions):
    nodes = [a for a in actions if isinstance(a, LifecycleNode)]
    assert len(nodes) == 1
    return nodes[0]


# launch_ros has no public getters for these before the node is executed

def node_parameters(context, node):
    """Parameter files and the merged dict parameters of a node."""
    files, values = [], {}
    for parameter in evaluate_parameters(context, node._Node__parameters):
        if isinstance(parameter, dict):
            values.update(parameter)
        else:
            files.append(str(parameter))
    return files, values


def node_name(node):
    return node._Node__node_name


def make_map(folder, name):
    """Pose graph files of map <name> in folder, returns the .posegraph."""
    folder.mkdir(parents=True, exist_ok=True)
    (folder / f'{name}.data').write_text('')
    pose_graph = folder / f'{name}.posegraph'
    pose_graph.write_text('')
    return pose_graph


# slam_launch.py

def test_slam_launch_defaults(slam_launch):
    assert declared_defaults(slam_launch) == {
        'mode': 'mapping',
        'map_path': '',
        'use_sim_time': 'false',
    }


def test_mapping_starts_async_node_with_mapping_config(slam_launch):
    context, actions = run(slam_launch, mode='mapping')
    node = slam_node(actions)
    files, values = node_parameters(context, node)

    assert node.node_package == 'slam_toolbox'
    assert node.node_executable == 'async_slam_toolbox_node'
    # the services save_map calls are /slam_toolbox/...
    assert node_name(node) == 'slam_toolbox'
    assert files == [os.path.join(CONFIG_DIR, 'slam_mapping.yaml')]
    assert 'map_file_name' not in values


def test_mapping_with_map_path_fails(slam_launch, tmp_path):
    # mapping always starts a new map, a given map would be ignored
    pose_graph = make_map(tmp_path, 'kitchen')

    with pytest.raises(RuntimeError, match='only used'):
        run(slam_launch, mode='mapping', map_path=str(pose_graph))


def test_localization_loads_pose_graph_of_map(slam_launch, tmp_path):
    pose_graph = make_map(tmp_path / 'kitchen', 'kitchen')

    context, actions = run(slam_launch, mode='localization',
                           map_path=str(pose_graph))
    node = slam_node(actions)
    files, values = node_parameters(context, node)

    assert node.node_executable == 'localization_slam_toolbox_node'
    assert files == [os.path.join(CONFIG_DIR, 'slam_localization.yaml')]
    # slam_toolbox appends .posegraph/.data itself
    assert values['map_file_name'] == str(tmp_path / 'kitchen' / 'kitchen')


def test_localization_resolves_relative_map_path_against_launch_cwd(
        slam_launch, tmp_path, monkeypatch):
    # where the RViz panel saves a bare file name
    make_map(tmp_path, 'kitchen')
    monkeypatch.chdir(tmp_path)

    context, actions = run(slam_launch, mode='localization',
                           map_path='kitchen.posegraph')

    assert node_parameters(context, slam_node(actions))[1][
        'map_file_name'] == str(tmp_path / 'kitchen')


def test_localization_expands_home_in_map_path(slam_launch, tmp_path,
                                               monkeypatch):
    # `map_path:=~/...` is not expanded by the shell
    monkeypatch.setenv('HOME', str(tmp_path))
    make_map(tmp_path / 'maps', 'kitchen')

    context, actions = run(slam_launch, mode='localization',
                           map_path='~/maps/kitchen.posegraph')

    assert node_parameters(context, slam_node(actions))[1][
        'map_file_name'] == str(tmp_path / 'maps' / 'kitchen')


@pytest.mark.parametrize('mode', ['mapping', 'localization'])
def test_slam_node_is_activated_by_the_launch(slam_launch, tmp_path, mode):
    # slam_toolbox is a lifecycle node and does nothing until active
    pose_graph = make_map(tmp_path, 'kitchen')
    map_path = str(pose_graph) if mode == 'localization' else ''

    _, actions = run(slam_launch, mode=mode, map_path=map_path)

    assert slam_node(actions).node_autostart is True


def test_use_sim_time_is_passed_to_slam_toolbox(slam_launch):
    context, actions = run(slam_launch, use_sim_time='true')

    assert node_parameters(context, slam_node(actions))[1][
        'use_sim_time'] is True


def test_localization_without_map_fails(slam_launch):
    with pytest.raises(RuntimeError, match='map_path:='):
        run(slam_launch, mode='localization')


def test_localization_with_missing_map_fails(slam_launch, tmp_path):
    with pytest.raises(RuntimeError, match='not found'):
        run(slam_launch, mode='localization',
            map_path=str(tmp_path / 'kitchen.posegraph'))


@pytest.mark.parametrize('name', ['kitchen', 'kitchen.data', 'kitchen.pgm'])
def test_localization_with_other_file_than_pose_graph_fails(
        slam_launch, tmp_path, name):
    make_map(tmp_path, 'kitchen')

    with pytest.raises(RuntimeError, match='.posegraph file'):
        run(slam_launch, mode='localization', map_path=str(tmp_path / name))


def test_unknown_mode_is_rejected(slam_launch):
    with pytest.raises(Exception, match='not valid'):
        run(slam_launch, mode='lifelong')


# mobile_robot_launch.py slam argument

def slam_includes(actions):
    return [a for a in actions if isinstance(a, IncludeLaunchDescription)]


def test_robot_launch_slam_defaults(robot_launch):
    defaults = declared_defaults(robot_launch)

    assert {k: defaults[k] for k in ('slam', 'map_path',
                                     'use_sim_time')} == {
        'slam': 'off', 'map_path': '', 'use_sim_time': 'false'}


def test_robot_launch_slam_off_starts_no_slam_toolbox(robot_launch):
    _, actions = run(robot_launch, slam='off')

    assert slam_includes(actions) == []
    assert not [a for a in actions if isinstance(a, Node)
                and a.node_package == 'slam_toolbox']


@pytest.mark.parametrize('slam', ['mapping', 'localization'])
def test_robot_launch_slam_includes_slam_launch(robot_launch, slam):
    context, actions = run(robot_launch, slam=slam,
                           map_path='/data/maps/kitchen.posegraph',
                           use_sim_time='true')
    includes = slam_includes(actions)

    assert len(includes) == 1
    source = includes[0].launch_description_source
    # resolves the location
    source.get_launch_description(context)
    assert source.location == \
        os.path.join(PACKAGE_DIR, 'launch', 'slam_launch.py')
    assert {k: perform_substitutions(context, [v])
            for k, v in includes[0].launch_arguments} == {
        'mode': slam, 'map_path': '/data/maps/kitchen.posegraph',
        'use_sim_time': 'true'}


def test_robot_launch_unknown_slam_mode_is_rejected(robot_launch):
    with pytest.raises(Exception, match='not valid'):
        run(robot_launch, slam='on')


# mobile_robot_launch.py velocity limits in the slam modes

VELOCITY_LIMITS = ('linear.x.max_velocity', 'angular.z.max_velocity')


def flatten(parameters, prefix=''):
    """Nested YAML parameters as {'a.b.c': value}."""
    flat = {}
    for key, value in parameters.items():
        if isinstance(value, dict):
            flat.update(flatten(value, f'{prefix}{key}.'))
        else:
            flat[f'{prefix}{key}'] = value
    return flat


def controller_parameters(context, actions):
    """
    Parameters mobile_robot_controller gets from ros2_control_node's files.

    Merged in file order, later files override earlier ones.
    """
    node = next(a for a in actions if isinstance(a, Node)
                and a.node_executable == 'ros2_control_node')
    merged = {}
    for file in node_parameters(context, node)[0]:
        with open(file) as f:
            content = yaml.safe_load(f) or {}
        for name in ('mobile_robot_controller', '/mobile_robot_controller'):
            merged.update(flatten(
                content.get(name, {}).get('ros__parameters', {})))
    return merged


def test_robot_launch_slam_mapping_limits_controller_velocity(robot_launch):
    context, actions = run(robot_launch, slam='mapping')
    parameters = controller_parameters(context, actions)

    assert parameters['linear.x.max_velocity'] == pytest.approx(0.10)
    assert parameters['angular.z.max_velocity'] == pytest.approx(0.4)


def test_robot_launch_slam_localization_limits_controller_velocity(
        robot_launch):
    localization = controller_parameters(
        *run(robot_launch, slam='localization'))
    mapping = controller_parameters(*run(robot_launch, slam='mapping'))

    # tuned on the robot, so only the relation to mapping is pinned
    for key in VELOCITY_LIMITS:
        assert localization[key] > 0
        assert localization[key] >= mapping[key]


def test_robot_launch_slam_off_keeps_velocity_unlimited(robot_launch):
    context, actions = run(robot_launch, slam='off')
    parameters = controller_parameters(context, actions)

    assert not [k for k in VELOCITY_LIMITS if k in parameters]
    # the other controller parameters still reach the controller
    assert 'wheel_separation' in parameters
    assert 'linear.x.max_acceleration' in parameters
