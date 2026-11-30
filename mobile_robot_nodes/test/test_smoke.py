"""
Smoke tests for the robot description, configs, launch files and plugin.xml.

Cheap static checks that catch typos on the dev machine instead of on the
robot. Nothing is started: launch files are only imported and their
LaunchDescription inspected.
"""

import importlib.util
import os
import re
import tempfile
import xml.etree.ElementTree as ET

from ament_index_python.packages import (get_package_share_directory,
                                         PackageNotFoundError)
from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.utilities import perform_substitutions
from launch_ros.actions import Node
import pytest
from urdf_parser_py.urdf import URDF
import xacro
import yaml

PKG_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), os.pardir)
REPO_DIR = os.path.join(PKG_DIR, os.pardir)

XACRO_FILE = os.path.join(PKG_DIR, 'description', 'mobile_robot.urdf.xacro')
CONFIG_DIR = os.path.join(PKG_DIR, 'config')
LAUNCH_DIR = os.path.join(PKG_DIR, 'launch')
PARAMS_CPP = os.path.join(REPO_DIR, 'mobile_robot_hardware', 'src',
                          'params.cpp')

# The required <param> names parseParams() reads in
# mobile_robot_hardware/src/params.cpp. Keep in sync with it;
# test_hardware_param_list_matches_parse_params guards against drift.
HARDWARE_PARAMS = {
    'serial_port',
    'baud_rate',
    'pid_kp',
    'pid_ki',
    'pid_integral_limit',
    'ff_slope_left',
    'ff_slope_right',
    'ff_min_duty_left',
    'ff_min_duty_right',
    'ticks_per_wheel_rev',
    'watchdog_timeout_ms',
    'control_rate_hz',
    'report_rate_hz',
    'invert_motor_left',
    'invert_motor_right',
    'invert_encoder_left',
    'invert_encoder_right',
}

# Params parseParams() reads only if present (with a default otherwise).
OPTIONAL_HARDWARE_PARAMS = {
    'handshake_timeout_ms',
}

WHEEL_JOINTS = ['left_wheel_joint', 'right_wheel_joint']

# Hardware plugin per value of the use_mock_hardware xacro arg.
HARDWARE_PLUGINS = {
    'false': 'mobile_robot_hardware/MobileRobotHardware',
    'true': 'mock_components/GenericSystem',
}

# Controller types from ros2_controllers this repo may use. Types not in
# here must be exported by a plugin.xml in this repo.
KNOWN_ROS2_CONTROLLERS_TYPES = {
    'joint_state_broadcaster/JointStateBroadcaster',
    'diff_drive_controller/DiffDriveController',
    'forward_command_controller/ForwardCommandController',
    'velocity_controllers/JointGroupVelocityController',
    'imu_sensor_broadcaster/IMUSensorBroadcaster',
}

PLUGIN_PACKAGES = ['mobile_robot_hardware', 'mobile_robot_controller']


# helpers

def expand_xacro(use_mock_hardware):
    return xacro.process_file(
        XACRO_FILE,
        mappings={'use_mock_hardware': use_mock_hardware}).toxml()


def ros2_control_block(urdf_xml):
    blocks = ET.fromstring(urdf_xml).findall('ros2_control')
    assert len(blocks) == 1
    return blocks[0]


@pytest.fixture(scope='module', params=sorted(HARDWARE_PLUGINS))
def use_mock_hardware(request):
    return request.param


@pytest.fixture(scope='module')
def urdf_xml(use_mock_hardware):
    # The description must hold on the robot and with the mock hardware.
    return expand_xacro(use_mock_hardware)


@pytest.fixture(scope='module')
def ros2_control(urdf_xml):
    return ros2_control_block(urdf_xml)


@pytest.fixture(scope='module')
def esp32_ros2_control():
    """<ros2_control> of the real robot; the mock has no esp32 params."""
    return ros2_control_block(expand_xacro('false'))


def load_yaml(name):
    with open(os.path.join(CONFIG_DIR, name)) as file:
        return yaml.safe_load(file)


def hardware_params(ros2_control):
    return {p.get('name'): p.text for p in ros2_control.findall(
        'hardware/param')}


def plugin_xml_classes(package):
    root = ET.parse(os.path.join(REPO_DIR, package, 'plugin.xml')).getroot()
    return root, root.findall('class')


def exported_classes(package):
    """(class type, base class type) of each PLUGINLIB_EXPORT_CLASS."""
    exports = []
    src_dir = os.path.join(REPO_DIR, package, 'src')
    for name in sorted(os.listdir(src_dir)):
        with open(os.path.join(src_dir, name)) as file:
            exports += re.findall(
                r'PLUGINLIB_EXPORT_CLASS\(\s*([\w:]+)\s*,\s*([\w:]+)\s*\)',
                file.read())
    return exports


def load_launch_description(name, tmp_path, monkeypatch):
    # mobile_robot_launch.py writes the kinematics params to the system temp
    # dir; redirect it so no file is left behind.
    monkeypatch.setattr(tempfile, 'tempdir', str(tmp_path))
    spec = importlib.util.spec_from_file_location(
        name[:-3], os.path.join(LAUNCH_DIR, name))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    # read description/ and config/ from the source tree
    monkeypatch.setattr(module, 'get_package_share_directory',
                        lambda package: PKG_DIR)
    return module.generate_launch_description()


def launch_entities(description):
    """Top-level actions, with OpaqueFunctions run at the default args."""
    context = LaunchContext()
    for action in description.entities:
        if isinstance(action, DeclareLaunchArgument):
            context.launch_configurations[action.name] = perform_substitutions(
                context, action.default_value)
    entities = []
    for action in description.entities:
        if isinstance(action, OpaqueFunction):
            entities += action.execute(context) or []
        else:
            entities.append(action)
    return [e for e in entities
            if e.condition is None or e.condition.evaluate(context)]


def resolve(value):
    """Text of a launch_ros Node field (str or list of substitutions)."""
    if isinstance(value, str):
        return value
    return perform_substitutions(LaunchContext(), value)


def nodes(description):
    """(package, executable, spawner arguments) of each Node in a launch."""
    result = []
    for action in launch_entities(description):
        if not isinstance(action, Node):
            continue
        # cmd[0] is the executable lookup (needs the package installed);
        # the user arguments follow it, up to the ROS specific ones.
        args = []
        for arg in action.cmd[1:]:
            text = resolve(arg)
            if text.startswith('--'):
                break
            args.append(text)
        result.append((resolve(action.node_package),
                       resolve(action.node_executable), tuple(args)))
    return result


# xacro / URDF

def test_xacro_processes_and_parses_as_urdf(urdf_xml):
    robot = URDF.from_xml_string(urdf_xml)

    assert robot.name == 'mobile_robot'
    assert robot.get_root() == 'base_link'


def test_urdf_has_expected_links(urdf_xml):
    robot = URDF.from_xml_string(urdf_xml)

    assert {link.name for link in robot.links} == {
        'base_link', 'chassis', 'left_wheel', 'right_wheel', 'caster_wheel',
        'imu', 'lidar'}


def test_urdf_has_expected_joints(urdf_xml):
    robot = URDF.from_xml_string(urdf_xml)

    # (parent, child, type); the lidar link is the frame_id the xv_11_driver
    # publishes in, see mobile_robot_launch.py.
    assert {j.name: (j.parent, j.child, j.type) for j in robot.joints} == {
        'base_to_chassis': ('base_link', 'chassis', 'fixed'),
        'left_wheel_joint': ('base_link', 'left_wheel', 'continuous'),
        'right_wheel_joint': ('base_link', 'right_wheel', 'continuous'),
        'caster_wheel_joint': ('chassis', 'caster_wheel', 'fixed'),
        'imu_joint': ('chassis', 'imu', 'fixed'),
        'lidar_joint': ('chassis', 'lidar', 'fixed'),
    }


def test_ros2_control_uses_expected_hardware_plugin(use_mock_hardware,
                                                    ros2_control):
    assert ros2_control.get('type') == 'system'
    assert ros2_control.findtext('hardware/plugin') == \
        HARDWARE_PLUGINS[use_mock_hardware]


def test_ros2_control_has_wheel_joints_with_expected_interfaces(
        ros2_control):
    # mobile_robot_controller claims velocity commands and reads position
    # (odometry) and velocity states of both wheels.
    joints = {
        j.get('name'): (
            sorted(c.get('name') for c in j.findall('command_interface')),
            sorted(s.get('name') for s in j.findall('state_interface')))
        for j in ros2_control.findall('joint')}

    assert joints == {name: (['velocity'], ['position', 'velocity'])
                      for name in WHEEL_JOINTS}


def test_ros2_control_joints_exist_in_urdf(urdf_xml, ros2_control):
    robot = URDF.from_xml_string(urdf_xml)

    for joint in ros2_control.findall('joint'):
        assert joint.get('name') in robot.joint_map


# hardware params

def test_ros2_control_hardware_params_match_parse_params(
        esp32_ros2_control):
    # A missing param makes on_init fail on the robot; an extra one is
    # silently ignored (likely a typo).
    params = set(hardware_params(esp32_ros2_control))

    assert HARDWARE_PARAMS <= params
    assert params - HARDWARE_PARAMS <= OPTIONAL_HARDWARE_PARAMS


def test_hardware_param_list_matches_parse_params():
    with open(PARAMS_CPP) as file:
        source = file.read()
    parse_params = source[source.index('parseParams(const'):]
    parse_params = parse_params[:parse_params.index('\n}\n')]

    keys = set(re.findall(r'parseParam<[\w:]+>\(\s*p\s*,\s*"(\w+)"\)',
                          parse_params))

    assert keys == HARDWARE_PARAMS | OPTIONAL_HARDWARE_PARAMS


# YAML configs

@pytest.mark.parametrize('name', [
    'controller_manager.yaml', 'twist_mux.yaml', 'joystick.yaml',
    'slam_mapping.yaml', 'slam_localization.yaml'])
def test_yaml_config_loads(name):
    config = load_yaml(name)

    assert isinstance(config, dict)
    for node_config in config.values():
        assert 'ros__parameters' in node_config


def test_controller_types_are_exported_or_known():
    params = load_yaml('controller_manager.yaml')[
        'controller_manager']['ros__parameters']
    exported = {c.get('name') for package in PLUGIN_PACKAGES
                for c in plugin_xml_classes(package)[1]}
    types = {name: value['type'] for name, value in params.items()
             if isinstance(value, dict) and 'type' in value}

    assert types == {
        'joint_state_broadcaster':
            'joint_state_broadcaster/JointStateBroadcaster',
        'mobile_robot_controller':
            'mobile_robot_controller/MobileRobotController',
    }
    for controller_type in types.values():
        assert controller_type in exported | KNOWN_ROS2_CONTROLLERS_TYPES


def test_controller_manager_update_rate_matches_hardware_control_rate(
        esp32_ros2_control):
    # controller_manager.yaml claims both loops run at the same rate.
    params = load_yaml('controller_manager.yaml')[
        'controller_manager']['ros__parameters']

    assert params['update_rate'] == int(
        hardware_params(esp32_ros2_control)['control_rate_hz'])


def test_controller_joint_names_exist_in_ros2_control(ros2_control):
    params = load_yaml('controller_manager.yaml')[
        'mobile_robot_controller']['ros__parameters']
    joints = [j.get('name') for j in ros2_control.findall('joint')]

    assert [params['left_wheel_joint_name'],
            params['right_wheel_joint_name']] == joints


def test_twist_mux_and_teleop_agree_on_stamped_twist():
    # twist_mux drops messages of the wrong type without an error.
    twist_mux = load_yaml('twist_mux.yaml')['twist_mux']['ros__parameters']
    teleop = load_yaml('joystick.yaml')['teleop_node']['ros__parameters']

    assert twist_mux['use_stamped'] == teleop['publish_stamped_twist']


def test_joystick_requires_enable_button():
    # Without one teleop publishes a zero twist on every autorepeated /joy,
    # so the joystick input (priority 100) blocks Nav2 in twist_mux.
    teleop = load_yaml('joystick.yaml')['teleop_node']['ros__parameters']

    assert teleop['require_enable_button'] is True
    assert 'enable_button' in teleop


SLAM_CONFIGS = {'mapping': 'slam_mapping.yaml',
                'localization': 'slam_localization.yaml'}
# must agree between mapping and localization, a map is only usable with
# the frames and resolution it was built with
SLAM_SHARED_PARAMS = ['odom_frame', 'map_frame', 'base_frame', 'scan_topic',
                      'resolution', 'max_laser_range']


def slam_params(mode):
    config = load_yaml(SLAM_CONFIGS[mode])
    # slam_launch.py names the node slam_toolbox
    assert list(config) == ['slam_toolbox']
    return config['slam_toolbox']['ros__parameters']


@pytest.mark.parametrize('mode', sorted(SLAM_CONFIGS))
def test_slam_config_mode_matches_file(mode):
    assert slam_params(mode)['mode'] == mode


@pytest.mark.parametrize('mode', sorted(SLAM_CONFIGS))
def test_slam_config_frames_match_robot(mode):
    # odom -> base_link comes from mobile_robot_controller, /scan from
    # xv_11_driver in the URDF's lidar frame (below base_link)
    params = slam_params(mode)
    robot = URDF.from_xml_string(expand_xacro('true'))

    assert (params['odom_frame'], params['map_frame']) == ('odom', 'map')
    assert params['base_frame'] == robot.get_root()
    assert params['scan_topic'] == '/scan'
    assert 'lidar' in robot.link_map


def test_slam_configs_share_frames_and_sensor_values():
    mapping = slam_params('mapping')
    localization = slam_params('localization')

    assert {k: mapping[k] for k in SLAM_SHARED_PARAMS} == \
        {k: localization[k] for k in SLAM_SHARED_PARAMS}


def test_slam_localization_map_comes_from_the_launch_file():
    # slam_launch.py sets map_file_name from the map argument
    assert 'map_file_name' not in slam_params('localization')


# plugin.xml

@pytest.mark.parametrize('package', PLUGIN_PACKAGES)
def test_plugin_xml_matches_pluginlib_export(package):
    library, classes = plugin_xml_classes(package)
    exports = exported_classes(package)

    assert library.get('path') == package
    assert [(c.get('type'), c.get('base_class_type')) for c in classes] == \
        exports
    for c in classes:
        # pluginlib name convention: <package>/<Class>
        assert c.get('name') == \
            f"{package}/{c.get('type').split('::')[-1]}"


# launch files

def test_mobile_robot_launch_has_expected_nodes(tmp_path, monkeypatch):
    description = load_launch_description('mobile_robot_launch.py',
                                          tmp_path, monkeypatch)

    assert isinstance(description, LaunchDescription)
    assert sorted(nodes(description)) == sorted([
        ('robot_state_publisher', 'robot_state_publisher', ()),
        ('controller_manager', 'ros2_control_node', ()),
        ('mobile_robot', 'hardware_watchdog', ()),
        # one spawner, the broadcaster is activated first
        ('controller_manager', 'spawner',
         ('joint_state_broadcaster', 'mobile_robot_controller')),
        ('twist_mux', 'twist_mux', ()),
        ('xv_11_driver', 'xv_11_driver', ()),
        ('foxglove_bridge', 'foxglove_bridge', ()),
    ])


def test_mobile_robot_launch_spawns_every_configured_controller(
        tmp_path, monkeypatch):
    description = load_launch_description('mobile_robot_launch.py',
                                          tmp_path, monkeypatch)
    params = load_yaml('controller_manager.yaml')[
        'controller_manager']['ros__parameters']
    configured = {name for name, value in params.items()
                  if isinstance(value, dict) and 'type' in value}

    spawned = {arg for package, executable, args in nodes(description)
               if executable == 'spawner' for arg in args}

    assert spawned == configured


def test_joystick_launch_has_expected_nodes(tmp_path, monkeypatch):
    description = load_launch_description('joystick_launch.py',
                                          tmp_path, monkeypatch)

    assert isinstance(description, LaunchDescription)
    assert sorted(nodes(description)) == sorted([
        ('joy', 'joy_node', ()),
        ('teleop_twist_joy', 'teleop_node', ()),
    ])
    assert [a.name for a in description.entities
            if isinstance(a, DeclareLaunchArgument)] == ['use_sim_time']


# Nav2 config

def nav2_params(node):
    """ros__parameters of a node in nav2_params.yaml ('a/b' = nested)."""
    config = load_yaml('nav2_params.yaml')
    for key in node.split('/'):
        config = config[key]
    return config['ros__parameters']


def controller_params(override=None):
    """mobile_robot_controller params, optionally with a launch override."""
    params = load_yaml('controller_manager.yaml')[
        'mobile_robot_controller']['ros__parameters']
    if override:
        for axis, values in load_yaml(override)['mobile_robot_controller'][
                'ros__parameters'].items():
            for dof, limits in values.items():
                params[axis][dof].update(limits)
    return params


NAV2_COSTMAPS = ['local_costmap/local_costmap',
                 'global_costmap/global_costmap']
# Nav2 runs with slam:=mapping and slam:=localization, both override the
# controller's velocity limits
CONTROLLER_MODES = [None, 'controller_slam_mapping.yaml',
                    'controller_slam_localization.yaml']


def test_nav2_config_has_one_section_per_node():
    config = load_yaml('nav2_params.yaml')

    assert sorted(config) == sorted([
        'bt_navigator', 'controller_server', 'planner_server',
        'behavior_server', 'local_costmap', 'global_costmap'])
    for costmap in NAV2_COSTMAPS:
        assert 'ros__parameters' in config[costmap.split('/')[0]][
            costmap.split('/')[1]]


@pytest.mark.parametrize('mode', sorted(SLAM_CONFIGS))
def test_nav2_frames_match_slam(mode):
    slam = slam_params(mode)
    navigator = nav2_params('bt_navigator')
    local = nav2_params('local_costmap/local_costmap')
    global_ = nav2_params('global_costmap/global_costmap')

    assert navigator['global_frame'] == slam['map_frame']
    assert global_['global_frame'] == slam['map_frame']
    # the local costmap rolls along in odom, it must not jump with map -> odom
    assert local['global_frame'] == slam['odom_frame']
    for params in (navigator, local, global_):
        assert params['robot_base_frame'] == slam['base_frame']
    # costmap cells line up with the slam map's cells
    assert local['resolution'] == global_['resolution'] == slam['resolution']


def test_nav2_costmaps_use_scan_and_map():
    slam = slam_params('mapping')

    for costmap in NAV2_COSTMAPS:
        params = nav2_params(costmap)
        assert params['obstacle_layer']['scan']['topic'] == \
            slam['scan_topic']
        assert params['obstacle_layer']['scan']['raytrace_max_range'] <= \
            slam['max_laser_range']
    assert nav2_params('global_costmap/global_costmap')[
        'static_layer']['map_topic'] == '/map'
    # mobile_robot_controller publishes /odom
    assert nav2_params('bt_navigator')['odom_topic'] == '/odom'
    assert nav2_params('controller_server')['odom_topic'] == '/odom'


def test_nav2_footprint_is_the_same_circle_in_both_costmaps():
    radii = {nav2_params(c)['robot_radius'] for c in NAV2_COSTMAPS}

    assert radii == {0.13}
    for costmap in NAV2_COSTMAPS:
        assert 'footprint' not in nav2_params(costmap)


@pytest.mark.parametrize('override', CONTROLLER_MODES)
def test_nav2_speeds_within_controller_limits(override):
    limits = controller_params(override)
    rpp = nav2_params('controller_server')['FollowPath']
    behaviors = nav2_params('behavior_server')
    max_linear = limits['linear']['x'].get('max_velocity', float('inf'))
    max_angular = limits['angular']['z'].get('max_velocity', float('inf'))

    assert rpp['desired_linear_vel'] <= max_linear
    assert rpp['regulated_linear_scaling_min_speed'] <= \
        rpp['desired_linear_vel']
    assert rpp['rotate_to_heading_angular_vel'] <= max_angular
    assert behaviors['max_rotational_vel'] <= max_angular


def test_nav2_accelerations_within_controller_limits():
    limits = controller_params()
    linear, angular = limits['linear']['x'], limits['angular']['z']
    rpp = nav2_params('controller_server')['FollowPath']
    behaviors = nav2_params('behavior_server')

    assert rpp['max_angular_accel'] <= angular['max_acceleration']
    assert behaviors['rotational_acc_lim'] <= angular['max_acceleration']
    for behavior in ('backup', 'drive_on_heading'):
        assert behaviors[behavior]['acceleration_limit'] <= \
            linear['max_acceleration']
        assert -behaviors[behavior]['deceleration_limit'] <= \
            linear['max_deceleration']


def test_nav2_progress_checker_counts_slow_driving_and_turning():
    controller = nav2_params('controller_server')
    checker = controller['progress_checker']
    rpp = controller['FollowPath']

    # RPP turns in place towards the path, which only counts as progress here
    assert checker['plugin'] == 'nav2_controller::PoseProgressChecker'
    allowance = checker['movement_time_allowance']
    assert checker['required_movement_radius'] / \
        rpp['regulated_linear_scaling_min_speed'] < allowance / 2
    assert checker['required_movement_angle'] / \
        rpp['rotate_to_heading_angular_vel'] < allowance / 2


# The behavior trees bt_navigator uses by default.
NAV2_DEFAULT_BTS = ['navigate_to_pose_w_replanning_and_recovery.xml',
                    'navigate_through_poses_w_replanning_and_recovery.xml']
# Selector attribute -> (node, plugin list param, Nav2's default list).
NAV2_SELECTOR_PLUGINS = {
    'default_controller': (
        'controller_server', 'controller_plugins', ['FollowPath']),
    'default_goal_checker': (
        'controller_server', 'goal_checker_plugins', ['goal_checker']),
    'default_progress_checker': (
        'controller_server', 'progress_checker_plugins',
        ['progress_checker']),
    'default_planner': (
        'planner_server', 'planner_plugins', ['GridBased']),
}


@pytest.mark.parametrize('tree', NAV2_DEFAULT_BTS)
def test_nav2_bt_selector_defaults_exist(tree):
    # An unknown name makes the server reject every goal of that tree and
    # the tree loops through its recoveries.
    try:
        share = get_package_share_directory('nav2_bt_navigator')
    except PackageNotFoundError:
        pytest.skip('nav2_bt_navigator not installed, the default behavior '
                    'trees are not available')
    root = ET.parse(os.path.join(share, 'behavior_trees', tree)).getroot()

    selected = [(attribute, element.get(attribute))
                for element in root.iter() if element.tag.endswith('Selector')
                for attribute in NAV2_SELECTOR_PLUGINS
                if attribute in element.attrib]

    assert selected
    for attribute, name in selected:
        node, param, default = NAV2_SELECTOR_PLUGINS[attribute]
        assert name in nav2_params(node).get(param, default), \
            f'{tree}: {attribute}="{name}" not in {node} {param}'


def test_nav2_controller_period_well_below_cmd_vel_timeout():
    # a single late cycle must not let the controller time out and stop
    period = 1.0 / nav2_params('controller_server')['controller_frequency']

    assert period <= controller_params()['cmd_vel_timeout'] / 4


def test_nav2_publishes_the_twist_type_twist_mux_expects():
    twist_mux = load_yaml('twist_mux.yaml')['twist_mux']['ros__parameters']

    for node in ('controller_server', 'behavior_server'):
        assert nav2_params(node)['enable_stamped_cmd_vel'] == \
            twist_mux['use_stamped']


def test_twist_mux_nav_input_has_lowest_priority():
    topics = load_yaml('twist_mux.yaml')['twist_mux'][
        'ros__parameters']['topics']
    navigation = topics.pop('navigation')

    assert navigation['topic'] == 'cmd_vel_nav'
    assert all(navigation['priority'] < other['priority']
               for other in topics.values())


def test_rviz_config_has_slam_and_nav2_tools():
    config = load_yaml('mobile_robot.rviz')
    manager = config['Visualization Manager']
    topics = {d['Topic']['Value'] for d in manager['Displays']
              if 'Topic' in d}

    assert {'slam_toolbox::SlamToolboxPlugin',
            'nav2_rviz_plugins/Navigation 2'} <= \
        {p['Class'] for p in config['Panels']}
    assert {'rviz_default_plugins/SetInitialPose',
            'nav2_rviz_plugins/GoalTool'} <= \
        {t['Class'] for t in manager['Tools']}
    assert {'/map', '/scan', '/global_costmap/costmap',
            '/local_costmap/costmap', '/plan', '/received_global_plan',
            '/local_costmap/published_footprint'} <= topics
