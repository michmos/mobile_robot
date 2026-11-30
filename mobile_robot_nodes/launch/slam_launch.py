import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode
from mobile_robot.map_storage import POSE_GRAPH_SUFFIX

# mode -> (slam_toolbox executable, config file)
MODES = {
    'mapping': ('async_slam_toolbox_node', 'slam_mapping.yaml'),
    'localization': ('localization_slam_toolbox_node',
                     'slam_localization.yaml'),
}


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'mode',
            default_value='mapping',
            choices=list(MODES),
            description='mapping: build a map (online async), '
                        'localization: localize in the saved map '
                        '`map_path`'),
        DeclareLaunchArgument(
            'map_path',
            default_value='',
            description='Pose graph file (<name>.posegraph) to localize in, '
                        'localization mode only. Relative to the directory '
                        'the launch was started in'),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use sim time if true'),
        # the map path is checked in Python, so it needs the resolved values
        OpaqueFunction(function=launch_setup),
    ])


def launch_setup(context):
    mode = LaunchConfiguration('mode').perform(context)
    map_path = LaunchConfiguration('map_path').perform(context)
    use_sim_time = LaunchConfiguration('use_sim_time')

    executable, config_name = MODES[mode]
    config = os.path.join(get_package_share_directory('mobile_robot'),
                          'config', config_name)
    parameters = [config, {'use_sim_time': use_sim_time}]

    if mode == 'localization':
        parameters.append({'map_file_name': map_file_name(map_path)})
    elif map_path:
        raise RuntimeError('map_path:= is only used in slam mode '
                           'localization')

    return [LifecycleNode(
        package='slam_toolbox',
        executable=executable,
        name='slam_toolbox',
        namespace='',
        parameters=parameters,
        autostart=True,
        output='screen',
    )]


def map_file_name(map_path):
    """
    slam_toolbox's map_file_name for the pose graph file map_path.

    slam_toolbox appends .posegraph/.data itself and resolves relative paths
    against its own working directory, so the path is made absolute here.
    """
    if not map_path:
        raise RuntimeError('slam mode localization needs '
                           'map_path:=<name>.posegraph')
    path = os.path.abspath(os.path.expanduser(map_path))
    if not path.endswith(POSE_GRAPH_SUFFIX):
        raise RuntimeError(f'map_path must be a {POSE_GRAPH_SUFFIX} file, '
                           f"got '{map_path}'")
    # fail here instead of only in slam_toolbox's log
    if not os.path.isfile(path):
        raise RuntimeError(f'map not found: no {path}')
    return path[:-len(POSE_GRAPH_SUFFIX)]
