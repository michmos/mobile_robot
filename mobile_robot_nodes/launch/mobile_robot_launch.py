import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler, Shutdown)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EqualsSubstitution, LaunchConfiguration
from launch_ros.actions import Node
from mobile_robot.urdf_kinematics import write_kinematics_params
import xacro


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'use_mock_hardware',
            default_value='false',
            description='Use mock_components/GenericSystem instead of the '
                        'esp32 (no hardware needed)'),
        DeclareLaunchArgument(
            'use_lidar',
            default_value='true',
            description='Start the xv_11 lidar driver on /dev/ttyAMA0'),
        DeclareLaunchArgument(
            'use_foxglove',
            default_value='true',
            description='Start foxglove_bridge'),
        DeclareLaunchArgument(
            'slam',
            default_value='off',
            choices=['off', 'mapping', 'localization'],
            description='Start slam_toolbox (slam_launch.py) in this mode'),
        DeclareLaunchArgument(
            'map_path',
            default_value='',
            description='Pose graph file (<name>.posegraph) for '
                        'slam:=localization, relative to the directory the '
                        'launch was started in'),
        DeclareLaunchArgument(
            'nav',
            default_value='false',
            choices=['true', 'false'],
            description='Start Nav2 (nav2_launch.py), needs slam mapping '
                        'or localization'),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use sim time in slam_toolbox and Nav2 if true'),
        # the robot description is expanded in Python (the controller
        # kinematics are derived from it), so it needs the resolved value
        OpaqueFunction(function=launch_setup),
    ])


def launch_setup(context):
    use_mock_hardware = LaunchConfiguration(
        'use_mock_hardware').perform(context)
    nav = LaunchConfiguration('nav').perform(context) == 'true'
    if nav and LaunchConfiguration('slam').perform(context) == 'off':
        # Nav2 needs map -> odom and /map from slam_toolbox
        raise RuntimeError('nav:=true needs slam:=mapping or '
                           'slam:=localization')

    xacro_file = os.path.join(
        get_package_share_directory('mobile_robot'),
        'description', 'mobile_robot.urdf.xacro')
    urdf_xml = xacro.process_file(
        xacro_file,
        mappings={'use_mock_hardware': use_mock_hardware}).toxml()
    robot_description = {'robot_description': urdf_xml}
    kinematics_config = write_kinematics_params(urdf_xml)

    controller_manager_config = os.path.join(
        get_package_share_directory('mobile_robot'),
        'config', 'controller_manager.yaml')

    controller_parameters = [robot_description, controller_manager_config,
                             kinematics_config]
    slam_mode = LaunchConfiguration('slam').perform(context)
    if slam_mode != 'off':
        # lower velocity limits, slam_toolbox doesn't deskew scans
        controller_parameters.append(os.path.join(
            get_package_share_directory('mobile_robot'),
            'config', f'controller_slam_{slam_mode}.yaml'))

    twist_mux_config = os.path.join(
        get_package_share_directory('mobile_robot'),
        'config', 'twist_mux.yaml')

    slam_launch = os.path.join(
        get_package_share_directory('mobile_robot'),
        'launch', 'slam_launch.py')
    nav2_launch = os.path.join(
        get_package_share_directory('mobile_robot'),
        'launch', 'nav2_launch.py')

    # One spawner for all controllers, activated in the listed order.
    # Separate spawners run one after the other (they share a lock
    # file), and each one's first service call can lose its response
    # (discovery race), so the stalls would add up.
    # --service-call-timeout: retry a lost response after 5 s instead
    # of the default 10 s. Not lower than the spawner's 5 s
    # --switch-timeout, so a slow activation isn't sent a second time.
    spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', 'mobile_robot_controller',
                   '--service-call-timeout', '5.0'],
        output='screen',
    )
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(nav2_launch),
        launch_arguments={
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }.items(),
    )

    return [
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[robot_description],
            output='both',
        ),
        Node(
            package='controller_manager',
            executable='ros2_control_node',
            parameters=controller_parameters,
            output='both',
            on_exit=Shutdown(reason='ros2_control_node exited'),
        ),
        # controller_manager takes a failed hardware component down but
        # keeps running (e.g. esp32 handshake timeout while active, #2).
        # The watchdog exits when a component leaves 'active', which ends
        # the launch, so systemd restarts the whole stack.
        Node(
            package='mobile_robot',
            executable='hardware_watchdog',
            output='both',
            on_exit=Shutdown(reason='hardware_watchdog exited'),
        ),
        spawner,
        Node(
            package='twist_mux',
            executable='twist_mux',
            parameters=[twist_mux_config],
            remappings={('/cmd_vel_out', '/cmd_vel')},
            output='screen',
        ),
        Node(
            package='xv_11_driver',
            executable='xv_11_driver',
            # slam_toolbox places a whole scan at its stamp, the middle of
            # the ~0.2 s rotation fits best
            parameters=[{'frame_id': 'lidar', 'port': '/dev/ttyAMA0',
                         'stamp_mid_scan': True}],
            output='screen',
            condition=IfCondition(LaunchConfiguration('use_lidar')),
        ),
        Node(
            package='foxglove_bridge',
            executable='foxglove_bridge',
            output='screen',
            condition=IfCondition(LaunchConfiguration('use_foxglove')),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(slam_launch),
            launch_arguments={
                'mode': LaunchConfiguration('slam'),
                'map_path': LaunchConfiguration('map_path'),
                'use_sim_time': LaunchConfiguration('use_sim_time'),
            }.items(),
            condition=UnlessCondition(
                EqualsSubstitution(LaunchConfiguration('slam'), 'off')),
        ),
        # Nav2 starts only once the controllers are active: its costmaps
        # need odom -> base_link, and its startup load on the Pi slows
        # discovery enough that the spawner loses all its responses
        RegisterEventHandler(
            OnProcessExit(target_action=spawner,
                          on_exit=start_after_success(nav2)),
            condition=IfCondition(LaunchConfiguration('nav')),
        ),
    ]


def start_after_success(action):
    """Return an OnProcessExit callback starting action on exit code 0."""
    def on_exit(event, context):
        return [action] if event.returncode == 0 else []
    return on_exit
