"""Everything herover on this machine: cmd_vel bridge, mocap, gamepad teleop.

    ros2 launch herover herover.launch.py
    ros2 launch herover herover.launch.py teleop:=false         # no gamepad
    ros2 launch herover herover.launch.py publish_pose:=false   # stack's pose_filter runs
    ros2 launch herover herover.launch.py publish_tf:=false     # no world -> <name> TF
    ros2 launch herover herover.launch.py mocap:=false          # mocap runs elsewhere
    ros2 launch herover herover.launch.py namespace:=herover_2 config_file:=/path/robots.yaml

- cmd_vel_bridge: /<ns>/cmd_vel -> UDP to every robot in config_file.
- motion_capture_tracking (mocap:=true): OptiTrack -> /poses and TF, with the
  settings in mocap_config (default: icuas26_finals' motion_capture.yaml). The
  same driver crazyswarm2 starts, so run only one of them.
- pose_filter: /poses -> /<name>/pose, /<name>/odom and TF world -> <name>.
- joy_teleop.launch.py (teleop:=true): gamepad drives /<namespace>/cmd_vel.
"""

import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def default_mocap_config():
    """icuas26_finals' OptiTrack settings, or '' where that package is not installed."""
    try:
        share = get_package_share_directory('icuas26_finals')
    except PackageNotFoundError:
        return ''
    return os.path.join(share, 'config', 'motion_capture.yaml')


def start_mocap(context):
    config = LaunchConfiguration('mocap_config').perform(context)
    if not os.path.isfile(config):
        raise RuntimeError(
            f'no mocap settings file at "{config}" (is icuas26_finals built in this '
            'workspace?). Pass mocap_config:=<file>, or mocap:=false')
    # The name must match the key in the file: /motion_capture_tracking.
    return [Node(
        package='motion_capture_tracking', executable='motion_capture_tracking_node',
        name='motion_capture_tracking', output='screen', parameters=[config])]


def generate_launch_description():
    share = get_package_share_directory('herover')
    return LaunchDescription([
        DeclareLaunchArgument(
            'config_file', default_value=os.path.join(share, 'config', 'robots.yaml'),
            description='robot list for the cmd_vel bridge'),
        DeclareLaunchArgument(
            'mocap', default_value='true',
            description='start motion_capture_tracking. Set false when something else '
                        'runs it, e.g. the crazyflie launch, so /poses is not '
                        'published twice'),
        DeclareLaunchArgument(
            'mocap_config', default_value=default_mocap_config(),
            description='motion_capture_tracking settings: driver type, OptiTrack IP, ...'),
        DeclareLaunchArgument(
            'publish_pose', default_value='true',
            description='pose_filter also publishes /<name>/pose. Set false when '
                        "hero_mrs_control_stack's own pose_filter runs (multi_agent "
                        'launch, support:=true), so poses are not published twice'),
        DeclareLaunchArgument(
            'publish_tf', default_value='true',
            description='pose_filter broadcasts TF world -> <name> (the mocap driver '
                        'broadcasts <name>_mocap). Set false when something else '
                        'already publishes the frame <name>'),
        DeclareLaunchArgument(
            'teleop', default_value='true',
            description='start joy_node + joy_teleop'),
        DeclareLaunchArgument(
            'namespace', default_value='herover_1',
            description='robot the gamepad drives'),
        DeclareLaunchArgument(
            'joy_dev', default_value='0',
            description='gamepad index, see: ros2 run joy joy_enumerate_devices'),
        # First, so that with no settings file nothing is started.
        OpaqueFunction(function=start_mocap, condition=IfCondition(LaunchConfiguration('mocap'))),
        Node(
            package='herover', executable='cmd_vel_bridge', output='screen',
            parameters=[{'config_file': LaunchConfiguration('config_file')}]),
        Node(
            package='herover', executable='pose_filter', output='screen',
            parameters=[{
                'publish_pose': ParameterValue(
                    LaunchConfiguration('publish_pose'), value_type=bool),
                'publish_tf': ParameterValue(
                    LaunchConfiguration('publish_tf'), value_type=bool),
            }]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'joy_teleop.launch.py')),
            launch_arguments={
                'namespace': LaunchConfiguration('namespace'),
                'joy_dev': LaunchConfiguration('joy_dev'),
            }.items(),
            condition=IfCondition(LaunchConfiguration('teleop'))),
    ])
