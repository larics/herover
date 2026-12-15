"""One gamepad for all herovers, jumping between them by itself.

    ros2 launch herover joy_roulette.launch.py
    ros2 launch herover joy_roulette.launch.py roulette_config:=/path/my_roulette.yaml

Robots, order, timing and speeds: config/christmass.yaml. Controls:
herover/joy_roulette.py. This does not start the cmd_vel_bridge;
startup/start_christmass.sh starts both.
There is no enable button, and every robot in the list can start moving, with
crazy: true also by itself: give all of them room.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = os.path.join(get_package_share_directory('herover'), 'config')
    return LaunchDescription([
        DeclareLaunchArgument(
            'roulette_config', default_value=os.path.join(config, 'christmass.yaml'),
            description='roulette settings: robots, order, timing, speeds, gamepad'),
        DeclareLaunchArgument(
            'config_file', default_value=os.path.join(config, 'robots.yaml'),
            description='robot list, the same file as the cmd_vel bridge'),
        DeclareLaunchArgument(
            'joy_dev', default_value='0',
            description='gamepad index, see: ros2 run joy joy_enumerate_devices'),
        Node(
            package='joy', executable='joy_node', namespace='joy_roulette',
            parameters=[{
                'device_id': LaunchConfiguration('joy_dev'),
                # Small stick offsets read as 0: there is no enable button.
                'deadzone': 0.1,
                # Repeat while the sticks are held still: joy_roulette stops
                # when joy goes quiet for its JOY_TIMEOUT_S (0.5 s).
                'autorepeat_rate': 20.0,
            }]),
        Node(
            package='herover', executable='joy_roulette', namespace='joy_roulette',
            output='screen',
            parameters=[{
                name: ParameterValue(LaunchConfiguration(name), value_type=str)
                for name in ('roulette_config', 'config_file')}]),
    ])
