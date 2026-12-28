"""Launch EvoFox Elite X2 Pro Wireless Controller teleoperation (`joy_node` + `joy_teleop`).

Usage:
  ros2 launch rover_teleoperation joy_teleop.launch.py
  ros2 launch rover_teleoperation joy_teleop.launch.py device:=/dev/input/js0
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    cfg = os.path.join(
        get_package_share_directory('rover_teleoperation'),
        'config',
        'joy_evofox_elite_x2_pro.yaml',
    )
    device = LaunchConfiguration('device')

    joy_node = Node(
        package='joy',
        executable='joy_node',
        name='joy_node',
        output='screen',
        parameters=[cfg, {'dev': device}],
    )

    teleop_node = Node(
        package='rover_teleoperation',
        executable='joy_teleop',
        name='evofox_joy_teleop',
        output='screen',
        parameters=[cfg],
    )

    return LaunchDescription([
        DeclareLaunchArgument('device', default_value='/dev/input/js0',
                              description='Linux joystick device path for EvoFox Elite X2 Pro'),
        joy_node,
        teleop_node,
    ])
