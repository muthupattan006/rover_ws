"""Keyboard teleop in a separate xterm window (needs a desktop, e.g. TigerVNC).

Over plain SSH run it directly instead:
  ros2 run rover_teleoperation keyboard_teleop --ros-args --params-file <teleop.yaml>
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory('rover_teleoperation'), 'config', 'teleop.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('terminal_prefix', default_value='xterm -e'),
        Node(package='rover_teleoperation', executable='keyboard_teleop', name='keyboard_teleop',
             parameters=[cfg], prefix=LaunchConfiguration('terminal_prefix'), output='screen'),
    ])
