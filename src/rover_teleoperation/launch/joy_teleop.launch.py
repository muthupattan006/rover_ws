"""Launch EvoFox Elite X2 Pro Wireless Controller teleoperation (`joy_node` + `joy_teleop`).

Uses official ROS 2 Humble `joy` 3.3.0 parameters (`device_id` int, `device_name` string).
Check attached device index with:  ros2 run joy joy_enumerate_devices

Usage:
  ros2 launch rover_teleoperation joy_teleop.launch.py
  ros2 launch rover_teleoperation joy_teleop.launch.py device_id:=0
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    cfg = os.path.join(
        get_package_share_directory('rover_teleoperation'),
        'config',
        'joy_evofox_elite_x2_pro.yaml',
    )
    device_id = ParameterValue(LaunchConfiguration('device_id'), value_type=int)
    device_name = LaunchConfiguration('device_name')

    joy_node = Node(
        package='joy',
        executable='joy_node',
        name='joy_node',
        output='screen',
        parameters=[cfg, {'device_id': device_id, 'device_name': device_name}],
    )

    teleop_node = Node(
        package='rover_teleoperation',
        executable='joy_teleop',
        name='evofox_joy_teleop',
        output='screen',
        parameters=[cfg],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'device_id',
            default_value='0',
            description='Joystick index from `ros2 run joy joy_enumerate_devices` (ROS 2 Humble joy_node)',
        ),
        DeclareLaunchArgument(
            'device_name',
            default_value='',
            description='Optional exact joystick name (overrides device_id when non-empty)',
        ),
        joy_node,
        teleop_node,
    ])
