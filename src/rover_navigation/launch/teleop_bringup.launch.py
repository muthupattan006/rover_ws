"""
Unified Teleop + Camera Feed + Arduino Mega 2560 Bringup (ROS 2 Humble).

Connects in ONE command:
  1. Real 3D CAD URDF (`rover_description` + `chassis_description` STLs, 18 deg tilted Gemini E)
  2. Single Arduino Mega 2560 motor bridge (`mega_rover_bridge` v0.3.0, CH340 /dev/ttyUSB0)
  3. EvoFox Elite X2 Pro Wireless Controller (`joy_node` + `joy_teleop`, LB deadman, RB turbo, B e-stop)
  4. Orbbec Gemini E live RGB + depth + point cloud + compressed RGB stream (/perception/rgb_throttled/compressed)
  5. Optional live boulder/crater detector, AprilTag tag36h11, static map->odom TF, and RViz2

Usage (headless on Raspberry Pi `kuka@kuka-desktop`):
  ros2 launch rover_navigation teleop_bringup.launch.py
  # Override Mega port or disable detector for lightest CPU load:
  ros2 launch rover_navigation teleop_bringup.launch.py serial_port:=/dev/ttyUSB0 enable_detector:=false
  # Enable motors (wheels lifted for first check!):
  ros2 service call /base_controller/enable std_srvs/srv/SetBool "{data: true}"
  # On ground-station laptop (view live camera feed + 3D rover):
  ros2 launch rover_viz viz.launch.py
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    serial_port = LaunchConfiguration('serial_port')
    enable_hardware = LaunchConfiguration('enable_hardware')
    enable_joy = LaunchConfiguration('enable_joy')
    joy_device_id = LaunchConfiguration('joy_device_id')
    enable_camera = LaunchConfiguration('enable_camera')
    enable_detector = LaunchConfiguration('enable_detector')
    enable_apriltag = LaunchConfiguration('enable_apriltag')
    enable_rviz_throttle = LaunchConfiguration('enable_rviz_throttle')
    publish_static_map_tf = LaunchConfiguration('publish_static_map_tf')
    use_rviz = LaunchConfiguration('use_rviz')
    camera_pitch_deg = LaunchConfiguration('camera_pitch_deg')

    set_rmw = SetEnvironmentVariable('RMW_IMPLEMENTATION', 'rmw_cyclonedds_cpp')

    # 1. Rover CAD URDF + 18 deg tilted Orbbec Gemini E TF
    description_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('rover_description'),
                'launch',
                'description.launch.py',
            ])
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'camera_pitch_deg': camera_pitch_deg,
            'use_cad_meshes': 'true',
            'animate_wheels': 'false',
        }.items(),
    )

    # 2. Single Arduino Mega 2560 bridge (motors + 4 active corner encoders + optional IMU)
    hardware_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('rover_hardware'),
                'launch',
                'hardware.launch.py',
            ])
        ),
        condition=IfCondition(enable_hardware),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'serial_port': serial_port,
            'publish_odom_tf': 'true',
        }.items(),
    )

    # 3. EvoFox Elite X2 Pro Wireless Controller (xpad XInput)
    joy_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('rover_teleoperation'),
                'launch',
                'joy_teleop.launch.py',
            ])
        ),
        condition=IfCondition(enable_joy),
        launch_arguments={'device_id': joy_device_id}.items(),
    )

    # 4. Orbbec Gemini E live RGB + depth + compressed preview (<= 4,000 Kbps budget)
    camera_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('rover_perception'),
                'launch',
                'orbbec_gemini_e.launch.py',
            ])
        ),
        condition=IfCondition(enable_camera),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'sim': 'false',
            'enable_camera': 'true',
            'enable_detector': enable_detector,
            'enable_apriltag': enable_apriltag,
            'enable_rviz_throttle': enable_rviz_throttle,
            'camera_pitch_deg': camera_pitch_deg,
        }.items(),
    )

    # Identity map -> odom TF for standalone teleop so RViz2 Fixed Frame `map` works immediately
    static_map_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='teleop_static_map_to_odom',
        condition=IfCondition(publish_static_map_tf),
        arguments=['--x', '0', '--y', '0', '--z', '0',
                   '--roll', '0', '--pitch', '0', '--yaw', '0',
                   '--frame-id', 'map', '--child-frame-id', 'odom'],
        parameters=[{'use_sim_time': use_sim_time}],
    )

    # 5. Optional RViz2
    viz_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('rover_viz'),
                'launch',
                'viz.launch.py',
            ])
        ),
        condition=IfCondition(use_rviz),
        launch_arguments={'use_sim_time': use_sim_time}.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('serial_port', default_value='', description='Optional override (e.g. /dev/ttyUSB0)'),
        DeclareLaunchArgument('enable_hardware', default_value='true'),
        DeclareLaunchArgument('enable_joy', default_value='true'),
        DeclareLaunchArgument('joy_device_id', default_value='0'),
        DeclareLaunchArgument('enable_camera', default_value='true'),
        DeclareLaunchArgument('enable_detector', default_value='true'),
        DeclareLaunchArgument('enable_apriltag', default_value='false'),
        DeclareLaunchArgument('enable_rviz_throttle', default_value='true'),
        DeclareLaunchArgument('publish_static_map_tf', default_value='true'),
        DeclareLaunchArgument('use_rviz', default_value='false'),
        DeclareLaunchArgument('camera_pitch_deg', default_value='18.0'),
        set_rmw,
        description_launch,
        hardware_launch,
        joy_launch,
        camera_launch,
        static_map_tf,
        viz_launch,
    ])
