"""
Orbbec Gemini E perception launch file for CAC 2027.

CRITICAL: Orbbec Gemini E (PID 0x065c, USB 2.0, OpenNI2 protocol) requires
the `main` branch of OrbbecSDK_ROS2 (NOT `v2-main`), which provides
`gemini_e.launch.py`.

Verified Gemini E hardware defaults configured here:
  - Depth: 640x400 @ 15 fps (0.20-2.50 m range, 79° H x 62° V FOV)
  - RGB:   640x480 @ 15 fps (MJPG, 86° H x 55° V FOV)
  - D2C alignment enabled (`depth_registration:=true`)
  - Point cloud enabled (`enable_point_cloud:=true`)
  - Colored point cloud disabled (`enable_colored_point_cloud:=false`)
  - NO onboard IMU on Gemini E (no accel/gyro/mag arguments passed)
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    enable_camera = LaunchConfiguration('enable_camera')
    enable_detector = LaunchConfiguration('enable_detector')
    enable_apriltag = LaunchConfiguration('enable_apriltag')
    enable_rviz_throttle = LaunchConfiguration('enable_rviz_throttle')
    sim = LaunchConfiguration('sim')
    camera_pitch_deg = LaunchConfiguration('camera_pitch_deg')

    perception_params = PathJoinSubstitution([
        FindPackageShare('rover_perception'),
        'config',
        'perception_params.yaml',
    ])
    apriltag_params = PathJoinSubstitution([
        FindPackageShare('rover_perception'),
        'config',
        'apriltag.yaml',
    ])

    # Live Orbbec Gemini E driver (OrbbecSDK_ROS2 `main` branch)
    gemini_e_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('orbbec_camera'),
                'launch',
                'gemini_e.launch.py',
            ])
        ),
        condition=IfCondition(enable_camera),
        launch_arguments={
            'camera_name': 'camera',
            'enable_color': 'true',
            'color_width': '640',
            'color_height': '480',
            'color_fps': '15',
            'enable_depth': 'true',
            'depth_width': '640',
            'depth_height': '480',
            'depth_fps': '15',
            'enable_ir': 'false',
            'depth_registration': 'true',
            'enable_point_cloud': 'true',
            'enable_colored_point_cloud': 'false',
            'publish_tf': 'false',  # TF tree owned by rover_description URDF
            'enable_frame_sync': 'true',
            'log_level': 'warn',
        }.items(),
    )

    # Bandwidth-friendly RGB preview for RViz2 (<= 4,000 Kbps Wi-Fi budget)
    rgb_throttle_node = Node(
        package='topic_tools',
        executable='throttle',
        name='rgb_throttle',
        condition=IfCondition(enable_rviz_throttle),
        arguments=['messages', '/camera/color/image_raw', '2.0', '/perception/rgb_throttled'],
        parameters=[{'use_sim_time': use_sim_time}],
    )
    rgb_compress_node = Node(
        package='image_transport',
        executable='republish',
        name='rgb_compressed_republish',
        condition=IfCondition(enable_rviz_throttle),
        arguments=['raw', 'compressed'],
        remappings=[
            ('in', '/perception/rgb_throttled'),
            ('out/compressed', '/perception/rgb_throttled/compressed'),
        ],
        parameters=[{
            'use_sim_time': use_sim_time,
            'jpeg_quality': 55,
        }],
    )

    # Positive (boulder) + negative (crater) detector with strict arena wall filter
    terrain_detector_node = Node(
        package='rover_perception',
        executable='terrain_obstacle_detector',
        name='terrain_obstacle_detector',
        output='screen',
        condition=IfCondition(enable_detector),
        parameters=[
            perception_params,
            {'use_sim_time': use_sim_time},
        ],
    )

    # Starting-zone AprilTag detector (IDs 0 & 1, <=25 cm, <=60 cm height)
    apriltag_node = Node(
        package='apriltag_ros',
        executable='apriltag_node',
        name='apriltag',
        output='screen',
        condition=IfCondition(enable_apriltag),
        remappings=[
            ('image_rect', '/camera/color/image_raw'),
            ('camera_info', '/camera/color/camera_info'),
            ('detections', '/apriltag/detections'),
        ],
        parameters=[
            apriltag_params,
            {'use_sim_time': use_sim_time},
        ],
    )

    apriltag_localizer_node = Node(
        package='rover_perception',
        executable='apriltag_localizer',
        name='apriltag_localizer',
        output='screen',
        condition=IfCondition(enable_apriltag),
        parameters=[
            apriltag_params,
            {'use_sim_time': use_sim_time},
        ],
    )

    # Offline mock arena + Orbbec Gemini E simulator
    mock_sim_node = Node(
        package='rover_perception',
        executable='mock_sensor_sim',
        name='mock_sensor_sim',
        output='screen',
        condition=IfCondition(sim),
        parameters=[{
            'use_sim_time': use_sim_time,
            'camera_pitch_deg': camera_pitch_deg,
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('enable_camera', default_value='true'),
        DeclareLaunchArgument('enable_detector', default_value='true'),
        DeclareLaunchArgument('enable_apriltag', default_value='true'),
        DeclareLaunchArgument('enable_rviz_throttle', default_value='true'),
        DeclareLaunchArgument('sim', default_value='false'),
        DeclareLaunchArgument('camera_pitch_deg', default_value='18.0'),
        gemini_e_launch,
        rgb_throttle_node,
        rgb_compress_node,
        terrain_detector_node,
        apriltag_node,
        apriltag_localizer_node,
        mock_sim_node,
    ])
