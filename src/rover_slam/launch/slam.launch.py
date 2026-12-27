"""
CAC 2027 SLAM launch file: EKF (wheel + RGB-D VO, no magnetometer) + RTAB-Map + Wall Filter.

Note: Orbbec Gemini E has NO onboard IMU. By default `enable_external_imu:=false`
uses `ekf_filter_node` (wheel /odom + /rtabmap/rgbd_odom).
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    enable_rtabmap = LaunchConfiguration('enable_rtabmap')
    enable_ekf = LaunchConfiguration('enable_ekf')
    enable_external_imu = LaunchConfiguration('enable_external_imu')
    enable_cloud_throttle = LaunchConfiguration('enable_cloud_throttle')

    ekf_config = PathJoinSubstitution([
        FindPackageShare('rover_slam'),
        'config',
        'ekf.yaml',
    ])
    rtabmap_config = PathJoinSubstitution([
        FindPackageShare('rover_slam'),
        'config',
        'rtabmap_params.yaml',
    ])

    ekf_no_imu = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        condition=IfCondition(PythonExpression([
            "'", enable_ekf, "' == 'true' and '", enable_external_imu, "' == 'false'"
        ])),
        parameters=[
            ekf_config,
            {'use_sim_time': use_sim_time},
        ],
        remappings=[('odometry/filtered', '/odometry/filtered')],
    )

    # Removes gyro bias from /imu/data_raw (Mega MPU6050) -> /imu/data while keeping
    # linear acceleration intact and magnetometer/orientation disabled.
    gyro_bias_node = Node(
        package='rover_hardware',
        executable='gyro_bias_tracker',
        name='gyro_bias_tracker',
        output='screen',
        condition=IfCondition(PythonExpression([
            "'", enable_ekf, "' == 'true' and '", enable_external_imu, "' == 'true'"
        ])),
        parameters=[{
            'use_sim_time': use_sim_time,
            'vo_topic': '/rtabmap/rgbd_odom',
        }],
    )

    # Note: switch to ekf_filter_node_with_imu explicitly when attaching an external
    # gyro+accel IMU (magnetometer remains strictly disabled in ekf.yaml).
    ekf_with_imu = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node_with_imu',
        output='screen',
        condition=IfCondition(PythonExpression([
            "'", enable_ekf, "' == 'true' and '", enable_external_imu, "' == 'true'"
        ])),
        parameters=[
            ekf_config,
            {'use_sim_time': use_sim_time},
        ],
        remappings=[('odometry/filtered', '/odometry/filtered')],
    )

    rgbd_odom_node = Node(
        package='rtabmap_odom',
        executable='rgbd_odometry',
        name='rgbd_odometry',
        output='screen',
        condition=IfCondition(enable_rtabmap),
        parameters=[
            rtabmap_config,
            {'use_sim_time': use_sim_time},
        ],
        remappings=[
            ('rgb/image', '/camera/color/image_raw'),
            ('rgb/camera_info', '/camera/color/camera_info'),
            ('depth/image', '/camera/depth/image_raw'),
            ('odom', '/rtabmap/rgbd_odom'),
        ],
    )

    rtabmap_node = Node(
        package='rtabmap_slam',
        executable='rtabmap',
        name='rtabmap',
        output='screen',
        condition=IfCondition(enable_rtabmap),
        arguments=['--delete_db_on_start'],
        parameters=[
            rtabmap_config,
            {'use_sim_time': use_sim_time},
        ],
        remappings=[
            ('rgb/image', '/camera/color/image_raw'),
            ('rgb/camera_info', '/camera/color/camera_info'),
            ('depth/image', '/camera/depth/image_raw'),
            ('odom', '/odometry/filtered'),
            ('grid_map', '/map'),
        ],
    )

    # Throttle 3D map cloud to 0.5 Hz for RViz2 (<= 4,000 Kbps Wi-Fi cap)
    cloud_throttle_node = Node(
        package='topic_tools',
        executable='throttle',
        name='rtabmap_cloud_throttle',
        condition=IfCondition(enable_cloud_throttle),
        arguments=[
            'messages', '/rtabmap/cloud_map', '0.5', '/rtabmap/cloud_map_throttled',
        ],
        parameters=[{'use_sim_time': use_sim_time}],
    )

    # Strips perimeter walls from /map -> /map_filtered (CAC 2027 compliance)
    map_filter_node = Node(
        package='rover_slam',
        executable='arena_map_filter',
        name='arena_map_filter',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'input_map_topic': '/map',
            'output_map_topic': '/map_filtered',
            'arena_width_m': 9.0,
            'arena_height_m': 5.0,
            'arena_x_min_m': 0.0,
            'arena_y_min_m': -5.0,
            'wall_strip_margin_m': 0.30,
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('enable_rtabmap', default_value='true'),
        DeclareLaunchArgument('enable_ekf', default_value='true'),
        DeclareLaunchArgument('enable_external_imu', default_value='false'),
        DeclareLaunchArgument('enable_cloud_throttle', default_value='true'),
        gyro_bias_node,
        ekf_no_imu,
        ekf_with_imu,
        rgbd_odom_node,
        rtabmap_node,
        cloud_throttle_node,
        map_filter_node,
    ])
