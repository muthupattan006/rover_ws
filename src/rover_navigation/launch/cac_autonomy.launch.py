"""
Master CAC 2027 autonomy bringup launch file.

Examples:
  # Offline simulation (no Orbbec camera or rover hardware required)
  ros2 launch rover_navigation cac_autonomy.launch.py sim:=true mode:=roam use_rviz:=true
  ros2 launch rover_navigation cac_autonomy.launch.py sim:=true mode:=cac_cycle use_rviz:=true

  # Live hardware with Orbbec Gemini E (onboard robot)
  ros2 launch rover_navigation cac_autonomy.launch.py mode:=roam use_rviz:=false
  ros2 launch rover_navigation cac_autonomy.launch.py mode:=cac_cycle use_low_cpu_controller:=true use_rviz:=false
"""

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    mode = LaunchConfiguration('mode')
    sim = LaunchConfiguration('sim')
    use_sim_time = LaunchConfiguration('use_sim_time')
    use_rviz = LaunchConfiguration('use_rviz')
    use_mission = LaunchConfiguration('use_mission')
    use_low_cpu_controller = LaunchConfiguration('use_low_cpu_controller')
    enable_external_imu = LaunchConfiguration('enable_external_imu')
    enable_hardware = LaunchConfiguration('enable_hardware')
    camera_pitch_deg = LaunchConfiguration('camera_pitch_deg')

    nav2_params = PathJoinSubstitution([
        FindPackageShare('rover_navigation'),
        'config',
        'nav2_params.yaml',
    ])
    nav2_params_rpp = PathJoinSubstitution([
        FindPackageShare('rover_navigation'),
        'config',
        'nav2_params_rpp.yaml',
    ])

    # Enforce CycloneDDS for <= 4,000 Kbps CAC 2027 Wi-Fi budget
    set_rmw = SetEnvironmentVariable('RMW_IMPLEMENTATION', 'rmw_cyclonedds_cpp')

    # 1. Rover Description + tilted Gemini E TF (real hardware publishes /joint_states)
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
            'enable_external_imu': enable_external_imu,
            'animate_wheels': sim,
        }.items(),
    )

    # 1b. Real hardware base controller (single Arduino Mega 2560: BTS7960 + 4 encoders + optional IMU)
    hardware_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('rover_hardware'),
                'launch',
                'hardware.launch.py',
            ])
        ),
        condition=IfCondition(PythonExpression([
            "'", enable_hardware, "' == 'true' and '", sim, "' == 'false'"
        ])),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'publish_odom_tf': 'false',  # EKF owns odom -> base_footprint; /odom stays published individually
        }.items(),
    )

    # 2. Perception (live Orbbec Gemini E in hardware mode, mock arena in sim mode)
    perception_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('rover_perception'),
                'launch',
                'orbbec_gemini_e.launch.py',
            ])
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'sim': sim,
            'enable_camera': PythonExpression(["'false' if '", sim, "' == 'true' else 'true'"]),
            'enable_apriltag': PythonExpression(["'false' if '", sim, "' == 'true' else 'true'"]),
            'enable_rviz_throttle': PythonExpression(["'false' if '", sim, "' == 'true' else 'true'"]),
            'camera_pitch_deg': camera_pitch_deg,
        }.items(),
    )

    # 3. SLAM (EKF + RTAB-Map in live mode; wall-filter always runs!)
    slam_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('rover_slam'),
                'launch',
                'slam.launch.py',
            ])
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'enable_ekf': PythonExpression(["'false' if '", sim, "' == 'true' else 'true'"]),
            'enable_rtabmap': PythonExpression(["'false' if '", sim, "' == 'true' else 'true'"]),
            'enable_external_imu': enable_external_imu,
            'enable_cloud_throttle': PythonExpression(["'false' if '", sim, "' == 'true' else 'true'"]),
        }.items(),
    )

    # 4. Virtual arena perimeter keepout mask + RViz zone overlays
    keepout_node = Node(
        package='rover_navigation',
        executable='arena_keepout_publisher',
        name='arena_keepout_publisher',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'arena_width_m': 9.0,
            'arena_height_m': 5.0,
            'arena_x_min_m': 0.0,
            'arena_y_min_m': -5.0,
            'resolution_m': 0.05,
            'wall_keepout_margin_m': 0.45,
        }],
    )

    # 5. Nav2 navigation stack (MPPI default, optional RPP low-CPU for Pi 5)
    nav2_mppi = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('nav2_bringup'),
                'launch',
                'navigation_launch.py',
            ])
        ),
        condition=UnlessCondition(use_low_cpu_controller),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'params_file': nav2_params,
            'autostart': 'true',
        }.items(),
    )

    nav2_rpp = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('nav2_bringup'),
                'launch',
                'navigation_launch.py',
            ])
        ),
        condition=IfCondition(use_low_cpu_controller),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'params_file': nav2_params_rpp,
            'autostart': 'true',
        }.items(),
    )

    # 6. Autonomous roaming / CAC 2027 mission state machine (delayed slightly for Nav2 startup)
    mission_node = TimerAction(
        period=4.0,
        actions=[
            Node(
                package='rover_navigation',
                executable='autonomous_roam_and_mission',
                name='cac_mission_monitor',
                output='screen',
                condition=IfCondition(use_mission),
                parameters=[{
                    'use_sim_time': use_sim_time,
                    'mode': mode,
                    'num_cycles': ParameterValue(LaunchConfiguration('num_cycles'), value_type=int),
                    'berm_ptb_x': ParameterValue(LaunchConfiguration('berm_x'), value_type=float),
                    'berm_ptb_y': ParameterValue(LaunchConfiguration('berm_y'), value_type=float),
                }],
            )
        ],
    )

    # 7. Real-time RViz2 visualization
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
        DeclareLaunchArgument('mode', default_value='roam', description='roam or cac_cycle'),
        DeclareLaunchArgument('num_cycles', default_value='1', description='1=450pts, 2=600pts Full Autonomy'),
        DeclareLaunchArgument('berm_x', default_value='1.00', description='PTB Berm X (m from top-left)'),
        DeclareLaunchArgument('berm_y', default_value='4.25', description='PTB Berm Y (m downward from top-left)'),
        DeclareLaunchArgument('sim', default_value='false', description='true for offline mock arena'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('use_mission', default_value='true'),
        DeclareLaunchArgument('use_low_cpu_controller', default_value='false'),
        DeclareLaunchArgument('enable_external_imu', default_value='false'),
        DeclareLaunchArgument('enable_hardware', default_value='true'),
        DeclareLaunchArgument('camera_pitch_deg', default_value='18.0'),
        set_rmw,
        description_launch,
        hardware_launch,
        perception_launch,
        slam_launch,
        keepout_node,
        nav2_mppi,
        nav2_rpp,
        mission_node,
        viz_launch,
    ])
