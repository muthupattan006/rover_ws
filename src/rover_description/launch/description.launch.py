"""Launch robot_state_publisher and wheel joint animation for rover_bot."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    camera_pitch_deg = LaunchConfiguration('camera_pitch_deg')
    enable_external_imu = LaunchConfiguration('enable_external_imu')
    use_cad_meshes = LaunchConfiguration('use_cad_meshes')
    animate_wheels = LaunchConfiguration('animate_wheels')
    use_jsp_gui = LaunchConfiguration('use_jsp_gui')
    odom_topic = LaunchConfiguration('odom_topic')

    xacro_file = PathJoinSubstitution([
        FindPackageShare('rover_description'),
        'urdf',
        'rover_bot.urdf.xacro',
    ])

    robot_description = ParameterValue(
        Command([
            'xacro ', xacro_file,
            ' camera_pitch_deg:=', camera_pitch_deg,
            ' enable_external_imu:=', enable_external_imu,
            ' use_cad_meshes:=', use_cad_meshes,
        ]),
        value_type=str,
    )

    rsp_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': use_sim_time,
            'publish_frequency': 30.0,
        }],
    )

    wheel_anim_node = Node(
        package='rover_description',
        executable='wheel_joint_state_pub.py',
        name='wheel_joint_state_pub',
        output='screen',
        condition=IfCondition(animate_wheels),
        parameters=[{
            'use_sim_time': use_sim_time,
            'odom_topic': odom_topic,
            'wheel_radius': 0.085,
            'track_width': 0.601,
            'publish_rate_hz': 20.0,
        }],
    )

    jsp_gui_node = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        name='joint_state_publisher_gui',
        condition=IfCondition(use_jsp_gui),
        parameters=[{'use_sim_time': use_sim_time}],
    )

    jsp_fallback_node = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        condition=UnlessCondition(animate_wheels),
        parameters=[{'use_sim_time': use_sim_time}],
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('camera_pitch_deg', default_value='18.0'),
        DeclareLaunchArgument('enable_external_imu', default_value='false'),
        DeclareLaunchArgument('use_cad_meshes', default_value='true'),
        DeclareLaunchArgument('animate_wheels', default_value='true'),
        DeclareLaunchArgument('use_jsp_gui', default_value='false'),
        DeclareLaunchArgument('odom_topic', default_value='/odom'),
        rsp_node,
        wheel_anim_node,
        jsp_gui_node,
        jsp_fallback_node,
    ])
