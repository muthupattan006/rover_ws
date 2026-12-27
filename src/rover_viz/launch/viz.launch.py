"""Launch RViz2 pre-configured for real-time CAC 2027 navigation monitoring."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')

    rviz_config = PathJoinSubstitution([
        FindPackageShare('rover_viz'),
        'rviz',
        'cac_nav.rviz',
    ])

    set_rmw = SetEnvironmentVariable('RMW_IMPLEMENTATION', 'rmw_cyclonedds_cpp')

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2_cac2027',
        output='screen',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': use_sim_time}],
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        set_rmw,
        rviz_node,
    ])
