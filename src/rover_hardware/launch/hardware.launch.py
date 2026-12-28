"""Start the base controller with parameters from rover_config.

The motors stay disabled until:  ros2 service call /base_controller/enable std_srvs/srv/SetBool "{data: true}"
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from rover_common.config import flatten, load_section


def _setup(context):
    dims = load_section('hardware/robot_dimensions.yaml', 'robot_dimensions')
    mc = load_section('hardware/motor_controller.yaml', 'motor_controller')
    bc = load_section('hardware/motor_controller.yaml', 'base_controller')
    odom = load_section('hardware/odometry.yaml', 'odometry')
    mech = load_section('hardware/motor_controller.yaml', 'mechanism')
    imu = load_section('hardware/imu.yaml', 'imu')
    imu = {k: imu[k] for k in ('on_serial', 'frame_id', 'accel_lsb_per_g', 'gyro_lsb_per_dps') if k in imu}
    params = flatten({'motor_controller': mc, 'base_controller': bc, 'odometry': odom,
                      'mechanism': mech, 'imu': imu})
    params['effective_track_width'] = float(dims['effective_track_width'])
    params['wheel_radius'] = float(dims['wheels']['radius'])
    params['use_sim_time'] = LaunchConfiguration('use_sim_time').perform(context) == 'true'
    publish_odom_tf = LaunchConfiguration('publish_odom_tf').perform(context).strip().lower()
    if publish_odom_tf in ('true', 'false'):
        params['odometry.publish_tf'] = (publish_odom_tf == 'true')
    serial_port = LaunchConfiguration('serial_port').perform(context).strip()
    if serial_port:
        params['motor_controller.serial_port'] = serial_port
    return [Node(package='rover_hardware', executable='base_controller',
                 name='base_controller', output='screen', parameters=[params])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument(
            'serial_port',
            default_value='',
            description='Optional override for motor_controller.serial_port (e.g. /dev/ttyUSB0)',
        ),
        DeclareLaunchArgument(
            'publish_odom_tf',
            default_value='true',
            description='true for standalone hardware; false when robot_localization EKF broadcasts odom->base_footprint',
        ),
        OpaqueFunction(function=_setup),
    ])
