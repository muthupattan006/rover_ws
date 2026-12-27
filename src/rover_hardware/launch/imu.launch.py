"""MPU6050 IMU on the Pi's I2C bus, configured from rover_config imu.yaml.

  ros2 launch rover_hardware imu.launch.py
Keep the robot still for ~2 s after start (gyro bias calibration).
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from rover_common.config import load_section


def _setup(context):
    cfg = load_section('hardware/imu.yaml', 'imu')
    force = LaunchConfiguration('force').perform(context) == 'true'
    if not cfg.get('available') and not force:
        return [LogInfo(msg='[imu] imu.available is false in imu.yaml; not started '
                            '(use force:=true to test the sensor)')]
    if cfg.get('driver') not in (None, 'mpu6050'):
        return [LogInfo(msg='[imu] driver %r is not supported by this launch' % cfg.get('driver'))]
    i2c = cfg.get('i2c') or {}
    params = {'frame_id': cfg['frame_id'], 'rate_hz': float(cfg.get('rate_hz', 50.0))}
    for key in ('bus', 'address'):
        if i2c.get(key) is not None:
            params['i2c_' + key if key == 'bus' else key] = int(i2c[key])
    return [Node(package='rover_hardware', executable='mpu6050', name='mpu6050', output='screen',
                 parameters=[params], remappings=[('imu/data', cfg['topic'])])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('force', default_value='false'),
        OpaqueFunction(function=_setup),
    ])
