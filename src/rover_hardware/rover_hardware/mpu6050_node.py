"""MPU6050 IMU node (I2C on the Raspberry Pi: SDA GPIO2 / pin 3, SCL GPIO3 / pin 5).

Publishes sensor_msgs/Imu on /imu/data (frame imu_link): angular velocity +
linear acceleration, NO orientation (the MPU6050 has no magnetometer, and
absolute yaw is not allowed anyway). The gyro bias is averaged at start-up:
**keep the robot still for ~2 s after launch.**
"""
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu

from rover_common.qos import SENSOR_PUB_QOS
from rover_hardware.mpu6050 import Mpu6050


class Mpu6050Node(Node):

    def __init__(self):
        super().__init__('mpu6050')
        p = lambda n, v: self.declare_parameter(n, v).value  # noqa: E731
        self.frame = p('frame_id', 'imu_link')
        rate = p('rate_hz', 50.0)
        calib_s = p('gyro_calibration_s', 2.0)
        self.gyro_var = p('gyro_variance', 2.0e-4)       # placeholder, characterise
        self.accel_var = p('accel_variance', 4.0e-3)     # placeholder, characterise
        try:
            self.imu = Mpu6050(p('i2c_bus', 1), p('address', 0x68), p('accel_range_g', 4),
                               p('gyro_range_dps', 500), p('dlpf_hz', 44))
            who = self.imu.init()
        except OSError as exc:
            raise RuntimeError('MPU6050 not reachable on I2C (wiring? `i2cdetect -y 1`): %s' % exc)
        if who != 0x68:
            self.get_logger().warn('WHO_AM_I=0x%02X (expected 0x68): clone chip, continuing' % who)
        self.bias = self._calibrate(calib_s)
        self.pub = self.create_publisher(Imu, 'imu/data', SENSOR_PUB_QOS)
        self.errors = 0
        self.create_timer(1.0 / rate, self._tick)

    def _calibrate(self, seconds):
        self.get_logger().info('Calibrating gyro bias for %.1f s, keep the robot still...' % seconds)
        sums, n = [0.0, 0.0, 0.0], 0
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            _, gyro, _ = self.imu.read()
            sums = [s + g for s, g in zip(sums, gyro)]
            n += 1
            time.sleep(0.005)
        bias = [s / max(n, 1) for s in sums]
        self.get_logger().info('gyro bias [rad/s]: %.4f %.4f %.4f (%d samples)' % (*bias, n))
        return bias

    def _tick(self):
        try:
            accel, gyro, _ = self.imu.read()
        except OSError as exc:
            self.errors += 1
            self.get_logger().error('I2C read failed (%d): %s' % (self.errors, exc),
                                    throttle_duration_sec=2.0)
            return
        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame
        msg.orientation_covariance[0] = -1.0                       # orientation not provided
        msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = \
            [g - b for g, b in zip(gyro, self.bias)]
        msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = accel
        for i in (0, 4, 8):
            msg.angular_velocity_covariance[i] = self.gyro_var
            msg.linear_acceleration_covariance[i] = self.accel_var
        self.pub.publish(msg)

    def destroy_node(self):
        try:
            self.imu.close()
        finally:
            super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = Mpu6050Node()
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except RuntimeError as exc:
        print('[mpu6050] fatal: %s' % exc)
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
