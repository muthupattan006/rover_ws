"""Base controller: /cmd_vel -> wheel commands, with layered safety.

Safety layers (any one forces zero wheel speed):
  1. Motors disabled until `~/enable` (std_srvs/SetBool) is called with true.
  2. Command watchdog: /cmd_vel older than cmd_timeout_s.
  3. Software e-stop: /estop (std_msgs/Bool, latched). Needs `~/reset_estop`.
  4. Speed and acceleration limits.

Odometry (/odom + odom->base_footprint TF + wheel /joint_states) is published
ONLY when the driver reports real encoder feedback. It is never derived from
commanded velocities.
"""
import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Bool, Float64
from std_srvs.srv import SetBool, Trigger
from tf2_ros import TransformBroadcaster

from rover_common.qos import LATCHED_QOS
from rover_common.transforms import yaw_to_quaternion
from rover_hardware.kinematics import OdometryIntegrator, SkidSteerKinematics
from rover_hardware.motor_driver import MotorDriverError, create_driver
from rover_hardware.safety import (CommandWatchdog, EStopLatch, SlewRateLimiter,
                                   clamp)

LEFT_JOINTS = ['front_left_wheel_joint', 'middle_left_wheel_joint', 'rear_left_wheel_joint']
RIGHT_JOINTS = ['front_right_wheel_joint', 'middle_right_wheel_joint', 'rear_right_wheel_joint']


class BaseController(Node):

    def __init__(self):
        # Parameters come flattened from rover_config (hardware.launch.py). Unknown
        # hardware values are simply absent, so declare from overrides and use defaults.
        super().__init__('base_controller',
                         automatically_declare_parameters_from_overrides=True)

        def p(name, default):
            if self.has_parameter(name):
                return self.get_parameter(name).value
            return self.declare_parameter(name, default).value

        self.driver_name = p('motor_controller.driver', 'mock')
        self.track = p('effective_track_width', 0.0)
        self.radius = p('wheel_radius', 0.0)
        max_wheel = p('motor_controller.max_wheel_speed_rad_s', 0.0)
        self.cmd_timeout = p('base_controller.cmd_timeout_s', 0.5)
        rate = p('base_controller.control_rate_hz', 20.0)
        self.max_lin = p('base_controller.max_linear_speed', 0.3)
        self.max_ang = p('base_controller.max_angular_speed', 0.8)
        self.enabled = p('base_controller.enable_on_start', False)
        self.invert_left = p('motor_controller.invert_left', False)
        self.invert_right = p('motor_controller.invert_right', False)
        self.publish_tf = p('odometry.publish_tf', True)
        self.odom_frame = p('odometry.odom_frame', 'odom')
        self.base_frame = p('odometry.base_frame', 'base_footprint')
        self.pose_cov = p('odometry.pose_covariance_diagonal', [0.0] * 6)
        self.twist_cov = p('odometry.twist_covariance_diagonal', [0.0] * 6)
        driver_params = {name: param.value for name, param in
                         self.get_parameters_by_prefix('motor_controller').items()}
        driver_params['encoders_available'] = p('odometry.encoders_available', False)
        max_lin_acc = p('base_controller.max_linear_accel', 0.5)
        max_ang_acc = p('base_controller.max_angular_accel', 1.5)

        if self.track <= 0.0 or self.radius <= 0.0:
            raise ValueError('effective_track_width and wheel_radius parameters must be set '
                             '(launch via rover_hardware/launch/hardware.launch.py)')

        self.kin = SkidSteerKinematics(self.track, self.radius, max_wheel if max_wheel > 0 else None)
        self.odom = OdometryIntegrator()
        self.watchdog = CommandWatchdog(self.cmd_timeout)
        self.estop = EStopLatch()
        self.lin_limiter = SlewRateLimiter(max_lin_acc)
        self.ang_limiter = SlewRateLimiter(max_ang_acc)
        self.target = (0.0, 0.0)
        self.wheel_pos = [0.0, 0.0]
        self.stop_reason = 'startup'

        self.driver = create_driver(self.driver_name, driver_params, logger=self.get_logger())
        self.driver.connect()
        self.driver.stop()

        # Mud mechanism (mega_rover_bridge): /mechanism/drum and /mechanism/actuator, std_msgs/Float64
        # duty -1..1 (open loop). Only while motors are enabled; zero if no message for mech_timeout.
        self.mech_max = p('mechanism.max_duty', 0.6)
        self.mech_timeout = p('mechanism.cmd_timeout_s', 0.5)
        self.mech = {'drum': (0.0, -1e9), 'actuator': (0.0, -1e9)}
        self.has_mech = hasattr(self.driver, 'set_mechanism') and p('mechanism.enabled', False)
        if self.has_mech:
            for k in self.mech:
                self.create_subscription(Float64, 'mechanism/' + k,
                                         lambda m, k=k: self._on_mech(k, m), 10)
        # IMU read by the Mega (raw MPU6050-family values on the serial link) -> imu/data_raw
        self.imu_pub = None
        if p('imu.on_serial', False) and hasattr(self.driver, 'on_imu'):
            self.imu_frame = p('imu.frame_id', 'imu_link')
            self.accel_lsb = p('imu.accel_lsb_per_g', 8192.0)
            self.gyro_lsb = p('imu.gyro_lsb_per_dps', 65.5)
            self.imu_pub = self.create_publisher(Imu, 'imu/data_raw', 20)
            self._imu_seen = None
            self.create_timer(0.01, self._publish_imu)
        self.create_subscription(Twist, 'cmd_vel', self._on_cmd, 10)
        self.create_subscription(Bool, 'estop', self._on_estop, LATCHED_QOS)
        self.create_service(SetBool, '~/enable', self._on_enable)
        self.create_service(Trigger, '~/reset_estop', self._on_reset)
        self.diag_pub = self.create_publisher(DiagnosticArray, '/diagnostics', 10)

        if self.driver.has_feedback:
            self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
            self.joint_pub = self.create_publisher(JointState, 'joint_states', 10)
            self.tf_pub = TransformBroadcaster(self) if self.publish_tf else None
        else:
            self.get_logger().warn('Driver has no encoder feedback: /odom will NOT be published.')

        self.dt = 1.0 / rate
        self.last_time = self.get_clock().now()
        self.create_timer(self.dt, self._control_step)
        self.create_timer(1.0, self._publish_diagnostics)
        self.get_logger().info(
            'base_controller ready (driver=%s, enabled=%s, timeout=%.2fs)'
            % (self.driver_name, self.enabled, self.cmd_timeout))

    # ------------------------------------------------------------- callbacks
    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_cmd(self, msg):
        self.target = (clamp(msg.linear.x, self.max_lin), clamp(msg.angular.z, self.max_ang))
        self.watchdog.feed(self._now())

    def _on_mech(self, kind, msg):
        self.mech[kind] = (clamp(msg.data, self.mech_max), self._now())

    def _mech_command(self, now):
        return [v if now - t <= self.mech_timeout else 0.0 for v, t in
                (self.mech['drum'], self.mech['actuator'])]

    def _publish_imu(self):
        raw = self.driver.imu_raw
        if raw is None or raw is self._imu_seen:
            return
        self._imu_seen = raw
        import math
        ax, ay, az, gx, gy, gz = raw[2]
        g, d2r = 9.80665 / self.accel_lsb, math.pi / 180.0 / self.gyro_lsb
        m = Imu()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = self.imu_frame
        m.orientation_covariance[0] = -1.0              # no orientation estimate / NO magnetometer
        m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = gx * d2r, gy * d2r, gz * d2r
        m.angular_velocity_covariance[0] = 4.0e-4       # ~0.02 rad/s std (MPU6050 placeholder)
        m.angular_velocity_covariance[4] = 4.0e-4
        m.angular_velocity_covariance[8] = 4.0e-4
        m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = ax * g, ay * g, az * g
        m.linear_acceleration_covariance[0] = 4.0e-2    # ~0.2 m/s^2 std (MPU6050 placeholder)
        m.linear_acceleration_covariance[4] = 4.0e-2
        m.linear_acceleration_covariance[8] = 4.0e-2
        self.imu_pub.publish(m)

    def _on_estop(self, msg):
        was = self.estop.active
        self.estop.set_input(msg.data)
        if self.estop.active and not was:
            self.get_logger().error('SOFTWARE E-STOP ACTIVATED')
            self._hard_stop()

    def _on_enable(self, req, res):
        if req.data and self.estop.active:
            res.success, res.message = False, 'e-stop active; reset it first'
            return res
        self.enabled = bool(req.data)
        if not self.enabled:
            self._hard_stop()
        res.success, res.message = True, 'motors %s' % ('ENABLED' if self.enabled else 'disabled')
        self.get_logger().warn(res.message)
        return res

    def _on_reset(self, req, res):
        res.success = self.estop.reset()
        res.message = 'e-stop reset (motors remain disabled until ~/enable)' if res.success \
            else 'e-stop input still asserted'
        if res.success:
            self.enabled = False
        self.get_logger().warn(res.message)
        return res

    # ------------------------------------------------------------- control
    def _hard_stop(self):
        self.lin_limiter.reset()
        self.ang_limiter.reset()
        try:
            self.driver.stop()
        except Exception as exc:  # noqa: BLE001 - never let stop crash the node
            self.get_logger().error('driver.stop() failed: %s' % exc, throttle_duration_sec=2.0)

    def _control_step(self):
        now_msg = self.get_clock().now()
        now = now_msg.nanoseconds * 1e-9
        dt = (now_msg - self.last_time).nanoseconds * 1e-9
        self.last_time = now_msg

        reason = None
        if self.estop.active:
            reason = 'estop'
        elif not self.enabled:
            reason = 'disabled'
        elif self.watchdog.is_stale(now):
            reason = 'cmd_timeout'

        if reason:
            if reason != self.stop_reason:
                self.get_logger().info('motors stopped: %s' % reason)
            self.stop_reason = reason
            self._hard_stop()
        else:
            self.stop_reason = None
            lin = self.lin_limiter.step(self.target[0], dt)
            ang = self.ang_limiter.step(self.target[1], dt)
            left, right = self.kin.twist_to_wheels(lin, ang)
            try:
                self.driver.set_wheel_velocities(-left if self.invert_left else left,
                                                 -right if self.invert_right else right)
                if self.has_mech:
                    self.driver.set_mechanism(*self._mech_command(now))
            except Exception as exc:  # noqa: BLE001
                self.get_logger().error('driver write failed, stopping: %s' % exc)
                self.enabled = False
                self._hard_stop()

        if self.driver.has_feedback:
            self._update_odometry(now_msg, dt)

    def _update_odometry(self, stamp, dt):
        meas = self.driver.read_wheel_velocities()
        if meas is None:
            return
        left, right = meas
        if self.invert_left:
            left = -left
        if self.invert_right:
            right = -right
        lin, ang = self.kin.wheels_to_twist(left, right)
        self.odom.update(lin, ang, dt)
        self.wheel_pos[0] += left * dt
        self.wheel_pos[1] += right * dt
        q = yaw_to_quaternion(self.odom.yaw)

        odom = Odometry()
        odom.header.stamp = stamp.to_msg()
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = self.odom.x
        odom.pose.pose.position.y = self.odom.y
        odom.pose.pose.orientation.z, odom.pose.pose.orientation.w = q[2], q[3]
        odom.twist.twist.linear.x = lin
        odom.twist.twist.angular.z = ang
        for i in range(6):
            odom.pose.covariance[i * 7] = self.pose_cov[i]
            odom.twist.covariance[i * 7] = self.twist_cov[i]
        self.odom_pub.publish(odom)

        if self.tf_pub:
            t = TransformStamped()
            t.header = odom.header
            t.child_frame_id = self.base_frame
            t.transform.translation.x = self.odom.x
            t.transform.translation.y = self.odom.y
            t.transform.rotation = odom.pose.pose.orientation
            self.tf_pub.sendTransform(t)

        js = JointState()
        js.header.stamp = odom.header.stamp
        js.name = LEFT_JOINTS + RIGHT_JOINTS
        js.position = [self.wheel_pos[0]] * 3 + [self.wheel_pos[1]] * 3
        js.velocity = [left] * 3 + [right] * 3
        self.joint_pub.publish(js)

    def _publish_diagnostics(self):
        st = DiagnosticStatus()
        st.name = 'rover_hardware: base_controller'
        st.hardware_id = self.driver_name
        if self.estop.active:
            st.level, st.message = DiagnosticStatus.ERROR, 'software e-stop active'
        elif self.driver_name == 'mock':
            st.level, st.message = DiagnosticStatus.WARN, 'mock driver (no hardware)'
        else:
            st.level, st.message = DiagnosticStatus.OK, 'running'
        st.values = [KeyValue(key='enabled', value=str(self.enabled)),
                     KeyValue(key='stop_reason', value=str(self.stop_reason)),
                     KeyValue(key='encoder_feedback', value=str(self.driver.has_feedback))]
        arr = DiagnosticArray()
        arr.header.stamp = self.get_clock().now().to_msg()
        arr.status = [st]
        self.diag_pub.publish(arr)

    def destroy_node(self):
        try:
            self.driver.close()
        finally:
            super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = BaseController()
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except (MotorDriverError, ValueError) as exc:
        print('[base_controller] fatal: %s' % exc)
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
