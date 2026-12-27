"""gyro_bias_tracker: removes the gyro offset (bias), re-measured whenever the rover stands still.

A MEMS gyro (MPU6050) reads a small non-zero rate at rest, and the offset changes with
temperature. The EKF integrates it into heading drift (0.1 deg/s = 6 deg per minute). Standing
still is the only moment the true rate is known (zero), so:

  still = no motion command for `settle_s` AND wheel odometry ~ 0
  while still: average the gyro; after `min_still_s` the average becomes the new bias
  (blended with the old one, weight `update_weight`).

  in : imu/data_raw (sensor_msgs/Imu), odom (wheel odometry, twist), cmd_vel (geometry_msgs/Twist)
  out: imu/data (same message, angular_velocity - bias). Nothing is published until the first
       still period has given a bias (the rover is still at start anyway).
"""
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu

from rover_common.qos import SENSOR_PUB_QOS, SENSOR_SUB_QOS


class StillBias:
    """Pure logic: feed samples, ask for the bias.

    Times are message stamps [s]. `reference()` takes the yaw rotation another sensor (visual
    odometry) measured over an interval: wheels can stand still while the rover slowly creeps round
    on soft ground, and that rotation must not be learned as bias.
    """

    def __init__(self, min_still_s=2.0, update_weight=0.5, max_std=0.004, max_step=3.5e-4,
                 update_still_s=5.0, use_reference=False, calib_s=30.0):
        # max_std [rad/s]: a window whose gyro spread is larger than sensor noise contains real
        # motion (suspension settling, a push) and is thrown away.
        # max_step [rad/s]: largest change per update (0.02 deg/s); temperature drift is slow.
        # update_still_s: later updates need a longer stop than the first one (settling, short halts).
        self.min_still_s, self.w, self.max_std = min_still_s, update_weight, max_std
        self.max_step, self.update_still_s, self.use_ref = max_step, update_still_s, use_reference
        # calib_s: the first this many seconds of standstill are simply averaged (a 2 s window alone is
        # noisy, and limited steps from a poor first value took minutes to converge).
        self.calib_s, self.calib_t = calib_s, 0.0
        self.rejected = 0
        self.ref_ok = False                          # a reference-corrected bias has been measured
        self.bias = None
        self.updates = 0
        self._last_t = None
        self._reset(None)

    def _reset(self, t0):
        self._acc, self._sq, self._n, self._t0 = [0.0, 0.0, 0.0], [0.0, 0.0, 0.0], 0, t0
        self._ref_angle = self._ref_time = 0.0

    def reference(self, rate_z, t_from, t_to):
        """Yaw rate seen by another sensor over [t_from, t_to]; ignored unless inside the window
        (it arrives late: an interval from before the stop still contains the last turn)."""
        if self._t0 is not None and t_from >= self._t0 and 0.0 < t_to - t_from < 1.5:
            self._ref_angle += rate_z * (t_to - t_from)
            self._ref_time += t_to - t_from

    def sample(self, gyro, t, still):
        if self._last_t is not None and not -1e-6 <= t - self._last_t < 1.0:
            self._reset(None)                        # clock jump or data gap: start over
        self._last_t = t
        if not still:
            self._commit(t)
            self._reset(None)
            return
        if self._t0 is None:
            self._t0 = t
        self._acc = [a + g for a, g in zip(self._acc, gyro)]
        self._sq = [a + g * g for a, g in zip(self._sq, gyro)]
        self._n += 1
        if t - self._t0 >= self.min_still_s and (self.bias is None or t - self._t0 >= 10.0):
            self._commit(t)                          # first bias as soon as possible, then every 10 s still
            self._reset(t)

    def _commit(self, t):
        need = self.min_still_s if self.bias is None else self.update_still_s
        if self._n == 0 or self._t0 is None or t - self._t0 < need:
            return
        m = [a / self._n for a in self._acc]
        std = [max(q / self._n - x * x, 0.0) ** 0.5 for q, x in zip(self._sq, m)]
        if max(std) > self.max_std:
            self.rejected += 1
            return
        if self.use_ref:
            if self._ref_time >= 0.5 * (t - self._t0):
                m[2] -= self._ref_angle / self._ref_time
                if not self.ref_ok:                  # the first bias was taken before VO ran: replace it
                    self.ref_ok, self.bias, self.calib_t = True, None, 0.0
            elif self.bias is not None and self.ref_ok:
                return                               # cannot tell creep from bias: keep the old one
        span = t - self._t0
        if self.bias is None:
            self.bias, self.calib_t = m, span
        elif self.calib_t < self.calib_s:
            k = span / (self.calib_t + span)
            self.bias = [b + k * (x - b) for b, x in zip(self.bias, m)]
            self.calib_t += span
        else:
            self.bias = [b + min(max(self.w * (x - b), -self.max_step), self.max_step)
                         for b, x in zip(self.bias, m)]
        self.updates += 1


class GyroBiasTracker(Node):

    def __init__(self):
        super().__init__('gyro_bias_tracker')
        g = lambda n, v: self.declare_parameter(n, v).value  # noqa: E731
        self.settle = g('settle_s', 0.5)
        self.v_still, self.w_still = g('still_speed_mps', 0.01), g('still_yaw_rate', 0.02)
        vo_topic = g('vo_topic', '')         # visual odometry; empty = not used
        self.est = StillBias(g('min_still_s', 2.0), g('update_weight', 0.5), g('max_still_std', 0.004),
                             g('max_bias_step', 3.5e-4), g('update_still_s', 5.0), bool(vo_topic), g('calibration_s', 30.0))
        self.last_cmd_t = None              # last non-zero command (monotonic)
        self.wheels_still = False
        self.pub = self.create_publisher(Imu, 'imu/data', SENSOR_PUB_QOS)
        self.create_subscription(Imu, 'imu/data_raw', self._on_imu, SENSOR_SUB_QOS)
        self.create_subscription(Odometry, 'odom', self._on_odom, 10)
        self.create_subscription(Twist, 'cmd_vel', self._on_cmd, 10)
        self.vo_t = None
        if vo_topic:
            self.create_subscription(Odometry, vo_topic, self._on_vo, 10)
        self.t_start = time.monotonic()
        self.logged = 0

    def _on_cmd(self, m):
        if abs(m.linear.x) > 1e-3 or abs(m.angular.z) > 1e-3:
            self.last_cmd_t = time.monotonic()

    def _on_odom(self, m):
        t = m.twist.twist
        self.wheels_still = abs(t.linear.x) < self.v_still and abs(t.angular.z) < self.w_still

    def _on_vo(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if self.vo_t is not None and m.twist.covariance[0] < 9999.0:   # rtabmap: 9999 = tracking lost
            self.est.reference(m.twist.twist.angular.z, self.vo_t, t)
        self.vo_t = t

    def _on_imu(self, m):
        now = time.monotonic()
        quiet = self.last_cmd_t is None or now - self.last_cmd_t > self.settle
        av = m.angular_velocity
        self.est.sample((av.x, av.y, av.z), m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
                        quiet and self.wheels_still)
        b = self.est.bias
        if b is None:
            self.get_logger().info('measuring gyro bias: keep the rover still', throttle_duration_sec=5.0)
            return
        if self.est.updates != self.logged:
            self.logged = self.est.updates
            self.get_logger().info('gyro bias update #%d: z = %.5f rad/s (%.3f deg/s)'
                                   % (self.logged, b[2], b[2] * 57.29578), throttle_duration_sec=10.0)
        m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = av.x - b[0], av.y - b[1], av.z - b[2]
        self.pub.publish(m)


def main(args=None):
    rclpy.init(args=args)
    node = GyroBiasTracker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
