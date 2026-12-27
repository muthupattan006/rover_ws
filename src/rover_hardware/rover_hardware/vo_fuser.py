"""vo_fuser: dead reckoning from visual odometry, with wheels + gyro filling the gaps.

Visual odometry (VO) measures the DISPLACEMENT between two images and arrives ~0.3 s late at an
uneven 4-8 Hz. An EKF that takes it as an instantaneous speed misplaces it in time, mixes in wheels
that over-count on sand, and jumped 1.7 m once when VO recovered from lost tracking. Here:

  * VO translation is applied over exactly the interval it was measured in;
  * heading comes from the gyro (bias removed by gyro_bias_tracker);
  * wheels * (recent VO/wheel ratio) + gyro carry the pose from the last VO image to now, and
    replace VO where tracking was lost or the VO motion is physically impossible.

  in : vo (nav_msgs/Odometry, pose + twist covariance 9999 = lost), wheel (Odometry), imu (bias-free)
  out: odometry/filtered + TF odom -> base_footprint
"""
import math

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu
from tf2_ros import TransformBroadcaster

from rover_common.qos import SENSOR_SUB_QOS


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class VoFusion:
    """Pure logic; times are message stamps [s], poses (x, y, yaw)."""

    def __init__(self, max_speed=0.35, max_side_speed=0.20, max_yaw_diff=0.10, max_gap=3.0,
                 ratio_gain=0.3, history_s=5.0, max_var=0.002, over_wheel=0.02, feature_dist=1.2):
        # max_var: VO's own translation variance; normal steps ~1e-4, a wrong one had 7e-3.
        # over_wheel [m]: VO may exceed the wheel distance by 15 % + this (wheels slip, not skip).
        # feature_dist [m]: mean distance of the tracked ground ahead of base_footprint. A small VO
        # rotation error d appears together with a side error -feature_dist * d; the gyro knows the
        # rotation better, so the side error is removed with it.
        self.max_var, self.over, self.l_feat = max_var, over_wheel, feature_dist
        self.max_v, self.max_side, self.max_dyaw = max_speed, max_side_speed, max_yaw_diff
        self.max_gap, self.gain, self.keep = max_gap, ratio_gain, history_s
        self.hist = []                         # (t_end, dt, wheel speed, yaw rate)
        self.v_wheel, self.ratio = 0.0, 1.0
        self.t = None                          # newest gyro stamp
        self.t_anchor, self.anchor = None, (0.0, 0.0, 0.0)
        self.pose = (0.0, 0.0, 0.0)
        self.prev_vo = None
        self.used = self.rejected = 0

    def wheel(self, v):
        self.v_wheel = v

    def _step(self, p, dt, v, w):
        th = p[2] + 0.5 * w * dt
        return p[0] + v * dt * math.cos(th), p[1] + v * dt * math.sin(th), p[2] + w * dt

    def _carry(self, p, t0, t1):
        for t, dt, v, w in self.hist:
            if t0 < t <= t1:
                p = self._step(p, dt, self.ratio * v, w)
        return p

    def imu(self, t, w):
        if self.t is None:
            self.t = self.t_anchor = t
            return
        dt = t - self.t
        if dt <= 0.0:
            return
        self.t = t
        if dt > 0.5:                           # data gap: nothing is known about the motion in it
            return
        self.hist.append((t, dt, self.v_wheel, w))
        if t - self.hist[0][0] > 2.0 * self.keep:
            self.hist = [h for h in self.hist if t - h[0] <= self.keep]
        self.pose = self._step(self.pose, dt, self.ratio * self.v_wheel, w)

    def vo(self, t, pose, valid, var=0.0):
        """pose: VO pose at image time t (its own frame, may reset when tracking is lost)."""
        prev, self.prev_vo = self.prev_vo, (t, pose)
        if prev is None or self.t is None or t <= prev[0]:
            return False
        if t > self.t:                         # VO newer than the gyro data: cannot happen normally
            self.prev_vo = prev
            return False
        t0, p0 = prev
        dt = t - t0
        if self.t_anchor < t0:
            self.anchor, self.t_anchor = self._carry(self.anchor, self.t_anchor, t0), t0
        elif self.t_anchor > t0:
            return False
        c, s = math.cos(p0[2]), math.sin(p0[2])
        dx, dy = pose[0] - p0[0], pose[1] - p0[1]
        fwd, side, dyaw = c * dx + s * dy, -s * dx + c * dy, wrap(pose[2] - p0[2])
        turn = sum(h[3] * h[1] for h in self.hist if t0 < h[0] <= t)
        rolled = sum(h[2] * h[1] for h in self.hist if t0 < h[0] <= t)
        side += self.l_feat * wrap(dyaw - turn)
        ok = valid and dt <= self.max_gap and var <= self.max_var and \
            abs(fwd) <= 1.15 * abs(rolled) + self.over and abs(fwd) <= self.max_v * dt + 0.01 and \
            abs(side) <= self.max_side * dt + 0.01 and abs(wrap(dyaw - turn)) <= self.max_dyaw
        if ok:
            if abs(rolled) > 0.01:
                self.ratio += self.gain * (min(max(fwd / rolled, 0.0), 1.1) - self.ratio)
            c, s = math.cos(self.anchor[2]), math.sin(self.anchor[2])
            self.anchor = (self.anchor[0] + c * fwd - s * side, self.anchor[1] + s * fwd + c * side,
                           self.anchor[2] + turn)
            self.used += 1
        else:
            self.anchor = self._carry(self.anchor, t0, t)
            self.rejected += 1
        self.t_anchor = t
        self.pose = self._carry(self.anchor, t, self.t)
        return ok


def stamp_s(m):
    return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9


class VoFuser(Node):

    def __init__(self):
        super().__init__('vo_fuser')
        g = lambda n, v: self.declare_parameter(n, v).value  # noqa: E731
        self.odom_frame, self.base_frame = g('odom_frame', 'odom'), g('base_frame', 'base_footprint')
        self.f = VoFusion(g('max_speed', 0.35), g('max_side_speed', 0.20), max_var=g('max_vo_variance', 0.002),
                           feature_dist=g('feature_distance', 1.2))
        self.period = 1.0 / g('publish_rate_hz', 25.0)
        self.last_pub = None
        self.w = 0.0
        self.tf = TransformBroadcaster(self)
        self.pub = self.create_publisher(Odometry, 'odometry/filtered', 10)
        self.create_subscription(Odometry, 'wheel', lambda m: self.f.wheel(m.twist.twist.linear.x), 10)
        self.create_subscription(Imu, 'imu', self._on_imu, SENSOR_SUB_QOS)
        self.create_subscription(Odometry, 'vo', self._on_vo, 10)
        self.create_timer(10.0, lambda: self.get_logger().info(
            'VO steps used %d, replaced by wheels+gyro %d, VO/wheel ratio %.2f'
            % (self.f.used, self.f.rejected, self.f.ratio), throttle_duration_sec=30.0))

    def _on_vo(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        self.f.vo(stamp_s(m), (p.x, p.y, 2.0 * math.atan2(q.z, q.w)), m.twist.covariance[0] < 9999.0,
                  m.twist.covariance[0])

    def _on_imu(self, m):
        t = stamp_s(m)
        self.w = m.angular_velocity.z
        self.f.imu(t, self.w)
        if self.last_pub is not None and 0.0 <= t - self.last_pub < self.period - 1e-3:
            return
        self.last_pub = t
        x, y, th = self.f.pose
        o = Odometry()
        o.header.stamp, o.header.frame_id, o.child_frame_id = m.header.stamp, self.odom_frame, self.base_frame
        o.pose.pose.position.x, o.pose.pose.position.y = x, y
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(th / 2.0), math.cos(th / 2.0)
        o.twist.twist.linear.x = self.f.ratio * self.f.v_wheel
        o.twist.twist.angular.z = self.w
        self.pub.publish(o)
        tr = TransformStamped()
        tr.header, tr.child_frame_id = o.header, self.base_frame
        tr.transform.translation.x, tr.transform.translation.y = x, y
        tr.transform.rotation = o.pose.pose.orientation
        self.tf.sendTransform(tr)


def main(args=None):
    rclpy.init(args=args)
    node = VoFuser()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
