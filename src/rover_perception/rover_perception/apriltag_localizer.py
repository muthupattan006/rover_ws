#!/usr/bin/env python3
"""
CAC 2027 Starting-Zone AprilTag Localizer.

Enforces competition rules strictly:
  - Only accepts single tags ID 0 and ID 1 (25 cm x 25 cm max, mounted <= 0.60 m high)
    on the 2 STARTING-ZONE perimeter walls.
  - Provides initial `map -> odom` lock inside the Starting Zone and periodic drift
    correction only when returning to the Starting Zone.
  - Publishes `/apriltag/locked` (std_msgs/Bool) and `/initialpose` for Nav2/RTAB-Map.
"""

import math
from typing import Dict, List, Optional, Tuple

import rclpy
from apriltag_msgs.msg import AprilTagDetectionArray
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from rclpy.duration import Duration as RclpyDuration
from rclpy.node import Node
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener


def _yaw_from_quat(x: float, y: float, z: float, w: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def _quat_from_yaw(yaw: float) -> Tuple[float, float, float, float]:
    half = yaw * 0.5
    return (0.0, 0.0, math.sin(half), math.cos(half))


def _wrap_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


class AprilTagLocalizer(Node):
    def __init__(self) -> None:
        super().__init__('apriltag_localizer')

        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('starting_zone_x_max', 2.35)
        self.declare_parameter('max_tag_detection_range_m', 3.50)
        self.declare_parameter('max_tag_height_m', 0.60)
        self.declare_parameter('correction_alpha', 0.65)
        self.declare_parameter('min_relock_interval_s', 2.0)
        self.declare_parameter('publish_initialpose', True)
        self.declare_parameter('publish_map_odom_tf', True)
        self.declare_parameter('tag_ids', [0, 1])
        self.declare_parameter('tag_frames', ['apriltag_start_wall_a', 'apriltag_start_wall_b'])
        self.declare_parameter('tag_0_pose', [0.0, -1.00, 0.45, 0.0, 1.5708, 0.0])
        self.declare_parameter('tag_1_pose', [1.00, 0.00, 0.45, 1.5708, 0.0, 0.0])

        self.map_frame = str(self.get_parameter('map_frame').value)
        self.odom_frame = str(self.get_parameter('odom_frame').value)
        self.base_frame = str(self.get_parameter('base_frame').value)
        self.starting_zone_x_max = float(self.get_parameter('starting_zone_x_max').value)
        self.max_range = float(self.get_parameter('max_tag_detection_range_m').value)
        self.max_height = float(self.get_parameter('max_tag_height_m').value)
        self.alpha = float(self.get_parameter('correction_alpha').value)
        self.min_interval = float(self.get_parameter('min_relock_interval_s').value)
        self.pub_init = bool(self.get_parameter('publish_initialpose').value)
        self.pub_tf = bool(self.get_parameter('publish_map_odom_tf').value)

        ids: List[int] = list(self.get_parameter('tag_ids').value)
        frames: List[str] = list(self.get_parameter('tag_frames').value)
        self.tag_map: Dict[int, Tuple[str, List[float]]] = {}
        for tid, frame in zip(ids, frames):
            pose_param = f'tag_{tid}_pose'
            if self.has_parameter(pose_param):
                pose = [float(v) for v in self.get_parameter(pose_param).value]
            else:
                self.declare_parameter(pose_param, [0.0, 2.50, 0.45, 0.0, 1.5708, 0.0])
                pose = [float(v) for v in self.get_parameter(pose_param).value]
            if pose[2] > self.max_height:
                self.get_logger().error(
                    f'CAC 2027 RULE VIOLATION: tag {tid} z={pose[2]:.2f}m exceeds {self.max_height:.2f}m cap!'
                )
            self.tag_map[tid] = (frame, pose)

        # Current map -> odom correction (planar x, y, yaw)
        self.corr_x = 0.0
        self.corr_y = 0.0
        self.corr_yaw = 0.0
        self.locked = False
        self.last_relock_s = -1e9

        self.tf_buffer = Buffer(cache_time=RclpyDuration(seconds=10.0))
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.create_subscription(
            AprilTagDetectionArray, '/apriltag/detections', self._det_cb, 10
        )
        self.pub_locked = self.create_publisher(Bool, '/apriltag/locked', 10)
        self.pub_initialpose = self.create_publisher(
            PoseWithCovarianceStamped, '/initialpose', 10
        )

        # Maintain map -> odom TF at 10 Hz if enabled (e.g., when RTAB-Map isn't broadcasting it)
        self.create_timer(0.1, self._broadcast_timer)

        self.get_logger().info(
            f'apriltag_localizer armed for starting-zone tags {list(self.tag_map.keys())} '
            f'(x <= {self.starting_zone_x_max:.2f}m, z <= {self.max_height:.2f}m)'
        )

    def _det_cb(self, msg: AprilTagDetectionArray) -> None:
        now_s = self.get_clock().now().nanoseconds * 1e-9
        if self.locked and (now_s - self.last_relock_s) < self.min_interval:
            return

        for det in msg.detections:
            tid = int(det.id)
            if tid not in self.tag_map:
                self.get_logger().warn(
                    f'Ignoring unauthorized tag ID {tid} (only starting-zone tags allowed).',
                    throttle_duration_sec=5.0,
                )
                continue

            tag_frame, tag_world = self.tag_map[tid]
            try:
                tf_base_tag = self.tf_buffer.lookup_transform(
                    self.base_frame,
                    tag_frame,
                    rclpy.time.Time(),
                    timeout=RclpyDuration(seconds=0.05),
                )
                tf_odom_base = self.tf_buffer.lookup_transform(
                    self.odom_frame,
                    self.base_frame,
                    rclpy.time.Time(),
                    timeout=RclpyDuration(seconds=0.05),
                )
            except TransformException:
                continue

            dx = tf_base_tag.transform.translation.x
            dy = tf_base_tag.transform.translation.y
            dist = math.hypot(dx, dy)
            if dist > self.max_range:
                continue

            # Planar base position in map estimated from known starting-zone wall tag
            tag_yaw_in_base = _yaw_from_quat(
                tf_base_tag.transform.rotation.x,
                tf_base_tag.transform.rotation.y,
                tf_base_tag.transform.rotation.z,
                tf_base_tag.transform.rotation.w,
            )
            tag_world_yaw = tag_world[5]
            base_yaw_map = _wrap_angle(tag_world_yaw - tag_yaw_in_base)
            c, s = math.cos(base_yaw_map), math.sin(base_yaw_map)
            base_x_map = tag_world[0] - (c * dx - s * dy)
            base_y_map = tag_world[1] - (s * dx + c * dy)

            # Enforce rule: accept lock/re-lock only in or re-entering Starting Zone
            if base_x_map > self.starting_zone_x_max:
                continue

            odom_x = tf_odom_base.transform.translation.x
            odom_y = tf_odom_base.transform.translation.y
            odom_yaw = _yaw_from_quat(
                tf_odom_base.transform.rotation.x,
                tf_odom_base.transform.rotation.y,
                tf_odom_base.transform.rotation.z,
                tf_odom_base.transform.rotation.w,
            )

            target_yaw = _wrap_angle(base_yaw_map - odom_yaw)
            ct, st = math.cos(target_yaw), math.sin(target_yaw)
            target_x = base_x_map - (ct * odom_x - st * odom_y)
            target_y = base_y_map - (st * odom_x + ct * odom_y)

            a = 1.0 if not self.locked else self.alpha
            self.corr_x = (1.0 - a) * self.corr_x + a * target_x
            self.corr_y = (1.0 - a) * self.corr_y + a * target_y
            self.corr_yaw = _wrap_angle(
                self.corr_yaw + a * _wrap_angle(target_yaw - self.corr_yaw)
            )
            self.locked = True
            self.last_relock_s = now_s

            if self.pub_init:
                ip = PoseWithCovarianceStamped()
                ip.header.stamp = self.get_clock().now().to_msg()
                ip.header.frame_id = self.map_frame
                ip.pose.pose.position.x = base_x_map
                ip.pose.pose.position.y = base_y_map
                qx, qy, qz, qw = _quat_from_yaw(base_yaw_map)
                ip.pose.pose.orientation.x = qx
                ip.pose.pose.orientation.y = qy
                ip.pose.pose.orientation.z = qz
                ip.pose.pose.orientation.w = qw
                ip.pose.covariance[0] = 0.04
                ip.pose.covariance[7] = 0.04
                ip.pose.covariance[35] = 0.03
                self.pub_initialpose.publish(ip)

            self.get_logger().info(
                f'AprilTag {tid} lock: base=({base_x_map:.2f}, {base_y_map:.2f}, '
                f'{math.degrees(base_yaw_map):.1f} deg) -> map->odom updated'
            )
            break

    def _broadcast_timer(self) -> None:
        self.pub_locked.publish(Bool(data=self.locked))
        if not self.pub_tf:
            return
        tf = TransformStamped()
        tf.header.stamp = self.get_clock().now().to_msg()
        tf.header.frame_id = self.map_frame
        tf.child_frame_id = self.odom_frame
        tf.transform.translation.x = self.corr_x
        tf.transform.translation.y = self.corr_y
        tf.transform.translation.z = 0.0
        qx, qy, qz, qw = _quat_from_yaw(self.corr_yaw)
        tf.transform.rotation.x = qx
        tf.transform.rotation.y = qy
        tf.transform.rotation.z = qz
        tf.transform.rotation.w = qw
        self.tf_broadcaster.sendTransform(tf)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = AprilTagLocalizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
