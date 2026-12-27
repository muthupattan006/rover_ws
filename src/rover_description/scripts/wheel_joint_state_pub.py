#!/usr/bin/env python3
"""
Real-time wheel joint state publisher for offline simulation / animation.

Uses the exact wheel dimensions and joint names from rover_config/robot_dimensions.yaml
and rover_hardware/base_controller_node.py:
  - wheel_radius = 0.085 m (170 mm)
  - effective_track_width = 0.601 m
  - LEFT:  front_left_wheel_joint, middle_left_wheel_joint, rear_left_wheel_joint
  - RIGHT: front_right_wheel_joint, middle_right_wheel_joint, rear_right_wheel_joint
"""

import math
from typing import List

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState


class WheelJointStatePublisher(Node):
    def __init__(self) -> None:
        super().__init__('wheel_joint_state_pub')

        self.declare_parameter('wheel_radius', 0.085)
        self.declare_parameter('track_width', 0.601)
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('publish_rate_hz', 20.0)
        self.declare_parameter(
            'left_wheel_joints',
            ['front_left_wheel_joint', 'middle_left_wheel_joint', 'rear_left_wheel_joint'],
        )
        self.declare_parameter(
            'right_wheel_joints',
            ['front_right_wheel_joint', 'middle_right_wheel_joint', 'rear_right_wheel_joint'],
        )

        self.wheel_radius: float = float(self.get_parameter('wheel_radius').value)
        self.track_width: float = float(self.get_parameter('track_width').value)
        odom_topic: str = str(self.get_parameter('odom_topic').value)
        rate_hz: float = float(self.get_parameter('publish_rate_hz').value)
        self.left_joints: List[str] = list(self.get_parameter('left_wheel_joints').value)
        self.right_joints: List[str] = list(self.get_parameter('right_wheel_joints').value)

        self.left_angle = 0.0
        self.right_angle = 0.0
        self.last_vx = 0.0
        self.last_wz = 0.0
        self.last_time = self.get_clock().now()

        self.create_subscription(Odometry, odom_topic, self._odom_cb, 10)
        self.pub = self.create_publisher(JointState, '/joint_states', 10)
        self.create_timer(1.0 / max(rate_hz, 1.0), self._publish_cb)

        self.get_logger().info(
            f'Animating 6 wheels (r={self.wheel_radius:.3f}m, track={self.track_width:.3f}m) '
            f'from {odom_topic}'
        )

    def _odom_cb(self, msg: Odometry) -> None:
        self.last_vx = msg.twist.twist.linear.x
        self.last_wz = msg.twist.twist.angular.z

    def _publish_cb(self) -> None:
        now = self.get_clock().now()
        dt = (now - self.last_time).nanoseconds * 1e-9
        self.last_time = now
        if dt <= 0.0 or dt > 1.0:
            dt = 0.0

        v_left = self.last_vx - (self.last_wz * self.track_width * 0.5)
        v_right = self.last_vx + (self.last_wz * self.track_width * 0.5)

        w_left = v_left / self.wheel_radius
        w_right = v_right / self.wheel_radius

        self.left_angle = (self.left_angle + w_left * dt) % (2.0 * math.pi)
        self.right_angle = (self.right_angle + w_right * dt) % (2.0 * math.pi)

        js = JointState()
        js.header.stamp = now.to_msg()
        js.name = self.left_joints + self.right_joints
        js.position = [self.left_angle] * len(self.left_joints) + [self.right_angle] * len(self.right_joints)
        js.velocity = [w_left] * len(self.left_joints) + [w_right] * len(self.right_joints)
        self.pub.publish(js)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = WheelJointStatePublisher()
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
