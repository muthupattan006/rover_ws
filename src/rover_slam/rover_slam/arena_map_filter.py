#!/usr/bin/env python3
"""
CAC 2027 Arena Wall Map Filter.

Enforces the strict competition rule: NEVER use arena perimeter walls for
mapping, localization, or collision avoidance.

Subscribes to `/map` (nav_msgs/OccupancyGrid) from RTAB-Map (or mock sim)
and zeroes out any occupied cells in the outer perimeter wall band around the
9.0 m x 5.0 m arena, publishing the sanitized grid on `/map_filtered`.
"""

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


class ArenaMapFilter(Node):
    def __init__(self) -> None:
        super().__init__('arena_map_filter')

        self.declare_parameter('input_map_topic', '/map')
        self.declare_parameter('output_map_topic', '/map_filtered')
        self.declare_parameter('arena_width_m', 9.0)
        self.declare_parameter('arena_height_m', 5.0)
        self.declare_parameter('arena_x_min_m', 0.0)
        self.declare_parameter('arena_y_min_m', -5.0)
        self.declare_parameter('wall_strip_margin_m', 0.30)

        in_topic = str(self.get_parameter('input_map_topic').value)
        out_topic = str(self.get_parameter('output_map_topic').value)
        self.arena_w = float(self.get_parameter('arena_width_m').value)
        self.arena_h = float(self.get_parameter('arena_height_m').value)
        self.arena_x_min = float(self.get_parameter('arena_x_min_m').value)
        self.arena_y_min = float(self.get_parameter('arena_y_min_m').value)
        self.margin = float(self.get_parameter('wall_strip_margin_m').value)

        map_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.sub = self.create_subscription(OccupancyGrid, in_topic, self._map_cb, 1)
        self.pub = self.create_publisher(OccupancyGrid, out_topic, map_qos)

        self.get_logger().info(
            f'arena_map_filter active: {in_topic} -> {out_topic} '
            f'(stripping {self.margin:.2f} m wall band of '
            f'x=[{self.arena_x_min:.1f},{self.arena_x_min + self.arena_w:.1f}] '
            f'y=[{self.arena_y_min:.1f},{self.arena_y_min + self.arena_h:.1f}])'
        )

    def _map_cb(self, msg: OccupancyGrid) -> None:
        w = msg.info.width
        h = msg.info.height
        res = msg.info.resolution
        ox = msg.info.origin.position.x
        oy = msg.info.origin.position.y

        x_min = self.arena_x_min + self.margin
        x_max = self.arena_x_min + self.arena_w - self.margin
        y_min = self.arena_y_min + self.margin
        y_max = self.arena_y_min + self.arena_h - self.margin

        data = list(msg.data)
        cleared = 0
        for row in range(h):
            cy = oy + (row + 0.5) * res
            in_y = y_min <= cy <= y_max
            row_offset = row * w
            for col in range(w):
                cx = ox + (col + 0.5) * res
                if not (in_y and x_min <= cx <= x_max):
                    if data[row_offset + col] != -1:
                        data[row_offset + col] = -1  # Mark wall band as unknown
                        cleared += 1

        out = OccupancyGrid()
        out.header = msg.header
        out.info = msg.info
        out.data = data
        self.pub.publish(out)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ArenaMapFilter()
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
