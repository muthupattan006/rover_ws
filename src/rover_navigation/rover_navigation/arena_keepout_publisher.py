#!/usr/bin/env python3
"""
CAC 2027 Virtual Arena Keepout Mask & Zone Overlay Publisher.

Aligned with rover_config/config/arena/cac_arena.yaml (x in [0, 9], y in [-5, 0]):
  - Starting Zone:     x in [0.0, 2.0], y in [-2.0,  0.0]
  - Construction Zone: x in [0.0, 2.0], y in [-5.0, -3.5]
  - Obstacle Zone:     x in [2.0, 7.5], y in [-5.0,  0.0]
  - Excavation Zone:   x in [7.5, 9.0], y in [-5.0,  0.0]
  - Berm Target:       center [1.0, -4.25], size [1.25, 0.90]
"""

import rclpy
from geometry_msgs.msg import Point
from nav2_msgs.msg import CostmapFilterInfo
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from visualization_msgs.msg import Marker, MarkerArray


class ArenaKeepoutPublisher(Node):
    def __init__(self) -> None:
        super().__init__('arena_keepout_publisher')

        self.declare_parameter('arena_width_m', 9.0)
        self.declare_parameter('arena_height_m', 5.0)
        self.declare_parameter('arena_x_min_m', 0.0)
        self.declare_parameter('arena_y_min_m', -5.0)
        self.declare_parameter('resolution_m', 0.05)
        self.declare_parameter('wall_keepout_margin_m', 0.45)

        self.w_m = float(self.get_parameter('arena_width_m').value)
        self.h_m = float(self.get_parameter('arena_height_m').value)
        self.x0 = float(self.get_parameter('arena_x_min_m').value)
        self.y0 = float(self.get_parameter('arena_y_min_m').value)
        self.res = float(self.get_parameter('resolution_m').value)
        self.margin = float(self.get_parameter('wall_keepout_margin_m').value)

        latched_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.pub_mask = self.create_publisher(OccupancyGrid, '/arena/keepout_mask', latched_qos)
        self.pub_info = self.create_publisher(CostmapFilterInfo, '/costmap_filter_info', latched_qos)
        self.pub_zones = self.create_publisher(MarkerArray, '/arena/zone_markers', latched_qos)

        self._publish_static()
        self.create_timer(2.0, self._publish_zones)

        self.get_logger().info(
            f'Virtual arena keepout published: x=[{self.x0:.1f},{self.x0 + self.w_m:.1f}] '
            f'y=[{self.y0:.1f},{self.y0 + self.h_m:.1f}] (margin={self.margin:.2f} m)'
        )

    def _publish_static(self) -> None:
        now = self.get_clock().now().to_msg()
        cols = int(round(self.w_m / self.res))
        rows = int(round(self.h_m / self.res))

        grid = OccupancyGrid()
        grid.header.stamp = now
        grid.header.frame_id = 'map'
        grid.info.resolution = self.res
        grid.info.width = cols
        grid.info.height = rows
        grid.info.origin.position.x = self.x0
        grid.info.origin.position.y = self.y0
        grid.info.origin.orientation.w = 1.0

        data = [0] * (cols * rows)
        x_lo = self.x0 + self.margin
        x_hi = self.x0 + self.w_m - self.margin
        y_lo = self.y0 + self.margin
        y_hi = self.y0 + self.h_m - self.margin
        for r in range(rows):
            cy = self.y0 + (r + 0.5) * self.res
            in_y = y_lo <= cy <= y_hi
            off = r * cols
            for c in range(cols):
                cx = self.x0 + (c + 0.5) * self.res
                if not (in_y and x_lo <= cx <= x_hi):
                    data[off + c] = 100
        grid.data = data
        self.pub_mask.publish(grid)

        info = CostmapFilterInfo()
        info.header.stamp = now
        info.header.frame_id = 'map'
        info.type = 0
        info.filter_mask_topic = '/arena/keepout_mask'
        info.base = 0.0
        info.multiplier = 1.0
        self.pub_info.publish(info)

        self._publish_zones()

    def _zone_rect(self, mid, label, x0, x1, y0, y1, z, rgba, stamp):
        m = Marker()
        m.header.stamp = stamp
        m.header.frame_id = 'map'
        m.ns = 'cac_arena_zones'
        m.id = mid
        m.type = Marker.CUBE
        m.action = Marker.ADD
        m.pose.position.x = 0.5 * (x0 + x1)
        m.pose.position.y = 0.5 * (y0 + y1)
        m.pose.position.z = z
        m.pose.orientation.w = 1.0
        m.scale.x = x1 - x0
        m.scale.y = y1 - y0
        m.scale.z = 0.015
        m.color.r, m.color.g, m.color.b, m.color.a = rgba

        txt = Marker()
        txt.header.stamp = stamp
        txt.header.frame_id = 'map'
        txt.ns = 'cac_arena_labels'
        txt.id = 100 + mid
        txt.type = Marker.TEXT_VIEW_FACING
        txt.action = Marker.ADD
        txt.pose.position.x = 0.5 * (x0 + x1)
        txt.pose.position.y = 0.5 * (y0 + y1)
        txt.pose.position.z = z + 0.14
        txt.pose.orientation.w = 1.0
        txt.scale.z = 0.24
        txt.color.r, txt.color.g, txt.color.b, txt.color.a = 1.0, 1.0, 1.0, 0.92
        txt.text = label
        return [m, txt]

    def _publish_zones(self) -> None:
        stamp = self.get_clock().now().to_msg()
        ma = MarkerArray()

        # Zones matching rover_config/config/arena/cac_arena.yaml (y in [-5, 0])
        ma.markers += self._zone_rect(
            1, 'STARTING ZONE (2.0x2.0m)', 0.0, 2.0, -2.0, 0.0, -0.025, (0.15, 0.75, 0.35, 0.18), stamp
        )
        ma.markers += self._zone_rect(
            2, 'OBSTACLE ZONE (5.5m)', 2.0, 7.5, -5.0, 0.0, -0.025, (0.90, 0.65, 0.15, 0.12), stamp
        )
        ma.markers += self._zone_rect(
            3, 'EXCAVATION ZONE (1.5m)', 7.5, 9.0, -5.0, 0.0, -0.025, (0.75, 0.30, 0.20, 0.18), stamp
        )
        ma.markers += self._zone_rect(
            4, 'CONSTRUCTION (2.0x1.5m)', 0.0, 2.0, -5.0, -3.5, -0.015, (0.20, 0.65, 0.95, 0.22), stamp
        )
        ma.markers += self._zone_rect(
            5, 'BERM (1.25x0.9m)', 0.375, 1.625, -4.70, -3.80, -0.005, (0.95, 0.45, 0.10, 0.44), stamp
        )

        # Arena perimeter outline
        border = Marker()
        border.header.stamp = stamp
        border.header.frame_id = 'map'
        border.ns = 'cac_arena_border'
        border.id = 50
        border.type = Marker.LINE_STRIP
        border.action = Marker.ADD
        border.scale.x = 0.04
        border.color.r, border.color.g, border.color.b, border.color.a = 0.95, 0.25, 0.25, 0.85
        x1, y1 = self.x0 + self.w_m, self.y0 + self.h_m
        for px, py in ((self.x0, self.y0), (x1, self.y0), (x1, y1), (self.x0, y1), (self.x0, self.y0)):
            border.points.append(Point(x=px, y=py, z=0.05))
        ma.markers.append(border)

        # Virtual keepout inner boundary
        inner = Marker()
        inner.header.stamp = stamp
        inner.header.frame_id = 'map'
        inner.ns = 'cac_keepout_border'
        inner.id = 51
        inner.type = Marker.LINE_STRIP
        inner.action = Marker.ADD
        inner.scale.x = 0.025
        inner.color.r, inner.color.g, inner.color.b, inner.color.a = 1.0, 0.82, 0.10, 0.70
        m = self.margin
        for px, py in (
            (self.x0 + m, self.y0 + m),
            (x1 - m, self.y0 + m),
            (x1 - m, y1 - m),
            (self.x0 + m, y1 - m),
            (self.x0 + m, self.y0 + m),
        ):
            inner.points.append(Point(x=px, y=py, z=0.04))
        ma.markers.append(inner)

        # Starting-zone AprilTag markers (25 cm max, z = 0.45 m <= 0.60 m cap)
        for tid, (tx, ty) in enumerate(((0.02, -1.00), (1.00, -0.02))):
            tag = Marker()
            tag.header.stamp = stamp
            tag.header.frame_id = 'map'
            tag.ns = 'cac_apriltags'
            tag.id = 60 + tid
            tag.type = Marker.CUBE
            tag.action = Marker.ADD
            tag.pose.position.x = tx
            tag.pose.position.y = ty
            tag.pose.position.z = 0.45
            tag.pose.orientation.w = 1.0
            tag.scale.x = 0.04 if tid == 0 else 0.25
            tag.scale.y = 0.25 if tid == 0 else 0.04
            tag.scale.z = 0.25
            tag.color.r, tag.color.g, tag.color.b, tag.color.a = 0.95, 0.95, 0.95, 0.95
            ma.markers.append(tag)

        self.pub_zones.publish(ma)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ArenaKeepoutPublisher()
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
