#!/usr/bin/env python3
"""
Offline CAC 2027 Arena & Orbbec Gemini E Simulator (No Hardware Required!).

Aligned with rover_config/config/arena/cac_arena.yaml:
  - Frame: x in [0.0, 9.0], y in [-5.0, 0.0] (origin = top-left of Starting Zone)
  - 3 boulders (36-40 cm dia, +22..26 cm tall) in Obstacle Zone (x in [2.0, 7.5])
  - 3 craters (46-50 cm dia, -19..-22 cm deep) in Obstacle Zone
  - 4 perimeter walls (to verify wall rejection in terrain_obstacle_detector + arena_map_filter)
  - Orbbec Gemini E frustum (79° H x 62° V FOV, 0.20-2.50 m range),
    mounted at [0.362, 0.038, 0.620] in base_footprint, pitched down 18 deg.
"""

import math
from typing import List, Tuple

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Bool, Header
from tf2_ros import TransformBroadcaster

ARENA_W = 9.0
ARENA_H = 5.0
Y_MIN = -ARENA_H
Y_MAX = 0.0

# Synthetic CAC 2027 obstacle layout (x, y, radius, peak height/depth) — SIM ONLY
BOULDERS: List[Tuple[float, float, float, float]] = [
    (3.2, -3.2, 0.19, 0.24),
    (5.1, -1.8, 0.20, 0.26),
    (6.4, -3.0, 0.18, 0.22),
]
CRATERS: List[Tuple[float, float, float, float]] = [
    (3.8, -1.5, 0.24, -0.20),
    (5.4, -3.5, 0.25, -0.22),
    (6.7, -1.6, 0.23, -0.19),
]


def _make_arena_cloud() -> np.ndarray:
    """Precompute dense static 3D world point cloud of the CAC 2027 sand arena."""
    pts: List[np.ndarray] = []

    gx, gy = np.meshgrid(
        np.arange(0.0, ARENA_W + 0.01, 0.06),
        np.arange(Y_MIN, Y_MAX + 0.01, 0.06),
    )
    gx = gx.ravel()
    gy = gy.ravel()
    gz = np.zeros_like(gx)

    for bx, by, br, bh in BOULDERS:
        d = np.hypot(gx - bx, gy - by)
        mask = d < br
        gz[mask] = np.maximum(gz[mask], bh * np.sqrt(1.0 - (d[mask] / br) ** 2))

    for cx, cy, cr, cd in CRATERS:
        d = np.hypot(gx - cx, gy - cy)
        mask = d < cr
        gz[mask] = np.minimum(gz[mask], cd * (1.0 - (d[mask] / cr) ** 2))

    pts.append(np.column_stack([gx, gy, gz]))

    wz = np.arange(0.0, 0.70, 0.08)
    wx = np.arange(0.0, ARENA_W + 0.01, 0.08)
    wy = np.arange(Y_MIN, Y_MAX + 0.01, 0.08)
    for y_val in (Y_MIN, Y_MAX):
        xx, zz = np.meshgrid(wx, wz)
        pts.append(np.column_stack([xx.ravel(), np.full(xx.size, y_val), zz.ravel()]))
    for x_val in (0.0, ARENA_W):
        yy, zz = np.meshgrid(wy, wz)
        pts.append(np.column_stack([np.full(yy.size, x_val), yy.ravel(), zz.ravel()]))

    return np.vstack(pts).astype(np.float32)


def _xyz_to_pc2(pts: np.ndarray, header: Header) -> PointCloud2:
    msg = PointCloud2()
    msg.header = header
    msg.height = 1
    msg.width = int(pts.shape[0])
    msg.fields = [
        PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
    ]
    msg.is_bigendian = False
    msg.point_step = 12
    msg.row_step = 12 * msg.width
    msg.is_dense = True
    msg.data = pts.astype(np.float32).tobytes()
    return msg


class MockSensorSim(Node):
    def __init__(self) -> None:
        super().__init__('mock_sensor_sim')

        # Start inside Starting Zone (x in [0, 2], y in [-2, 0])
        self.declare_parameter('start_x', 1.00)
        self.declare_parameter('start_y', -1.00)
        self.declare_parameter('start_yaw', 0.0)
        # Measured Gemini E mount in base_footprint (sensor_extrinsics.yaml + 0.085 base_link_height)
        self.declare_parameter('camera_x', 0.362)
        self.declare_parameter('camera_y', 0.038)
        self.declare_parameter('camera_z', 0.620)
        self.declare_parameter('camera_pitch_deg', 18.0)

        self.min_range = 0.20
        self.max_range = 2.50
        self.tan_hfov_half = math.tan(math.radians(79.0 * 0.5))
        self.tan_vfov_half = math.tan(math.radians(62.0 * 0.5))

        self.x = float(self.get_parameter('start_x').value)
        self.y = float(self.get_parameter('start_y').value)
        self.yaw = float(self.get_parameter('start_yaw').value)
        self.cam_x = float(self.get_parameter('camera_x').value)
        self.cam_y = float(self.get_parameter('camera_y').value)
        self.cam_z = float(self.get_parameter('camera_z').value)
        self.cam_pitch = math.radians(float(self.get_parameter('camera_pitch_deg').value))

        self.vx = 0.0
        self.wz = 0.0
        self.last_cmd_time = self.get_clock().now()
        self.last_step_time = self.get_clock().now()
        self.rng = np.random.default_rng(7)
        self.world_cloud = _make_arena_cloud()
        self.tag_locked = False

        self.tf_br = TransformBroadcaster(self)
        self.pub_odom = self.create_publisher(Odometry, '/odom', 10)
        self.pub_cloud = self.create_publisher(PointCloud2, '/camera/depth/points', 5)
        self.pub_locked = self.create_publisher(Bool, '/apriltag/locked', 5)
        self.pub_map = self.create_publisher(OccupancyGrid, '/map', 1)

        self.create_subscription(Twist, '/cmd_vel', self._cmd_cb, 10)
        self.create_timer(0.05, self._step_odom)
        self.create_timer(0.10, self._step_camera)
        self.create_timer(1.0, self._publish_map)

        self.get_logger().info(
            f'Mock CAC 2027 arena (y in [-5, 0]) & Orbbec Gemini E sim active '
            f'(start=({self.x:.2f}, {self.y:.2f}), 3 boulders, 3 craters, 4 walls)'
        )

    def _cmd_cb(self, msg: Twist) -> None:
        self.vx = max(-0.20, min(0.35, msg.linear.x))
        self.wz = max(-0.8, min(0.8, msg.angular.z))
        self.last_cmd_time = self.get_clock().now()

    def _step_odom(self) -> None:
        now = self.get_clock().now()
        dt = (now - self.last_step_time).nanoseconds * 1e-9
        self.last_step_time = now
        if dt <= 0.0 or dt > 0.5:
            return

        if (now - self.last_cmd_time).nanoseconds * 1e-9 > 0.6:
            self.vx = 0.0
            self.wz = 0.0

        self.yaw = math.atan2(math.sin(self.yaw + self.wz * dt), math.cos(self.yaw + self.wz * dt))
        nx = self.x + self.vx * math.cos(self.yaw) * dt
        ny = self.y + self.vx * math.sin(self.yaw) * dt
        self.x = max(0.35, min(ARENA_W - 0.35, nx))
        self.y = max(Y_MIN + 0.35, min(Y_MAX - 0.35, ny))

        stamp = now.to_msg()
        qz = math.sin(self.yaw * 0.5)
        qw = math.cos(self.yaw * 0.5)

        tf_mo = TransformStamped()
        tf_mo.header.stamp = stamp
        tf_mo.header.frame_id = 'map'
        tf_mo.child_frame_id = 'odom'
        tf_mo.transform.rotation.w = 1.0
        self.tf_br.sendTransform(tf_mo)

        tf_ob = TransformStamped()
        tf_ob.header.stamp = stamp
        tf_ob.header.frame_id = 'odom'
        tf_ob.child_frame_id = 'base_footprint'
        tf_ob.transform.translation.x = self.x
        tf_ob.transform.translation.y = self.y
        tf_ob.transform.rotation.z = qz
        tf_ob.transform.rotation.w = qw
        self.tf_br.sendTransform(tf_ob)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_footprint'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = self.vx
        odom.twist.twist.angular.z = self.wz
        self.pub_odom.publish(odom)

        if self.x <= 2.2 and self.y >= -2.2:
            self.tag_locked = True
        self.pub_locked.publish(Bool(data=self.tag_locked))

    def _step_camera(self) -> None:
        dx = self.world_cloud[:, 0] - self.x
        dy = self.world_cloud[:, 1] - self.y
        dz = self.world_cloud[:, 2]

        cy, sy = math.cos(-self.yaw), math.sin(-self.yaw)
        bx = cy * dx - sy * dy
        by = sy * dx + cy * dy
        bz = dz

        cx0 = bx - self.cam_x
        cy0 = by - self.cam_y
        cz0 = bz - self.cam_z

        cp, sp = math.cos(-self.cam_pitch), math.sin(-self.cam_pitch)
        fx = cp * cx0 + sp * cz0
        fy = cy0
        fz = -sp * cx0 + cp * cz0

        valid = (
            (fx >= self.min_range)
            & (fx <= self.max_range)
            & (np.abs(fy) <= fx * self.tan_hfov_half)
            & (np.abs(fz) <= fx * self.tan_vfov_half)
        )
        pts_cam = np.column_stack([fx[valid], fy[valid], fz[valid]])
        if pts_cam.shape[0] == 0:
            return

        noise_std = 0.004 + 0.003 * pts_cam[:, 0]
        pts_cam[:, 0] += self.rng.normal(0.0, noise_std).astype(np.float32)
        pts_cam[:, 2] += self.rng.normal(0.0, 0.004, size=pts_cam.shape[0]).astype(np.float32)

        header = Header()
        header.stamp = self.get_clock().now().to_msg()
        header.frame_id = 'camera_link'
        self.pub_cloud.publish(_xyz_to_pc2(pts_cam, header))

    def _publish_map(self) -> None:
        res = 0.05
        w = int(round(ARENA_W / res))
        h = int(round(ARENA_H / res))
        grid = OccupancyGrid()
        grid.header.stamp = self.get_clock().now().to_msg()
        grid.header.frame_id = 'map'
        grid.info.resolution = res
        grid.info.width = w
        grid.info.height = h
        grid.info.origin.position.x = 0.0
        grid.info.origin.position.y = Y_MIN
        grid.info.origin.orientation.w = 1.0
        grid.data = [0] * (w * h)
        self.pub_map.publish(grid)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MockSensorSim()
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
