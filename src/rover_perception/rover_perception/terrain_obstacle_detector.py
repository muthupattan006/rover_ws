#!/usr/bin/env python3
"""
ROS 2 terrain obstacle detector node for CAC 2027 (Orbbec Gemini E).

Subscribes to:
  /camera/depth/points (sensor_msgs/PointCloud2)

Publishes:
  /perception/obstacles        (PointCloud2 in base_footprint — feeds Nav2 costmaps)
  /perception/boulders         (PointCloud2 — positive obstacles > +8 cm)
  /perception/craters          (PointCloud2 — negative obstacles < -8 cm or drop-off)
  /perception/obstacles_viz    (PointCloud2 — throttled & downsampled for <= 4 Mbps Wi-Fi)
  /perception/ground_plane     (PointCloud2 — throttled sand plane preview)
  /perception/obstacle_markers (MarkerArray — red boulders, blue craters for RViz2)
"""

import math
from typing import List, Optional

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from rclpy.duration import Duration as RclpyDuration
from rclpy.node import Node
from rclpy.qos import QoSPresetProfiles
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from rover_perception.terrain_core import (
    ObstacleCluster,
    TerrainConfig,
    detect_terrain_obstacles,
    voxel_downsample,
)


def _quat_to_rot_matrix(x: float, y: float, z: float, w: float) -> np.ndarray:
    """Convert unit quaternion (x, y, z, w) to 3x3 rotation matrix."""
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n < 1e-12:
        return np.eye(3, dtype=np.float32)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=np.float32,
    )


def _transform_to_matrix(tf_msg) -> np.ndarray:
    """Convert geometry_msgs/TransformStamped into a 4x4 homogeneous matrix."""
    t = tf_msg.transform.translation
    q = tf_msg.transform.rotation
    mat = np.eye(4, dtype=np.float32)
    mat[:3, :3] = _quat_to_rot_matrix(q.x, q.y, q.z, q.w)
    mat[:3, 3] = [t.x, t.y, t.z]
    return mat


def _pointcloud2_to_xyz(msg: PointCloud2) -> np.ndarray:
    """Vectorized extraction of (N, 3) float32 XYZ array from PointCloud2."""
    offsets = {}
    for field in msg.fields:
        if field.name in ('x', 'y', 'z'):
            offsets[field.name] = field.offset
    if len(offsets) < 3 or msg.point_step == 0:
        return np.zeros((0, 3), dtype=np.float32)

    raw = np.frombuffer(msg.data, dtype=np.uint8)
    total_pts = len(raw) // msg.point_step
    if total_pts == 0:
        return np.zeros((0, 3), dtype=np.float32)
    raw = raw[: total_pts * msg.point_step].reshape(total_pts, msg.point_step)

    endian = '>' if msg.is_bigendian else '<'
    f32 = np.dtype(endian + 'f4')
    xs = raw[:, offsets['x'] : offsets['x'] + 4].copy().view(f32).ravel()
    ys = raw[:, offsets['y'] : offsets['y'] + 4].copy().view(f32).ravel()
    zs = raw[:, offsets['z'] : offsets['z'] + 4].copy().view(f32).ravel()
    return np.column_stack([xs, ys, zs]).astype(np.float32)


def _xyz_to_pointcloud2(points: np.ndarray, header: Header) -> PointCloud2:
    """Pack an (N, 3) float32 array into a compact XYZ PointCloud2 message."""
    pts = np.asarray(points, dtype=np.float32)
    if pts.ndim != 2 or pts.shape[1] != 3:
        pts = np.zeros((0, 3), dtype=np.float32)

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
    msg.data = pts.tobytes()
    return msg


class TerrainObstacleDetector(Node):
    def __init__(self) -> None:
        super().__init__('terrain_obstacle_detector')

        # Declare parameters matching config/perception_params.yaml
        self.declare_parameter('input_cloud_topic', '/camera/depth/points')
        self.declare_parameter('target_frame', 'base_footprint')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('min_range_m', 0.22)
        self.declare_parameter('max_range_m', 2.35)
        self.declare_parameter('voxel_size_m', 0.04)
        self.declare_parameter('max_points_processed', 12000)
        self.declare_parameter('ransac_iterations', 80)
        self.declare_parameter('ransac_distance_threshold_m', 0.035)
        self.declare_parameter('ransac_min_inlier_ratio', 0.35)
        self.declare_parameter('ransac_max_slope_rad', 0.26)
        self.declare_parameter('ransac_seed', 42)
        self.declare_parameter('ground_candidate_min_z', -0.25)
        self.declare_parameter('ground_candidate_max_z', 0.15)
        self.declare_parameter('boulder_min_height_m', 0.08)
        self.declare_parameter('boulder_max_height_m', 0.65)
        self.declare_parameter('crater_min_depth_m', 0.08)
        self.declare_parameter('crater_max_depth_m', 0.55)
        self.declare_parameter('crater_gradient_threshold_m', 0.07)
        self.declare_parameter('cluster_cell_size_m', 0.08)
        self.declare_parameter('min_cluster_points', 6)
        self.declare_parameter('max_boulder_diameter_m', 0.90)
        self.declare_parameter('max_crater_diameter_m', 1.00)
        self.declare_parameter('enable_arena_wall_filter', True)
        self.declare_parameter('arena_interior_x_min', 0.35)
        self.declare_parameter('arena_interior_x_max', 8.65)
        self.declare_parameter('arena_interior_y_min', -4.65)
        self.declare_parameter('arena_interior_y_max', -0.35)
        self.declare_parameter('self_filter_x_min', -0.74)
        self.declare_parameter('self_filter_x_max', 0.41)
        self.declare_parameter('self_filter_y_min', -0.42)
        self.declare_parameter('self_filter_y_max', 0.42)
        self.declare_parameter('viz_publish_rate_hz', 2.0)
        self.declare_parameter('viz_voxel_size_m', 0.07)
        self.declare_parameter('marker_lifetime_s', 0.75)
        self.declare_parameter('project_craters_to_nav2_z', True)
        self.declare_parameter('crater_nav2_virtual_z', 0.12)
        self.declare_parameter('crater_nav2_inflation_dilation_m', 0.08)

        self.input_topic = str(self.get_parameter('input_cloud_topic').value)
        self.target_frame = str(self.get_parameter('target_frame').value)
        self.map_frame = str(self.get_parameter('map_frame').value)
        self.viz_interval_s = 1.0 / max(float(self.get_parameter('viz_publish_rate_hz').value), 0.2)
        self.marker_lifetime_s = float(self.get_parameter('marker_lifetime_s').value)
        self.project_craters_z = bool(self.get_parameter('project_craters_to_nav2_z').value)
        self.crater_virtual_z = float(self.get_parameter('crater_nav2_virtual_z').value)
        self.crater_dilation_m = max(0.0, float(self.get_parameter('crater_nav2_inflation_dilation_m').value))

        self.cfg = TerrainConfig(
            min_range_m=float(self.get_parameter('min_range_m').value),
            max_range_m=float(self.get_parameter('max_range_m').value),
            voxel_size_m=float(self.get_parameter('voxel_size_m').value),
            max_points_processed=int(self.get_parameter('max_points_processed').value),
            ransac_iterations=int(self.get_parameter('ransac_iterations').value),
            ransac_distance_threshold_m=float(self.get_parameter('ransac_distance_threshold_m').value),
            ransac_min_inlier_ratio=float(self.get_parameter('ransac_min_inlier_ratio').value),
            ransac_max_slope_rad=float(self.get_parameter('ransac_max_slope_rad').value),
            ransac_seed=int(self.get_parameter('ransac_seed').value),
            ground_candidate_min_z=float(self.get_parameter('ground_candidate_min_z').value),
            ground_candidate_max_z=float(self.get_parameter('ground_candidate_max_z').value),
            boulder_min_height_m=float(self.get_parameter('boulder_min_height_m').value),
            boulder_max_height_m=float(self.get_parameter('boulder_max_height_m').value),
            crater_min_depth_m=float(self.get_parameter('crater_min_depth_m').value),
            crater_max_depth_m=float(self.get_parameter('crater_max_depth_m').value),
            crater_gradient_threshold_m=float(self.get_parameter('crater_gradient_threshold_m').value),
            cluster_cell_size_m=float(self.get_parameter('cluster_cell_size_m').value),
            min_cluster_points=int(self.get_parameter('min_cluster_points').value),
            max_boulder_diameter_m=float(self.get_parameter('max_boulder_diameter_m').value),
            max_crater_diameter_m=float(self.get_parameter('max_crater_diameter_m').value),
            enable_arena_wall_filter=bool(self.get_parameter('enable_arena_wall_filter').value),
            arena_interior_x_min=float(self.get_parameter('arena_interior_x_min').value),
            arena_interior_x_max=float(self.get_parameter('arena_interior_x_max').value),
            arena_interior_y_min=float(self.get_parameter('arena_interior_y_min').value),
            arena_interior_y_max=float(self.get_parameter('arena_interior_y_max').value),
            self_filter_x_min=float(self.get_parameter('self_filter_x_min').value),
            self_filter_x_max=float(self.get_parameter('self_filter_x_max').value),
            self_filter_y_min=float(self.get_parameter('self_filter_y_min').value),
            self_filter_y_max=float(self.get_parameter('self_filter_y_max').value),
            viz_voxel_size_m=float(self.get_parameter('viz_voxel_size_m').value),
        )

        self.tf_buffer = Buffer(cache_time=RclpyDuration(seconds=10.0))
        self.tf_listener = TransformListener(self.tf_buffer, self)

        sensor_qos = QoSPresetProfiles.SENSOR_DATA.value
        self.create_subscription(PointCloud2, self.input_topic, self._cloud_cb, sensor_qos)

        self.pub_obstacles = self.create_publisher(PointCloud2, '/perception/obstacles', 10)
        self.pub_boulders = self.create_publisher(PointCloud2, '/perception/boulders', 10)
        self.pub_craters = self.create_publisher(PointCloud2, '/perception/craters', 10)
        self.pub_obstacles_viz = self.create_publisher(PointCloud2, '/perception/obstacles_viz', 5)
        self.pub_ground = self.create_publisher(PointCloud2, '/perception/ground_plane', 5)
        self.pub_markers = self.create_publisher(MarkerArray, '/perception/obstacle_markers', 5)

        self._last_viz_time_s = 0.0
        self._warned_no_map_tf = False

        self.get_logger().info(
            f'terrain_obstacle_detector ready for Orbbec Gemini E '
            f'(range=[{self.cfg.min_range_m:.2f}, {self.cfg.max_range_m:.2f}] m, '
            f'wall_filter={self.cfg.enable_arena_wall_filter})'
        )

    def _cloud_cb(self, msg: PointCloud2) -> None:
        pts_cam = _pointcloud2_to_xyz(msg)
        if pts_cam.shape[0] == 0:
            return

        src_frame = msg.header.frame_id
        try:
            tf_base_cam = self.tf_buffer.lookup_transform(
                self.target_frame,
                src_frame,
                rclpy.time.Time(),
                timeout=RclpyDuration(seconds=0.05),
            )
        except TransformException as exc:
            self.get_logger().warn(
                f'TF lookup failed ({src_frame} -> {self.target_frame}): {exc}',
                throttle_duration_sec=2.0,
            )
            return

        t_base_cam = _transform_to_matrix(tf_base_cam)
        pts_base = pts_cam @ t_base_cam[:3, :3].T + t_base_cam[:3, 3]

        # Optional lookup of map -> base_footprint for strict arena wall removal
        t_map_base: Optional[np.ndarray] = None
        if self.cfg.enable_arena_wall_filter:
            try:
                tf_map_base = self.tf_buffer.lookup_transform(
                    self.map_frame,
                    self.target_frame,
                    rclpy.time.Time(),
                    timeout=RclpyDuration(seconds=0.05),
                )
                t_map_base = _transform_to_matrix(tf_map_base)
            except TransformException:
                if not self._warned_no_map_tf:
                    self.get_logger().warn(
                        f'{self.map_frame} -> {self.target_frame} TF not yet available; '
                        'arena wall filter will activate once map TF locks.'
                    )
                    self._warned_no_map_tf = True

        result = detect_terrain_obstacles(pts_base, self.cfg, base_to_map=t_map_base)

        out_header = Header()
        out_header.stamp = msg.header.stamp
        out_header.frame_id = self.target_frame

        # Always publish full-rate obstacle cloud for Nav2 costmaps (local DDS).
        # Negative obstacles (craters) are optionally projected to positive Z AND
        # dilated outward (+0.08 m default, Iter-4 winning methodology) so Nav2's
        # 2D ObstacleLayer protects against loose-sand crater rim collapse.
        nav2_obs = result.obstacle_points
        if self.project_craters_z and result.crater_points.shape[0] > 0:
            crater_proj = result.crater_points.copy()
            crater_proj[:, 2] = self.crater_virtual_z
            if self.crater_dilation_m > 1e-3:
                d = self.crater_dilation_m
                offsets = np.array(
                    [[0.0, 0.0, 0.0], [d, 0.0, 0.0], [-d, 0.0, 0.0], [0.0, d, 0.0], [0.0, -d, 0.0]],
                    dtype=np.float32,
                )
                dilated = (crater_proj[:, None, :] + offsets[None, :, :]).reshape(-1, 3)
                crater_proj = voxel_downsample(dilated, self.cfg.voxel_size_m)
            if result.boulder_points.shape[0] > 0:
                nav2_obs = np.vstack([result.boulder_points, crater_proj])
            else:
                nav2_obs = crater_proj

        self.pub_obstacles.publish(_xyz_to_pointcloud2(nav2_obs, out_header))
        self.pub_boulders.publish(_xyz_to_pointcloud2(result.boulder_points, out_header))
        self.pub_craters.publish(_xyz_to_pointcloud2(result.crater_points, out_header))

        # Throttle RViz2 visualization streams to stay <= 4,000 Kbps over Wi-Fi
        now_s = self.get_clock().now().nanoseconds * 1e-9
        if (now_s - self._last_viz_time_s) >= self.viz_interval_s:
            self._last_viz_time_s = now_s
            viz_obs = voxel_downsample(result.obstacle_points, self.cfg.viz_voxel_size_m)
            viz_gnd = voxel_downsample(result.ground_points, self.cfg.viz_voxel_size_m * 1.5)
            self.pub_obstacles_viz.publish(_xyz_to_pointcloud2(viz_obs, out_header))
            self.pub_ground.publish(_xyz_to_pointcloud2(viz_gnd, out_header))
            self.pub_markers.publish(self._build_markers(result.clusters, out_header))

    def _build_markers(self, clusters: List[ObstacleCluster], header: Header) -> MarkerArray:
        ma = MarkerArray()
        clear_all = Marker()
        clear_all.header = header
        clear_all.action = Marker.DELETEALL
        ma.markers.append(clear_all)

        lifetime = Duration(
            sec=int(self.marker_lifetime_s),
            nanosec=int((self.marker_lifetime_s % 1.0) * 1e9),
        )

        for idx, cl in enumerate(clusters):
            m = Marker()
            m.header = header
            m.ns = 'cac_boulders' if cl.kind == 'boulder' else 'cac_craters'
            m.id = idx
            m.type = Marker.CYLINDER
            m.action = Marker.ADD
            m.pose.position.x = cl.center_x
            m.pose.position.y = cl.center_y
            m.pose.orientation.w = 1.0
            m.scale.x = cl.radius * 2.0
            m.scale.y = cl.radius * 2.0
            m.lifetime = lifetime

            if cl.kind == 'boulder':
                # Red cylinder for positive obstacle (boulder)
                h = max(abs(cl.height_or_depth), 0.16)
                m.pose.position.z = h * 0.5
                m.scale.z = h
                m.color.r, m.color.g, m.color.b, m.color.a = 0.92, 0.18, 0.15, 0.78
            else:
                # Blue disc/ring marker for negative obstacle (crater)
                m.pose.position.z = -0.02
                m.scale.z = 0.05
                m.color.r, m.color.g, m.color.b, m.color.a = 0.12, 0.45, 0.95, 0.80

            ma.markers.append(m)

            # Label above marker
            lbl = Marker()
            lbl.header = header
            lbl.ns = 'cac_obstacle_labels'
            lbl.id = 1000 + idx
            lbl.type = Marker.TEXT_VIEW_FACING
            lbl.action = Marker.ADD
            lbl.pose.position.x = cl.center_x
            lbl.pose.position.y = cl.center_y
            lbl.pose.position.z = 0.45 if cl.kind == 'boulder' else 0.25
            lbl.pose.orientation.w = 1.0
            lbl.scale.z = 0.16
            lbl.color.r, lbl.color.g, lbl.color.b, lbl.color.a = 1.0, 1.0, 1.0, 0.95
            lbl.text = f'{cl.kind.upper()} ({cl.height_or_depth:+.2f}m)'
            lbl.lifetime = lifetime
            ma.markers.append(lbl)

        return ma


def main(args=None) -> None:
    rclpy.init(args=args)
    node = TerrainObstacleDetector()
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
