"""
Pure-NumPy terrain obstacle detection core for CAC 2027 (Orbbec Gemini E).

Decoupled from rclpy so the exact same RANSAC ground-plane estimator, positive
(boulder) / negative (crater) classifier, depth drop-off lip detector, interior
arena wall filter, and connected-component clusterer can be unit-tested offline
without a ROS 2 runtime.
"""

from collections import deque
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple
import math

import numpy as np


@dataclass
class TerrainConfig:
    # Orbbec Gemini E reliable depth window (datasheet: 0.20 m - 2.50 m)
    min_range_m: float = 0.22
    max_range_m: float = 2.35
    voxel_size_m: float = 0.04
    max_points_processed: int = 12000

    # Ground-plane RANSAC (z = a*x + b*y + c in base_footprint frame)
    ransac_iterations: int = 80
    ransac_distance_threshold_m: float = 0.035
    ransac_min_inlier_ratio: float = 0.35
    ransac_max_slope_rad: float = 0.26
    ransac_seed: int = 42
    ground_candidate_min_z: float = -0.25
    ground_candidate_max_z: float = 0.15

    # Positive (boulder) and negative (crater) thresholds relative to ground plane
    boulder_min_height_m: float = 0.08
    boulder_max_height_m: float = 0.65
    crater_min_depth_m: float = 0.08
    crater_max_depth_m: float = 0.55
    crater_gradient_threshold_m: float = 0.07

    # Connected-component clustering
    cluster_cell_size_m: float = 0.08
    min_cluster_points: int = 6
    max_boulder_diameter_m: float = 0.90
    max_crater_diameter_m: float = 1.00

    # STRICT CAC 2027 RULE: strip arena walls (interior of 9.0 m x 5.0 m sand box)
    # Frame matches rover_config/config/arena/cac_arena.yaml: x in [0, 9], y in [-5, 0]
    enable_arena_wall_filter: bool = True
    arena_interior_x_min: float = 0.35
    arena_interior_x_max: float = 8.65
    arena_interior_y_min: float = -4.65
    arena_interior_y_max: float = -0.35

    # Self-filter bounding box in base_footprint frame (robot_dimensions.yaml + margin)
    self_filter_x_min: float = -0.74
    self_filter_x_max: float = 0.41
    self_filter_y_min: float = -0.42
    self_filter_y_max: float = 0.42

    viz_voxel_size_m: float = 0.07


@dataclass
class ObstacleCluster:
    kind: str                 # "boulder" or "crater"
    center_x: float
    center_y: float
    center_z: float
    radius: float
    height_or_depth: float
    num_points: int


@dataclass
class TerrainDetectionResult:
    plane: Tuple[float, float, float]  # (a, b, c) where z_ground = a*x + b*y + c
    ground_points: np.ndarray
    boulder_points: np.ndarray
    crater_points: np.ndarray
    obstacle_points: np.ndarray
    clusters: List[ObstacleCluster] = field(default_factory=list)
    wall_points_filtered: int = 0
    used_nominal_plane: bool = False


def voxel_downsample(points: np.ndarray, voxel_size: float) -> np.ndarray:
    """Fast pure-NumPy voxel grid downsampling (keeps first point per voxel)."""
    if points.shape[0] == 0 or voxel_size <= 0.0:
        return points
    coords = np.floor(points / voxel_size).astype(np.int64)
    # Encode 3D integer coordinates into unique keys using structured view
    keys = coords.view(np.dtype((np.void, coords.dtype.itemsize * 3))).ravel()
    _, unique_idx = np.unique(keys, return_index=True)
    return points[unique_idx]


def filter_arena_walls(
    points_base: np.ndarray,
    base_to_map: Optional[np.ndarray],
    cfg: TerrainConfig,
) -> Tuple[np.ndarray, int]:
    """
    Strip points that lie outside the interior arena bounds (perimeter walls).

    base_to_map is a 4x4 homogeneous transform T_map_base. If None, wall filtering
    cannot be applied in map frame and points are returned unchanged.
    """
    if not cfg.enable_arena_wall_filter or base_to_map is None or points_base.shape[0] == 0:
        return points_base, 0

    rot = base_to_map[:3, :3]
    trans = base_to_map[:3, 3]
    pts_map = points_base @ rot.T + trans

    inside = (
        (pts_map[:, 0] >= cfg.arena_interior_x_min)
        & (pts_map[:, 0] <= cfg.arena_interior_x_max)
        & (pts_map[:, 1] >= cfg.arena_interior_y_min)
        & (pts_map[:, 1] <= cfg.arena_interior_y_max)
    )
    filtered_count = int(np.sum(~inside))
    return points_base[inside], filtered_count


def estimate_ground_plane_ransac(
    points: np.ndarray,
    cfg: TerrainConfig,
) -> Tuple[Tuple[float, float, float], bool]:
    """
    Fit ground plane z = a*x + b*y + c using seeded RANSAC on near-ground points.

    Returns ((a, b, c), used_nominal_fallback).
    """
    nominal = (0.0, 0.0, 0.0)
    cand_mask = (
        (points[:, 2] >= cfg.ground_candidate_min_z)
        & (points[:, 2] <= cfg.ground_candidate_max_z)
    )
    cands = points[cand_mask]
    n = cands.shape[0]
    if n < 30:
        return nominal, True

    rng = np.random.default_rng(cfg.ransac_seed)
    max_tan = math.tan(cfg.ransac_max_slope_rad)
    best_inliers = 0
    best_plane = nominal
    best_mask = None

    xs = cands[:, 0]
    ys = cands[:, 1]
    zs = cands[:, 2]

    for _ in range(cfg.ransac_iterations):
        idx = rng.choice(n, size=3, replace=False)
        p0, p1, p2 = cands[idx[0]], cands[idx[1]], cands[idx[2]]
        normal = np.cross(p1 - p0, p2 - p0)
        nz = normal[2]
        if abs(nz) < 1e-6:
            continue
        if nz < 0.0:
            normal = -normal
            nz = -nz
        a = -normal[0] / nz
        b = -normal[1] / nz
        if math.hypot(a, b) > max_tan:
            continue
        c = p0[2] - a * p0[0] - b * p0[1]
        if abs(c) > 0.15:
            continue

        denom = math.sqrt(a * a + b * b + 1.0)
        dist = np.abs(zs - (a * xs + b * ys + c)) / denom
        inlier_mask = dist <= cfg.ransac_distance_threshold_m
        count = int(np.sum(inlier_mask))
        if count > best_inliers:
            best_inliers = count
            best_plane = (float(a), float(b), float(c))
            best_mask = inlier_mask

    if best_mask is None or (best_inliers / float(n)) < cfg.ransac_min_inlier_ratio:
        return nominal, True

    # Refine plane using ordinary least squares on best inliers
    inliers = cands[best_mask]
    design = np.column_stack([inliers[:, 0], inliers[:, 1], np.ones(inliers.shape[0])])
    coeffs, _, _, _ = np.linalg.lstsq(design, inliers[:, 2], rcond=None)
    a, b, c = float(coeffs[0]), float(coeffs[1]), float(coeffs[2])
    if math.hypot(a, b) > max_tan or abs(c) > 0.15:
        return nominal, True
    return (a, b, c), False


def detect_crater_gradient_lips(
    points: np.ndarray,
    heights: np.ndarray,
    cfg: TerrainConfig,
) -> np.ndarray:
    """
    Detect sudden negative elevation drop-offs (crater rims) on a coarse 2D height grid.

    Useful when the Gemini E sees only the near lip of a crater and the crater floor
    is partially self-occluded by the sand rim.
    """
    if points.shape[0] < 10:
        return np.zeros(points.shape[0], dtype=bool)

    cell = cfg.cluster_cell_size_m
    ix = np.floor(points[:, 0] / cell).astype(np.int32)
    iy = np.floor(points[:, 1] / cell).astype(np.int32)

    cell_min: Dict[Tuple[int, int], float] = {}
    for x, y, h in zip(ix.tolist(), iy.tolist(), heights.tolist()):
        key = (x, y)
        prev = cell_min.get(key)
        if prev is None or h < prev:
            cell_min[key] = h

    lip_cells = set()
    grad_thr = cfg.crater_gradient_threshold_m
    for (x, y), h_here in cell_min.items():
        if h_here >= -0.04:
            continue
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            h_nbr = cell_min.get((x + dx, y + dy))
            if h_nbr is not None and (h_nbr - h_here) >= grad_thr:
                lip_cells.add((x, y))
                break

    if not lip_cells:
        return np.zeros(points.shape[0], dtype=bool)

    return np.array([(x, y) in lip_cells for x, y in zip(ix.tolist(), iy.tolist())], dtype=bool)


def cluster_obstacles(
    points: np.ndarray,
    heights: np.ndarray,
    kind: str,
    cfg: TerrainConfig,
) -> Tuple[List[ObstacleCluster], np.ndarray]:
    """
    2D grid connected-component clustering (8-connectivity) for noise rejection
    and RViz bounding marker generation.
    """
    if points.shape[0] < cfg.min_cluster_points:
        return [], np.zeros((0, 3), dtype=np.float32)

    cell = cfg.cluster_cell_size_m
    ix = np.floor(points[:, 0] / cell).astype(np.int32)
    iy = np.floor(points[:, 1] / cell).astype(np.int32)

    grid: Dict[Tuple[int, int], List[int]] = {}
    for i, (cx, cy) in enumerate(zip(ix.tolist(), iy.tolist())):
        grid.setdefault((cx, cy), []).append(i)

    visited = set()
    clusters: List[ObstacleCluster] = []
    kept_indices: List[int] = []
    max_diam = cfg.max_boulder_diameter_m if kind == 'boulder' else cfg.max_crater_diameter_m

    neighbors = [
        (-1, -1), (-1, 0), (-1, 1),
        (0, -1),           (0, 1),
        (1, -1),  (1, 0),  (1, 1),
    ]

    for start_cell in grid.keys():
        if start_cell in visited:
            continue
        queue = deque([start_cell])
        visited.add(start_cell)
        comp_idx: List[int] = []
        while queue:
            c = queue.popleft()
            comp_idx.extend(grid[c])
            for dx, dy in neighbors:
                nbr = (c[0] + dx, c[1] + dy)
                if nbr in grid and nbr not in visited:
                    visited.add(nbr)
                    queue.append(nbr)

        if len(comp_idx) < cfg.min_cluster_points:
            continue

        cpts = points[comp_idx]
        ch = heights[comp_idx]
        cx = float(np.mean(cpts[:, 0]))
        cy = float(np.mean(cpts[:, 1]))
        cz = float(np.mean(cpts[:, 2]))
        span_x = float(np.max(cpts[:, 0]) - np.min(cpts[:, 0]))
        span_y = float(np.max(cpts[:, 1]) - np.min(cpts[:, 1]))
        diam = max(span_x, span_y, 0.12)
        if diam > max_diam:
            # Split/ignore long wall-like artifact that somehow escaped bounds filter
            continue
        metric = float(np.max(ch)) if kind == 'boulder' else float(np.min(ch))
        clusters.append(
            ObstacleCluster(
                kind=kind,
                center_x=cx,
                center_y=cy,
                center_z=cz,
                radius=max(diam * 0.5, 0.12),
                height_or_depth=metric,
                num_points=len(comp_idx),
            )
        )
        kept_indices.extend(comp_idx)

    if not kept_indices:
        return clusters, np.zeros((0, 3), dtype=np.float32)
    return clusters, points[kept_indices].astype(np.float32)


def detect_terrain_obstacles(
    points_base: np.ndarray,
    cfg: TerrainConfig,
    base_to_map: Optional[np.ndarray] = None,
) -> TerrainDetectionResult:
    """
    Full pipeline:
      1) Finite / range / self-filter (matched to Gemini E 0.22-2.35 m)
      2) Voxel downsample
      3) Interior arena wall filter (strict CAC 2027 compliance)
      4) RANSAC ground plane fit
      5) Boulder (> +8 cm) & crater (< -8 cm or drop-off lip) classification
      6) Connected-component clustering
    """
    empty = np.zeros((0, 3), dtype=np.float32)
    if points_base.shape[0] == 0:
        return TerrainDetectionResult((0.0, 0.0, 0.0), empty, empty, empty, empty, [], 0, True)

    pts = np.asarray(points_base, dtype=np.float32)
    finite_mask = np.all(np.isfinite(pts), axis=1)
    pts = pts[finite_mask]
    if pts.shape[0] == 0:
        return TerrainDetectionResult((0.0, 0.0, 0.0), empty, empty, empty, empty, [], 0, True)

    # Filter forward range (Gemini E reliable range)
    ranges = np.linalg.norm(pts, axis=1)
    range_mask = (ranges >= cfg.min_range_m) & (ranges <= cfg.max_range_m) & (pts[:, 0] > 0.05)
    pts = pts[range_mask]

    # Remove points on rover chassis itself
    on_self = (
        (pts[:, 0] >= cfg.self_filter_x_min)
        & (pts[:, 0] <= cfg.self_filter_x_max)
        & (pts[:, 1] >= cfg.self_filter_y_min)
        & (pts[:, 1] <= cfg.self_filter_y_max)
    )
    pts = pts[~on_self]

    # Downsample for predictable Jetson / Pi 5 compute
    pts = voxel_downsample(pts, cfg.voxel_size_m)
    if pts.shape[0] > cfg.max_points_processed:
        step = max(1, pts.shape[0] // cfg.max_points_processed)
        pts = pts[::step]

    # Strict CAC 2027 rule: reject arena wall returns
    pts, wall_filtered = filter_arena_walls(pts, base_to_map, cfg)
    if pts.shape[0] == 0:
        return TerrainDetectionResult((0.0, 0.0, 0.0), empty, empty, empty, empty, [], wall_filtered, True)

    # Estimate local sand ground plane
    plane, used_nominal = estimate_ground_plane_ransac(pts, cfg)
    a, b, c = plane
    z_ground = a * pts[:, 0] + b * pts[:, 1] + c
    heights = pts[:, 2] - z_ground

    ground_mask = (heights >= -cfg.crater_min_depth_m) & (heights <= cfg.boulder_min_height_m)
    boulder_mask = (heights > cfg.boulder_min_height_m) & (heights <= cfg.boulder_max_height_m)
    crater_depth_mask = (heights < -cfg.crater_min_depth_m) & (heights >= -cfg.crater_max_depth_m)
    crater_lip_mask = detect_crater_gradient_lips(pts, heights, cfg)
    crater_mask = (crater_depth_mask | crater_lip_mask) & (~boulder_mask)

    boulder_clusters, boulder_pts = cluster_obstacles(
        pts[boulder_mask], heights[boulder_mask], 'boulder', cfg
    )
    crater_clusters, crater_pts = cluster_obstacles(
        pts[crater_mask], heights[crater_mask], 'crater', cfg
    )

    if boulder_pts.shape[0] > 0 and crater_pts.shape[0] > 0:
        obstacle_pts = np.vstack([boulder_pts, crater_pts])
    elif boulder_pts.shape[0] > 0:
        obstacle_pts = boulder_pts
    elif crater_pts.shape[0] > 0:
        obstacle_pts = crater_pts
    else:
        obstacle_pts = empty

    return TerrainDetectionResult(
        plane=plane,
        ground_points=pts[ground_mask].astype(np.float32),
        boulder_points=boulder_pts,
        crater_points=crater_pts,
        obstacle_points=obstacle_pts,
        clusters=boulder_clusters + crater_clusters,
        wall_points_filtered=wall_filtered,
        used_nominal_plane=used_nominal,
    )
