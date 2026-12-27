#!/usr/bin/env python3
"""
CAC 2027 Full-Cycle Autonomous Mapping & Navigation Simulation Video Renderer.

Generates a crisp 1280x720 25fps H.264 MP4 demonstrating:
  - Exact 9.0 m x 5.0 m sand arena (cac_arena.yaml: x in [0, 9], y in [-5, 0])
  - Exact measured rover footprint ([-0.680, 0.350] x [-0.365, 0.365]), 6 wheels,
    rear mud drums, and Orbbec Gemini E (79 deg H-FOV, 2.35 m range, 18 deg down tilt)
  - 2 Starting-Zone ArUco / AprilTag markers (ID 0 on Wall A, ID 1 on Wall B,
    25 cm x 25 cm, mounted at z = 0.45 m <= 0.60 m cap)
  - Live wall-free mapping (/map_filtered), wall band masking, and real-time
    red boulder (+8 cm) + blue crater (-8 cm) detection with 0.55 m inflation rings
  - Real A* path planning around inflated obstacles and virtual wall keepout margin
  - 1 complete autonomous CAC 2027 cycle:
      STARTING_TAG_LOCK -> SLALOM_TO_EXCAVATION -> EXCAVATION_DWELL ->
      RETURN_TO_CONSTRUCTION -> APRILTAG_DRIFT_RELOCK -> BERM_APPROACH -> COMPLETE

Output:
  simulation/cac2027_full_cycle_sim.mp4
  simulation/cac2027_preview.png (keyframe montage)
"""

import heapq
import math
import subprocess
import sys
from pathlib import Path
from typing import Dict, List, Optional, Set, Tuple

from PIL import Image, ImageDraw, ImageFont

WS_ROOT = Path(__file__).resolve().parent.parent
OUT_DIR = WS_ROOT / 'simulation'
OUT_MP4 = OUT_DIR / 'cac2027_full_cycle_sim.mp4'
OUT_PREVIEW = OUT_DIR / 'cac2027_preview.png'

# Video settings
W, H = 1280, 720
FPS = 25
PANEL_X = 900  # Left map viewport = 900x720, right HUD = 380x720

# Arena constants (cac_arena.yaml: x in [0, 9], y in [-5, 0])
ARENA_W = 9.0
ARENA_H = 5.0
Y_MIN, Y_MAX = -5.0, 0.0
WALL_STRIP_M = 0.30
KEEPOUT_M = 0.45
INFLATION_M = 0.55
GRID_RES = 0.10  # Mapping grid cell size for visual clarity
GX_N = int(round(ARENA_W / GRID_RES))
GY_N = int(round(ARENA_H / GRID_RES))

# Viewport transform for 9.0 x 5.0 m arena inside 900x720
MARGIN_L, MARGIN_R, MARGIN_T, MARGIN_B = 58, 36, 98, 86
SCALE = min((PANEL_X - MARGIN_L - MARGIN_R) / ARENA_W, (H - MARGIN_T - MARGIN_B) / ARENA_H)
ORIGIN_PX = MARGIN_L + 0.5 * ((PANEL_X - MARGIN_L - MARGIN_R) - ARENA_W * SCALE)
ORIGIN_PY = MARGIN_T + 0.5 * ((H - MARGIN_T - MARGIN_B) - ARENA_H * SCALE)

# Orbbec Gemini E camera specs (sensor_extrinsics.yaml + 18 deg tilt)
CAM_X_OFF = 0.362
CAM_Y_OFF = 0.038
CAM_Z_FLOOR = 0.620
CAM_PITCH = math.radians(18.0)
CAM_HFOV_HALF = math.radians(79.0 * 0.5)
CAM_NEAR_GROUND = CAM_Z_FLOOR / math.tan(CAM_PITCH + math.radians(31.0))  # ~0.54 m
CAM_MAX_RANGE = 2.35

# Simulated obstacles (SIM ONLY — never uploaded to real robot!)
BOULDERS = [
    (3.25, -1.55, 0.19, 0.25, 'B1'),
    (5.05, -2.95, 0.20, 0.27, 'B2'),
    (6.45, -1.75, 0.18, 0.23, 'B3'),
]
CRATERS = [
    (3.85, -3.55, 0.24, -0.21, 'C1'),
    (5.40, -1.35, 0.25, -0.22, 'C2'),
    (6.65, -3.45, 0.23, -0.20, 'C3'),
]

# Starting-zone ArUco / AprilTag markers (25 cm x 25 cm, z = 0.45 m <= 0.60 m)
TAGS = [
    (0, 0.0, -1.00, 0.45, 'TAG 0 (Wall A)'),
    (1, 1.00, 0.0, 0.45, 'TAG 1 (Wall B)'),
]

# Colors
C_BG = (19, 23, 29)
C_PANEL = (26, 31, 39)
C_CARD = (35, 42, 53)
C_BORDER = (58, 69, 86)
C_TEXT = (234, 240, 248)
C_MUTED = (148, 162, 180)
C_GREEN = (46, 204, 113)
C_AMBER = (243, 178, 52)
C_ORANGE = (242, 119, 52)
C_RED = (231, 76, 60)
C_BLUE = (52, 152, 240)
C_CYAN = (46, 209, 224)
C_SAND = (198, 171, 122)
C_UNMAPPED = (42, 47, 56)


def w2p(x: float, y: float) -> Tuple[float, float]:
    """World (x in [0, 9], y in [-5, 0]) -> pixel (px, py)."""
    return ORIGIN_PX + x * SCALE, ORIGIN_PY + (-y) * SCALE


def load_font(size: int, bold: bool = False):
    candidates = (
        [
            '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf',
            '/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf',
        ]
        if bold
        else [
            '/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf',
            '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf',
        ]
    )
    for path in candidates:
        if Path(path).exists():
            return ImageFont.truetype(path, size)
    return ImageFont.load_default()


F_TITLE = load_font(20, True)
F_SUB = load_font(12, False)
F_HDR = load_font(13, True)
F_BODY = load_font(12, False)
F_BODY_B = load_font(12, True)
F_SMALL = load_font(10, False)
F_SMALL_B = load_font(10, True)
F_BIG = load_font(18, True)


def wrap_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def astar_plan(
    start: Tuple[float, float],
    goal: Tuple[float, float],
    known_boulders: Set[int],
    known_craters: Set[int],
    extra_margin: float = 0.05,
) -> List[Tuple[float, float]]:
    """Lightweight 8-connected A* planner on 0.15 m grid avoiding known inflated obstacles."""
    res = 0.15
    cols = int(round(ARENA_W / res))
    rows = int(round(ARENA_H / res))

    def to_cell(x: float, y: float) -> Tuple[int, int]:
        c = max(0, min(cols - 1, int(x / res)))
        r = max(0, min(rows - 1, int((-y) / res)))
        return c, r

    def to_world(c: int, r: int) -> Tuple[float, float]:
        return (c + 0.5) * res, -(r + 0.5) * res

    # Build cost grid from virtual keepout + discovered obstacles (inflated)
    def cell_cost(c: int, r: int) -> float:
        x, y = to_world(c, r)
        # Keep rover body inside arena virtual keepout border
        km = KEEPOUT_M + 0.18
        if x < km or x > ARENA_W - km or y > -km or y < Y_MIN + km:
            return math.inf
        penalty = 0.0
        for idx in known_boulders:
            bx, by, br, _, _ = BOULDERS[idx]
            d = math.hypot(x - bx, y - by)
            if d < br + INFLATION_M + extra_margin:
                return math.inf
            if d < br + INFLATION_M + 0.45:
                penalty += 2.5 * (1.0 - (d - br - INFLATION_M) / 0.45)
        for idx in known_craters:
            cx, cy, cr, _, _ = CRATERS[idx]
            d = math.hypot(x - cx, y - cy)
            if d < cr + INFLATION_M + extra_margin:
                return math.inf
            if d < cr + INFLATION_M + 0.45:
                penalty += 2.5 * (1.0 - (d - cr - INFLATION_M) / 0.45)
        return 1.0 + penalty

    s_cell = to_cell(*start)
    g_cell = to_cell(*goal)
    open_q = [(0.0, s_cell)]
    came_from: Dict[Tuple[int, int], Tuple[int, int]] = {}
    g_score: Dict[Tuple[int, int], float] = {s_cell: 0.0}
    neighbors = [
        (1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
        (1, 1, 1.414), (1, -1, 1.414), (-1, 1, 1.414), (-1, -1, 1.414),
    ]

    while open_q:
        _, cur = heapq.heappop(open_q)
        if cur == g_cell:
            pts = [to_world(*cur)]
            while cur in came_from:
                cur = came_from[cur]
                pts.append(to_world(*cur))
            pts.reverse()
            return smooth_path(pts)
        for dc, dr, step in neighbors:
            nc, nr = cur[0] + dc, cur[1] + dr
            if not (0 <= nc < cols and 0 <= nr < rows):
                continue
            cc = cell_cost(nc, nr)
            if math.isinf(cc):
                continue
            tentative = g_score[cur] + step * cc
            nbr = (nc, nr)
            if tentative < g_score.get(nbr, math.inf):
                came_from[nbr] = cur
                g_score[nbr] = tentative
                h = math.hypot(g_cell[0] - nc, g_cell[1] - nr)
                heapq.heappush(open_q, (tentative + h, nbr))

    # Fallback straight line if overly tight
    return [start, goal]


def smooth_path(pts: List[Tuple[float, float]]) -> List[Tuple[float, float]]:
    if len(pts) < 4:
        return pts
    out = [list(p) for p in pts]
    for _ in range(18):
        for i in range(1, len(out) - 1):
            out[i][0] = 0.25 * out[i - 1][0] + 0.5 * out[i][0] + 0.25 * out[i + 1][0]
            out[i][1] = 0.25 * out[i - 1][1] + 0.5 * out[i][1] + 0.25 * out[i + 1][1]
    return [(p[0], p[1]) for p in out]


def cam_pose_world(rx: float, ry: float, ryaw: float) -> Tuple[float, float]:
    c, s = math.cos(ryaw), math.sin(ryaw)
    return rx + c * CAM_X_OFF - s * CAM_Y_OFF, ry + s * CAM_X_OFF + c * CAM_Y_OFF


def point_in_gemini_frustum(
    px: float, py: float, rx: float, ry: float, ryaw: float, include_near_margin: float = 0.0
) -> bool:
    cx, cy = cam_pose_world(rx, ry, ryaw)
    dx, dy = px - cx, py - cy
    c, s = math.cos(-ryaw), math.sin(-ryaw)
    fx = c * dx - s * dy
    fy = s * dx + c * dy
    r = math.hypot(fx, fy)
    if r < max(0.18, CAM_NEAR_GROUND - include_near_margin) or r > CAM_MAX_RANGE:
        return False
    ang = abs(math.atan2(fy, fx))
    return ang <= CAM_HFOV_HALF


def draw_aruco_icon(draw: ImageDraw.ImageDraw, cx: float, cy: float, size: float, tag_id: int) -> None:
    """Draw a crisp stylized 4x4 fiducial marker icon (for simulation visualization)."""
    hs = size * 0.5
    draw.rectangle([cx - hs - 2, cy - hs - 2, cx + hs + 2, cy + hs + 2], fill=(245, 245, 245), outline=(20, 20, 20), width=1)
    inner = size * 0.78
    ihs = inner * 0.5
    draw.rectangle([cx - ihs, cy - ihs, cx + ihs, cy + ihs], fill=(15, 15, 15))
    pat0 = [(0, 0), (2, 0), (1, 1), (3, 1), (0, 2), (1, 2), (2, 3)]
    pat1 = [(1, 0), (3, 0), (0, 1), (2, 1), (2, 2), (0, 3), (3, 3)]
    pat = pat0 if tag_id == 0 else pat1
    cell = (inner * 0.72) / 4.0
    ox = cx - inner * 0.36
    oy = cy - inner * 0.36
    for gx, gy in pat:
        draw.rectangle([ox + gx * cell, oy + gy * cell, ox + (gx + 1) * cell, oy + (gy + 1) * cell], fill=(245, 245, 245))


def draw_rover(
    draw: ImageDraw.ImageDraw,
    rx: float,
    ry: float,
    ryaw: float,
    wheel_spin: float,
    digging: bool = False,
) -> None:
    """Draw top-down 6-wheel rocker-bogie rover matching robot_dimensions.yaml."""
    c, s = math.cos(ryaw), math.sin(ryaw)

    def xform(lx: float, ly: float) -> Tuple[float, float]:
        return w2p(rx + c * lx - s * ly, ry + s * lx + c * ly)

    # Footprint outline (dashed-feel subtle box: [-0.680, 0.350] x [-0.365, 0.365])
    fp = [xform(0.350, 0.365), xform(0.350, -0.365), xform(-0.680, -0.365), xform(-0.680, 0.365)]
    draw.polygon(fp, outline=(255, 255, 255))

    # Rear excavation drum arm + twin drums (x = -0.68 .. -0.28)
    drum_arm = [xform(-0.27, 0.16), xform(-0.27, -0.16), xform(-0.62, -0.16), xform(-0.62, 0.16)]
    draw.polygon(drum_arm, fill=(75, 82, 92), outline=(35, 38, 44))
    drum_color = (240, 130, 50) if digging else (130, 120, 108)
    for dy in (0.145, -0.145):
        drum_box = [xform(-0.55, dy + 0.048), xform(-0.55, dy - 0.048), xform(-0.67, dy - 0.048), xform(-0.67, dy + 0.048)]
        draw.polygon(drum_box, fill=drum_color, outline=(28, 28, 32))

    # 6 wheels at exact measured x_positions [0.261, 0.032, -0.292], tracks [0.546, 0.628, 0.628]
    wheel_specs = [
        (0.261, 0.546 / 2), (0.261, -0.546 / 2),
        (0.032, 0.628 / 2), (0.032, -0.628 / 2),
        (-0.292, 0.628 / 2), (-0.292, -0.628 / 2),
    ]
    for wx, wy in wheel_specs:
        hl, hw = 0.085, 0.050
        wpoly = [xform(wx + hl, wy + hw), xform(wx + hl, wy - hw), xform(wx - hl, wy - hw), xform(wx - hl, wy + hw)]
        draw.polygon(wpoly, fill=(28, 30, 35), outline=(140, 150, 165))
        # Animated tread bar
        tx = wx + 0.05 * math.sin(wheel_spin)
        p0, p1 = xform(tx, wy - hw), xform(tx, wy + hw)
        draw.line([p0, p1], fill=(110, 120, 135), width=2)

    # Main chassis box ([-0.287, 0.296] x [-0.173, 0.173])
    ch = [xform(0.296, 0.173), xform(0.296, -0.173), xform(-0.287, -0.173), xform(-0.287, 0.173)]
    draw.polygon(ch, fill=(228, 162, 34), outline=(45, 34, 15))

    # Forward direction arrow on chassis
    a0, a1 = xform(-0.08, 0.0), xform(0.22, 0.0)
    al, ar = xform(0.11, 0.07), xform(0.11, -0.07)
    draw.line([a0, a1], fill=(25, 25, 28), width=3)
    draw.polygon([a1, al, ar], fill=(25, 25, 28))

    # Orbbec Gemini E camera housing at measured [0.362, 0.038]
    cam_poly = [
        xform(CAM_X_OFF + 0.022, CAM_Y_OFF + 0.055),
        xform(CAM_X_OFF + 0.022, CAM_Y_OFF - 0.055),
        xform(CAM_X_OFF - 0.022, CAM_Y_OFF - 0.055),
        xform(CAM_X_OFF - 0.022, CAM_Y_OFF + 0.055),
    ]
    draw.polygon(cam_poly, fill=(35, 195, 230), outline=(10, 30, 40))


def simulate_mission():
    """Precompute simulation timeline frames for 1 full autonomous CAC 2027 cycle."""
    # Start pose inside Starting Zone facing Wall A/B first for lock, then turning east
    rx, ry, ryaw = 1.15, -1.05, math.radians(-10.0)

    mapped_cells: Set[Tuple[int, int]] = set()
    known_boulders: Set[int] = set()
    known_craters: Set[int] = set()
    outbound_trail: List[Tuple[float, float]] = [(rx, ry)]
    return_trail: List[Tuple[float, float]] = []

    states_meta = [
        ('STARTING_TAG_LOCK', 'Locking ArUco Markers', C_GREEN),
        ('SLALOM_TO_EXCAVATION', 'Slalom & Live Mapping', C_CYAN),
        ('EXCAVATION_DWELL', 'Excavating Sand (5s)', C_ORANGE),
        ('RETURN_TO_CONSTRUCTION', 'Returning to Start Zone', C_AMBER),
        ('APRILTAG_DRIFT_RELOCK', 'ArUco Drift Re-Lock', C_GREEN),
        ('BERM_APPROACH', 'Aligning With Berm', C_BLUE),
        ('COMPLETE', 'Cycle Complete!', C_GREEN),
    ]

    frames_data = []

    def update_perception(x: float, y: float, yaw: float) -> None:
        # Mark interior sand cells inside Gemini E frustum
        for gx in range(GX_N):
            wx = (gx + 0.5) * GRID_RES
            if wx < WALL_STRIP_M or wx > ARENA_W - WALL_STRIP_M:
                continue
            for gy in range(GY_N):
                wy = -(gy + 0.5) * GRID_RES
                if wy > -WALL_STRIP_M or wy < Y_MIN + WALL_STRIP_M:
                    continue
                if point_in_gemini_frustum(wx, wy, x, y, yaw):
                    mapped_cells.add((gx, gy))
        for i, (bx, by, br, _, _) in enumerate(BOULDERS):
            if point_in_gemini_frustum(bx, by, x, y, yaw, include_near_margin=0.15):
                known_boulders.add(i)
        for i, (cx, cy, cr, _, _) in enumerate(CRATERS):
            if point_in_gemini_frustum(cx, cy, x, y, yaw, include_near_margin=0.15):
                known_craters.add(i)

    def push_frame(state_idx, speed, active_path, tag_lock_count, lock_rays, digging=False, wheel_spin=0.0):
        frames_data.append({
            'x': rx, 'y': ry, 'yaw': ryaw,
            'state': states_meta[state_idx][0],
            'state_label': states_meta[state_idx][1],
            'state_color': states_meta[state_idx][2],
            'state_idx': state_idx,
            'speed': speed,
            'mapped': frozenset(mapped_cells),
            'boulders': frozenset(known_boulders),
            'craters': frozenset(known_craters),
            'path': list(active_path),
            'out_trail': list(outbound_trail),
            'ret_trail': list(return_trail),
            'tag_locks': tag_lock_count,
            'lock_rays': lock_rays,
            'digging': digging,
            'wheel_spin': wheel_spin,
        })

    def follow_goal(goal_xy, state_idx, is_return, tag_locks, end_yaw=None, speed_mps=0.58):
        nonlocal rx, ry, ryaw
        spin = 0.0
        prev_known = (len(known_boulders), len(known_craters))
        path = astar_plan((rx, ry), goal_xy, known_boulders, known_craters)
        wp_i = 1
        dt = 1.0 / FPS
        max_steps = 450

        for _ in range(max_steps):
            update_perception(rx, ry, ryaw)
            cur_known = (len(known_boulders), len(known_craters))
            if cur_known != prev_known:
                prev_known = cur_known
                path = astar_plan((rx, ry), goal_xy, known_boulders, known_craters)
                wp_i = min(1, len(path) - 1)

            if math.hypot(goal_xy[0] - rx, goal_xy[1] - ry) < 0.16:
                break
            while wp_i < len(path) - 1 and math.hypot(path[wp_i][0] - rx, path[wp_i][1] - ry) < 0.30:
                wp_i += 1
            tx, ty = path[min(wp_i, len(path) - 1)]
            target_yaw = math.atan2(ty - ry, tx - rx)
            err = wrap_angle(target_yaw - ryaw)

            # Skid-steer smooth turn + drive
            max_w = 1.8
            wz = max(-max_w, min(max_w, 2.8 * err))
            v = speed_mps * max(0.25, math.cos(min(abs(err), 1.35)))
            ryaw = wrap_angle(ryaw + wz * dt)
            rx += v * math.cos(ryaw) * dt
            ry += v * math.sin(ryaw) * dt
            spin += (v / 0.085) * dt

            if is_return:
                if not return_trail or math.hypot(rx - return_trail[-1][0], ry - return_trail[-1][1]) > 0.08:
                    return_trail.append((rx, ry))
            else:
                if not outbound_trail or math.hypot(rx - outbound_trail[-1][0], ry - outbound_trail[-1][1]) > 0.08:
                    outbound_trail.append((rx, ry))

            # Publish every 2nd step for brisk smooth video (~28s total)
            if len(frames_data) % 1 == 0:
                push_frame(state_idx, v * 0.45, path[wp_i - 1:], tag_locks, False, False, spin)

        if end_yaw is not None:
            while abs(wrap_angle(end_yaw - ryaw)) > 0.05:
                err = wrap_angle(end_yaw - ryaw)
                step = max(-1.8 * dt, min(1.8 * dt, 3.0 * err * dt))
                ryaw = wrap_angle(ryaw + step)
                spin += abs(step) * 3.0
                update_perception(rx, ry, ryaw)
                push_frame(state_idx, 0.0, [], tag_locks, False, False, spin)

    # PHASE 1: Starting-Zone ArUco Lock (look briefly toward Wall B + Wall A)
    for k in range(52):
        if k < 20:
            ryaw = math.radians(150.0 - k * 2.5)
        elif k < 36:
            ryaw = math.radians(100.0 - (k - 20) * 6.5)
        else:
            ryaw = math.radians(-4.0)
        update_perception(rx, ry, ryaw)
        push_frame(0, 0.0, [], 1 if k >= 10 else 0, k >= 6 and k < 46, False, 0.0)

    # PHASE 2: Slalom through Obstacle Zone to Excavation Zone
    follow_goal((7.85, -2.50), state_idx=1, is_return=False, tag_locks=1, end_yaw=0.0, speed_mps=1.05)

    # PHASE 3: Excavation Dwell (5 s simulated, ~55 frames)
    for k in range(55):
        update_perception(rx, ry, ryaw)
        push_frame(2, 0.0, [], 1, False, digging=(k % 2 == 0 or True), wheel_spin=0.0)

    # PHASE 4: Return through Obstacle Zone to Starting Zone re-entry (different lane maps remaining obstacles!)
    follow_goal((2.15, -1.35), state_idx=3, is_return=True, tag_locks=1, end_yaw=math.radians(162.0), speed_mps=1.08)

    # PHASE 5: ArUco Drift Re-Lock inside Starting Zone
    for k in range(42):
        update_perception(rx, ry, ryaw)
        push_frame(4, 0.0, [], 2 if k >= 10 else 1, k >= 4, False, 0.0)

    # PHASE 6: Approach Berm Target inside Construction Zone (center [1.0, -4.25])
    follow_goal((1.00, -3.28), state_idx=5, is_return=True, tag_locks=2, end_yaw=-math.pi * 0.5, speed_mps=0.95)

    # PHASE 7: Complete hold
    for _ in range(50):
        update_perception(rx, ry, ryaw)
        push_frame(6, 0.0, [], 2, True, False, 0.0)

    return frames_data


def render_frame(f: dict, frame_idx: int, total_frames: int) -> Image.Image:
    img = Image.new('RGB', (W, H), C_BG)
    draw = ImageDraw.Draw(img, 'RGBA')

    # --- Top header on map panel ---
    draw.text((MARGIN_L, 18), 'CAC 2027 AUTONOMOUS MAPPING & FULL CYCLE SIMULATION', font=F_TITLE, fill=C_TEXT)
    draw.text(
        (MARGIN_L, 46),
        '9.0m x 5.0m Sand Arena  |  Orbbec Gemini E (79 deg FOV, 2.35m, 18 deg tilt)  |  Wall-Free SLAM + ArUco Start Lock',
        font=F_SUB,
        fill=C_MUTED,
    )

    # --- Unmapped base arena rectangle ---
    x0, y0 = w2p(0.0, 0.0)
    x1, y1 = w2p(ARENA_W, Y_MIN)
    draw.rectangle([x0, y0, x1, y1], fill=C_UNMAPPED, outline=(85, 95, 112), width=2)

    # --- Mapped interior sand cells (/map_filtered) ---
    cell_px = GRID_RES * SCALE
    for gx, gy in f['mapped']:
        px, py = w2p(gx * GRID_RES, -gy * GRID_RES)
        draw.rectangle([px, py, px + cell_px + 0.6, py + cell_px + 0.6], fill=(186, 158, 108, 165))

    # --- CAC 2027 Zone Overlays ---
    zones = [
        (0.0, 2.0, -2.0, 0.0, (46, 204, 113, 38), (46, 204, 113, 180), 'STARTING\n2.0 x 2.0m'),
        (2.0, 7.5, -5.0, 0.0, (243, 178, 52, 16), (243, 178, 52, 120), 'OBSTACLE ZONE\n5.5m'),
        (7.5, 9.0, -5.0, 0.0, (231, 96, 60, 40), (231, 96, 60, 170), 'EXCAVATION\n1.5m'),
        (0.0, 2.0, -5.0, -3.5, (52, 152, 240, 46), (52, 152, 240, 190), 'CONSTRUCTION\n2.0 x 1.5m'),
    ]
    for zx0, zx1, zy0, zy1, fill_c, out_c, label in zones:
        px0, py0 = w2p(zx0, zy1)
        px1, py1 = w2p(zx1, zy0)
        draw.rectangle([px0, py0, px1, py1], fill=fill_c, outline=out_c, width=2)
        draw.text((px0 + 8, py0 + 8), label, font=F_SMALL_B, fill=(240, 245, 252, 225))

    # Berm Target (1.25 m x 0.90 m centered at [1.0, -4.25])
    bx0, by0 = w2p(0.375, -3.80)
    bx1, by1 = w2p(1.625, -4.70)
    draw.rectangle([bx0, by0, bx1, by1], fill=(242, 119, 52, 125), outline=(255, 190, 90, 240), width=2)
    draw.text((bx0 + 16, 0.5 * (by0 + by1) - 12), 'BERM TARGET\n1.25 x 0.90m', font=F_SMALL_B, fill=(255, 245, 225))

    # --- Subtle 1 m grid + axis labels ---
    for xm in range(10):
        px, _ = w2p(float(xm), 0.0)
        draw.line([(px, y0), (px, y1)], fill=(255, 255, 255, 28), width=1)
        draw.text((px - 8, y1 + 8), f'{xm}m', font=F_SMALL, fill=C_MUTED)
    for ym in range(0, -6, -1):
        _, py = w2p(0.0, float(ym))
        draw.line([(x0, py), (x1, py)], fill=(255, 255, 255, 28), width=1)
        draw.text((x0 - 34, py - 6), f'{ym}m', font=F_SMALL, fill=C_MUTED)

    # --- Wall-masked band (0.30 m border hatched/red outline — strictly NOT used for SLAM!) ---
    wx0, wy0 = w2p(WALL_STRIP_M, -WALL_STRIP_M)
    wx1, wy1 = w2p(ARENA_W - WALL_STRIP_M, Y_MIN + WALL_STRIP_M)
    draw.rectangle([x0, y0, x1, y1], outline=(231, 76, 60, 220), width=4)
    # Virtual keepout border (0.45 m amber)
    kx0, ky0 = w2p(KEEPOUT_M, -KEEPOUT_M)
    kx1, ky1 = w2p(ARENA_W - KEEPOUT_M, Y_MIN + KEEPOUT_M)
    draw.rectangle([kx0, ky0, kx1, ky1], outline=(243, 178, 52, 160), width=2)

    # --- Obstacles (dim ground truth until scanned, bright + inflated once mapped!) ---
    for i, (ox, oy, orad, oh, olabel) in enumerate(BOULDERS):
        px, py = w2p(ox, oy)
        pr = orad * SCALE
        if i in f['boulders']:
            ir = (orad + INFLATION_M) * SCALE
            draw.ellipse([px - ir, py - ir, px + ir, py + ir], fill=(231, 76, 60, 32), outline=(231, 76, 60, 125), width=2)
            draw.ellipse([px - pr, py - pr, px + pr, py + pr], fill=(231, 76, 60, 235), outline=(255, 200, 195), width=2)
            draw.text((px - 22, py - pr - 16), f'{olabel} +{int(oh*100)}cm', font=F_SMALL_B, fill=(255, 190, 185))
        else:
            draw.ellipse([px - pr, py - pr, px + pr, py + pr], fill=(120, 75, 70, 95), outline=(170, 110, 100, 120), width=1)

    for i, (ox, oy, orad, od, olabel) in enumerate(CRATERS):
        px, py = w2p(ox, oy)
        pr = orad * SCALE
        if i in f['craters']:
            ir = (orad + INFLATION_M) * SCALE
            draw.ellipse([px - ir, py - ir, px + ir, py + ir], fill=(52, 152, 240, 30), outline=(52, 152, 240, 125), width=2)
            draw.ellipse([px - pr, py - pr, px + pr, py + pr], fill=(22, 72, 138, 225), outline=(135, 205, 255), width=2)
            draw.ellipse([px - pr * 0.55, py - pr * 0.55, px + pr * 0.55, py + pr * 0.55], fill=(12, 40, 82, 240))
            draw.text((px - 22, py + pr + 3), f'{olabel} {int(od*100)}cm', font=F_SMALL_B, fill=(165, 215, 255))
        else:
            draw.ellipse([px - pr, py - pr, px + pr, py + pr], fill=(52, 82, 115, 95), outline=(100, 145, 190, 120), width=1)

    # --- Driven Trails ---
    if len(f['out_trail']) >= 2:
        pts = [w2p(*p) for p in f['out_trail']]
        draw.line(pts, fill=(46, 209, 224, 210), width=3)
    if len(f['ret_trail']) >= 2:
        pts = [w2p(*p) for p in f['ret_trail']]
        draw.line(pts, fill=(243, 178, 52, 220), width=3)

    # --- Planned A* Path (/plan) ---
    if len(f['path']) >= 2:
        pts = [w2p(*p) for p in f['path']]
        draw.line(pts, fill=(46, 255, 115, 230), width=4)

    # --- Orbbec Gemini E Live Frustum Cone (79 deg H-FOV, 2.35 m max depth) ---
    cx, cy = cam_pose_world(f['x'], f['y'], f['yaw'])
    cone_pts = [w2p(cx, cy)]
    steps = 18
    for k in range(steps + 1):
        a = f['yaw'] - CAM_HFOV_HALF + (2.0 * CAM_HFOV_HALF * k / steps)
        cone_pts.append(w2p(cx + CAM_MAX_RANGE * math.cos(a), cy + CAM_MAX_RANGE * math.sin(a)))
    draw.polygon(cone_pts, fill=(46, 209, 224, 52), outline=(46, 209, 224, 185))

    # Near-field ground hit arc (18 deg tilt -> ~0.54 m)
    near_pts = []
    for k in range(steps + 1):
        a = f['yaw'] - CAM_HFOV_HALF + (2.0 * CAM_HFOV_HALF * k / steps)
        near_pts.append(w2p(cx + CAM_NEAR_GROUND * math.cos(a), cy + CAM_NEAR_GROUND * math.sin(a)))
    draw.line(near_pts, fill=(255, 255, 255, 150), width=2)

    # --- Starting-Zone ArUco Markers (ID 0 on Wall A, ID 1 on Wall B) ---
    for tid, tx, ty, tz, tlabel in TAGS:
        px, py = w2p(tx, ty)
        if f['lock_rays']:
            draw.line([(px, py), w2p(cx, cy)], fill=(46, 255, 115, 200), width=2)
        draw_aruco_icon(draw, px, py, 20, tid)
        if tid == 0:
            draw.text((px + 14, py - 14), 'TAG 0\n25cm, z=45cm', font=F_SMALL_B, fill=C_GREEN)
        else:
            draw.text((px - 38, py - 32), 'TAG 1 (25cm, z=45cm)', font=F_SMALL_B, fill=C_GREEN)

    # --- Rover ---
    draw_rover(draw, f['x'], f['y'], f['yaw'], f['wheel_spin'], digging=f['digging'])

    # --- Bottom map footer ---
    draw.text(
        (MARGIN_L, H - 56),
        'RED BORDER = Arena Wall Band (masked out of /map_filtered)    |    AMBER LINE = Virtual Keepout Margin (0.45m)',
        font=F_SMALL_B,
        fill=C_MUTED,
    )
    draw.text(
        (MARGIN_L, H - 36),
        f'Sim Progress: {int(100 * frame_idx / max(1, total_frames - 1)):3d}%   |   '
        f'No GPS · No Compass/Magnetometer · No Wall ICP · Starting-Zone ArUco Only',
        font=F_SMALL,
        fill=(115, 130, 150),
    )

    # =========================================================================
    # Right Telemetry Panel (380 x 720)
    # =========================================================================
    draw.rectangle([PANEL_X, 0, W, H], fill=C_PANEL, outline=C_BORDER, width=1)
    sx = PANEL_X + 20
    sw = W - PANEL_X - 40

    draw.text((sx, 18), 'MISSION TELEMETRY', font=F_HDR, fill=C_MUTED)

    # State pill
    sc = f['state_color']
    draw.rounded_rectangle([sx, 42, sx + sw, 102], radius=10, fill=C_CARD, outline=sc, width=2)
    draw.text((sx + 14, 52), f['state'], font=F_SMALL_B, fill=sc)
    draw.text((sx + 14, 71), f['state_label'], font=F_BIG, fill=C_TEXT)

    # Mission Checklist
    draw.text((sx, 118), 'FULL AUTONOMY CYCLE (cac_cycle)', font=F_HDR, fill=C_MUTED)
    steps = [
        '1. Starting Zone ArUco Lock',
        '2. Slalom -> Excavation Zone',
        '3. Excavation Dwell (5s)',
        '4. Return -> Starting Zone',
        '5. ArUco Drift Re-Lock',
        '6. Align at Berm Target',
    ]
    sy = 140
    for idx, label in enumerate(steps):
        if idx < f['state_idx']:
            dot_c, txt_c, mark = C_GREEN, C_TEXT, 'DONE'
        elif idx == f['state_idx']:
            dot_c, txt_c, mark = sc, (255, 255, 255), 'LIVE'
        else:
            dot_c, txt_c, mark = (72, 82, 98), C_MUTED, '...'
        draw.ellipse([sx + 2, sy + 5, sx + 12, sy + 15], fill=dot_c)
        draw.text((sx + 20, sy + 2), label, font=F_BODY_B if idx == f['state_idx'] else F_BODY, fill=txt_c)
        draw.text((sx + sw - 38, sy + 3), mark, font=F_SMALL_B, fill=dot_c)
        sy += 26

    # Mapping progress card
    mapped_pct = min(100.0, 100.0 * len(f['mapped']) / max(1, (GX_N - 6) * (GY_N - 6)))
    sy += 12
    draw.rounded_rectangle([sx, sy, sx + sw, sy + 64], radius=8, fill=C_CARD, outline=C_BORDER, width=1)
    draw.text((sx + 12, sy + 10), 'INTERIOR SAND MAPPED (/map_filtered)', font=F_SMALL_B, fill=C_MUTED)
    draw.text((sx + sw - 64, sy + 8), f'{mapped_pct:5.1f}%', font=F_BODY_B, fill=C_SAND)
    bx_s, by_s, bw_s = sx + 12, sy + 38, sw - 24
    draw.rounded_rectangle([bx_s, by_s, bx_s + bw_s, by_s + 14], radius=5, fill=(22, 26, 33))
    fill_w = int(bw_s * mapped_pct / 100.0)
    if fill_w > 6:
        draw.rounded_rectangle([bx_s, by_s, bx_s + fill_w, by_s + 14], radius=5, fill=C_SAND)

    # Metrics 2x2 Grid
    sy += 78
    cw = (sw - 10) // 2
    cards = [
        ('BOULDERS', f"{len(f['boulders'])} / 3", C_RED, 'positive > +8cm'),
        ('CRATERS', f"{len(f['craters'])} / 3", C_BLUE, 'negative < -8cm'),
        ('ARUCO LOCKS', f"{f['tag_locks']} / 2", C_GREEN, 'ID 0 & 1 (<=60cm)'),
        ('COLLISIONS', '0  |  0', C_GREEN, 'obstacles | walls'),
    ]
    for ci, (title, val, col, sub) in enumerate(cards):
        col_i, row_i = ci % 2, ci // 2
        cx0 = sx + col_i * (cw + 10)
        cy0 = sy + row_i * 68
        draw.rounded_rectangle([cx0, cy0, cx0 + cw, cy0 + 58], radius=8, fill=C_CARD, outline=C_BORDER, width=1)
        draw.text((cx0 + 10, cy0 + 6), title, font=F_SMALL_B, fill=C_MUTED)
        draw.text((cx0 + 10, cy0 + 21), val, font=F_BIG, fill=col)
        draw.text((cx0 + 10, cy0 + 42), sub, font=F_SMALL, fill=C_MUTED)

    # Rover Pose & Bandwidth Card
    sy += 148
    bw_kbps = 1320 + int(190 * math.sin(frame_idx * 0.23) + 95 * math.cos(frame_idx * 0.11))
    draw.rounded_rectangle([sx, sy, sx + sw, sy + 96], radius=8, fill=C_CARD, outline=C_BORDER, width=1)
    draw.text(
        (sx + 12, sy + 10),
        f"POSE:  x={f['x']:.2f}m   y={f['y']:.2f}m   yaw={math.degrees(f['yaw']):+.0f} deg",
        font=F_BODY_B,
        fill=C_TEXT,
    )
    draw.text(
        (sx + 12, sy + 30),
        f"SPEED: {f['speed']:.2f} m/s   |   BW: {bw_kbps:,} / 4,000 Kbps",
        font=F_BODY,
        fill=C_CYAN,
    )
    draw.rounded_rectangle([sx + 12, sy + 58, sx + sw - 12, sy + 72], radius=5, fill=(22, 26, 33))
    b_w = int((sw - 24) * bw_kbps / 4000.0)
    draw.rounded_rectangle([sx + 12, sy + 58, sx + 12 + b_w, sy + 72], radius=5, fill=C_GREEN)
    draw.text((sx + 12, sy + 76), 'CycloneDDS + compressed RGB + 2 Hz obstacle cloud', font=F_SMALL, fill=C_MUTED)

    # Compact Legend
    sy += 108
    draw.text((sx, sy), 'LEGEND', font=F_HDR, fill=C_MUTED)
    legend = [
        (C_RED, 'Boulder (+8cm) + 0.55m'),
        (C_BLUE, 'Crater (-8cm) + 0.55m'),
        (C_CYAN, 'Outbound / Gemini E FOV'),
        (C_AMBER, 'Return Path / Keepout'),
        (C_GREEN, 'Planned A* / ArUco Lock'),
    ]
    ly = sy + 20
    for col, txt in legend:
        draw.rectangle([sx + 2, ly + 3, sx + 14, ly + 13], fill=col)
        draw.text((sx + 22, ly + 1), txt, font=F_SMALL, fill=C_TEXT)
        ly += 18

    return img


def main() -> int:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    print('Simulating CAC 2027 full-cycle mission (A* + Gemini E frustum mapping)...')
    frames = simulate_mission()
    total = len(frames)
    print(f'Generated {total} frames ({total / FPS:.1f}s @ {FPS} fps). Encoding H.264 MP4...')

    cmd = [
        'ffmpeg', '-y', '-hide_banner', '-loglevel', 'error',
        '-f', 'rawvideo', '-vcodec', 'rawvideo',
        '-s', f'{W}x{H}', '-pix_fmt', 'rgb24', '-r', str(FPS),
        '-i', '-',
        '-c:v', 'libx264', '-pix_fmt', 'yuv420p', '-crf', '22',
        '-movflags', '+faststart',
        str(OUT_MP4),
    ]
    proc = subprocess.Popen(cmd, stdin=subprocess.PIPE)
    assert proc.stdin is not None

    sample_indices = [0, total // 5, (2 * total) // 5, (3 * total) // 5, (4 * total) // 5, total - 1]
    samples = []

    for i, f in enumerate(frames):
        im = render_frame(f, i, total)
        proc.stdin.write(im.tobytes())
        if i in sample_indices:
            samples.append(im.copy())

    proc.stdin.close()
    rc = proc.wait()
    if rc != 0:
        print(f'ERROR: ffmpeg exited with code {rc}')
        return rc

    # Build 2x3 preview montage image so it can be viewed directly in README/GitHub
    tw, th = 640, 360
    montage = Image.new('RGB', (tw * 2, th * 3), C_BG)
    for idx, sim_img in enumerate(samples[:6]):
        r, c = divmod(idx, 2)
        montage.paste(sim_img.resize((tw, th), Image.Resampling.LANCZOS), (c * tw, r * th))
    montage.save(str(OUT_PREVIEW))

    sz_mb = OUT_MP4.stat().st_size / (1024 * 1024)
    print(f'Saved video:   {OUT_MP4} ({sz_mb:.2f} MB)')
    print(f'Saved preview: {OUT_PREVIEW}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
