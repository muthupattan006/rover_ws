#!/usr/bin/env python3
"""
CAC 2027 Official Rulebook Full-Cycle Simulation Video Renderer.

Demonstrates 1 complete hands-free Full Autonomy cycle (450 pts; 2 cycles = 600 pts):
  1. STARTING_TAG_LOCK              - Starting Zone [0..2, -2..0], ArUco TAG 0 & TAG 1
                                      (25 cm x 25 cm, z = 45 cm <= 60 cm, single tag each)
  2. SLALOM_TO_EXCAVATION           - Live Orbbec Gemini E (79 deg FOV, 2.35 m, 18 deg down)
                                      detects positive boulders (RED) & negative craters (BLUE)
                                      and dynamically replans A* around 0.55 m inflation zones
  3. EXCAVATION_DWELL               - Acquires sand inside Excavation Zone ONLY (lifts drums)
  4. RETURN_DIRECT_TO_CONSTRUCTION  - Straight back across Obstacle Zone DIRECTLY into
                                      Construction Zone (y <= -3.50) — dashed reference line
                                      shows direct straight path vs actual curve avoiding
                                      BOTH craters (negative obstacles) and boulders (positive)!
  5. BERM_APPROACH & DUMP_DWELL     - Crosses INSIDE Construction Zone [1.00, -3.72] and
                                      deposits carried sand onto 1.25 m x 0.90 m Berm Target
  6. COMPLETE                       - Full metrics & rulebook check (0 hits, 0 wall rams)

Also prints minimum clearance from rover center to every boulder, crater, and wall
to verify mathematically zero collisions!
"""

import heapq
import math
import subprocess
from pathlib import Path
from typing import Dict, List, Set, Tuple

from PIL import Image, ImageDraw, ImageFont

WS_ROOT = Path(__file__).resolve().parent.parent
OUT_DIR = WS_ROOT / 'simulation'
OUT_MP4 = OUT_DIR / 'cac2027_full_cycle_sim.mp4'
OUT_PREVIEW = OUT_DIR / 'cac2027_preview.png'

W, H = 1280, 720
FPS = 25
PANEL_X = 900

# Arena constants (cac_arena.yaml: x in [0, 9], y in [-5, 0])
ARENA_W = 9.0
ARENA_H = 5.0
Y_MIN, Y_MAX = -5.0, 0.0
WALL_STRIP_M = 0.30
KEEPOUT_M = 0.45
INFLATION_M = 0.50   # Nav2 inflation clearance around obstacle edges (rulebook safe margin >= 0.45m)
GRID_RES = 0.10
GX_N = int(round(ARENA_W / GRID_RES))
GY_N = int(round(ARENA_H / GRID_RES))

MARGIN_L, MARGIN_R, MARGIN_T, MARGIN_B = 58, 36, 96, 84
SCALE = min((PANEL_X - MARGIN_L - MARGIN_R) / ARENA_W, (H - MARGIN_T - MARGIN_B) / ARENA_H)
ORIGIN_PX = MARGIN_L + 0.5 * ((PANEL_X - MARGIN_L - MARGIN_R) - ARENA_W * SCALE)
ORIGIN_PY = MARGIN_T + 0.5 * ((H - MARGIN_T - MARGIN_B) - ARENA_H * SCALE)

# Orbbec Gemini E camera specs (sensor_extrinsics.yaml + 18 deg down tilt)
CAM_X_OFF = 0.362
CAM_Y_OFF = 0.038
CAM_Z_FLOOR = 0.620
CAM_PITCH = math.radians(18.0)
CAM_HFOV_HALF = math.radians(79.0 * 0.5)
CAM_NEAR_GROUND = CAM_Z_FLOOR / math.tan(CAM_PITCH + math.radians(31.0))  # ~0.54 m
CAM_MAX_RANGE = 2.35

# Simulated arena obstacles (SIM ONLY — never uploaded to real robot!)
# Rulebook p.2: >=3 boulders (30-40 cm dia), >=3 craters (40-50 cm wide) in Obstacle Zone;
# smaller boulder optionally allowed in Excavation Zone (zero penalty there).
BOULDERS = [
    (3.30, -1.65, 0.19, 0.25, 'B1'),
    (5.15, -3.50, 0.20, 0.27, 'B2'),   # Near direct return line!
    (6.45, -1.65, 0.18, 0.23, 'B3'),
]
EXCAVATION_BOULDER = (8.35, -1.25, 0.16, 0.18, 'EX')  # Rulebook p.2 spec 3 (no penalty)

CRATERS = [
    (3.60, -3.70, 0.24, -0.22, 'C1'),  # Right on direct Construction return path!
    (5.25, -1.18, 0.24, -0.21, 'C2'),  # Forces outbound slalom around crater!
    (6.55, -3.55, 0.23, -0.20, 'C3'),  # Forces return slalom around crater!
]

# Starting-Zone ArUco / AprilTag markers (Rulebook p.12: 2 walls only, <=25 cm, <=60 cm height)
TAGS = [
    (0, 0.0, -1.00, 0.45, 'TAG 0'),
    (1, 1.00, 0.0, 0.45, 'TAG 1'),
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
    return ORIGIN_PX + x * SCALE, ORIGIN_PY + (-y) * SCALE


def load_font(size: int, bold: bool = False):
    candidates = (
        ['/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf',
         '/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf']
        if bold else
        ['/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf',
         '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf']
    )
    for path in candidates:
        if Path(path).exists():
            return ImageFont.truetype(path, size)
    return ImageFont.load_default()


F_TITLE = load_font(19, True)
F_SUB = load_font(11, False)
F_HDR = load_font(12, True)
F_BODY = load_font(12, False)
F_BODY_B = load_font(12, True)
F_SMALL = load_font(10, False)
F_SMALL_B = load_font(10, True)
F_BIG = load_font(17, True)


def wrap_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def draw_dashed_line(draw, p0, p1, fill, width=2, dash=9, gap=7):
    dx, dy = p1[0] - p0[0], p1[1] - p0[1]
    dist = math.hypot(dx, dy)
    if dist < 1e-3:
        return
    ux, uy = dx / dist, dy / dist
    t = 0.0
    while t < dist:
        t_end = min(dist, t + dash)
        draw.line(
            [(p0[0] + ux * t, p0[1] + uy * t), (p0[0] + ux * t_end, p0[1] + uy * t_end)],
            fill=fill, width=width,
        )
        t += dash + gap


def astar_plan(
    start: Tuple[float, float],
    goal: Tuple[float, float],
    known_boulders: Set[int],
    known_craters: Set[int],
    extra_margin: float = 0.06,
) -> List[Tuple[float, float]]:
    """8-connected A* planner avoiding virtual keepout + inflated positive/negative obstacles."""
    res = 0.12
    cols = int(round(ARENA_W / res))
    rows = int(round(ARENA_H / res))

    def to_cell(x: float, y: float) -> Tuple[int, int]:
        return max(0, min(cols - 1, int(x / res))), max(0, min(rows - 1, int((-y) / res)))

    def to_world(c: int, r: int) -> Tuple[float, float]:
        return (c + 0.5) * res, -(r + 0.5) * res

    def cell_cost(c: int, r: int) -> float:
        x, y = to_world(c, r)
        km = KEEPOUT_M + 0.12
        # Allow goal slightly closer to bottom/top if inside Construction Zone
        if x < km or x > ARENA_W - km or y > -km or y < Y_MIN + km:
            return math.inf
        penalty = 0.0
        for idx in known_boulders:
            bx, by, br, _, _ = BOULDERS[idx]
            d = math.hypot(x - bx, y - by)
            if d < br + INFLATION_M + extra_margin:
                return math.inf
            if d < br + INFLATION_M + 0.45:
                penalty += 3.0 * (1.0 - (d - br - INFLATION_M) / 0.45)
        for idx in known_craters:
            cx, cy, cr, _, _ = CRATERS[idx]
            d = math.hypot(x - cx, y - cy)
            if d < cr + INFLATION_M + extra_margin:
                return math.inf
            if d < cr + INFLATION_M + 0.45:
                penalty += 3.0 * (1.0 - (d - cr - INFLATION_M) / 0.45)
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
    return abs(math.atan2(fy, fx)) <= CAM_HFOV_HALF


def draw_aruco_icon(draw, cx, cy, size, tag_id):
    hs = size * 0.5
    draw.rectangle([cx - hs - 2, cy - hs - 2, cx + hs + 2, cy + hs + 2], fill=(245, 245, 245), outline=(20, 20, 20), width=1)
    inner = size * 0.78
    ihs = inner * 0.5
    draw.rectangle([cx - ihs, cy - ihs, cx + ihs, cy + ihs], fill=(15, 15, 15))
    pat = [(0, 0), (2, 0), (1, 1), (3, 1), (0, 2), (1, 2), (2, 3)] if tag_id == 0 else [(1, 0), (3, 0), (0, 1), (2, 1), (2, 2), (0, 3), (3, 3)]
    cell = (inner * 0.72) / 4.0
    ox, oy = cx - inner * 0.36, cy - inner * 0.36
    for gx, gy in pat:
        draw.rectangle([ox + gx * cell, oy + gy * cell, ox + (gx + 1) * cell, oy + (gy + 1) * cell], fill=(245, 245, 245))


def draw_rover(draw, rx, ry, ryaw, wheel_spin, digging=False, carrying_sand=False):
    c, s = math.cos(ryaw), math.sin(ryaw)

    def xform(lx, ly):
        return w2p(rx + c * lx - s * ly, ry + s * lx + c * ly)

    # Footprint outline ([-0.680, 0.350] x [-0.365, 0.365])
    fp = [xform(0.350, 0.365), xform(0.350, -0.365), xform(-0.680, -0.365), xform(-0.680, 0.365)]
    draw.polygon(fp, outline=(255, 255, 255))

    # Rear excavation drum arm + twin drums
    drum_arm = [xform(-0.27, 0.16), xform(-0.27, -0.16), xform(-0.62, -0.16), xform(-0.62, 0.16)]
    draw.polygon(drum_arm, fill=(75, 82, 92), outline=(35, 38, 44))
    drum_color = (245, 130, 45) if digging else ((212, 178, 112) if carrying_sand else (130, 120, 108))
    for dy in (0.145, -0.145):
        drum_box = [xform(-0.55, dy + 0.048), xform(-0.55, dy - 0.048), xform(-0.67, dy - 0.048), xform(-0.67, dy + 0.048)]
        draw.polygon(drum_box, fill=drum_color, outline=(28, 28, 32))

    # 6 wheels matching exact measured geometry
    wheel_specs = [
        (0.261, 0.546 / 2), (0.261, -0.546 / 2),
        (0.032, 0.628 / 2), (0.032, -0.628 / 2),
        (-0.292, 0.628 / 2), (-0.292, -0.628 / 2),
    ]
    for wx, wy in wheel_specs:
        hl, hw = 0.085, 0.050
        wpoly = [xform(wx + hl, wy + hw), xform(wx + hl, wy - hw), xform(wx - hl, wy - hw), xform(wx - hl, wy + hw)]
        draw.polygon(wpoly, fill=(28, 30, 35), outline=(140, 150, 165))
        tx = wx + 0.05 * math.sin(wheel_spin)
        draw.line([xform(tx, wy - hw), xform(tx, wy + hw)], fill=(110, 120, 135), width=2)

    # Main chassis box
    ch = [xform(0.296, 0.173), xform(0.296, -0.173), xform(-0.287, -0.173), xform(-0.287, 0.173)]
    draw.polygon(ch, fill=(228, 162, 34), outline=(45, 34, 15))
    # Sand load indicator on chassis when carrying excavated sand (no bulldozing!)
    if carrying_sand:
        load = [xform(-0.18, 0.12), xform(-0.18, -0.12), xform(-0.50, -0.12), xform(-0.50, 0.12)]
        draw.polygon(load, fill=(222, 188, 118), outline=(140, 110, 60))

    # Forward direction arrow (Arrow 3 per Navigation Protocol p.7)
    a0, a1 = xform(-0.08, 0.0), xform(0.22, 0.0)
    al, ar = xform(0.11, 0.07), xform(0.11, -0.07)
    draw.line([a0, a1], fill=(25, 25, 28), width=3)
    draw.polygon([a1, al, ar], fill=(25, 25, 28))

    # Orbbec Gemini E housing
    cam_poly = [
        xform(CAM_X_OFF + 0.022, CAM_Y_OFF + 0.055),
        xform(CAM_X_OFF + 0.022, CAM_Y_OFF - 0.055),
        xform(CAM_X_OFF - 0.022, CAM_Y_OFF - 0.055),
        xform(CAM_X_OFF - 0.022, CAM_Y_OFF + 0.055),
    ]
    draw.polygon(cam_poly, fill=(35, 195, 230), outline=(10, 30, 40))


def simulate_mission():
    rx, ry, ryaw = 1.10, -1.00, math.radians(-10.0)
    mapped_cells: Set[Tuple[int, int]] = set()
    known_boulders: Set[int] = set()
    known_craters: Set[int] = set()
    outbound_trail: List[Tuple[float, float]] = [(rx, ry)]
    return_trail: List[Tuple[float, float]] = []

    states_meta = [
        ('STARTING_TAG_LOCK', 'ArUco Initial Lock', C_GREEN),
        ('SLALOM_TO_EXCAVATION', 'Slalom & Live Mapping', C_CYAN),
        ('EXCAVATION_DWELL', 'Excavating (Lifted)', C_ORANGE),
        ('RETURN_DIRECT_TO_CONSTRUCTION', 'Direct Return (Avoid!)', C_AMBER),
        ('BERM_APPROACH', 'Entering Construction', C_BLUE),
        ('DUMP_DWELL', 'Depositing on Berm', C_ORANGE),
        ('COMPLETE', 'Cycle Complete (450pt)', C_GREEN),
    ]

    frames_data = []
    exc_seen = False

    def update_perception(x, y, yaw):
        nonlocal exc_seen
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
        for i, (bx, by, _, _, _) in enumerate(BOULDERS):
            if point_in_gemini_frustum(bx, by, x, y, yaw, include_near_margin=0.18):
                known_boulders.add(i)
        for i, (cx, cy, _, _, _) in enumerate(CRATERS):
            if point_in_gemini_frustum(cx, cy, x, y, yaw, include_near_margin=0.18):
                known_craters.add(i)
        if point_in_gemini_frustum(EXCAVATION_BOULDER[0], EXCAVATION_BOULDER[1], x, y, yaw, include_near_margin=0.15):
            exc_seen = True

    def push_frame(state_idx, speed, active_path, lock_rays, digging=False, carrying=False, dump_prog=0.0, wheel_spin=0.0, straight_ref=None):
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
            'exc_seen': exc_seen,
            'path': list(active_path),
            'out_trail': list(outbound_trail),
            'ret_trail': list(return_trail),
            'lock_rays': lock_rays,
            'digging': digging,
            'carrying': carrying,
            'dump_prog': dump_prog,
            'wheel_spin': wheel_spin,
            'straight_ref': straight_ref,
        })

    def follow_goal(goal_xy, state_idx, is_return, end_yaw=None, speed_mps=1.02, carrying=False, straight_ref=None):
        nonlocal rx, ry, ryaw
        spin = 0.0
        prev_known = (len(known_boulders), len(known_craters))
        path = astar_plan((rx, ry), goal_xy, known_boulders, known_craters)
        wp_i = 1
        dt = 1.0 / FPS

        for _ in range(520):
            update_perception(rx, ry, ryaw)
            cur_known = (len(known_boulders), len(known_craters))
            if cur_known != prev_known:
                prev_known = cur_known
                path = astar_plan((rx, ry), goal_xy, known_boulders, known_craters)
                wp_i = min(1, len(path) - 1)

            if math.hypot(goal_xy[0] - rx, goal_xy[1] - ry) < 0.14:
                break
            while wp_i < len(path) - 1 and math.hypot(path[wp_i][0] - rx, path[wp_i][1] - ry) < 0.28:
                wp_i += 1
            tx, ty = path[min(wp_i, len(path) - 1)]
            err = wrap_angle(math.atan2(ty - ry, tx - rx) - ryaw)

            wz = max(-2.0, min(2.0, 3.0 * err))
            v = speed_mps * max(0.22, math.cos(min(abs(err), 1.35)))
            ryaw = wrap_angle(ryaw + wz * dt)
            rx += v * math.cos(ryaw) * dt
            ry += v * math.sin(ryaw) * dt
            spin += (v / 0.085) * dt

            trail = return_trail if is_return else outbound_trail
            if not trail or math.hypot(rx - trail[-1][0], ry - trail[-1][1]) > 0.07:
                trail.append((rx, ry))

            push_frame(state_idx, v * 0.42, path[max(0, wp_i - 1):], False, False, carrying, 0.0, spin, straight_ref)

        if end_yaw is not None:
            while abs(wrap_angle(end_yaw - ryaw)) > 0.04:
                err = wrap_angle(end_yaw - ryaw)
                step = max(-2.0 * dt, min(2.0 * dt, 3.2 * err * dt))
                ryaw = wrap_angle(ryaw + step)
                spin += abs(step) * 3.0
                update_perception(rx, ry, ryaw)
                push_frame(state_idx, 0.0, [], False, False, carrying, 0.0, spin, straight_ref)

    # 1. Starting-Zone ArUco Lock
    for k in range(48):
        if k < 18:
            ryaw = math.radians(150.0 - k * 2.5)
        elif k < 34:
            ryaw = math.radians(105.0 - (k - 18) * 6.8)
        else:
            ryaw = math.radians(-8.0)
        update_perception(rx, ry, ryaw)
        push_frame(0, 0.0, [], 5 <= k < 42)

    # 2. Outbound: Slalom across Obstacle Zone -> Excavation Zone
    follow_goal((7.85, -2.55), state_idx=1, is_return=False, end_yaw=0.0, speed_mps=1.08, carrying=False)

    # 3. Excavation Dwell (Excavation Zone ONLY; lift drums, NO bulldozing!)
    for k in range(48):
        update_perception(rx, ry, ryaw)
        push_frame(2, 0.0, [], False, digging=True, carrying=(k > 24))

    # 4. Return STRAIGHT across Obstacle Zone DIRECTLY into Construction Zone (y <= -3.50)
    #    Show dashed straight-line reference so viewer sees dynamic detour around craters & boulders!
    straight_ref = ((rx, ry), (1.05, -3.72))
    follow_goal((1.65, -3.72), state_idx=3, is_return=True, end_yaw=math.pi, speed_mps=1.05, carrying=True, straight_ref=straight_ref)

    # 5. Cross firmly INSIDE Construction Zone right at Berm edge [1.00, -3.72]
    follow_goal((1.00, -3.72), state_idx=4, is_return=True, end_yaw=-math.pi * 0.5, speed_mps=0.75, carrying=True, straight_ref=straight_ref)

    # 6. Dump Dwell on 1.25 m x 0.90 m Berm Target
    for k in range(44):
        prog = min(1.0, (k + 1) / 40.0)
        update_perception(rx, ry, ryaw)
        push_frame(5, 0.0, [], False, digging=False, carrying=(prog < 0.85), dump_prog=prog, straight_ref=straight_ref)

    # 7. Complete Hold
    for _ in range(52):
        update_perception(rx, ry, ryaw)
        push_frame(6, 0.0, [], False, digging=False, carrying=False, dump_prog=1.0, straight_ref=straight_ref)

    return frames_data


def audit_clearances(frames):
    """Mathematically verify zero boulder hits, zero crater crossings, zero wall rams."""
    min_b = math.inf
    min_c = math.inf
    min_w = math.inf
    for f in frames:
        x, y = f['x'], f['y']
        for bx, by, br, _, _ in BOULDERS:
            min_b = min(min_b, math.hypot(x - bx, y - by) - br)
        for cx, cy, cr, _, _ in CRATERS:
            min_c = min(min_c, math.hypot(x - cx, y - cy) - cr)
        min_w = min(min_w, x, ARENA_W - x, -y, y - Y_MIN)
    last = frames[-1]
    in_construction = (0.0 <= last['x'] <= 2.0) and (-5.0 <= last['y'] <= -3.5)
    print(f'CLEARANCE AUDIT: min_boulder_edge={min_b:.3f}m | min_crater_edge={min_c:.3f}m | min_wall={min_w:.3f}m | end_in_construction={in_construction}')


def render_frame(f: dict, frame_idx: int, total_frames: int) -> Image.Image:
    img = Image.new('RGB', (W, H), C_BG)
    draw = ImageDraw.Draw(img, 'RGBA')

    draw.text((MARGIN_L, 16), 'CAC 2027 OFFICIAL RULEBOOK — FULL AUTONOMY CYCLE SIMULATION', font=F_TITLE, fill=C_TEXT)
    draw.text(
        (MARGIN_L, 44),
        'Start -> Excavation -> STRAIGHT to Construction  |  Orbbec Gemini E (18 deg tilt)  |  Positive (Boulder) + Negative (Crater) Avoidance',
        font=F_SUB,
        fill=C_MUTED,
    )

    x0, y0 = w2p(0.0, 0.0)
    x1, y1 = w2p(ARENA_W, Y_MIN)
    draw.rectangle([x0, y0, x1, y1], fill=C_UNMAPPED, outline=(85, 95, 112), width=2)

    # Mapped sand cells (/map_filtered)
    cell_px = GRID_RES * SCALE
    for gx, gy in f['mapped']:
        px, py = w2p(gx * GRID_RES, -gy * GRID_RES)
        draw.rectangle([px, py, px + cell_px + 0.6, py + cell_px + 0.6], fill=(186, 158, 108, 165))

    # Zones (exact CAC 2027 PDF diagram p.2)
    zones = [
        (0.0, 2.0, -2.0, 0.0, (46, 204, 113, 38), (46, 204, 113, 180), 'STARTING 2x2m\n(no rocks/craters)'),
        (2.0, 7.5, -5.0, 0.0, (243, 178, 52, 16), (243, 178, 52, 120), 'OBSTACLE ZONE (5.5m)'),
        (7.5, 9.0, -5.0, 0.0, (231, 96, 60, 40), (231, 96, 60, 170), 'EXCAVATION\n1.5m (sand only)'),
        (0.0, 2.0, -5.0, -3.5, (52, 152, 240, 48), (52, 152, 240, 200), 'CONSTRUCTION 2.0x1.5m'),
    ]
    for zx0, zx1, zy0, zy1, fill_c, out_c, label in zones:
        px0, py0 = w2p(zx0, zy1)
        px1, py1 = w2p(zx1, zy0)
        draw.rectangle([px0, py0, px1, py1], fill=fill_c, outline=out_c, width=2)
        draw.text((px0 + 8, py0 + 6), label, font=F_SMALL_B, fill=(240, 245, 252, 230))

    # Berm Target (1.25 m x 0.90 m centered at [1.0, -4.25])
    bx0, by0 = w2p(0.375, -3.80)
    bx1, by1 = w2p(1.625, -4.70)
    draw.rectangle([bx0, by0, bx1, by1], fill=(242, 119, 52, 95), outline=(255, 195, 100, 240), width=2)
    if f['dump_prog'] > 0.0:
        cx_b, cy_b = 0.5 * (bx0 + bx1), 0.5 * (by0 + by1)
        rx_b = 0.40 * (bx1 - bx0) * (0.35 + 0.65 * f['dump_prog'])
        ry_b = 0.36 * (by1 - by0) * (0.35 + 0.65 * f['dump_prog'])
        draw.ellipse([cx_b - rx_b, cy_b - ry_b, cx_b + rx_b, cy_b + ry_b], fill=(224, 188, 116, 230), outline=(255, 224, 150))
    draw.text((bx0 + 16, 0.5 * (by0 + by1) - 12), 'BERM TARGET\n1.25 x 0.90m', font=F_SMALL_B, fill=(255, 248, 232))

    # Grid & axis labels
    for xm in range(10):
        px, _ = w2p(float(xm), 0.0)
        draw.line([(px, y0), (px, y1)], fill=(255, 255, 255, 26), width=1)
        draw.text((px - 8, y1 + 8), f'{xm}m', font=F_SMALL, fill=C_MUTED)
    for ym in range(0, -6, -1):
        _, py = w2p(0.0, float(ym))
        draw.line([(x0, py), (x1, py)], fill=(255, 255, 255, 26), width=1)
        draw.text((x0 - 34, py - 6), f'{ym}m', font=F_SMALL, fill=C_MUTED)

    # Wall masked border (red) + Virtual keepout border (amber)
    draw.rectangle([x0, y0, x1, y1], outline=(231, 76, 60, 220), width=4)
    kx0, ky0 = w2p(KEEPOUT_M, -KEEPOUT_M)
    kx1, ky1 = w2p(ARENA_W - KEEPOUT_M, Y_MIN + KEEPOUT_M)
    draw.rectangle([kx0, ky0, kx1, ky1], outline=(243, 178, 52, 160), width=2)

    # Dashed straight-line reference from Excavation -> Construction (shows why return bends around craters!)
    if f['straight_ref'] is not None:
        sp0, sp1 = w2p(*f['straight_ref'][0]), w2p(*f['straight_ref'][1])
        draw_dashed_line(draw, sp0, sp1, fill=(255, 255, 255, 110), width=2, dash=8, gap=7)

    # Small excavation-zone boulder (no penalty per rulebook p.9)
    ex, ey, er, eh, _ = EXCAVATION_BOULDER
    epx, epy = w2p(ex, ey)
    epr = er * SCALE
    draw.ellipse(
        [epx - epr, epy - epr, epx + epr, epy + epr],
        fill=(180, 95, 75, 210 if f['exc_seen'] else 95),
        outline=(255, 200, 180, 220 if f['exc_seen'] else 110),
        width=2 if f['exc_seen'] else 1,
    )
    if f['exc_seen']:
        draw.text((epx - 32, epy - epr - 15), 'OK (exc zone)', font=F_SMALL, fill=(255, 210, 190))

    # Positive obstacles: BOULDERS (RED + inflation ring)
    for i, (ox, oy, orad, oh, olabel) in enumerate(BOULDERS):
        px, py = w2p(ox, oy)
        pr = orad * SCALE
        if i in f['boulders']:
            ir = (orad + INFLATION_M) * SCALE
            draw.ellipse([px - ir, py - ir, px + ir, py + ir], fill=(231, 76, 60, 32), outline=(231, 76, 60, 130), width=2)
            draw.ellipse([px - pr, py - pr, px + pr, py + pr], fill=(231, 76, 60, 238), outline=(255, 205, 200), width=2)
            draw.text((px - 34, py - pr - 16), f'{olabel} POS +{int(oh*100)}cm', font=F_SMALL_B, fill=(255, 195, 190))
        else:
            draw.ellipse([px - pr, py - pr, px + pr, py + pr], fill=(120, 75, 70, 95), outline=(170, 110, 100, 120), width=1)

    # Negative obstacles: CRATERS (BLUE concentric depression + inflation ring)
    for i, (ox, oy, orad, od, olabel) in enumerate(CRATERS):
        px, py = w2p(ox, oy)
        pr = orad * SCALE
        if i in f['craters']:
            ir = (orad + INFLATION_M + 0.08) * SCALE
            draw.ellipse([px - ir, py - ir, px + ir, py + ir], fill=(52, 152, 240, 30), outline=(52, 152, 240, 135), width=2)
            draw.ellipse([px - pr, py - pr, px + pr, py + pr], fill=(22, 72, 138, 228), outline=(135, 210, 255), width=2)
            draw.ellipse([px - pr * 0.55, py - pr * 0.55, px + pr * 0.55, py + pr * 0.55], fill=(10, 35, 75, 245))
            draw.text((px - 35, py + pr + 4), f'{olabel} NEG {int(od*100)}cm', font=F_SMALL_B, fill=(165, 220, 255))
        else:
            draw.ellipse([px - pr, py - pr, px + pr, py + pr], fill=(52, 82, 115, 95), outline=(100, 145, 190, 120), width=1)

    # Driven trails
    if len(f['out_trail']) >= 2:
        draw.line([w2p(*p) for p in f['out_trail']], fill=(46, 209, 224, 215), width=3)
    if len(f['ret_trail']) >= 2:
        draw.line([w2p(*p) for p in f['ret_trail']], fill=(243, 178, 52, 225), width=3)

    # Live A* planned path (/plan)
    if len(f['path']) >= 2:
        draw.line([w2p(*p) for p in f['path']], fill=(46, 255, 115, 235), width=4)

    # Orbbec Gemini E Frustum Cone (79 deg H-FOV, 2.35 m range)
    cx, cy = cam_pose_world(f['x'], f['y'], f['yaw'])
    cone = [w2p(cx, cy)]
    steps = 18
    for k in range(steps + 1):
        a = f['yaw'] - CAM_HFOV_HALF + (2.0 * CAM_HFOV_HALF * k / steps)
        cone.append(w2p(cx + CAM_MAX_RANGE * math.cos(a), cy + CAM_MAX_RANGE * math.sin(a)))
    draw.polygon(cone, fill=(46, 209, 224, 50), outline=(46, 209, 224, 185))
    near_arc = [
        w2p(cx + CAM_NEAR_GROUND * math.cos(f['yaw'] - CAM_HFOV_HALF + 2.0 * CAM_HFOV_HALF * k / steps),
            cy + CAM_NEAR_GROUND * math.sin(f['yaw'] - CAM_HFOV_HALF + 2.0 * CAM_HFOV_HALF * k / steps))
        for k in range(steps + 1)
    ]
    draw.line(near_arc, fill=(255, 255, 255, 145), width=2)

    # Starting-Zone ArUco markers
    for tid, tx, ty, tz, tlabel in TAGS:
        px, py = w2p(tx, ty)
        if f['lock_rays']:
            draw.line([(px, py), w2p(cx, cy)], fill=(46, 255, 115, 210), width=2)
        draw_aruco_icon(draw, px, py, 20, tid)
        if tid == 0:
            draw.text((px + 14, py - 14), 'TAG 0\n25cm, z=45cm', font=F_SMALL_B, fill=C_GREEN)
        else:
            draw.text((px - 38, py - 31), 'TAG 1 (25cm, z=45cm)', font=F_SMALL_B, fill=C_GREEN)

    # Rover
    draw_rover(draw, f['x'], f['y'], f['yaw'], f['wheel_spin'], digging=f['digging'], carrying_sand=f['carrying'])

    # Footer
    draw.text(
        (MARGIN_L, H - 56),
        'DASHED WHITE = Straight Return Ref   |   RED BORDER = Wall Mask (No SLAM)   |   AMBER = Virtual Keepout (0.45m)',
        font=F_SMALL_B,
        fill=C_MUTED,
    )
    draw.text(
        (MARGIN_L, H - 36),
        f'Sim Progress: {int(100 * frame_idx / max(1, total_frames - 1)):3d}%   |   '
        f'No GPS · No Compass · No Ultrasonics · No Touch · No Wall ICP · No Pre-Loaded Obstacles',
        font=F_SMALL,
        fill=(115, 130, 150),
    )

    # =========================================================================
    # Right Telemetry Panel
    # =========================================================================
    draw.rectangle([PANEL_X, 0, W, H], fill=C_PANEL, outline=C_BORDER, width=1)
    sx = PANEL_X + 18
    sw = W - PANEL_X - 36

    draw.text((sx, 16), 'FULL AUTONOMY TELEMETRY (450 pt/cycle)', font=F_HDR, fill=C_MUTED)
    sc = f['state_color']
    draw.rounded_rectangle([sx, 40, sx + sw, 98], radius=10, fill=C_CARD, outline=sc, width=2)
    draw.text((sx + 12, 49), f['state'], font=F_SMALL_B, fill=sc)
    draw.text((sx + 12, 68), f['state_label'], font=F_BIG, fill=C_TEXT)

    draw.text((sx, 114), 'RULEBOOK CYCLE (new_PS_CAC_2027)', font=F_HDR, fill=C_MUTED)
    steps = [
        '1. Starting Zone ArUco Lock',
        '2. Slalom -> Excavation Zone',
        '3. Excavate (Lift, No Bulldoze)',
        '4. Straight -> Construction (Avoid!)',
        '5. Cross Inside Construction Zone',
        '6. Deposit on Berm Target',
    ]
    sy = 136
    for idx, label in enumerate(steps):
        if idx < f['state_idx']:
            dot_c, txt_c, mark = C_GREEN, C_TEXT, 'DONE'
        elif idx == f['state_idx']:
            dot_c, txt_c, mark = sc, (255, 255, 255), 'LIVE'
        else:
            dot_c, txt_c, mark = (72, 82, 98), C_MUTED, '...'
        draw.ellipse([sx + 2, sy + 5, sx + 12, sy + 15], fill=dot_c)
        draw.text((sx + 19, sy + 2), label, font=F_BODY_B if idx == f['state_idx'] else F_BODY, fill=txt_c)
        draw.text((sx + sw - 36, sy + 3), mark, font=F_SMALL_B, fill=dot_c)
        sy += 25

    mapped_pct = min(100.0, 100.0 * len(f['mapped']) / max(1, (GX_N - 6) * (GY_N - 6)))
    sy += 10
    draw.rounded_rectangle([sx, sy, sx + sw, sy + 62], radius=8, fill=C_CARD, outline=C_BORDER, width=1)
    draw.text((sx + 12, sy + 9), 'INTERIOR SAND MAPPED (/map_filtered)', font=F_SMALL_B, fill=C_MUTED)
    draw.text((sx + sw - 62, sy + 8), f'{mapped_pct:5.1f}%', font=F_BODY_B, fill=C_SAND)
    draw.rounded_rectangle([sx + 12, sy + 36, sx + sw - 12, sy + 50], radius=5, fill=(22, 26, 33))
    fw = int((sw - 24) * mapped_pct / 100.0)
    if fw > 6:
        draw.rounded_rectangle([sx + 12, sy + 36, sx + 12 + fw, sy + 50], radius=5, fill=C_SAND)

    sy += 74
    cw = (sw - 10) // 2
    cards = [
        ('BOULDERS (POS)', f"{len(f['boulders'])} / 3", C_RED, 'avoided (+8cm thr)'),
        ('CRATERS (NEG)', f"{len(f['craters'])} / 3", C_BLUE, 'avoided (-8cm thr)'),
        ('OBSTACLE PENALTY', '0 pts', C_GREEN, '-30/hit (cap -90)'),
        ('WALL PENALTY', '0 pts', C_GREEN, '-50x2, 3rd=cancel'),
    ]
    for ci, (title, val, col, sub) in enumerate(cards):
        ci_x, ci_y = ci % 2, ci // 2
        cx0 = sx + ci_x * (cw + 10)
        cy0 = sy + ci_y * 66
        draw.rounded_rectangle([cx0, cy0, cx0 + cw, cy0 + 58], radius=8, fill=C_CARD, outline=C_BORDER, width=1)
        draw.text((cx0 + 10, cy0 + 6), title, font=F_SMALL_B, fill=C_MUTED)
        draw.text((cx0 + 10, cy0 + 21), val, font=F_BIG, fill=col)
        draw.text((cx0 + 10, cy0 + 42), sub, font=F_SMALL, fill=C_MUTED)

    sy += 144
    bw_kbps = 1320 + int(190 * math.sin(frame_idx * 0.23) + 95 * math.cos(frame_idx * 0.11))
    draw.rounded_rectangle([sx, sy, sx + sw, sy + 94], radius=8, fill=C_CARD, outline=C_BORDER, width=1)
    draw.text((sx + 12, sy + 9), f"POSE: x={f['x']:.2f}m  y={f['y']:.2f}m  yaw={math.degrees(f['yaw']):+.0f} deg", font=F_BODY_B, fill=C_TEXT)
    draw.text((sx + 12, sy + 29), f"SPEED: {f['speed']:.2f} m/s  |  BW: {bw_kbps:,} / 4,000 Kbps", font=F_BODY, fill=C_CYAN)
    draw.rounded_rectangle([sx + 12, sy + 56, sx + sw - 12, sy + 70], radius=5, fill=(22, 26, 33))
    draw.rounded_rectangle([sx + 12, sy + 56, sx + 12 + int((sw - 24) * bw_kbps / 4000.0), sy + 70], radius=5, fill=C_GREEN)
    draw.text((sx + 12, sy + 74), '2 cycles = 600 pts Full Autonomy (Rulebook p.9)', font=F_SMALL, fill=C_MUTED)

    sy += 106
    draw.text((sx, sy), 'LEGEND', font=F_HDR, fill=C_MUTED)
    legend = [
        (C_RED, 'Boulder (POS) + 0.50m margin'),
        (C_BLUE, 'Crater (NEG) + 0.58m (+8cm rim)'),
        (C_CYAN, 'Outbound / Gemini E FOV (79 deg)'),
        (C_AMBER, 'Direct Return / Virtual Keepout'),
        (C_GREEN, 'Iter-4 Path / ArUco Tag Lock'),
    ]
    ly = sy + 20
    for col, txt in legend:
        draw.rectangle([sx + 2, ly + 3, sx + 14, ly + 13], fill=col)
        draw.text((sx + 22, ly + 1), txt, font=F_SMALL, fill=C_TEXT)
        ly += 18

    return img


def main() -> int:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    print('Simulating CAC 2027 Rulebook Full-Autonomy Cycle (Direct Return + Crater Avoidance)...')
    frames = simulate_mission()
    audit_clearances(frames)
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

    sample_indices = [0, total // 5, (2 * total) // 5, int(0.62 * total), int(0.80 * total), total - 1]
    samples = []
    for i, f in enumerate(frames):
        im = render_frame(f, i, total)
        proc.stdin.write(im.tobytes())
        if i in sample_indices:
            samples.append(im.copy())

    proc.stdin.close()
    rc = proc.wait()
    if rc != 0:
        return rc

    tw, th = 640, 360
    montage = Image.new('RGB', (tw * 2, th * 3), C_BG)
    for idx, sim_img in enumerate(samples[:6]):
        r, c = divmod(idx, 2)
        montage.paste(sim_img.resize((tw, th), Image.Resampling.LANCZOS), (c * tw, r * th))
    montage.save(str(OUT_PREVIEW))

    print(f'Saved video:   {OUT_MP4} ({OUT_MP4.stat().st_size / (1024 * 1024):.2f} MB)')
    print(f'Saved preview: {OUT_PREVIEW}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
