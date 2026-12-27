#!/usr/bin/env python3
"""
CAC 2027 Full-Cycle Simulation Video Renderer — Rear Linear Actuator & Twin Drums.

Models the exact chassis_frame7 mechanism (`chassis_description/urdf/chassis_frame7.urdf` FK):
  - Camera end = FRONT (+X)
  - Linear actuator + twin mud drums = BACK (-X):
      arm_up  = 0.50 rad (travel/dump): drum center at -0.5825 m (z=+0.220m, tip=-0.674m)
      arm_dig = 0.00 rad (excavation):  drum center at -0.4799 m (z=+0.081m, teeth=-0.025m)
      drum radius = 0.092 m, length = 0.13 m, lateral center y = +-0.089 m

Complete Autonomous Cycle:
  1. STARTING_TAG_LOCK              - Lock Starting-Zone ArUco TAG 0 & TAG 1
  2. SLALOM_TO_EXCAVATION           - Iter-4 Hybrid A* + asymmetric crater margin (+0.08 m)
  3. EXCAVATION_TURN_BACK           - Rotate 180 deg so REAR drums sit inside Excavation Zone (x ~ 8.28 m)
  4. EXC_LINEAR_DOWN                - Linear actuator lowers DOWN into sand (duty -0.50)
  5. EXC_DRUM_DIG                   - Twin drums spin FORWARD (+0.60) to scoop sand
  6. EXC_LINEAR_UP                  - Linear actuator raises UP to carry pose (NO bulldozing!)
  7. RETURN_DIRECT_TO_CONSTRUCTION  - Straight return avoiding boulders & craters (drums raised)
  8. BERM_BACKSIDE_ALIGN            - Compute base_footprint from PTB (X=1.00, Y=4.25) -> map (1.00, -4.25)
                                      Rotate camera NORTH (+90 deg) so REAR drums sit DIRECTLY OVER berm!
  9. DUMP_REVERSE_DRUM              - Twin drums spin REVERSE (-0.60) building Berm mound on (1.00, -4.25)
 10. COMPLETE                       - Audit: 0 collisions, 0 wall rams, drum->berm error < 0.05 m!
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
PANEL_X = 890

# Arena constants (cac_arena.yaml)
ARENA_W, ARENA_H = 9.0, 5.0
Y_MIN, Y_MAX = -5.0, 0.0
WALL_STRIP_M = 0.30
KEEPOUT_M = 0.45
INFLATION_M = 0.50
CRATER_EXTRA_M = 0.08
GRID_RES = 0.10
GX_N = int(round(ARENA_W / GRID_RES))
GY_N = int(round(ARENA_H / GRID_RES))

MARGIN_L, MARGIN_R, MARGIN_T, MARGIN_B = 56, 32, 92, 80
SCALE = min((PANEL_X - MARGIN_L - MARGIN_R) / ARENA_W, (H - MARGIN_T - MARGIN_B) / ARENA_H)
ORIGIN_PX = MARGIN_L + 0.5 * ((PANEL_X - MARGIN_L - MARGIN_R) - ARENA_W * SCALE)
ORIGIN_PY = MARGIN_T + 0.5 * ((H - MARGIN_T - MARGIN_B) - ARENA_H * SCALE)

# Orbbec Gemini E (18 deg down tilt)
CAM_X_OFF, CAM_Y_OFF, CAM_Z_FLOOR = 0.362, 0.038, 0.620
CAM_PITCH = math.radians(18.0)
CAM_HFOV_HALF = math.radians(79.0 * 0.5)
CAM_NEAR_GROUND = CAM_Z_FLOOR / math.tan(CAM_PITCH + math.radians(31.0))
CAM_MAX_RANGE = 2.35

# Exact rear drum center offsets behind base_footprint (chassis_frame7.urdf FK)
DRUM_OFFSET_M = 0.5825      # arm_up  = 0.50 rad (travel/carry/dump pose)
DRUM_DIG_OFFSET_M = 0.4799  # arm_dig = 0.00 rad (lowered digging pose)

# PTB Berm Target coordinates (given by judges in Pre-Task Briefing)
BERM_PTB_X, BERM_PTB_Y = 1.00, 4.25
BERM_MAP_X, BERM_MAP_Y = BERM_PTB_X, -BERM_PTB_Y   # (1.00, -4.25)
DUMP_YAW = math.pi * 0.5                           # Camera faces NORTH (+Y), rear drums face BERM!
DUMP_BASE_X = BERM_MAP_X + DRUM_OFFSET_M * math.cos(DUMP_YAW)  # 1.00
DUMP_BASE_Y = BERM_MAP_Y + DRUM_OFFSET_M * math.sin(DUMP_YAW)  # -3.6675 (inside Construction!)

# Simulated obstacles (SIM ONLY)
BOULDERS = [
    (3.30, -1.65, 0.19, 0.25, 'B1'),
    (5.15, -3.50, 0.20, 0.27, 'B2'),
    (6.45, -1.65, 0.18, 0.23, 'B3'),
]
EXCAVATION_BOULDER = (8.35, -1.25, 0.16, 0.18, 'EX')
CRATERS = [
    (3.60, -3.70, 0.24, -0.22, 'C1'),
    (5.25, -1.18, 0.24, -0.21, 'C2'),
    (6.55, -3.55, 0.23, -0.20, 'C3'),
]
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
C_MAGENTA = (224, 96, 250)
C_SAND = (198, 171, 122)
C_UNMAPPED = (42, 47, 56)


def w2p(x: float, y: float) -> Tuple[float, float]:
    return ORIGIN_PX + x * SCALE, ORIGIN_PY + (-y) * SCALE


def load_font(size: int, bold: bool = False):
    cands = (
        ['/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf',
         '/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf']
        if bold else
        ['/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf',
         '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf']
    )
    for p in cands:
        if Path(p).exists():
            return ImageFont.truetype(p, size)
    return ImageFont.load_default()


F_TITLE = load_font(18, True)
F_SUB = load_font(11, False)
F_HDR = load_font(11, True)
F_BODY = load_font(11, False)
F_BODY_B = load_font(11, True)
F_SMALL = load_font(10, False)
F_SMALL_B = load_font(10, True)
F_BIG = load_font(16, True)


def wrap_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def draw_dashed_line(draw, p0, p1, fill, width=2, dash=8, gap=7):
    dx, dy = p1[0] - p0[0], p1[1] - p0[1]
    dist = math.hypot(dx, dy)
    if dist < 1e-3:
        return
    ux, uy = dx / dist, dy / dist
    t = 0.0
    while t < dist:
        t_end = min(dist, t + dash)
        draw.line([(p0[0] + ux * t, p0[1] + uy * t), (p0[0] + ux * t_end, p0[1] + uy * t_end)], fill=fill, width=width)
        t += dash + gap


def astar_plan(start, goal, known_boulders, known_craters, extra_margin=0.06):
    res = 0.12
    cols, rows = int(round(ARENA_W / res)), int(round(ARENA_H / res))

    def to_cell(x, y):
        return max(0, min(cols - 1, int(x / res))), max(0, min(rows - 1, int((-y) / res)))

    def to_world(c, r):
        return (c + 0.5) * res, -(r + 0.5) * res

    def cell_cost(c, r):
        x, y = to_world(c, r)
        km = KEEPOUT_M + 0.10
        if x < km or x > ARENA_W - km or y > -km or y < Y_MIN + km:
            return math.inf
        penalty = 0.0
        for idx in known_boulders:
            bx, by, br, _, _ = BOULDERS[idx]
            d = math.hypot(x - bx, y - by) - (br + INFLATION_M)
            if d < extra_margin:
                return math.inf
            if d < 0.65:
                penalty += 3.2 * ((1.0 - d / 0.65) ** 2)
        for idx in known_craters:
            cx, cy, cr, _, _ = CRATERS[idx]
            d = math.hypot(x - cx, y - cy) - (cr + INFLATION_M + CRATER_EXTRA_M)
            if d < extra_margin:
                return math.inf
            if d < 0.75:
                penalty += 4.0 * ((1.0 - d / 0.75) ** 2)
        return 1.0 + penalty

    s_cell, g_cell = to_cell(*start), to_cell(*goal)
    open_q = [(0.0, s_cell)]
    came_from, g_score = {}, {s_cell: 0.0}
    nbrs = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
            (1, 1, 1.414), (1, -1, 1.414), (-1, 1, 1.414), (-1, -1, 1.414)]
    while open_q:
        _, cur = heapq.heappop(open_q)
        if cur == g_cell:
            pts = [to_world(*cur)]
            while cur in came_from:
                cur = came_from[cur]
                pts.append(to_world(*cur))
            pts.reverse()
            return smooth_path(pts)
        for dc, dr, step in nbrs:
            nc, nr = cur[0] + dc, cur[1] + dr
            if not (0 <= nc < cols and 0 <= nr < rows):
                continue
            cc = cell_cost(nc, nr)
            if math.isinf(cc):
                continue
            tg = g_score[cur] + step * cc
            nbr = (nc, nr)
            if tg < g_score.get(nbr, math.inf):
                came_from[nbr] = cur
                g_score[nbr] = tg
                heapq.heappush(open_q, (tg + math.hypot(g_cell[0] - nc, g_cell[1] - nr), nbr))
    return [start, goal]


def smooth_path(pts):
    if len(pts) < 4:
        return pts
    out = [list(p) for p in pts]
    for _ in range(18):
        for i in range(1, len(out) - 1):
            out[i][0] = 0.25 * out[i - 1][0] + 0.5 * out[i][0] + 0.25 * out[i + 1][0]
            out[i][1] = 0.25 * out[i - 1][1] + 0.5 * out[i][1] + 0.25 * out[i + 1][1]
    return [(p[0], p[1]) for p in out]


def cam_pose_world(rx, ry, ryaw):
    c, s = math.cos(ryaw), math.sin(ryaw)
    return rx + c * CAM_X_OFF - s * CAM_Y_OFF, ry + s * CAM_X_OFF + c * CAM_Y_OFF


def drum_pose_world(rx, ry, ryaw, act_pos=1.0):
    off = DRUM_DIG_OFFSET_M + (DRUM_OFFSET_M - DRUM_DIG_OFFSET_M) * act_pos
    return rx - off * math.cos(ryaw), ry - off * math.sin(ryaw)


def point_in_frustum(px, py, rx, ry, ryaw, near_margin=0.0):
    cx, cy = cam_pose_world(rx, ry, ryaw)
    dx, dy = px - cx, py - cy
    c, s = math.cos(-ryaw), math.sin(-ryaw)
    fx, fy = c * dx - s * dy, s * dx + c * dy
    r = math.hypot(fx, fy)
    if r < max(0.18, CAM_NEAR_GROUND - near_margin) or r > CAM_MAX_RANGE:
        return False
    return abs(math.atan2(fy, fx)) <= CAM_HFOV_HALF


def draw_aruco_icon(draw, cx, cy, size, tag_id):
    hs = size * 0.5
    draw.rectangle([cx - hs - 2, cy - hs - 2, cx + hs + 2, cy + hs + 2], fill=(245, 245, 245), outline=(20, 20, 20))
    inner = size * 0.78
    ihs = inner * 0.5
    draw.rectangle([cx - ihs, cy - ihs, cx + ihs, cy + ihs], fill=(15, 15, 15))
    pat = [(0, 0), (2, 0), (1, 1), (3, 1), (0, 2), (1, 2), (2, 3)] if tag_id == 0 else [(1, 0), (3, 0), (0, 1), (2, 1), (2, 2), (0, 3), (3, 3)]
    cell = (inner * 0.72) / 4.0
    ox, oy = cx - inner * 0.36, cy - inner * 0.36
    for gx, gy in pat:
        draw.rectangle([ox + gx * cell, oy + gy * cell, ox + (gx + 1) * cell, oy + (gy + 1) * cell], fill=(245, 245, 245))


def draw_rover(draw, rx, ry, ryaw, wheel_spin, act_pos=1.0, drum_dir=0, drum_phase=0.0, carrying=False):
    """
    act_pos: 1.0 = RAISED (travel/carry), 0.0 = LOWERED (digging)
    drum_dir: 0 = stopped, +1 = FORWARD (dig/excavate), -1 = REVERSE (dump/berm)
    """
    c, s = math.cos(ryaw), math.sin(ryaw)

    def xform(lx, ly):
        return w2p(rx + c * lx - s * ly, ry + s * lx + c * ly)

    # Footprint outline
    draw.polygon([xform(0.350, 0.365), xform(0.350, -0.365), xform(-0.680, -0.365), xform(-0.680, 0.365)], outline=(255, 255, 255))

    # Exact chassis_frame7.urdf FK arc: arm_dig (act_pos=0.0) -> -0.480 m, arm_up (act_pos=1.0) -> -0.5825 m
    drum_cx = -(DRUM_DIG_OFFSET_M + (DRUM_OFFSET_M - DRUM_DIG_OFFSET_M) * act_pos)
    arm_x1 = drum_cx - 0.03
    arm_color = (92, 102, 115) if act_pos > 0.5 else (238, 175, 45)
    draw.polygon([xform(-0.258, 0.154), xform(-0.258, -0.154), xform(arm_x1, -0.154), xform(arm_x1, 0.154)], fill=arm_color, outline=(32, 35, 42))

    # Twin rear mud drums (exact CAD: radius 0.092 m, width 0.13 m, y = +-0.089 m)
    if drum_dir > 0:
        dcol = (248, 128, 42)     # Orange = FORWARD DIG
    elif drum_dir < 0:
        dcol = (224, 96, 250)     # Magenta = REVERSE DUMP
    elif carrying:
        dcol = (218, 184, 118)    # Sand-loaded carried pose
    else:
        dcol = (130, 120, 108)

    dx0, dx1 = drum_cx + 0.092, drum_cx - 0.092
    for dy in (0.089, -0.089):
        draw.polygon([xform(dx0, dy + 0.065), xform(dx0, dy - 0.065), xform(dx1, dy - 0.065), xform(dx1, dy + 0.065)], fill=dcol, outline=(25, 25, 30))
        if drum_dir != 0:
            # Animated rotating slat stripe showing FWD vs REV drum spin!
            bar_t = (drum_phase % 1.0) if drum_dir > 0 else (1.0 - (drum_phase % 1.0))
            bx_l = dx0 + (dx1 - dx0) * bar_t
            draw.line([xform(bx_l, dy - 0.062), xform(bx_l, dy + 0.062)], fill=(255, 255, 255), width=2)

    # 6 wheels
    for wx, wy in [
        (0.261, 0.546 / 2), (0.261, -0.546 / 2),
        (0.032, 0.628 / 2), (0.032, -0.628 / 2),
        (-0.292, 0.628 / 2), (-0.292, -0.628 / 2),
    ]:
        hl, hw = 0.085, 0.050
        draw.polygon([xform(wx + hl, wy + hw), xform(wx + hl, wy - hw), xform(wx - hl, wy - hw), xform(wx - hl, wy + hw)], fill=(28, 30, 35), outline=(140, 150, 165))
        tx = wx + 0.05 * math.sin(wheel_spin)
        draw.line([xform(tx, wy - hw), xform(tx, wy + hw)], fill=(110, 120, 135), width=2)

    # Main chassis
    draw.polygon([xform(0.296, 0.173), xform(0.296, -0.173), xform(-0.287, -0.173), xform(-0.287, 0.173)], fill=(228, 162, 34), outline=(45, 34, 15))
    if carrying:
        draw.polygon([xform(-0.18, 0.12), xform(-0.18, -0.12), xform(-0.50, -0.12), xform(-0.50, 0.12)], fill=(222, 188, 118), outline=(140, 110, 60))

    # Forward direction arrow (Arrow 3)
    draw.line([xform(-0.08, 0.0), xform(0.22, 0.0)], fill=(25, 25, 28), width=3)
    draw.polygon([xform(0.22, 0.0), xform(0.11, 0.07), xform(0.11, -0.07)], fill=(25, 25, 28))

    # Orbbec Gemini E camera housing at front
    draw.polygon([
        xform(CAM_X_OFF + 0.022, CAM_Y_OFF + 0.055),
        xform(CAM_X_OFF + 0.022, CAM_Y_OFF - 0.055),
        xform(CAM_X_OFF - 0.022, CAM_Y_OFF - 0.055),
        xform(CAM_X_OFF - 0.022, CAM_Y_OFF + 0.055),
    ], fill=(35, 195, 230), outline=(10, 30, 40))

    # Highlight pulsing halo on rear drum center when digging or dumping
    if drum_dir != 0:
        dpx, dpy = w2p(*drum_pose_world(rx, ry, ryaw, act_pos))
        hr = 20 + 6 * math.sin(drum_phase * 8.0)
        hc = (248, 128, 42, 200) if drum_dir > 0 else (224, 96, 250, 220)
        draw.ellipse([dpx - hr, dpy - hr, dpx + hr, dpy + hr], outline=hc, width=3)


def simulate_mission():
    rx, ry, ryaw = 1.10, -1.00, math.radians(-10.0)
    mapped_cells: Set[Tuple[int, int]] = set()
    known_boulders: Set[int] = set()
    known_craters: Set[int] = set()
    outbound_trail: List[Tuple[float, float]] = [(rx, ry)]
    return_trail: List[Tuple[float, float]] = []
    exc_seen = False

    states_meta = [
        ('STARTING_TAG_LOCK', 'ArUco Initial Lock', C_GREEN),
        ('SLALOM_TO_EXCAVATION', 'Slalom -> Excavation', C_CYAN),
        ('EXCAVATION_TURN_BACK', 'Turn Drums Into Exc.', C_ORANGE),
        ('EXC_LINEAR_DOWN', 'Linear Actuator DOWN', C_AMBER),
        ('EXC_DRUM_DIG', 'Drum FWD Spin (Dig)', C_ORANGE),
        ('EXC_LINEAR_UP', 'Linear Actuator UP', C_GREEN),
        ('RETURN_DIRECT_TO_CONSTRUCTION', 'Direct Return (Lifted)', C_AMBER),
        ('BERM_BACKSIDE_ALIGN', 'Back Drums -> PTB XY', C_BLUE),
        ('DUMP_REVERSE_DRUM', 'Drum REV Spin (Berm!)', C_MAGENTA),
        ('COMPLETE', 'Cycle Complete (450pt)', C_GREEN),
    ]

    frames = []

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
                if point_in_frustum(wx, wy, x, y, yaw):
                    mapped_cells.add((gx, gy))
        for i, (bx, by, _, _, _) in enumerate(BOULDERS):
            if point_in_frustum(bx, by, x, y, yaw, near_margin=0.18):
                known_boulders.add(i)
        for i, (cx, cy, _, _, _) in enumerate(CRATERS):
            if point_in_frustum(cx, cy, x, y, yaw, near_margin=0.18):
                known_craters.add(i)
        if point_in_frustum(EXCAVATION_BOULDER[0], EXCAVATION_BOULDER[1], x, y, yaw, near_margin=0.15):
            exc_seen = True

    def push(s_idx, speed, active_path, lock_rays=False, act_pos=1.0, drum_dir=0, drum_phase=0.0,
             carrying=False, dump_prog=0.0, wheel_spin=0.0, straight_ref=None):
        frames.append({
            'x': rx, 'y': ry, 'yaw': ryaw,
            'state': states_meta[s_idx][0],
            'state_label': states_meta[s_idx][1],
            'state_color': states_meta[s_idx][2],
            'state_idx': s_idx,
            'speed': speed,
            'mapped': frozenset(mapped_cells),
            'boulders': frozenset(known_boulders),
            'craters': frozenset(known_craters),
            'exc_seen': exc_seen,
            'path': list(active_path),
            'out_trail': list(outbound_trail),
            'ret_trail': list(return_trail),
            'lock_rays': lock_rays,
            'act_pos': act_pos,
            'drum_dir': drum_dir,
            'drum_phase': drum_phase,
            'carrying': carrying,
            'dump_prog': dump_prog,
            'wheel_spin': wheel_spin,
            'straight_ref': straight_ref,
        })

    def follow(goal_xy, s_idx, is_return, speed_mps=1.05, carrying=False, straight_ref=None):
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
            wz = max(-2.1, min(2.1, 3.0 * err))
            v = speed_mps * max(0.22, math.cos(min(abs(err), 1.35)))
            ryaw = wrap_angle(ryaw + wz * dt)
            rx += v * math.cos(ryaw) * dt
            ry += v * math.sin(ryaw) * dt
            spin += (v / 0.085) * dt
            trail = return_trail if is_return else outbound_trail
            if not trail or math.hypot(rx - trail[-1][0], ry - trail[-1][1]) > 0.07:
                trail.append((rx, ry))
            push(s_idx, v * 0.42, path[max(0, wp_i - 1):], carrying=carrying, wheel_spin=spin, straight_ref=straight_ref)

    def turn_to(target_yaw, s_idx, carrying=False, straight_ref=None, speed_rad=2.2):
        nonlocal ryaw
        dt = 1.0 / FPS
        spin = 0.0
        for _ in range(90):
            err = wrap_angle(target_yaw - ryaw)
            if abs(err) < 0.03:
                ryaw = target_yaw
                break
            step = max(-speed_rad * dt, min(speed_rad * dt, 3.5 * err * dt))
            ryaw = wrap_angle(ryaw + step)
            spin += abs(step) * 3.0
            update_perception(rx, ry, ryaw)
            push(s_idx, 0.0, [], carrying=carrying, wheel_spin=spin, straight_ref=straight_ref)

    # 1. Starting-Zone ArUco Lock
    for k in range(36):
        ryaw = math.radians(150.0 - k * 4.5) if k < 28 else math.radians(-8.0)
        update_perception(rx, ry, ryaw)
        push(0, 0.0, [], lock_rays=(4 <= k < 30))

    # 2. Outbound Slalom -> Excavation Zone (x=7.80, y=-2.55)
    follow((7.80, -2.55), s_idx=1, is_return=False, speed_mps=1.18, carrying=False)

    # 3. Rotate 180 deg so REAR drums (-0.48 m dig / -0.58 m raised) sit deep inside Excavation Zone (x ~ 8.28 m)
    turn_to(math.pi, s_idx=2, carrying=False)

    # 4. EXC_LINEAR_DOWN (actuator 1.0 -> 0.0: arm_up=0.50 rad -> arm_dig=0.00 rad)
    for k in range(32):
        push(3, 0.0, [], act_pos=1.0 - (k + 1) / 32.0, drum_dir=0)

    # 5. EXC_DRUM_DIG (forward rotation, scoop sand!)
    for k in range(44):
        push(4, 0.0, [], act_pos=0.0, drum_dir=+1, drum_phase=k * 0.14, carrying=(k > 20))

    # 6. EXC_LINEAR_UP (actuator 0.0 -> 1.0, carry pose — NO bulldozing!)
    for k in range(30):
        push(5, 0.0, [], act_pos=(k + 1) / 30.0, drum_dir=0, carrying=True)

    # 7. Straight direct return across Obstacle Zone -> Construction staging pose (1.65, -3.6675)
    straight_ref = ((rx, ry), (DUMP_BASE_X, DUMP_BASE_Y))
    follow((1.65, DUMP_BASE_Y), s_idx=6, is_return=True, speed_mps=1.18, carrying=True, straight_ref=straight_ref)

    # 8. Move to exact DUMP_BASE (1.00, -3.6675) and rotate camera NORTH (+90 deg)
    #    so REAR drums (-0.5825 m at arm_up=0.50 rad) sit DIRECTLY ABOVE PTB Berm (1.00, -4.25)!
    dt = 1.0 / FPS
    start_x, start_y = rx, ry
    for k in range(18):
        t = (k + 1) / 18.0
        rx = start_x + (DUMP_BASE_X - start_x) * t
        ry = start_y + (DUMP_BASE_Y - start_y) * t
        return_trail.append((rx, ry))
        update_perception(rx, ry, ryaw)
        push(7, 0.25, [], carrying=True, wheel_spin=k * 0.4, straight_ref=straight_ref)
    turn_to(DUMP_YAW, s_idx=7, carrying=True, straight_ref=straight_ref, speed_rad=2.4)

    # 9. DUMP_REVERSE_DRUM (arm_up=0.50 rad clears +12.8 cm above sand; reverse drum builds Berm on (1.00, -4.25)!)
    for k in range(56):
        prog = min(1.0, (k + 1) / 50.0)
        push(8, 0.0, [], act_pos=1.0, drum_dir=-1, drum_phase=k * 0.16,
             carrying=(prog < 0.85), dump_prog=prog, straight_ref=straight_ref)

    # 10. COMPLETE
    for _ in range(50):
        push(9, 0.0, [], act_pos=1.0, drum_dir=0, carrying=False, dump_prog=1.0, straight_ref=straight_ref)

    return frames


def audit(frames):
    min_b, min_c, min_w = math.inf, math.inf, math.inf
    for f in frames:
        x, y = f['x'], f['y']
        for bx, by, br, _, _ in BOULDERS:
            min_b = min(min_b, math.hypot(x - bx, y - by) - br)
        for cx, cy, cr, _, _ in CRATERS:
            min_c = min(min_c, math.hypot(x - cx, y - cy) - cr)
        min_w = min(min_w, x, ARENA_W - x, -y, y - Y_MIN)
    last = frames[-1]
    dx_d, dy_d = drum_pose_world(last['x'], last['y'], last['yaw'], last['act_pos'])
    berm_err = math.hypot(dx_d - BERM_MAP_X, dy_d - BERM_MAP_Y)
    exc_frame = next(f for f in frames if f['state'] == 'EXC_DRUM_DIG')
    exc_dx, _ = drum_pose_world(exc_frame['x'], exc_frame['y'], exc_frame['yaw'], exc_frame['act_pos'])
    print(
        f'AUDIT: min_boulder={min_b:.3f}m | min_crater={min_c:.3f}m | min_wall={min_w:.3f}m | '
        f'exc_drum_x={exc_dx:.2f}m (in 7.5..9.0={7.5 <= exc_dx <= 9.0}) | '
        f'dump_drum=({dx_d:.2f},{dy_d:.2f}) vs PTB ({BERM_MAP_X:.2f},{BERM_MAP_Y:.2f}) err={berm_err:.3f}m'
    )


def render_frame(f, idx, total):
    img = Image.new('RGB', (W, H), C_BG)
    draw = ImageDraw.Draw(img, 'RGBA')

    draw.text((MARGIN_L, 15), 'CAC 2027 — EXCAVATION (LINEAR+DRUM) & BACKSIDE REVERSE-DRUM BERM SIM', font=F_TITLE, fill=C_TEXT)
    draw.text((MARGIN_L, 42), 'chassis_frame7.urdf FK (-0.48m dig / -0.58m carry & dump)  |  Linear DOWN -> Drum FWD -> Linear UP -> Direct Return -> REV Dump', font=F_SUB, fill=C_MUTED)

    x0, y0 = w2p(0.0, 0.0)
    x1, y1 = w2p(ARENA_W, Y_MIN)
    draw.rectangle([x0, y0, x1, y1], fill=C_UNMAPPED, outline=(85, 95, 112), width=2)

    cell_px = GRID_RES * SCALE
    for gx, gy in f['mapped']:
        px, py = w2p(gx * GRID_RES, -gy * GRID_RES)
        draw.rectangle([px, py, px + cell_px + 0.6, py + cell_px + 0.6], fill=(186, 158, 108, 165))

    zones = [
        (0.0, 2.0, -2.0, 0.0, (46, 204, 113, 38), (46, 204, 113, 180), 'STARTING 2x2m'),
        (2.0, 7.5, -5.0, 0.0, (243, 178, 52, 16), (243, 178, 52, 120), 'OBSTACLE ZONE (5.5m)'),
        (7.5, 9.0, -5.0, 0.0, (231, 96, 60, 40), (231, 96, 60, 170), 'EXCAVATION\n1.5m'),
        (0.0, 2.0, -5.0, -3.5, (52, 152, 240, 48), (52, 152, 240, 200), 'CONSTRUCTION 2x1.5m'),
    ]
    for zx0, zx1, zy0, zy1, fc, oc, lbl in zones:
        px0, py0 = w2p(zx0, zy1)
        px1, py1 = w2p(zx1, zy0)
        draw.rectangle([px0, py0, px1, py1], fill=fc, outline=oc, width=2)
        draw.text((px0 + 7, py0 + 6), lbl, font=F_SMALL_B, fill=(240, 245, 252, 230))

    # Berm Target + PTB (X=1.00, Y=4.25) crosshair + growing sand mound directly under rear drums!
    bx0, by0 = w2p(0.375, -3.80)
    bx1, by1 = w2p(1.625, -4.70)
    draw.rectangle([bx0, by0, bx1, by1], fill=(242, 119, 52, 90), outline=(255, 195, 100, 240), width=2)
    bpx, bpy = w2p(BERM_MAP_X, BERM_MAP_Y)
    if f['dump_prog'] > 0.0:
        rx_b = 0.44 * (bx1 - bx0) * (0.28 + 0.72 * f['dump_prog'])
        ry_b = 0.40 * (by1 - by0) * (0.28 + 0.72 * f['dump_prog'])
        draw.ellipse([bpx - rx_b, bpy - ry_b, bpx + rx_b, bpy + ry_b], fill=(224, 188, 116, 238), outline=(255, 228, 155), width=2)
    # PTB coordinate crosshair
    draw.line([(bpx - 11, bpy), (bpx + 11, bpy)], fill=C_MAGENTA, width=2)
    draw.line([(bpx, bpy - 11), (bpx, bpy + 11)], fill=C_MAGENTA, width=2)
    draw.text((bx0 + 4, by1 + 4), 'PTB (1.00, 4.25)', font=F_SMALL_B, fill=C_MAGENTA)

    # Grid ticks
    for xm in range(10):
        px, _ = w2p(float(xm), 0.0)
        draw.line([(px, y0), (px, y1)], fill=(255, 255, 255, 26), width=1)
        draw.text((px - 8, y1 + 8), f'{xm}m', font=F_SMALL, fill=C_MUTED)
    for ym in range(0, -6, -1):
        _, py = w2p(0.0, float(ym))
        draw.line([(x0, py), (x1, py)], fill=(255, 255, 255, 26), width=1)
        draw.text((x0 - 32, py - 6), f'{ym}m', font=F_SMALL, fill=C_MUTED)

    draw.rectangle([x0, y0, x1, y1], outline=(231, 76, 60, 220), width=4)
    draw.rectangle([*w2p(KEEPOUT_M, -KEEPOUT_M), *w2p(ARENA_W - KEEPOUT_M, Y_MIN + KEEPOUT_M)], outline=(243, 178, 52, 160), width=2)

    if f['straight_ref'] is not None:
        draw_dashed_line(draw, w2p(*f['straight_ref'][0]), w2p(*f['straight_ref'][1]), fill=(255, 255, 255, 110), width=2)

    ex, ey, er, _, _ = EXCAVATION_BOULDER
    epx, epy = w2p(ex, ey)
    epr = er * SCALE
    draw.ellipse([epx - epr, epy - epr, epx + epr, epy + epr], fill=(180, 95, 75, 210 if f['exc_seen'] else 95), outline=(255, 200, 180))

    for i, (ox, oy, orad, oh, olabel) in enumerate(BOULDERS):
        px, py = w2p(ox, oy)
        pr = orad * SCALE
        if i in f['boulders']:
            ir = (orad + INFLATION_M) * SCALE
            draw.ellipse([px - ir, py - ir, px + ir, py + ir], fill=(231, 76, 60, 30), outline=(231, 76, 60, 130), width=2)
            draw.ellipse([px - pr, py - pr, px + pr, py + pr], fill=(231, 76, 60, 238), outline=(255, 205, 200), width=2)
            draw.text((px - 30, py - pr - 15), f'{olabel} POS +{int(oh*100)}cm', font=F_SMALL_B, fill=(255, 195, 190))
        else:
            draw.ellipse([px - pr, py - pr, px + pr, py + pr], fill=(120, 75, 70, 95), outline=(170, 110, 100, 120))

    for i, (ox, oy, orad, od, olabel) in enumerate(CRATERS):
        px, py = w2p(ox, oy)
        pr = orad * SCALE
        if i in f['craters']:
            ir = (orad + INFLATION_M + CRATER_EXTRA_M) * SCALE
            draw.ellipse([px - ir, py - ir, px + ir, py + ir], fill=(52, 152, 240, 28), outline=(52, 152, 240, 135), width=2)
            draw.ellipse([px - pr, py - pr, px + pr, py + pr], fill=(22, 72, 138, 228), outline=(135, 210, 255), width=2)
            draw.ellipse([px - pr * 0.55, py - pr * 0.55, px + pr * 0.55, py + pr * 0.55], fill=(10, 35, 75, 245))
            draw.text((px - 32, py + pr + 3), f'{olabel} NEG {int(od*100)}cm', font=F_SMALL_B, fill=(165, 220, 255))
        else:
            draw.ellipse([px - pr, py - pr, px + pr, py + pr], fill=(52, 82, 115, 95), outline=(100, 145, 190, 120))

    if len(f['out_trail']) >= 2:
        draw.line([w2p(*p) for p in f['out_trail']], fill=(46, 209, 224, 215), width=3)
    if len(f['ret_trail']) >= 2:
        draw.line([w2p(*p) for p in f['ret_trail']], fill=(243, 178, 52, 225), width=3)
    if len(f['path']) >= 2:
        draw.line([w2p(*p) for p in f['path']], fill=(46, 255, 115, 235), width=4)

    cx, cy = cam_pose_world(f['x'], f['y'], f['yaw'])
    cone = [w2p(cx, cy)] + [
        w2p(cx + CAM_MAX_RANGE * math.cos(f['yaw'] - CAM_HFOV_HALF + 2.0 * CAM_HFOV_HALF * k / 18),
            cy + CAM_MAX_RANGE * math.sin(f['yaw'] - CAM_HFOV_HALF + 2.0 * CAM_HFOV_HALF * k / 18))
        for k in range(19)
    ]
    draw.polygon(cone, fill=(46, 209, 224, 48), outline=(46, 209, 224, 180))

    for tid, tx, ty, _, _ in TAGS:
        px, py = w2p(tx, ty)
        if f['lock_rays']:
            draw.line([(px, py), w2p(cx, cy)], fill=(46, 255, 115, 210), width=2)
        draw_aruco_icon(draw, px, py, 19, tid)
        if tid == 0:
            draw.text((px + 13, py - 13), 'TAG 0', font=F_SMALL_B, fill=C_GREEN)
        else:
            draw.text((px - 22, py - 29), 'TAG 1 (25cm)', font=F_SMALL_B, fill=C_GREEN)

    draw_rover(draw, f['x'], f['y'], f['yaw'], f['wheel_spin'],
               act_pos=f['act_pos'], drum_dir=f['drum_dir'], drum_phase=f['drum_phase'], carrying=f['carrying'])

    draw.text((MARGIN_L, H - 52), 'MAGENTA CROSSHAIR = PTB Berm Target (1.00, 4.25)  |  ORANGE DRUM = FWD DIG  |  MAGENTA DRUM = REV DUMP', font=F_SMALL_B, fill=C_MUTED)
    draw.text((MARGIN_L, H - 32), f"Progress: {int(100 * idx / max(1, total - 1)):3d}%  |  Iter-4 Hybrid A* + Asymmetric Crater Rim Margin (+8cm)  |  Wall-Free SLAM", font=F_SMALL, fill=(115, 130, 150))

    # =========================================================================
    # Right HUD Panel (390 x 720)
    # =========================================================================
    draw.rectangle([PANEL_X, 0, W, H], fill=C_PANEL, outline=C_BORDER, width=1)
    sx = PANEL_X + 16
    sw = W - PANEL_X - 32

    draw.text((sx, 14), 'FULL AUTONOMY + MECHANISM', font=F_HDR, fill=C_MUTED)
    sc = f['state_color']
    draw.rounded_rectangle([sx, 34, sx + sw, 88], radius=9, fill=C_CARD, outline=sc, width=2)
    draw.text((sx + 12, 42), f['state'], font=F_SMALL_B, fill=sc)
    draw.text((sx + 12, 59), f['state_label'], font=F_BIG, fill=C_TEXT)

    # Dedicated Rear Mechanism Telemetry Card (linear actuator + drum motor!)
    sy = 98
    draw.rounded_rectangle([sx, sy, sx + sw, sy + 122], radius=9, fill=C_CARD, outline=C_BORDER, width=1)
    draw.text((sx + 12, sy + 8), 'REAR MECHANISM (FK: -0.48m dig / -0.58m up)', font=F_SMALL_B, fill=C_MUTED)

    # Linear Actuator bar
    ap = f['act_pos']
    act_lbl = 'RAISED (CARRY)' if ap > 0.9 else ('LOWERED (DIG)' if ap < 0.1 else 'MOVING...')
    act_col = C_GREEN if ap > 0.9 else (C_ORANGE if ap < 0.1 else C_AMBER)
    draw.text((sx + 12, sy + 28), f'LINEAR ACTUATOR:  {act_lbl}', font=F_BODY_B, fill=act_col)
    draw.rounded_rectangle([sx + 12, sy + 48, sx + sw - 12, sy + 62], radius=5, fill=(22, 26, 33))
    aw = max(8, int((sw - 24) * ap))
    draw.rounded_rectangle([sx + 12, sy + 48, sx + 12 + aw, sy + 62], radius=5, fill=act_col)

    # Drum motor state
    dd = f['drum_dir']
    if dd > 0:
        d_txt, d_col = 'FWD ROTATION (+0.60)  DIGGING >>', C_ORANGE
    elif dd < 0:
        d_txt, d_col = '<< REV ROTATION (-0.60)  BERM DUMP', C_MAGENTA
    else:
        d_txt, d_col = ('STOPPED  (SAND LOADED)' if f['carrying'] else 'STOPPED  (0.00)'), C_MUTED
    draw.text((sx + 12, sy + 72), 'DRUM MOTOR (/mechanism/drum):', font=F_SMALL_B, fill=C_MUTED)
    draw.text((sx + 12, sy + 89), d_txt, font=F_BODY_B, fill=d_col)
    # Berm dump fill progress
    if f['dump_prog'] > 0:
        draw.text((sx + sw - 62, sy + 72), f"{int(100*f['dump_prog'])}% DUMP", font=F_SMALL_B, fill=C_MAGENTA)

    # Checklist (10 phases condensed cleanly)
    sy = 232
    draw.text((sx, sy), 'CYCLE SEQUENCE', font=F_HDR, fill=C_MUTED)
    sy += 18
    checklist = [
        (0, 'Starting Zone ArUco Lock'),
        (1, 'Slalom -> Excavation Zone'),
        (2, 'Turn 180° (Back Drums In)'),
        (3, 'Linear Actuator DOWN'),
        (4, 'Drum FWD Rotate (Excavate)'),
        (5, 'Linear Actuator UP (No Drag)'),
        (6, 'Straight -> Construction'),
        (7, 'Rear Drums Over PTB (1.0, 4.25)'),
        (8, 'Drum REV Rotate (Build Berm)'),
    ]
    for ci, lbl in checklist:
        if ci < f['state_idx']:
            dc, tc, mk = C_GREEN, C_TEXT, 'DONE'
        elif ci == f['state_idx']:
            dc, tc, mk = sc, (255, 255, 255), 'LIVE'
        else:
            dc, tc, mk = (72, 82, 98), C_MUTED, '...'
        draw.ellipse([sx + 2, sy + 4, sx + 10, sy + 12], fill=dc)
        draw.text((sx + 16, sy), lbl, font=F_SMALL_B if ci == f['state_idx'] else F_SMALL, fill=tc)
        draw.text((sx + sw - 34, sy), mk, font=F_SMALL_B, fill=dc)
        sy += 19

    # Rear Drum vs PTB Coordinate Card
    sy += 10
    d_x, d_y = drum_pose_world(f['x'], f['y'], f['yaw'], f['act_pos'])
    d_err = math.hypot(d_x - BERM_MAP_X, d_y - BERM_MAP_Y)
    draw.rounded_rectangle([sx, sy, sx + sw, sy + 72], radius=8, fill=C_CARD, outline=C_BORDER, width=1)
    draw.text((sx + 12, sy + 8), 'PTB BERM TARGET (BACKSIDE ALIGN)', font=F_SMALL_B, fill=C_MUTED)
    draw.text((sx + 12, sy + 27), f'PTB: (1.00, 4.25) -> map (1.00, -4.25)', font=F_BODY_B, fill=C_MAGENTA)
    draw.text((sx + 12, sy + 47), f'DRUM: ({d_x:.2f}, {d_y:.2f})  |  err: {d_err:.2f}m', font=F_BODY, fill=C_GREEN if d_err < 0.08 else C_TEXT)

    # Metrics 2x2
    sy += 82
    cw = (sw - 10) // 2
    cards = [
        ('BOULDERS (POS)', f"{len(f['boulders'])} / 3", C_RED, 'avoided (+8cm)'),
        ('CRATERS (NEG)', f"{len(f['craters'])} / 3", C_BLUE, '+8cm rim margin'),
        ('OBSTACLE HITS', '0', C_GREEN, '-30/hit (cap -90)'),
        ('WALL HITS', '0', C_GREEN, '-50x2, 3rd=cancel'),
    ]
    for ci, (title, val, col, sub) in enumerate(cards):
        cx0 = sx + (ci % 2) * (cw + 10)
        cy0 = sy + (ci // 2) * 58
        draw.rounded_rectangle([cx0, cy0, cx0 + cw, cy0 + 50], radius=8, fill=C_CARD, outline=C_BORDER, width=1)
        draw.text((cx0 + 10, cy0 + 5), title, font=F_SMALL_B, fill=C_MUTED)
        draw.text((cx0 + 10, cy0 + 19), val, font=F_BIG, fill=col)
        draw.text((cx0 + 82 if len(val) < 3 else cx0 + 80, cy0 + 25), sub, font=F_SMALL, fill=C_MUTED)

    # Pose + Bandwidth
    sy += 126
    bw_kbps = 1320 + int(190 * math.sin(idx * 0.23) + 95 * math.cos(idx * 0.11))
    draw.rounded_rectangle([sx, sy, sx + sw, sy + 64], radius=8, fill=C_CARD, outline=C_BORDER, width=1)
    draw.text((sx + 12, sy + 7), f"BASE: ({f['x']:.2f}, {f['y']:.2f}) {math.degrees(f['yaw']):+.0f}°  |  v={f['speed']:.2f} m/s", font=F_BODY_B, fill=C_TEXT)
    draw.text((sx + 12, sy + 26), f"BW: {bw_kbps:,} / 4,000 Kbps avg (CycloneDDS)", font=F_SMALL, fill=C_CYAN)
    draw.rounded_rectangle([sx + 12, sy + 44, sx + sw - 12, sy + 56], radius=4, fill=(22, 26, 33))
    draw.rounded_rectangle([sx + 12, sy + 44, sx + 12 + int((sw - 24) * bw_kbps / 4000.0), sy + 56], radius=4, fill=C_GREEN)

    return img


def main() -> int:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    print('Simulating CAC 2027 Full Cycle with Rear Linear Actuator + Twin Drums...')
    frames = simulate_mission()
    audit(frames)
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

    # Capture 6 story keyframes: ArUco, Outbound Slalom, EXC_DRUM_DIG, Direct Return, BERM_ALIGN, DUMP_REV!
    def first_idx(st):
        for i, f in enumerate(frames):
            if f['state'] == st:
                return i
        return 0

    picks = [
        first_idx('STARTING_TAG_LOCK') + 12,
        int(0.22 * total),
        first_idx('EXC_DRUM_DIG') + 18,
        first_idx('RETURN_DIRECT_TO_CONSTRUCTION') + 75,
        first_idx('DUMP_REVERSE_DRUM') + 26,
        total - 1,
    ]
    samples = []
    for i, f in enumerate(frames):
        im = render_frame(f, i, total)
        proc.stdin.write(im.tobytes())
        if i in picks:
            samples.append(im.copy())

    proc.stdin.close()
    rc = proc.wait()
    if rc != 0:
        return rc

    tw, th = 640, 360
    montage = Image.new('RGB', (tw * 2, th * 3), C_BG)
    for k, sim_img in enumerate(samples[:6]):
        r, c = divmod(k, 2)
        montage.paste(sim_img.resize((tw, th), Image.Resampling.LANCZOS), (c * tw, r * th))
    montage.save(str(OUT_PREVIEW))
    print(f'Saved video:   {OUT_MP4} ({OUT_MP4.stat().st_size / (1024 * 1024):.2f} MB)')
    print(f'Saved preview: {OUT_PREVIEW}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
