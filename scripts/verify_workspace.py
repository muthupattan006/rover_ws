#!/usr/bin/env python3
"""
Offline workspace verifier for CAC 2027 rover_ws (works without ROS 2 installed).

Checks:
  1. Python syntax compilation (py_compile) for every .py file.
  2. XML well-formedness for every package.xml, .xacro, and .xml file.
  3. Basic YAML structural sanity (indentation, tabs, colon keys, balanced brackets).
  4. CAC 2027 rule invariants across configs (no magnetometer yaw in EKF,
     Gemini E 0.20-2.50 m range alignment, wall filtering enabled, AprilTag height <= 0.60 m,
     inflation_radius >= 0.45 m, OrbbecSDK_ROS2 main branch).
  5. Pure-NumPy terrain_core unit test (if numpy is installed).
"""

import os
import py_compile
import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

WS_ROOT = Path(__file__).resolve().parent.parent
ERRORS = []


def ok(msg: str) -> None:
    print(f'  [PASS] {msg}')


def fail(msg: str) -> None:
    print(f'  [FAIL] {msg}')
    ERRORS.append(msg)


def check_python() -> None:
    print('\n1. Checking Python syntax...')
    py_files = sorted(WS_ROOT.rglob('*.py'))
    for f in py_files:
        if 'build' in f.parts or 'install' in f.parts or 'log' in f.parts:
            continue
        try:
            py_compile.compile(str(f), doraise=True)
        except py_compile.PyCompileError as e:
            fail(f'{f.relative_to(WS_ROOT)}: {e}')
    ok(f'Compiled {len(py_files)} Python files cleanly')


def check_xml() -> None:
    print('\n2. Checking XML / URDF / Xacro well-formedness...')
    xml_files = sorted(
        list(WS_ROOT.rglob('*.xml')) + list(WS_ROOT.rglob('*.xacro'))
    )
    for f in xml_files:
        if 'build' in f.parts or 'install' in f.parts or 'log' in f.parts:
            continue
        try:
            ET.parse(str(f))
        except ET.ParseError as e:
            fail(f'{f.relative_to(WS_ROOT)}: {e}')
    ok(f'Parsed {len(xml_files)} XML/Xacro files cleanly')


def check_yaml() -> None:
    print('\n3. Checking YAML / RViz files...')
    yaml_files = sorted(
        list(WS_ROOT.rglob('*.yaml'))
        + list(WS_ROOT.rglob('*.rviz'))
        + [WS_ROOT / 'rover_ws.repos']
    )
    try:
        import yaml  # type: ignore
        has_pyyaml = True
    except ImportError:
        has_pyyaml = False

    for f in yaml_files:
        text = f.read_text(encoding='utf-8')
        if '\t' in text:
            fail(f'{f.relative_to(WS_ROOT)}: contains tab characters')
        if has_pyyaml:
            try:
                yaml.safe_load(text)
            except Exception as e:
                fail(f'{f.relative_to(WS_ROOT)}: {e}')
        else:
            # Lightweight structural check when PyYAML isn't installed
            for i, line in enumerate(text.splitlines(), 1):
                stripped = line.strip()
                if not stripped or stripped.startswith('#') or stripped.startswith('-'):
                    continue
                if line.startswith(' ') and (len(line) - len(line.lstrip(' '))) % 2 != 0:
                    # Allow odd indentation only inside multi-line lists
                    if not re.match(r'^\s+(true|false|[-\d])', line):
                        fail(f'{f.relative_to(WS_ROOT)}:{i}: unexpected odd indent')
    mode = 'PyYAML safe_load' if has_pyyaml else 'structural sanity check'
    ok(f'Checked {len(yaml_files)} YAML/RViz files ({mode})')


def check_cac_rules() -> None:
    print('\n4. Checking CAC 2027 & Orbbec Gemini E rule invariants...')

    repos = (WS_ROOT / 'rover_ws.repos').read_text(encoding='utf-8')
    if 'version: main' in repos and 'v2-main' not in repos.split('version:')[1]:
        ok('OrbbecSDK_ROS2 pinned to `main` branch (required for Gemini E)')
    else:
        fail('OrbbecSDK_ROS2 must use `main` branch for Gemini E')

    gemini_launch = (WS_ROOT / 'src/rover_perception/launch/orbbec_gemini_e.launch.py').read_text()
    if 'gemini_e.launch.py' in gemini_launch and 'enable_accel' not in gemini_launch and 'enable_gyro' not in gemini_launch:
        ok('orbbec_gemini_e.launch.py uses gemini_e.launch.py without IMU flags')
    else:
        fail('orbbec_gemini_e.launch.py has wrong launch file or invalid IMU flags')

    ekf = (WS_ROOT / 'src/rover_slam/config/ekf.yaml').read_text()
    # Ensure imu0 roll/pitch/yaw orientation entries are strictly false
    if re.search(r'imu0_config:\s*\[false,\s*false,\s*false,\s*\n\s*false,\s*false,\s*false', ekf):
        ok('ekf.yaml hard-disables magnetometer / absolute orientation')
    else:
        fail('ekf.yaml did not confirm disabled magnetometer/orientation')

    perc = (WS_ROOT / 'src/rover_perception/config/perception_params.yaml').read_text()
    if 'enable_arena_wall_filter: true' in perc and 'max_range_m: 2.35' in perc:
        ok('perception_params.yaml matches Gemini E 2.35 m cap & enables wall filter')
    else:
        fail('perception_params.yaml missing wall filter or Gemini E range cap')

    for nav_file in ('nav2_params.yaml', 'nav2_params_rpp.yaml'):
        nav = (WS_ROOT / 'src/rover_navigation/config' / nav_file).read_text()
        radii = [float(x) for x in re.findall(r'inflation_radius:\s*([0-9.]+)', nav)]
        if radii and all(r >= 0.45 for r in radii) and 'obstacle_max_range: 2.35' in nav and 'keepout_filter' in nav and '/map_filtered' in nav:
            ok(f'{nav_file} enforces inflation_radius={radii} (>=0.45m), 2.35m range, /map_filtered & keepout_filter')
        else:
            fail(f'{nav_file} missing required CAC 2027 / Gemini E constraints (radii={radii})')

    rtab = (WS_ROOT / 'src/rover_slam/config/rtabmap_params.yaml').read_text()
    if 'Reg/Strategy: "0"' in rtab and 'subscribe_scan: false' in rtab and 'Grid/RangeMax: "2.35"' in rtab:
        ok('rtabmap_params.yaml enforces visual-only SLAM (no wall ICP) & 2.35 m range')
    else:
        fail('rtabmap_params.yaml missing wall-free SLAM constraints')

    april = (WS_ROOT / 'src/rover_perception/config/apriltag.yaml').read_text()
    m_size = re.search(r'^\s*size:\s*([0-9.]+)', april, re.MULTILINE)
    m_height = re.search(r'^\s*max_tag_height_m:\s*([0-9.]+)', april, re.MULTILINE)
    if m_size and m_height and 0.0 < float(m_size.group(1)) <= 0.25 and 0.0 < float(m_height.group(1)) <= 0.60:
        ok(f'apriltag.yaml enforces size={m_size.group(1)}m (<=0.25m) and max_tag_height_m={m_height.group(1)}m (<=0.60m)')
    else:
        fail('apriltag.yaml missing CAC 2027 size/height constraints')

    imu_cfg = (WS_ROOT / 'src/rover_config/config/hardware/imu.yaml').read_text()
    if 'use_magnetometer: false' in imu_cfg:
        ok('rover_config imu.yaml disables magnetometer')
    else:
        fail('rover_config imu.yaml does not disable magnetometer')

    cam_cfg = (WS_ROOT / 'src/rover_config/config/hardware/camera.yaml').read_text()
    if 'Orbbec Gemini E' in cam_cfg and 'has_imu: false' in cam_cfg:
        ok('rover_config camera.yaml configured for Orbbec Gemini E (no IMU)')
    else:
        fail('rover_config camera.yaml not updated for Orbbec Gemini E')

    ext_cfg = (WS_ROOT / 'src/rover_config/config/hardware/sensor_extrinsics.yaml').read_text()
    if '0.314159' in ext_cfg:
        ok('sensor_extrinsics.yaml sets 18 deg downward tilt for Gemini E')
    else:
        fail('sensor_extrinsics.yaml missing 18 deg camera tilt')


def check_terrain_core() -> None:
    print('\n5. Checking terrain_core.py unit test...')
    try:
        import numpy as np  # type: ignore
    except ImportError:
        print('  [SKIP] numpy not installed in this Python environment')
        return

    sys.path.insert(0, str(WS_ROOT / 'src/rover_perception'))
    from rover_perception.terrain_core import TerrainConfig, detect_terrain_obstacles

    rng = np.random.default_rng(123)
    gx, gy = np.meshgrid(np.linspace(0.9, 2.2, 40), np.linspace(-1.0, 1.0, 40))
    pts = np.column_stack([gx.ravel(), gy.ravel(), rng.normal(0.0, 0.005, gx.size)])

    bx, by, br = 1.55, -0.40, 0.18
    d_b = np.hypot(pts[:, 0] - bx, pts[:, 1] - by)
    pts[d_b < br, 2] = 0.22 * np.sqrt(1.0 - (d_b[d_b < br] / br) ** 2)

    cx, cy, cr = 1.65, 0.42, 0.23
    d_c = np.hypot(pts[:, 0] - cx, pts[:, 1] - cy)
    pts[d_c < cr, 2] = -0.20 * (1.0 - (d_c[d_c < cr] / cr) ** 2)

    # Synthetic arena wall at map y = -0.05 m (rover at map (3.0, -1.2))
    wall_x = np.linspace(1.2, 2.0, 20)
    wall_z = np.linspace(0.1, 0.5, 5)
    wx, wz = np.meshgrid(wall_x, wall_z)
    wall_pts = np.column_stack([wx.ravel(), np.full(wx.size, 1.15), wz.ravel()])
    pts_all = np.vstack([pts, wall_pts]).astype(np.float32)

    t_map_base = np.eye(4, dtype=np.float32)
    t_map_base[:3, 3] = [3.0, -1.2, 0.0]

    res = detect_terrain_obstacles(pts_all, TerrainConfig(), base_to_map=t_map_base)
    kinds = sorted(c.kind for c in res.clusters)
    if res.wall_points_filtered > 0 and 'boulder' in kinds and 'crater' in kinds:
        ok(
            f'Detected clusters={kinds}, filtered {res.wall_points_filtered} wall pts, '
            f'plane={tuple(round(v, 4) for v in res.plane)}'
        )
    else:
        fail(f'Unexpected terrain_core result: kinds={kinds}, wall_filtered={res.wall_points_filtered}')


def main() -> int:
    print(f'=== Verifying CAC 2027 rover_ws at {WS_ROOT} ===')
    check_python()
    check_xml()
    check_yaml()
    check_cac_rules()
    check_terrain_core()
    print('')
    if ERRORS:
        print(f'FAILED with {len(ERRORS)} error(s).')
        return 1
    print('ALL CHECKS PASSED!')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
