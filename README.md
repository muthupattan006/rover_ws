# CAC 2027 Autonomous Rover Workspace (`rover_ws`)

Complete ROS 2 workspace for the **Shaastra 2027 Caterpillar Autonomy Challenge (CAC 2027)** merging the real hardware packages (`rover_common`, `rover_config`, `rover_hardware`, `rover_teleoperation`) with the full **Orbbec Gemini E** perception, SLAM, Nav2 navigation, autonomous mission FSM, and RViz2 stack.

---

## Full-Cycle Mapping & Navigation Simulation

- **Simulation Video (MP4):** [`simulation/cac2027_full_cycle_sim.mp4`](simulation/cac2027_full_cycle_sim.mp4)
- **Keyframe Montage:**

![CAC 2027 Full-Cycle Simulation Preview](simulation/cac2027_preview.png)

Demonstrates Starting-Zone **ArUco/AprilTag** markers (`ID 0` at `[0.0, -1.0, 0.45]`, `ID 1` at `[1.0, 0.0, 0.45]`), live wall-free mapping (`/map_filtered`), positive boulders (`+8 cm`, RED) and negative craters (`-8 cm`, BLUE) with `+8 cm` asymmetric crater rim margin, and **1 complete Full Autonomy cycle (450 pts; `num_cycles:=2` = 600 pts)** using the exact **`chassis_frame7.urdf` rear linear actuator + twin mud drums (`-0.480 m` dig @ `0.00 rad` / `-0.583 m` travel & dump @ `0.50 rad`, drum radius `0.092 m`)**:
`STARTING_TAG_LOCK` → `SLALOM_TO_EXCAVATION` → `EXCAVATION_TURN_BACK` (rear drums deep in Excavation Zone) → `EXC_LINEAR_DOWN` → `EXC_DRUM_DIG` (forward drum spin) → `EXC_LINEAR_UP` (raised carry, no bulldozing) → **`RETURN_DIRECT_TO_CONSTRUCTION`** (straight across Obstacle Zone avoiding boulders & craters) → `BERM_BACKSIDE_ALIGN` (rear drums positioned directly above PTB `(berm_x, berm_y)`) → `DUMP_REVERSE_DRUM` (reverse drum spin builds berm) → `DUMP_CLEAR_RAISE` → `COMPLETE`.

- **Full Official Rulebook Audit (`new_PS_CAC_(2).pdf`):** [`docs/CAC2027_RULEBOOK_COMPLIANCE.md`](docs/CAC2027_RULEBOOK_COMPLIANCE.md)
- **Multi-Iteration Planner Benchmark (10 Arenas):** [`docs/PATH_PLANNING_ITERATIONS.md`](docs/PATH_PLANNING_ITERATIONS.md) · ![4-Iteration Comparison](simulation/cac2027_iterations_comparison.png)
- **ROS 2 Humble Terminal Commands Guide:** [`docs/TERMINAL_COMMANDS_HUMBLE.md`](docs/TERMINAL_COMMANDS_HUMBLE.md)

Re-render anytime with:
```bash
python3 scripts/benchmark_planners.py
python3 scripts/render_cac_simulation.py
```

---

## Hardware Configuration (Aligned With `rover_config`)

| Subsystem | Actual Hardware & Settings | Source File |
| :--- | :--- | :--- |
| **ROS 2 Target** | ROS 2 **Humble** (Ubuntu 22.04) — also compatible with Jazzy (`nav2` `::` plugins) | `scripts/install_deps.sh` |
| **Depth Camera** | **Orbbec Gemini E** (`G102200000`, `0x2BC5:0x065C`, USB 2.0, **OpenNI2**) — **`OrbbecSDK_ROS2` `main` branch** (NOT `v2-main`!), `640×480 @ 15 fps` depth (`0.20–2.50 m`, H79°×V62°), `640×480 @ 15 fps` RGB, D2C enabled, **NO onboard IMU**. | `rover_ws.repos`, `camera.yaml`, `orbbec_gemini_e.launch.py` |
| **Camera Mount** | Measured `[0.362, 0.038, 0.535]` m in `base_link` (`0.620 m` above floor), tilted **18° downward** (`rpy: [0, 0.314159, 0]`) so lower ray hits sand ~0.54 m ahead of the camera and upper ray still sees boulders & starting-zone AprilTags. | `sensor_extrinsics.yaml`, `rover_bot.urdf.xacro` |
| **Chassis / Wheels** | 6-wheel rocker-bogie (`radius: 0.085 m`, `effective_track_width: 0.601 m`, `base_link_height: 0.085 m`), Nav2 footprint `[-0.680, 0.350] × [-0.365, 0.365]` m (`padding: 0.03 m`, drum arm extends behind center). | `robot_dimensions.yaml`, `nav2_params.yaml` |
| **Drive / Encoders** | Single **Arduino Mega 2560** (`/dev/ttyACM0`, `mega_rover_bridge` v0.3.0): 4× BTS7960 (`500 Hz` Timer1 SW PWM: `RF 50/52`, `RM_RR 46/48`, `LF 38/40`, `LM_LR 42/44`) + 4 active OE-775 encoders (`LF D8/D9`, `LR D12/D13`, `RF D2/D3`, `RR A=D5/B=D4`; `LM/RM` disabled) + optional MPU6050 I2C (`D20/D21`). | `motor_controller.yaml`, `firmware/mega_rover_bridge/` |
| **Arena Frame** | `9.0 m × 5.0 m`, origin top-left of Starting Zone: `x ∈ [0, 9]`, **`y ∈ [-5, 0]`**; Starting `y ∈ [-2, 0]`; Construction `y ∈ [-5, -3.5]`; Berm center `[1.0, -4.25]` (`1.25×0.90 m`). | `cac_arena.yaml`, `arena_zones.yaml` |

> **Pre-field-test checklist (from `rover_config`):**
> - Confirm encoder counts/signs with `ros2 run rover_hardware encoder_monitor`, then set `encoders_available: true` in `src/rover_config/config/hardware/odometry.yaml` so `base_controller` publishes `/odom`, `odom → base_footprint`, and `/joint_states`.
> - Physically tilt the Gemini E mount down to **`18°`** (matching `sensor_extrinsics.yaml` & `rover_bot.urdf.xacro`). A flat (`0°`) mount at `0.62 m` creates a `~1.03 m` blind spot ahead of the wheels.
> - When the Mega MPU6050 IMU is wired & verified, set `imu.available: true` in `imu.yaml` and `sensor_extrinsics.yaml` and pass `enable_external_imu:=true` (orientation/magnetometer remain hard-disabled!).
> - Once the rear excavation board (linear actuator + twin drums) is wired to the Pi/serial bridge, set `mechanism.enabled: true` in `src/rover_config/config/hardware/motor_controller.yaml` so `base_controller` forwards `/mechanism/actuator` and `/mechanism/drum` (10 Hz, 0.5 s watchdog).

---

## CAC 2027 Rule Compliance Matrix

| Rule | Enforcement | Files |
| :--- | :--- | :--- |
| **No arena walls for SLAM / localization / collision avoidance** | Interior wall filter (`x ∈ [0.35, 8.65]`, `y ∈ [-4.65, -0.35]`), visual-only RTAB-Map (`Reg/Strategy: "0"`, no wall ICP), `arena_map_filter` masks `0.30 m` border → `/map_filtered`, Nav2 virtual `/arena/keepout_mask`. | `perception_params.yaml`, `rtabmap_params.yaml`, `arena_map_filter.py`, `arena_keepout_publisher.py` |
| **No GPS / No Compass / Magnetometer** | `imu.yaml` has `use_magnetometer: false`; `base_controller_node.py` sets `orientation_covariance[0] = -1.0`; `ekf.yaml` sets all `imu0` orientation flags to `false`. | `imu.yaml`, `base_controller_node.py`, `ekf.yaml` |
| **Starting-zone AprilTags only** | Single `tag36h11` markers (`size: 0.25 m`, `z = 0.45 m ≤ 0.60 m`) on the 2 starting-zone walls (`x = 0, y = -1.0` and `x = 1.0, y = 0.0`). Ignored outside Starting Zone. | `apriltag.yaml`, `apriltag_localizer.py` |
| **Boulders & Craters (`-30 pt` penalty)** | RANSAC ground plane + boulder (`> +8 cm`) + crater (`< -8 cm` + depth drop-off lip + `+8 cm` Nav2 rim dilation), `inflation_radius: 0.62 m` (`≥ 0.45 m`), Hybrid A\* soft-clearance planning. | `terrain_core.py`, `terrain_obstacle_detector.py`, `nav2_params.yaml` |
| **Bandwidth ≤ `4,000 Kbps` avg** | `rmw_cyclonedds_cpp`, compressed RGB at 2 Hz, throttled RViz obstacle cloud at 2 Hz, `scripts/check_bandwidth.sh`. | `config/cyclonedds.xml`, `orbbec_gemini_e.launch.py`, `scripts/check_bandwidth.sh` |

---

## Packages

```text
rover_ws/
├── config/cyclonedds.xml                  # Bandwidth-tuned CycloneDDS profile
├── firmware/mega_rover_bridge/            # Arduino Mega 2560 encoder + MPU6050 sketch
├── rover_ws.repos                         # Pins OrbbecSDK_ROS2 `main` branch (Gemini E)
├── scripts/                               # install_deps.sh, check_bandwidth.sh, verify_workspace.py
└── src/
    ├── chassis_description/               # Exact SolidWorks chassis_frame7.urdf + 23 STL meshes (29.80 kg CAD)
    ├── rover_common/                      # Shared config/QoS/transform/CAD-URDF helpers (from hardware ws)
    ├── rover_config/                      # Single source of truth YAML & DDS configs (from hardware ws)
    ├── rover_hardware/                    # Single Arduino Mega 2560 base_controller, IMU, vo_fuser
    ├── rover_teleoperation/               # Safe keyboard teleop (from hardware ws)
    ├── rover_description/                 # 6-wheel rocker-bogie xacro (uses chassis_description STLs) + Gemini E 18° mount
    ├── rover_perception/                  # Orbbec Gemini E launch + RANSAC boulder/crater + AprilTag + mock sim
    ├── rover_slam/                        # EKF + RTAB-Map (visual-only) + wall-masking map filter
    ├── rover_navigation/                  # Nav2 (Smac Hybrid-A* + MPPI/RPP + virtual keepout) + roam/cac_cycle FSM
    └── rover_viz/                         # Pre-configured cac_nav.rviz + launch file
```

---

## Build & Run

```bash
cd ~/rover_ws
chmod +x scripts/*.sh
./scripts/install_deps.sh

source /opt/ros/humble/setup.bash          # or /opt/ros/jazzy/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=file://$HOME/rover_ws/config/cyclonedds.xml
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash

# Offline simulation test (no camera or rover hardware required)
ros2 launch rover_navigation cac_autonomy.launch.py sim:=true mode:=cac_cycle berm_x:=1.00 berm_y:=4.25 num_cycles:=1 use_rviz:=true

# Real hardware onboard (Arduino Mega 2560 + Orbbec Gemini E)
ros2 launch rover_navigation cac_autonomy.launch.py mode:=cac_cycle berm_x:=1.00 berm_y:=4.25 num_cycles:=2 use_rviz:=false
ros2 launch rover_navigation cac_autonomy.launch.py mode:=roam use_rviz:=false
# Low-CPU Raspberry Pi 5 controller (Regulated Pure Pursuit)
ros2 launch rover_navigation cac_autonomy.launch.py mode:=cac_cycle berm_x:=1.00 berm_y:=4.25 use_low_cpu_controller:=true use_rviz:=false

# Ground-station laptop RViz2
ros2 launch rover_viz viz.launch.py

# EvoFox Elite X2 Pro Wireless Controller teleop (hold LB deadman, RB=turbo, B=e-stop, D-pad=actuator/drum)
ros2 launch rover_teleoperation joy_teleop.launch.py

# Verify offline without ROS 2 installed
python3 scripts/verify_workspace.py
```
