# CAC 2027 Rover — ROS 2 Humble Terminal Commands Guide

Complete copy-paste terminal playbook for **Ubuntu 22.04 + ROS 2 Humble** covering your:
- **Single Arduino Mega 2560** (`firmware/mega_rover_bridge/mega_rover_bridge.ino` v0.3.0 — 4× BTS7960 + 4 active corner encoders `LF/LR/RF/RR` + optional I2C MPU6050 IMU)
- **EvoFox Elite X2 Pro Wireless Controller** (`P.Code: 387GR`)
- **Orbbec Gemini E** (`OrbbecSDK_ROS2` `main` branch, tilted `18°` down)
- **Official AprilTag `tag36h11`** Starting-Zone markers (`ID 0` & `ID 1`)
- **Exact `chassis_description` CAD meshes** (`chassis_frame7.urdf`, 23 STLs)
- **Nav2 + RTAB-Map + EKF** (no walls, no GPS, no magnetometer, avg Wi-Fi ≤ `4,000 Kbps`)

> **Every command below is written for ROS 2 Humble (`/opt/ros/humble/setup.bash`).**

---

## 1. Clone / Pull Latest Code & One-Time Install

```bash
# Clone fresh (skip if you already have ~/rover_ws)
cd ~
git clone https://github.com/muthupattan006/rover_ws.git

# Or pull latest updates
cd ~/rover_ws
git pull origin main

# Install all ROS 2 Humble deps (Nav2, RTAB-Map, EKF, AprilTag, CycloneDDS, Joy, OrbbecSDK_ROS2 main branch + udev)
chmod +x scripts/*.sh
ROS_DISTRO=humble ./scripts/install_deps.sh

# Allow serial port access for Arduino Mega (/dev/ttyACM0) & joystick without sudo (log out & back in once)
sudo usermod -aG dialout,input $USER
```

### Add CycloneDDS & Humble environment to `~/.bashrc` (run once on BOTH rover and laptop)

```bash
cat <<'EOF' >> ~/.bashrc
source /opt/ros/humble/setup.bash
if [ -f ~/rover_ws/install/setup.bash ]; then
  source ~/rover_ws/install/setup.bash
fi
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=file://$HOME/rover_ws/config/cyclonedds.xml
export ROS_DOMAIN_ID=42
EOF
source ~/.bashrc
```

*(Make sure rover and ground-station laptop use the **same `ROS_DOMAIN_ID`** and are on the same Wi-Fi network.)*

---

## 2. Build the Workspace (ROS 2 Humble)

```bash
cd ~/rover_ws
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash

# Fast partial rebuild after editing only hardware/teleop/configs:
colcon build --symlink-install --packages-select rover_config rover_hardware rover_teleoperation
source install/setup.bash
```

*(Quick offline syntax & CAC rule check anytime — works even without ROS 2):*
```bash
python3 ~/rover_ws/scripts/verify_workspace.py
```

---

## 3. Arduino Mega 2560 — Flash & Bench Test

1. Open `~/rover_ws/firmware/mega_rover_bridge/mega_rover_bridge.ino` in **Arduino IDE** (must replace the old `MEGA_ROVER_READY` sketch!).
2. Select **Board:** `Arduino Mega or Mega 2560` → **Port:** `/dev/ttyUSB0` (CH340 clone confirmed on `kuka@kuka-desktop`) → **Upload**.
3. Check the Mega port (already configured in `motor_controller.yaml` as `/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0`):

```bash
ls -l /dev/ttyUSB* /dev/ttyACM* /dev/serial/by-id/ 2>/dev/null
```

4. **Serial Monitor check (`115200` baud, Line ending: `Newline`):**
   - On reset, it must print **`I mega_rover_bridge 0.3.0 encoders=4 imu=none`** (or `imu=0x68`) — **NOT** `MEGA_ROVER_READY`.
   - `?` → repeats identify line & starts 50 Hz telemetry
   - `FWD` / `BWD` / `RT` / `LT` / `STOP` → direct motor test (**wheels lifted off the ground!**)
   - `C` → counts table | `D` → detailed diagnosis (`Counts/s`, `A/B edges`, `Invalid`) | `P` → raw A/B pin states | `R` → reset | `T` → 10-turn CPR

5. **ROS 2 encoder calibration tool (stop `base_controller` first, wheels lifted):**

```bash
# Hand-turn ONE wheel 10 full turns to verify CPR (~2786 counts/rev; LM & RM are disabled)
ros2 run rover_hardware encoder_monitor --port /dev/ttyUSB0 --turns 10

# Spin test at 25% duty (suggests encoder_signs / checks direction)
ros2 run rover_hardware encoder_monitor --port /dev/ttyUSB0 --spin-test 250
```

> **Enable feedback after bench test:**
> - Set `encoders_available: true` in `src/rover_config/config/hardware/odometry.yaml`.
> - If MPU6050 is wired on Mega `D20 (SDA) / D21 (SCL)` and `?` prints `imu=0x68`, set `available: true` in `src/rover_config/config/hardware/imu.yaml`.
> - Once your rear excavation board (linear actuator + drums) is connected, set `mechanism.enabled: true` in `src/rover_config/config/hardware/motor_controller.yaml`.

---

## 4. Print & Configure Starting-Zone AprilTags (`tag36h11`)

Print the ready-made PDFs in `src/rover_perception/markers/` at **100% / Actual Size** (**matte paper, no glare**, check the `100 mm` ruler bar!):

- **A3 (Recommended — `25 × 25 cm` total cutout, `20 cm` black square, default `size: 0.20`):**
  - `src/rover_perception/markers/apriltag_36h11_id0_wall_a_A3_20cm_total25cm.pdf` → Wall A (`x=0.00, y=-1.00, z=0.45 m`, facing `+X`)
  - `src/rover_perception/markers/apriltag_36h11_id1_wall_b_A3_20cm_total25cm.pdf` → Wall B (`x=1.00, y=0.00, z=0.45 m`, facing `-Y`)
- **A4 (`20 × 20 cm` total cutout, `16 cm` black square):**
  - `src/rover_perception/markers/apriltag_36h11_id0_wall_a_A4_16cm.pdf`
  - `src/rover_perception/markers/apriltag_36h11_id1_wall_b_A4_16cm.pdf`
  - **If printing A4**, update `size: 0.16` and `sizes: [0.16, 0.16]` in `src/rover_perception/config/apriltag.yaml`!

---

## 5. Preview Real 3D Rover CAD Model (`chassis_description`)

```bash
# Real SolidWorks STL meshes (chassis_frame7.urdf) + 18 deg tilted Gemini E camera frame
ros2 launch rover_description description.launch.py use_cad_meshes:=true use_jsp_gui:=true

# Optional: lightweight primitive boxes instead of STLs
ros2 launch rover_description description.launch.py use_cad_meshes:=false
```

---

## 6. Manual Driving — EvoFox Elite X2 Pro Wireless Controller

Plug in the EvoFox 2.4 GHz USB dongle (or USB cable) and verify Linux sees it:

```bash
ls -l /dev/input/js*
jstest /dev/input/js0
```

*(XInput mode: Left Stick Y = `axis 1`, Right Stick X = `axis 3`, `LB` = `button 4`, `RB` = `button 5`, `B` = `button 1`, D-pad = `axis 6/7`. If Right Stick X shows up as `axis 2` (DInput), change `angular_axis: 2` in `src/rover_teleoperation/config/joy_evofox_elite_x2_pro.yaml`.)*

### Option A — One-Command Bringup (Mega + EvoFox Joy + Orbbec Gemini E Camera + 3D CAD URDF)

```bash
# Terminal 1 (on Pi `kuka@kuka-desktop`) — connects Mega + Joystick + Gemini E camera feed
ros2 launch rover_navigation teleop_bringup.launch.py
# (Add enable_detector:=false for lightest CPU load; serial_port:=/dev/ttyUSB0 to override port)

# Terminal 2 — Enable motors (wheels lifted off the ground for first check!)
ros2 service call /base_controller/enable std_srvs/srv/SetBool "{data: true}"

# Laptop Terminal — View live compressed camera feed + 3D CAD rover in RViz2
ros2 launch rover_viz viz.launch.py
```

### Option B — Individual Terminals (Bench Testing)

```bash
# Terminal 1 — Single Arduino Mega 2560 base controller
ros2 launch rover_hardware hardware.launch.py

# Terminal 2 — Enable motors
ros2 service call /base_controller/enable std_srvs/srv/SetBool "{data: true}"

# Terminal 3 — EvoFox Elite X2 Pro joystick teleop (ROS 2 Humble uses device_id, NOT dev!)
ros2 run joy joy_enumerate_devices
ros2 launch rover_teleoperation joy_teleop.launch.py device_id:=0
```

**EvoFox controls:**
- Hold **`LB`** = deadman enable (release = instant stop)
- **Left Stick Y** = forward/back | **Right Stick X** = turn left/right
- Hold **`LB + RB`** = turbo speed (`1.0×`; `LB` alone = `0.5×`)
- **D-pad Up / Down** = rear linear actuator UP / DOWN (`/mechanism/actuator`)
- **D-pad Right / Left** = rear drum FWD dig / REV dump (`/mechanism/drum`)
- **`B`** = software E-stop (latched `/estop = true`)

**Reset software E-stop (motors stay disabled until re-enabled):**
```bash
ros2 service call /base_controller/reset_estop std_srvs/srv/Trigger "{}"
ros2 service call /base_controller/enable std_srvs/srv/SetBool "{data: true}"
```

**Keyboard teleop fallback (over SSH):**
```bash
ros2 run rover_teleoperation keyboard_teleop --ros-args \
  --params-file $(ros2 pkg prefix rover_teleoperation)/share/rover_teleoperation/config/teleop.yaml
```

---

## 7. Verify Individual Odom, IMU (Accel + Gyro, No Mag) & Fused EKF

```bash
# Check individual raw streams + fused EKF output exist
ros2 topic list | grep -E "odom|imu|rgbd_odom|apriltag|perception"

# Individual raw 6-wheel/4-encoder odometry
ros2 topic echo /odom --once

# Individual raw MPU6050 accel + gyro (verify orientation_covariance[0] == -1.0 -> NO magnetometer!)
ros2 topic echo /imu/data_raw --once

# Bias-corrected gyro + original accel (published by gyro_bias_tracker when enable_external_imu:=true)
ros2 topic echo /imu/data --once

# Individual Orbbec Gemini E RGB-D visual odometry
ros2 topic echo /rtabmap/rgbd_odom --once

# FUSED EKF output (wheel /odom + /rtabmap/rgbd_odom + optional /imu/data)
ros2 topic echo /odometry/filtered --once

# Check update rates
ros2 topic hz /odom
ros2 topic hz /imu/data_raw
ros2 topic hz /odometry/filtered
ros2 topic hz /perception/obstacles

# Verify TF tree (only ONE broadcaster for odom -> base_footprint!)
ros2 run tf2_tools view_frames
```

---

## 8. Offline Simulation Test (No Hardware / Camera Needed)

```bash
# Full Cycle (Starting Lock -> Excavation -> Direct Return -> Backside Berm Dump)
ros2 launch rover_navigation cac_autonomy.launch.py \
  sim:=true mode:=cac_cycle berm_x:=1.00 berm_y:=4.25 num_cycles:=1 use_rviz:=true

# Autonomous roaming practice
ros2 launch rover_navigation cac_autonomy.launch.py sim:=true mode:=roam use_rviz:=true
```

---

## 9. Live Competition Run (ROS 2 Humble — No Pre-Exploration Needed!)

Enter the **Pre-Task Briefing (PTB)** berm coordinates directly via `berm_x` and `berm_y` (measured from top-left Starting-Zone corner: `X` right, `Y` downward). Boulders and craters are detected **live** from the Orbbec Gemini E — nothing is pre-loaded.

### On the Rover (headless, saves CPU & Wi-Fi bandwidth)

```bash
# 1 Full Autonomy cycle (450 pts) — default MPPI controller
ros2 launch rover_navigation cac_autonomy.launch.py \
  mode:=cac_cycle berm_x:=1.00 berm_y:=4.25 num_cycles:=1 use_rviz:=false

# 2 Full Autonomy cycles (600 pts) + Mega MPU6050 accel/gyro fused into EKF (NO magnetometer!)
ros2 launch rover_navigation cac_autonomy.launch.py \
  mode:=cac_cycle berm_x:=1.00 berm_y:=4.25 num_cycles:=2 \
  enable_external_imu:=true use_rviz:=false

# Low-CPU Raspberry Pi 5 variant (Regulated Pure Pursuit controller)
ros2 launch rover_navigation cac_autonomy.launch.py \
  mode:=cac_cycle berm_x:=1.00 berm_y:=4.25 num_cycles:=2 \
  use_low_cpu_controller:=true enable_external_imu:=true use_rviz:=false
```

In a **second SSH terminal** on the rover, enable motors once judges give the start signal:

```bash
ros2 service call /base_controller/enable std_srvs/srv/SetBool "{data: true}"

# Monitor live mission state (STARTING_TAG_LOCK -> EXC_DRUM_DIG -> DUMP_REVERSE_DRUM -> COMPLETE)
ros2 topic echo /mission/state
```

### On Your Ground-Station Laptop (RViz2)

```bash
ros2 launch rover_viz viz.launch.py
```

---

## 10. Bandwidth Audit (`≤ 4,000 Kbps` Average Limit)

```bash
# Sample RViz2-facing topics for 10 s each
~/rover_ws/scripts/check_bandwidth.sh 10

# Total Wi-Fi interface throughput (500 KB/s = 4,000 Kbps)
ifstat -i wlan0 1 10
```

---

## 11. Regenerate Simulations, Benchmarks, or Print Sheets

```bash
cd ~/rover_ws
python3 scripts/generate_aruco_markers.py    # Printable tag36h11 A3/A4 PDFs + PNGs
python3 scripts/benchmark_planners.py        # 4-iteration planner comparison (10 random arenas)
python3 scripts/render_cac_simulation.py     # Full-cycle MP4 + preview PNG (exact CAD FK)
```

---

## 12. Quick Troubleshooting (ROS 2 Humble)

| Symptom | Fix |
| :--- | :--- |
| `cannot open /dev/ttyACM0` | Run `sudo usermod -aG dialout $USER`, re-login, and check `ls -l /dev/ttyACM*` (close Arduino Serial Monitor first!). |
| `no reply from mega_rover_bridge` | Flash `firmware/mega_rover_bridge/mega_rover_bridge.ino`, verify `115200` baud, check `connect_timeout_s: 6.0`. |
| Motors don't move in teleop | Check `~/enable` returned `true`, hold **`LB`**, verify no E-stop (`~/reset_estop`), check Mega `500 ms` watchdog. |
| Right stick doesn't turn rover | Run `jstest /dev/input/js0`; if Right Stick X is `axis 2`, set `angular_axis: 2` in `joy_evofox_elite_x2_pro.yaml`. |
| Rover jitters in RViz2 | Never run standalone `hardware.launch.py` with `publish_odom_tf:=true` alongside `slam.launch.py` EKF. (`cac_autonomy.launch.py` already passes `publish_odom_tf:=false` automatically!) |
| `/odometry/filtered` missing with IMU | Confirm `imu.available: true` in `imu.yaml` and Mega `?` prints `imu=0x68` (otherwise run with `enable_external_imu:=false`). |
| AprilTag not detected | Verify printed sheet is **`tag36h11`** (NOT ArUco `4x4_50`), matte paper, `size: 0.20` (A3) or `0.16` (A4) in `apriltag.yaml`. |
| Orbbec Gemini E not found | Confirm `OrbbecSDK_ROS2` is on **`main` branch** (NOT `v2-main`), udev rules installed, unplug/replug USB 2.0 cable. |
| Laptop RViz2 shows no topics | Verify same `ROS_DOMAIN_ID`, same Wi-Fi, `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`, and `CYCLONEDDS_URI` exported on both machines. |
