# CAC 2027 Official Rulebook Compliance Audit (`new_PS_CAC_(2).pdf`)

Verified line-by-line against the official **Shaastra 2027 Caterpillar Autonomy Challenge** problem statement (`new_PS_CAC_(2).pdf`, 12 pages).

---

## 1. Arena & Obstacles (Page 2)
| Rule | Official Spec | Repo Status |
| :--- | :--- | :--- |
| Arena size | `~9 m × 5 m`, `~30 cm` tilled dry sand | ✅ `cac_arena.yaml`, `arena_zones.yaml` (`x ∈ [0, 9]`, `y ∈ [-5, 0]`) |
| Starting Zone | `2 m` wide (`x ∈ [0, 2], y ∈ [-2, 0]`), **no rocks/craters** | ✅ Clear in `cac_arena.yaml` & simulation |
| Obstacle Zone | `5.5 m` wide (`x ∈ [2, 7.5]`), `≥3` boulders (`30–40 cm` dia) + `≥3` craters (`40–50 cm` wide) | ✅ `terrain_core.py` detects `+8 cm` boulders & `-8 cm`/gradient craters |
| Excavation Zone | `1.5 m` wide (`x ∈ [7.5, 9]`), smaller boulders allowed, no penalties | ✅ No obstacle penalties applied in Excavation Zone |
| Construction Zone & Berm | `2.0 × 1.5 m` (`x ∈ [0, 2], y ∈ [-5, -3.5]`), Berm `1.25 × 0.90 m` | ✅ Center `[1.0, -4.25]`; rover crosses **inside** `y ≤ -3.50` |
| No pre-loaded obstacle maps | Autonomy Rule 6 (p. 7) | ✅ `cac_arena.yaml` contains **zones only** (`test_config_files.py` asserts no obstacle keys) |

## 2. Robot, E-Stop & Power Meter (Pages 3–5)
| Rule | Official Spec | Status / Action Needed Before Inspection |
| :--- | :--- | :--- |
| Payload envelope | `≤ 1.5 m × 0.75 m × 0.75 m` stowed, `≤ 80 kg` | ✅ Footprint `1.03 × 0.73 m` (verify total mass including battery + markers ≤ 80 kg!) |
| Prohibited hardware | No GPS, no rubber pneumatic tires, no ultrasonic proximity sensors, no hydraulics, no touch sensors | ✅ None used anywhere in stack |
| Orientation arrows | 3 marked arrows: Length (1), Width (2), Forward starting direction (3) | ⚠️ Apply physical arrows on chassis before inspection |
| E-STOP | Single unmodified COTS red mushroom button `≥ 40 mm`, manual reset, isolates battery from controllers | ⚠️ Hardware check during inspection (software `/estop` latch is secondary only) |
| Power meter | COTS logger (e.g. `PZEM-051`) **between battery & kill switch**, mounted high & visible (`-30 pt` penalty if miswired!) | ⚠️ Hardware check during inspection |

## 3. Navigation, Autonomy & Wall Prohibition (Pages 7–10)
| Rule | Official Spec | Repo Status |
| :--- | :--- | :--- |
| **No GPS / Compass / Magnetometer** | Must prove disabled/subtracted to judges | ✅ `imu.yaml: use_magnetometer: false`; `base_controller_node.py: orientation_covariance[0] = -1.0`; `ekf.yaml`: all `imu0` orientation flags `false` |
| **No walls for SLAM / nav / collision avoidance** | Must prove to inspection judges | ✅ 1) `terrain_obstacle_detector.py` strips `[0.35, 8.65] × [-4.65, -0.35]`<br>2) `rtabmap_params.yaml`: `Reg/Strategy: "0"` (visual only, no wall ICP), `subscribe_scan: false`, `Grid/RangeMax: "2.35"`<br>3) `arena_map_filter.py` masks `0.30 m` perimeter → `/map_filtered`<br>4) Nav2 uses virtual `/arena/keepout_mask` polygon |
| **No "Point and traverse"** | Travel Automation Rule 7 (p. 9) | ✅ Uses live RGB-D detection + Nav2 costmap + Smac Hybrid-A* + MPPI/RPP replanning |
| **Positive & negative obstacle avoidance** | `-30 pt` per hit/crater in Obstacle Zone (`-90 pt` cap in Full Autonomy; 1-time `-30 pt` in Travel Automation) | ✅ Both boulders (`> +8 cm`) and craters (`< -8 cm` + rim drop-off) feed `/perception/obstacles` with **`inflation_radius: 0.55 m`**, with craters projected to `z = +0.12 m` in the Nav2 obstacle cloud so 2D costmap marking is rock-solid |
| **Wall ramming** | `-50 pt` × 2; **3rd hit = run cancelled** | ✅ Virtual `0.45 m` keepout border keeps rover body clear of all 4 walls |
| **Excavation & dump rules** | Excavate in Excavation Zone only; **no bulldozing** (lift carried sand); verbal declaration to MCJ before hands-free mode | ✅ Mission FSM supports `mode:=cac_cycle` (`num_cycles:=1` for 450 pts / `2` for 600 pts); direct return from Excavation → Construction Zone crossing inside `y ≤ -3.50` |

## 4. Communications & Bandwidth (Page 11)
| Rule | Official Spec | Repo Status |
| :--- | :--- | :--- |
| Wi-Fi settings | Assigned SSID (visible, WPA2/WPA3), 2.4 GHz @ 20 MHz only (or 5 GHz), no external PA, no Zigbee/Class-1 BT | ⚠️ Configure competition router at venue |
| **Avg bandwidth ≤ `4,000 Kbps`** | No peak limit | ✅ `rmw_cyclonedds_cpp`, `cyclonedds.xml`, compressed RGB @ 2 Hz, throttled RViz cloud @ 2 Hz, `scripts/check_bandwidth.sh` |

## 5. Beacons & Fiducial Markers (Page 12)
| Rule | Official Spec | Repo Status |
| :--- | :--- | :--- |
| Mounting location | **2 Starting-Zone perimeter walls only**, non-damaging (tape/clamps/rods, no screws/holes) | ✅ Wall A (`x=0, y=-1.0, z=0.45`), Wall B (`x=1.0, y=0, z=0.45`) |
| Max size & height | **`≤ 25 cm × 25 cm`**, **`≤ 60 cm` height**, matte non-glare, non-sharp | ✅ `apriltag.yaml: size: 0.25, max_tag_height_m: 0.60` |
| Single tag per marker | No multiple tags/QR codes on same marker | ✅ Enforced in `markers/README.md` and `generate_aruco_markers.py` |
| Laser eye safety | Class I / Class II / `< 5 mW` only | ✅ **Orbbec Gemini E** is a **Class 1 laser** Active Stereo IR product |
| Autonomous use only | No human-in-the-loop interpretation | ✅ `apriltag_localizer.py` runs autonomously onboard; ignored outside Starting Zone |
