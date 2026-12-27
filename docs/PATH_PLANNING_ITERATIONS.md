# CAC 2027 Multi-Iteration Path Planning & Methodology Study

Evaluated **4 path-planning & obstacle-avoidance methodologies** across **10 randomized CAC 2027 arenas** (`9.0 m × 5.0 m` sand arena, `3–4` boulders `32–40 cm` dia, `3–4` craters `42–50 cm` wide, random Starting-Zone pose & heading, direct `Excavation → Construction` return crossing inside `y ≤ -3.50`) using [`scripts/benchmark_planners.py`](../scripts/benchmark_planners.py).

![4-Iteration Path Planning Comparison](../simulation/cac2027_iterations_comparison.png)

## 10-Arena Quantitative Benchmark Results

| Iteration | Methodology | Success | Avg Dist | Avg Turn (Sand Slip Risk) | Avg Min Boulder Edge | Avg Min Crater Edge | Collisions | Est. Score |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **Iter 1** | Baseline Grid A\* (`0.38 m` tight margin, sharp corners) | `100%` | `15.10 m` | **`17.51 rad`** ⚠️ | `0.403 m` | `0.414 m` | `0` | `450/450` |
| **Iter 2** | Uniform Inflated A\* + Naive Smooth (`0.48 m`) | `100%` | `14.51 m` | `2.95 rad` | `0.440 m` ⚠️ | `0.474 m` ⚠️ | `0` | `450/450` |
| **Iter 3** | Soft-Clearance Potential A\* + Corner-Safe Smooth | `100%` | `16.74 m` | `5.49 rad` | **`0.671 m`** | **`0.904 m`** | `0` | `450/450` |
| **Iter 4 ✅** | **Hybrid A\* `(x,y,θ)` + Asymmetric Crater Rim Margin (`+0.08 m`) + Soft-Clearance Field** | **`100%`** | **`16.25 m`** | **`4.79 rad`** | **`0.556 m`** | **`0.851 m`** | **`0`** | **`450/450`** |

*(Raw results saved in [`simulation/benchmark_results.json`](../simulation/benchmark_results.json). Rover half-width + padding = `0.395 m`.)*

## Why Iteration 4 Wins for Loose Dry Sand
1. **Eliminates zig-zag wheel slip (vs. Iter 1):** Cuts total turning angle by **`73%`** (`17.51 → 4.79 rad`), directly improving odometry accuracy and lowering `Wh` energy draw (better **BCP-Energy** score).
2. **Never cuts corners into craters (vs. Iter 2):** Naive smoothing in Iter 2 clipped inside the `0.48 m` safety buffer on tight random gates (`minB = 0.440 m`, `minC = 0.474 m`). Iter 4 keeps **`0.851 m`** crater clearance and **`0.556 m`** boulder clearance.
3. **Shorter & smoother than pure soft-clearance Grid A\* (vs. Iter 3):** Adds kinematic curvature awareness (`minimum_turning_radius: 0.72 m`), cutting path length by **`0.49 m`** and turning by **`13%`** (`5.49 → 4.79 rad`) while maintaining wide slalom corridors.
4. **Protects against loose-sand crater rim collapse:** Adds an **asymmetric `+0.08 m` dilation ring** around detected craters (negative obstacles) on `/perception/obstacles`, because dry-sand crater rims crumble under a 6-wheel rocker-bogie even when solid boulders do not.

## Deployed ROS 2 Parameter Updates
- [`src/rover_perception/config/perception_params.yaml`](../src/rover_perception/config/perception_params.yaml) & [`terrain_obstacle_detector.py`](../src/rover_perception/rover_perception/terrain_obstacle_detector.py):
  - `project_craters_to_nav2_z: true`, `crater_nav2_virtual_z: 0.12`, **`crater_nav2_inflation_dilation_m: 0.08`**
- [`src/rover_navigation/config/nav2_params.yaml`](../src/rover_navigation/config/nav2_params.yaml) & [`nav2_params_rpp.yaml`](../src/rover_navigation/config/nav2_params_rpp.yaml):
  - `inflation_radius: 0.62`, `cost_scaling_factor: 2.2` (soft corridor-centering field)
  - `SmacPlannerHybrid`: `minimum_turning_radius: 0.72`, `cost_penalty: 3.2`, `non_straight_penalty: 1.25`
