# Starting-Zone ArUco / AprilTag Placement (CAC 2027)

Competition rules permit **single markers only** (`max 25 cm × 25 cm`, mounted **≤ 60 cm high**) on the **2 Starting-Zone perimeter walls only**.

| Marker | Wall | Arena Coordinates (`cac_arena.yaml`) | Normal Direction | Size |
| :--- | :--- | :--- | :--- | :--- |
| **ID 0** | Starting Zone Wall A (back wall) | `x = 0.00 m, y = -1.00 m, z = 0.45 m` | `+X` (into arena) | `25 cm × 25 cm` |
| **ID 1** | Starting Zone Wall B (top wall) | `x = 1.00 m, y = 0.00 m, z = 0.45 m` | `-Y` (into arena) | `25 cm × 25 cm` |

## Generate Printable ArUco PNGs (`DICT_4X4_50`)
```bash
sudo apt install python3-opencv
python3 scripts/generate_aruco_markers.py
```
Print the generated black square at **exact 25 cm × 25 cm** (100% scale, no "fit to page") on matte paper to avoid glare under arena lights.
