# Starting-Zone AprilTag (`tag36h11`) Print Sheets — CAC 2027

These are **exact official `AprilRobotics/apriltag` `tag36h11`** markers matching `src/rover_perception/config/apriltag.yaml` (`family: 36h11`, IDs `0` and `1`).  
*(Earlier `DICT_4X4_50` ArUco generator was replaced because `apriltag_ros` expects `tag36h11`.)*

## Which File Should I Print?
| Paper Size | Files (PDF ready to print) | Black Square (`apriltag.yaml size`) | Total Cutout (with white quiet zone) |
| :--- | :--- | :--- | :--- |
| **A3** *(Recommended — max legal CAC 2027 size)* | `apriltag_36h11_id0_wall_a_A3_20cm_total25cm.pdf`<br>`apriltag_36h11_id1_wall_b_A3_20cm_total25cm.pdf` | **`20.0 cm × 20.0 cm`** (`size: 0.20`) | **`25.0 cm × 25.0 cm`** *(≤ 25 cm max even including border!)* |
| **A4** *(Standard printer sheet)* | `apriltag_36h11_id0_wall_a_A4_16cm.pdf`<br>`apriltag_36h11_id1_wall_b_A4_16cm.pdf` | **`16.0 cm × 16.0 cm`** (`size: 0.16`) | **`20.0 cm × 20.0 cm`** |

*(High-res 300 DPI PNG copies of all 4 sheets are also stored in this folder.)*

## Printing Checklist
1. Open the **PDF** file and print at **100% / Actual Size** (**DO NOT** choose *"Fit to Page"* / *"Shrink to Printable Area"*).
2. Use **matte, non-glare paper** (no glossy lamination — arena lights cause glare).
3. Verify with a ruler that the **10 cm calibration bar** at the bottom of the sheet measures **exactly 100 mm**.
4. Cut along the dashed grey border (leave the full white quiet zone intact!).
5. Mount with **non-damaging tape/mount**, **TOP / UP arrow pointing up**, center **≤ 60 cm** high (`0.45 m`):

| Marker | Wall | Arena Coordinates (`cac_arena.yaml`) | Normal Direction |
| :--- | :--- | :--- | :--- |
| **ID 0** | Starting Zone Wall A (back wall) | `x = 0.00 m, y = -1.00 m, z = 0.45 m` | `+X` (into arena) |
| **ID 1** | Starting Zone Wall B (top wall) | `x = 1.00 m, y = 0.00 m, z = 0.45 m` | `-Y` (into arena) |

> **Important:** If you print the **A4 sheets**, update `size: 0.16` and `sizes: [0.16, 0.16]` in `src/rover_perception/config/apriltag.yaml` so camera distance estimates are exact!

## Regenerate Anytime
```bash
python3 scripts/generate_aruco_markers.py
```
