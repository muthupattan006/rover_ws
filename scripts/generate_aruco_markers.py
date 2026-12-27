#!/usr/bin/env python3
"""
Generate printable 25 cm x 25 cm ArUco (DICT_4X4_50) markers ID 0 and ID 1
for the CAC 2027 Starting Zone perimeter walls (mounted <= 60 cm high).

Requires OpenCV contrib (`pip install opencv-contrib-python` or `python3-opencv`).
"""
from pathlib import Path
import sys


def main() -> int:
    try:
        import cv2  # type: ignore
    except ImportError:
        print('ERROR: OpenCV not installed. Install with: sudo apt install python3-opencv')
        return 1

    if not hasattr(cv2, 'aruco'):
        print('ERROR: cv2.aruco module missing. Install opencv-contrib-python.')
        return 1

    out_dir = Path(__file__).resolve().parent.parent / 'src' / 'rover_perception' / 'markers'
    out_dir.mkdir(parents=True, exist_ok=True)

    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    px = 1000  # 1000x1000 px -> ~101 DPI when printed at 25 cm x 25 cm (crisp vector-like edges)
    for tag_id, wall_label in ((0, 'wall_a_x0_y-1.0_z0.45m'), (1, 'wall_b_x1.0_y0_z0.45m')):
        img = cv2.aruco.generateImageMarker(dictionary, tag_id, px, borderBits=1)
        # Add white quiet zone border (10% margin on each side)
        pad = 100
        canvas = cv2.copyMakeBorder(img, pad, pad, pad, pad, cv2.BORDER_CONSTANT, value=255)
        out_path = out_dir / f'aruco_4x4_50_id{tag_id}_{wall_label}.png'
        cv2.imwrite(str(out_path), canvas)
        print(f'Wrote {out_path} (print black square at EXACTLY 25 cm x 25 cm, center z <= 60 cm)')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
