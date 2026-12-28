#!/usr/bin/env python3
"""
Generate EXACT official AprilTag `tag36h11` ID 0 and ID 1 printable PDF + PNG sheets
for the Shaastra 2027 Caterpillar Autonomy Challenge (CAC 2027) Starting Zone walls.

Matches `src/rover_perception/config/apriltag.yaml` (`family: 36h11`, IDs 0 & 1).
Zero OpenCV dependency — uses pure Python + Pillow with bit-patterns taken verbatim
from `AprilRobotics/apriltag-imgs` (`tag36_11_00000.png` and `tag36_11_00001.png`,
corresponding to `0x0000000d7e00984bUL` and `0x0000000dda664ca7UL` in `tag36h11.c`).

Outputs in `src/rover_perception/markers/`:
  1. A4 Print Sheets (210 x 297 mm @ 300 DPI) — fits 1 standard printer sheet:
       - Black outer square (`apriltag_ros size`): 16.0 cm x 16.0 cm (`size: 0.16`)
       - With 1-cell white quiet zone:            20.0 cm x 20.0 cm total cutout
  2. A3 Print Sheets (297 x 420 mm @ 300 DPI) — MAX legal CAC 2027 total cutout:
       - Black outer square (`apriltag_ros size`): 20.0 cm x 20.0 cm (`size: 0.20`)
       - With 2.5 cm white quiet zone:            25.0 cm x 25.0 cm total cutout
"""
from pathlib import Path
from PIL import Image, ImageDraw, ImageFont

# Official 10x10 bitmaps from AprilRobotics/apriltag-imgs/tag36h11/
# ('#' = black cell, '.' = white cell; outer 1-cell ring = white quiet zone,
#  next ring = 8x8 black border whose edge length is `apriltag_ros` `size`.)
TAG36H11_GRIDS = {
    0: [
        '..........',
        '.########.',
        '.#..#.#.#.',
        '.##...#.#.',
        '.##..####.',
        '.#.#.####.',
        '.##.#..##.',
        '.####.###.',
        '.########.',
        '..........',
    ],
    1: [
        '..........',
        '.########.',
        '.#..#..##.',
        '.##.#...#.',
        '.#....###.',
        '.##..####.',
        '.#.#..#.#.',
        '.###.##.#.',
        '.########.',
        '..........',
    ],
}

TAG_INFO = {
    0: {
        'slug': 'wall_a',
        'title': 'STARTING ZONE — WALL A  (x = 0.00 m, y = -1.00 m, center z = 0.45 m)',
        'normal': 'Faces +X into arena  |  Mount center <= 60 cm high',
    },
    1: {
        'slug': 'wall_b',
        'title': 'STARTING ZONE — WALL B  (x = 1.00 m, y = 0.00 m, center z = 0.45 m)',
        'normal': 'Faces -Y into arena  |  Mount center <= 60 cm high',
    },
}

DPI = 300
MM_PER_INCH = 25.4


def mm_to_px(mm: float) -> int:
    return int(round(mm * DPI / MM_PER_INCH))


def load_font(size_px: int, bold: bool = False):
    candidates = (
        ['/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf',
         '/usr/share/fonts/truetype/liberation/LiberationSans-Bold.ttf']
        if bold else
        ['/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf',
         '/usr/share/fonts/truetype/liberation/LiberationSans-Regular.ttf']
    )
    for path in candidates:
        if Path(path).is_file():
            return ImageFont.truetype(path, size_px)
    return ImageFont.load_default()


def draw_dashed_rect(draw, box, color=(150, 150, 150), width=4, dash=28, gap=18):
    x0, y0, x1, y1 = box
    # Top & bottom
    x = x0
    while x < x1:
        nx = min(x1, x + dash)
        draw.line([(x, y0), (nx, y0)], fill=color, width=width)
        draw.line([(x, y1), (nx, y1)], fill=color, width=width)
        x += dash + gap
    # Left & right
    y = y0
    while y < y1:
        ny = min(y1, y + dash)
        draw.line([(x0, y), (x0, ny)], fill=color, width=width)
        draw.line([(x1, y), (x1, ny)], fill=color, width=width)
        y += dash + gap


def build_tag_image(tag_id: int, black_square_mm: float, total_cutout_mm: float) -> Image.Image:
    """Render crisp tag36h11 with exact physical black square (8 cells) and white quiet zone."""
    grid = TAG36H11_GRIDS[tag_id]
    assert len(grid) == 10 and all(len(r) == 10 for r in grid)

    total_px = mm_to_px(total_cutout_mm)
    black_px = mm_to_px(black_square_mm)
    # 8x8 black inner marker region (grid rows/cols 1..8)
    quiet_px = (total_px - black_px) // 2

    canvas = Image.new('RGB', (total_px, total_px), (255, 255, 255))
    draw = ImageDraw.Draw(canvas)
    for gy in range(1, 9):
        for gx in range(1, 9):
            if grid[gy][gx] == '#':
                x0 = quiet_px + round((gx - 1) * black_px / 8.0)
                y0 = quiet_px + round((gy - 1) * black_px / 8.0)
                x1 = quiet_px + round(gx * black_px / 8.0) - 1
                y1 = quiet_px + round(gy * black_px / 8.0) - 1
                draw.rectangle([x0, y0, x1, y1], fill=(0, 0, 0))
    return canvas


def build_print_sheet(
    tag_id: int,
    paper_name: str,
    page_w_mm: float,
    page_h_mm: float,
    black_square_mm: float,
    total_cutout_mm: float,
    out_dir: Path,
) -> tuple[Path, Path]:
    pw, ph = mm_to_px(page_w_mm), mm_to_px(page_h_mm)
    img = Image.new('RGB', (pw, ph), (255, 255, 255))
    draw = ImageDraw.Draw(img)

    info = TAG_INFO[tag_id]
    f_title = load_font(mm_to_px(6.2 if paper_name == 'A4' else 7.8), bold=True)
    f_sub = load_font(mm_to_px(3.9 if paper_name == 'A4' else 4.9), bold=False)
    f_small = load_font(mm_to_px(3.3 if paper_name == 'A4' else 4.1), bold=False)
    f_bold = load_font(mm_to_px(3.7 if paper_name == 'A4' else 4.6), bold=True)

    # Header (well above marker quiet zone)
    draw.text((pw // 2, mm_to_px(13)), f'CAC 2027  —  AprilTag tag36h11  ID {tag_id}  ({paper_name})', font=f_title, fill=(20, 20, 20), anchor='mt')
    draw.text((pw // 2, mm_to_px(22)), info['title'], font=f_sub, fill=(45, 45, 45), anchor='mt')
    draw.text((pw // 2, mm_to_px(28.5)), info['normal'], font=f_small, fill=(80, 80, 80), anchor='mt')

    # Orientation indicator
    draw.text((pw // 2, mm_to_px(36.5)), '▲  TOP / UP (+Z)  ▲', font=f_bold, fill=(0, 90, 175), anchor='mt')

    # Marker centered horizontally
    tag_img = build_tag_image(tag_id, black_square_mm, total_cutout_mm)
    tag_x = (pw - tag_img.width) // 2
    tag_y = (ph - tag_img.height) // 2 - mm_to_px(2)
    img.paste(tag_img, (tag_x, tag_y))

    # Dashed cut line around the exact total white-quiet-zone cutout
    draw_dashed_rect(draw, (tag_x, tag_y, tag_x + tag_img.width, tag_y + tag_img.height),
                     color=(135, 135, 135), width=4, dash=30, gap=20)

    # Dimension summary below cut box
    black_cm = black_square_mm / 10.0
    total_cm = total_cutout_mm / 10.0
    y_info = tag_y + tag_img.height + mm_to_px(6.5)
    draw.text(
        (pw // 2, y_info),
        f'CUT LINE: {total_cm:.1f} cm × {total_cm:.1f} cm  |  BLACK SQUARE: {black_cm:.1f} cm × {black_cm:.1f} cm  |  apriltag.yaml size: {black_square_mm / 1000.0:.2f}',
        font=f_small,
        fill=(30, 30, 30),
        anchor='mt',
    )

    # Exact 100.0 mm (10 cm) calibration ruler bar to verify 100% print scale
    bar_w = mm_to_px(100.0)
    bar_h = mm_to_px(5.0)
    bar_x = (pw - bar_w) // 2
    bar_y = y_info + mm_to_px(9.0)
    draw.rectangle([bar_x, bar_y, bar_x + bar_w, bar_y + bar_h], fill=(255, 255, 255), outline=(0, 0, 0), width=4)
    # 1 cm alternating ticks
    for cm in range(10):
        tx0 = bar_x + round(cm * bar_w / 10.0)
        tx1 = bar_x + round((cm + 1) * bar_w / 10.0)
        if cm % 2 == 0:
            draw.rectangle([tx0, bar_y, tx1, bar_y + bar_h], fill=(0, 0, 0))
    draw.text((bar_x, bar_y + bar_h + mm_to_px(1.5)), '0 cm', font=f_small, fill=(20, 20, 20), anchor='lt')
    draw.text((bar_x + bar_w // 2, bar_y + bar_h + mm_to_px(1.5)), '5 cm', font=f_small, fill=(20, 20, 20), anchor='mt')
    draw.text((bar_x + bar_w, bar_y + bar_h + mm_to_px(1.5)), '10 cm', font=f_small, fill=(20, 20, 20), anchor='rt')
    draw.text((pw // 2, bar_y + bar_h + mm_to_px(6.8)), 'Measure bar above with a ruler: must be EXACTLY 100 mm', font=f_small, fill=(65, 65, 65), anchor='mt')

    # Footer printing rules
    draw.text(
        (pw // 2, ph - mm_to_px(13)),
        'PRINT AT 100% / ACTUAL SIZE (NO "FIT TO PAGE")  •  MATTE NON-GLARE PAPER  •  NON-DAMAGING TAPE/MOUNT',
        font=f_small,
        fill=(160, 40, 30),
        anchor='mb',
    )

    stem = f"apriltag_36h11_id{tag_id}_{info['slug']}_{paper_name}_{int(black_cm)}cm"
    if paper_name == 'A3':
        stem += f'_total{int(total_cm)}cm'
    png_path = out_dir / f'{stem}.png'
    pdf_path = out_dir / f'{stem}.pdf'

    img.save(png_path, dpi=(DPI, DPI))
    img.save(pdf_path, 'PDF', resolution=float(DPI))
    return png_path, pdf_path


def main() -> int:
    out_dir = Path(__file__).resolve().parent.parent / 'src' / 'rover_perception' / 'markers'
    out_dir.mkdir(parents=True, exist_ok=True)

    for tag_id in (0, 1):
        # 1. A4 sheet (210 x 297 mm): 16 cm black square + 2 cm quiet zone = 20 cm cutout
        p_a4, d_a4 = build_print_sheet(tag_id, 'A4', 210.0, 297.0, 160.0, 200.0, out_dir)
        print(f'Wrote {p_a4.name} & {d_a4.name} (A4 100%, black=16cm, total=20cm, apriltag.yaml size: 0.16)')
        # 2. A3 sheet (297 x 420 mm): 20 cm black square + 2.5 cm quiet zone = 25 cm MAX legal cutout
        p_a3, d_a3 = build_print_sheet(tag_id, 'A3', 297.0, 420.0, 200.0, 250.0, out_dir)
        print(f'Wrote {p_a3.name} & {d_a3.name} (A3 100%, black=20cm, total=25cm, apriltag.yaml size: 0.20)')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
