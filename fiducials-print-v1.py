"""Issue #142: the sheets to print for the table's AprilTags. CPU only (PIL, cv2, cell.fiducials).

    ~/env_isaacsim/bin/python fiducials-print-v1.py

Writes figures/fiducials-print-v1.pdf: A4 portrait at 300 dpi, one page per 150 mm overhead tag (ids 0 to 9: the
tag, its one-cell white margin, the id and the position to stick it at in the table frame), then one page of the nine
50 mm wrist tags (ids 10 to 18). Print at 100 percent (no "fit to page"), measure one tag edge with calipers, and
write the measured size in results/area-6-cameras.md: the solve scales with it. Stick the sheet to the table as it is
(white margin included) and measure the tag centre from the arm base mark.
"""
import os, sys
import numpy as np
from PIL import Image, ImageDraw, ImageFont
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from cell import fiducials as F

DPI = 300
MM = DPI / 25.4
A4 = (int(round(210 * MM)), int(round(297 * MM)))


def mm(v):
    return int(round(v * MM))


def plate_image(tag):
    cell_px = mm(tag.size * 1000 / F.CELLS)            # whole pixels per cell so the edges are crisp
    img = F.tag_plate(tag.id, cell_px)
    return Image.fromarray(img), cell_px * (F.CELLS + 2 * F.QUIET_CELLS)


font = ImageFont.load_default(size=34)
pages = []
for i in F.OVERHEAD_IDS:
    t = F.LAYOUT[i]
    page = Image.new("L", A4, 255)
    pi, n = plate_image(t)
    page.paste(pi, ((A4[0] - n) // 2, mm(40)))
    d = ImageDraw.Draw(page)
    d.text((mm(15), mm(10)), f"AprilTag 36h11 id {i}   black square {t.size * 1000:.0f} mm   print at 100 percent", fill=0, font=font)
    d.text((mm(15), mm(18)), f"stick centre at x {t.x:+.3f} m, y {t.y:+.3f} m from the arm base mark", fill=0, font=font)
    d.text((mm(15), mm(25)), "(x along the seam, y across it, +y toward the pile side); top edge toward +y", fill=0, font=font)
    d.text((mm(15), mm(260)), f"measured black square edge: ______ mm     measured centre: x ______ m   y ______ m", fill=0, font=font)
    pages.append(page)
page = Image.new("L", A4, 255)
d = ImageDraw.Draw(page)
d.text((mm(15), mm(10)), f"Wrist tags ids {F.WRIST_IDS[0]} to {F.WRIST_IDS[-1]}, {F.SMALL_M * 1000:.0f} mm, print at 100 percent", fill=0, font=font)
x0, y0 = mm(9), mm(30)
for k, i in enumerate(F.WRIST_IDS):
    t = F.LAYOUT[i]
    pi, n = plate_image(t)
    col, row = k % 3, k // 3
    cx, cy = x0 + col * mm(66), y0 + row * mm(85)
    page.paste(pi, (cx, cy))
    d.rectangle([cx - 1, cy - 1, cx + n, cy + n], outline=160)
    d.text((cx, cy + n + mm(2)), f"id {i}  x {t.x:+.3f}  y {t.y:+.3f}", fill=0, font=ImageFont.load_default(size=24))
pages.append(page)
os.makedirs("figures", exist_ok=True)
pages[0].save("figures/fiducials-print-v1.pdf", save_all=True, append_images=pages[1:], resolution=DPI)
print(f"RESULT print sheets: {len(pages)} pages, figures/fiducials-print-v1.pdf; plate {F.plate_size_m(F.LAYOUT[0]) * 1000:.1f} mm for a {F.BIG_M * 1000:.0f} mm tag, {F.plate_size_m(F.LAYOUT[F.WRIST_IDS[0]]) * 1000:.1f} mm for {F.SMALL_M * 1000:.0f} mm")
