"""PLAN-v2 area 1 step 1: build the 20-model brand catalogue and preview it.

Builds every `cell.catalogue.CATALOGUE` model at seeds 0, 1 and 2 under
assets/phones/ (pure USD and PNG writing through `cell.phones.ensure_asset`;
no Isaac Sim, no GPU) and writes catalogue-v1-sheet.png: one row per model,
grouped by brand, with the screen at seed 0 and the back at each seed,
labelled with brand, model, year and size.

Run: ~/env_isaacsim/bin/python catalogue-v1.py 2>&1 | tee catalogue-v1.log | grep -E "RESULT|Error|Traceback"
"""
import os
import sys
import time
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from cell import catalogue as C  # noqa: E402
from cell import phones as P  # noqa: E402

OUT = Path(__file__).resolve().parent
SEEDS = (0, 1, 2)
TAG = "v1"

BRAND_COLOURS = {"apple": (160, 160, 165), "samsung": (60, 110, 200), "google": (90, 170, 100),
                 "motorola": (200, 90, 80), "other": (190, 170, 90)}


def _font(size):
    try:
        return ImageFont.load_default(size=size)
    except TypeError:  # old PIL without sized default fonts
        return ImageFont.load_default()


def contact_sheet(out_png, cell_w=220, pad=6, label_w=250):
    rows = []
    for brand in C.BRANDS:
        for m in C.by_brand()[brand]:
            tiles = []
            d0 = P.asset_path(m, 0).parent
            tiles.append(Image.open(d0 / "screen.png").convert("RGB"))
            for s in SEEDS:
                tiles.append(Image.open(P.asset_path(m, s).parent / "back.png").convert("RGB"))
            tiles = [t.resize((cell_w, max(1, int(round(cell_w * t.height / t.width))))) for t in tiles]
            rows.append((m, tiles))
    row_h = max(t.height for _, tiles in rows for t in tiles) + pad
    header_h = 34
    W = label_w + len(rows[0][1]) * (cell_w + pad) + pad
    H = header_h + len(rows) * (row_h + pad) + pad
    sheet = Image.new("RGB", (W, H), (30, 30, 32))
    draw = ImageDraw.Draw(sheet)
    big, small = _font(16), _font(12)
    draw.text((pad, 8), f"catalogue-{TAG}: 20 historic models, five brands. Columns: screen (seed 0), back at seeds 0, 1, 2. "
              f"Top end of the phone to the right.", fill=(225, 225, 225), font=small)
    for r, (m, tiles) in enumerate(rows):
        y = header_h + r * (row_h + pad)
        draw.rectangle((0, y, label_w - pad, y + row_h - 1), fill=(38, 38, 42))
        draw.rectangle((0, y, 6, y + row_h - 1), fill=BRAND_COLOURS[m.brand])
        L, Wd, T = m.size_mm
        draw.text((14, y + 8), m.brand.upper(), fill=BRAND_COLOURS[m.brand], font=big)
        draw.text((14, y + 30), f"{m.display_name} ({m.year})", fill=(235, 235, 235), font=big)
        draw.text((14, y + 54), f"{L:.1f} x {Wd:.1f} x {T:.1f} mm, {m.mass_kg * 1000:.0f} g", fill=(190, 190, 190), font=small)
        draw.text((14, y + 70), f"logo {m.logo}, {m.bump.lenses} lens {m.bump.layout}, {m.notch}",
                  fill=(190, 190, 190), font=small)
        x = label_w
        for t in tiles:
            sheet.paste(t, (x, y + (row_h - t.height) // 2))
            x += cell_w + pad
    sheet.save(out_png)
    return sheet.size


def main():
    t0 = time.time()
    built = 0
    for m in C.CATALOGUE:
        for s in SEEDS:
            path = P.asset_path(m, s)
            fresh = not path.exists()
            P.ensure_asset(m, s)
            built += fresh
    n = len(C.CATALOGUE) * len(SEEDS)
    total_bytes = sum(f.stat().st_size for m in C.CATALOGUE for s in SEEDS for f in P.asset_path(m, s).parent.iterdir())
    print(f"RESULT built {built} of {n} catalogue assets ({n - built} were cached) under {P.ASSET_DIR} "
          f"in {time.time() - t0:.1f} s, {total_bytes / 1e6:.2f} MB on disk", flush=True)

    per_brand = {b: [m.display_name for m in ms] for b, ms in C.by_brand().items()}
    for b, names in per_brand.items():
        print(f"RESULT {b}: {len(names)} models: {', '.join(names)}", flush=True)
    print(f"RESULT {len(C.CATALOGUE)} models, {sum(len(v) for v in per_brand.values())} across {len(C.BRANDS)} brands; "
          f"unknown bin label: {C.UNKNOWN!r}", flush=True)
    Ls = [m.size_mm[0] for m in C.CATALOGUE]
    Ws = [m.size_mm[1] for m in C.CATALOGUE]
    Ts = [m.size_mm[2] for m in C.CATALOGUE]
    Ms = [m.mass_kg * 1000 for m in C.CATALOGUE]
    years = [m.year for m in C.CATALOGUE]
    print(f"RESULT size range: length {min(Ls):.1f} to {max(Ls):.1f} mm, width {min(Ws):.1f} to {max(Ws):.1f} mm, "
          f"thickness {min(Ts):.1f} to {max(Ts):.1f} mm, mass {min(Ms):.0f} to {max(Ms):.0f} g, years {min(years)} to {max(years)}",
          flush=True)
    smallest = min(C.CATALOGUE, key=lambda m: m.size_mm[0] * m.size_mm[1])
    largest = max(C.CATALOGUE, key=lambda m: m.size_mm[0] * m.size_mm[1])
    print(f"RESULT smallest footprint {smallest.display_name} ({smallest.size_mm[0]:.1f} x {smallest.size_mm[1]:.1f}), "
          f"largest {largest.display_name} ({largest.size_mm[0]:.1f} x {largest.size_mm[1]:.1f})", flush=True)
    logos = sorted({m.logo for m in C.CATALOGUE})
    layouts = sorted({f"{m.bump.lenses}x{m.bump.layout}" for m in C.CATALOGUE})
    print(f"RESULT logo kinds {logos}; camera layouts {layouts}", flush=True)

    sheet = OUT / f"catalogue-{TAG}-sheet.png"
    size = contact_sheet(sheet)
    print(f"RESULT contact sheet {sheet.name} {size[0]}x{size[1]} px", flush=True)
    print("RESULT done.", flush=True)


if __name__ == "__main__":
    main()
