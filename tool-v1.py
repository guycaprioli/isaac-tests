"""Phase 1 step 6: vacuum cup against finger gripper on loose, mixed phone piles.

Pure geometry, no simulator: random layouts of phones dropped loosely on a
patch of table (touching, overlapping, some lying on others), then for each
phone: can a suction cup land on exposed flat top surface, and can a pair of
fingers close on it without hitting a neighbour? Prints RESULT lines and
saves tool-v1-layouts.png.
"""
import math, os, random
import numpy as np

OUT = os.path.dirname(os.path.abspath(__file__))
random.seed(7); np.random.seed(7)

PHONE_L, PHONE_W = 0.150, 0.075
PATCH = 0.60                  # phones land in a 0.6 x 0.6 m patch
N_LAYOUTS = 200
PHONES_PER_LAYOUT = (6, 12)
RES = 0.002                   # raster cell, m
CUP_DIAMETERS = (0.020, 0.030, 0.040)
FINGER_WIDTH = 0.020          # finger pad width along the phone edge
FINGER_THICK = 0.012          # finger thickness (how far it sticks out from the phone edge)
FINGER_CLEAR = 0.005          # extra gap needed beside the phone
GRIPPER_STROKE = 0.086        # UFACTORY xArm Gripper opening
CASED_WIDTH = 0.082           # a typical phone in a case across the short side


def phone_poly(x, y, yaw, L=PHONE_L, W=PHONE_W):
    c, s = math.cos(yaw), math.sin(yaw)
    pts = [(-L / 2, -W / 2), (L / 2, -W / 2), (L / 2, W / 2), (-L / 2, W / 2)]
    return [(x + c * px - s * py, y + s * px + c * py) for px, py in pts]


def raster(poly, grid):
    """Boolean mask of the polygon on the grid (cells centred at grid coords)."""
    xs, ys = grid
    X, Y = np.meshgrid(xs, ys)
    inside = np.ones_like(X, dtype=bool)
    n = len(poly)
    for i in range(n):
        (x0, y0), (x1, y1) = poly[i], poly[(i + 1) % n]
        inside &= ((x1 - x0) * (Y - y0) - (y1 - y0) * (X - x0)) >= 0
    return inside


def disc_fits(mask, radius_cells):
    """Does any disc of radius_cells fit entirely in mask? (erosion by a disc)"""
    if radius_cells <= 0:
        return mask.any()
    r = radius_cells
    yy, xx = np.mgrid[-r:r + 1, -r:r + 1]
    kernel = (xx ** 2 + yy ** 2) <= r * r
    # erosion: a cell survives if every kernel cell around it is True
    from numpy.lib.stride_tricks import sliding_window_view
    pad = np.pad(mask, r, constant_values=False)
    win = sliding_window_view(pad, kernel.shape)
    return bool(np.any(np.all(win[..., kernel], axis=-1)))


def layout(n):
    """Drop n phones into the patch one by one; a phone landing on another is one level up."""
    phones = []
    for i in range(n):
        x, y = np.random.uniform(-PATCH / 2 + PHONE_L / 2, PATCH / 2 - PHONE_L / 2, 2)
        yaw = np.random.uniform(0, math.pi)
        poly = phone_poly(x, y, yaw)
        level = 0
        for q in phones:
            if polys_overlap(poly, q["poly"]):
                level = max(level, q["level"] + 1)
        phones.append({"x": x, "y": y, "yaw": yaw, "poly": poly, "level": level,
                       "face_up": random.random() < 0.5})
    return phones


def polys_overlap(a, b):
    # separating axis test for convex quads
    for poly in (a, b):
        for i in range(len(poly)):
            (x0, y0), (x1, y1) = poly[i], poly[(i + 1) % len(poly)]
            nx, ny = y0 - y1, x1 - x0
            pa = [nx * px + ny * py for px, py in a]
            pb = [nx * px + ny * py for px, py in b]
            if max(pa) < min(pb) or max(pb) < min(pa):
                return False
    return True


def analyse(phones):
    xs = np.arange(-PATCH / 2 - 0.1, PATCH / 2 + 0.1, RES)
    grid = (xs, xs)
    masks = [raster(p["poly"], grid) for p in phones]
    out = []
    for i, p in enumerate(phones):
        # exposed top: this phone minus every phone on a higher level that overlaps it
        exposed = masks[i].copy()
        blocked_sides = masks[i] & False
        for j, q in enumerate(phones):
            if j == i:
                continue
            if q["level"] > p["level"] and polys_overlap(p["poly"], q["poly"]):
                exposed &= ~masks[j]
        suction = {}
        for dia in CUP_DIAMETERS:
            suction[dia] = disc_fits(exposed, int(round(dia / 2 / RES)))
        # fingers: two pads on opposite short sides (across the 150 mm length is too wide
        # for the 86 mm stroke, so grip across the width). Each pad needs a free box
        # FINGER_THICK deep beside the edge, FINGER_WIDTH wide, at the phone's level or above.
        c, s = math.cos(p["yaw"]), math.sin(p["yaw"])
        free = True
        for side in (-1, 1):
            cx = p["x"] + side * c * (PHONE_L / 2 + FINGER_CLEAR + FINGER_THICK / 2)
            cy = p["y"] + side * s * (PHONE_L / 2 + FINGER_CLEAR + FINGER_THICK / 2)
            pad = raster(phone_poly(cx, cy, p["yaw"], L=FINGER_THICK + 2 * FINGER_CLEAR, W=FINGER_WIDTH), grid)
            for j, q in enumerate(phones):
                if j != i and q["level"] >= p["level"] and (pad & masks[j]).any():
                    free = False
        # gripping across the width needs the width inside the stroke, fine bare, marginal cased
        fingers_long = False   # across the length (150 mm) never fits an 86 mm stroke
        free_w = True
        for side in (-1, 1):
            cx = p["x"] - side * s * (PHONE_W / 2 + FINGER_CLEAR + FINGER_THICK / 2)
            cy = p["y"] + side * c * (PHONE_W / 2 + FINGER_CLEAR + FINGER_THICK / 2)
            pad = raster(phone_poly(cx, cy, p["yaw"] + math.pi / 2, L=FINGER_THICK + 2 * FINGER_CLEAR, W=FINGER_WIDTH), grid)
            for j, q in enumerate(phones):
                if j != i and q["level"] >= p["level"] and (pad & masks[j]).any():
                    free_w = False
        covered = 1 - exposed.sum() / max(1, masks[i].sum())
        out.append({"level": p["level"], "covered": covered, "suction": suction,
                    "fingers_across_width": free_w, "top": not any(
                        q["level"] > p["level"] and polys_overlap(p["poly"], q["poly"]) for q in phones)})
    return out


stats = {"phones": 0, "top": 0, "fingers": 0, "fingers_top": 0}
for dia in CUP_DIAMETERS:
    stats[f"suction_{dia}"] = 0
    stats[f"suction_top_{dia}"] = 0
levels = {}
examples = []
for k in range(N_LAYOUTS):
    n = random.randint(*PHONES_PER_LAYOUT)
    phones = layout(n)
    res = analyse(phones)
    if k < 6:
        examples.append((phones, res))
    for r in res:
        stats["phones"] += 1
        levels[r["level"]] = levels.get(r["level"], 0) + 1
        stats["top"] += r["top"]
        stats["fingers"] += r["fingers_across_width"]
        stats["fingers_top"] += r["fingers_across_width"] and r["top"]
        for dia in CUP_DIAMETERS:
            stats[f"suction_{dia}"] += r["suction"][dia]
            stats[f"suction_top_{dia}"] += r["suction"][dia] and r["top"]

N = stats["phones"]
print(f"RESULT layouts: {N_LAYOUTS} piles of {PHONES_PER_LAYOUT[0]} to {PHONES_PER_LAYOUT[1]} phones in a {PATCH:.1f} m patch, "
      f"{N} phones; levels {dict(sorted(levels.items()))} (0 = on the table)", flush=True)
print(f"RESULT first pass (phones with nothing on top): {100 * stats['top'] / N:.0f} % of all phones", flush=True)
for dia in CUP_DIAMETERS:
    print(f"RESULT suction cup {dia * 1000:.0f} mm: can land on {100 * stats[f'suction_{dia}'] / N:.0f} % of all phones now, "
          f"{100 * stats[f'suction_top_{dia}'] / stats['top']:.0f} % of the ones with nothing on top", flush=True)
print(f"RESULT fingers across the width ({GRIPPER_STROKE * 1000:.0f} mm stroke, {FINGER_THICK * 1000:.0f} mm fingers, "
      f"{FINGER_CLEAR * 1000:.0f} mm gap): can close on {100 * stats['fingers'] / N:.0f} % of all phones now, "
      f"{100 * stats['fingers_top'] / stats['top']:.0f} % of the ones with nothing on top", flush=True)
print(f"RESULT fingers across the length: never, 150 mm phone against an {GRIPPER_STROKE * 1000:.0f} mm stroke", flush=True)
print(f"RESULT fingers and cases: a cased phone is about {CASED_WIDTH * 1000:.0f} mm wide, "
      f"{(GRIPPER_STROKE - CASED_WIDTH) * 1000:.0f} mm inside the stroke; bare phones 70 to 78 mm", flush=True)
print(f"RESULT after each pick the pile changes, so the 'now' figures are per pass; every phone becomes a top phone eventually", flush=True)

try:
    from PIL import Image, ImageDraw
    S = 600
    pad = 20
    tile = int(PATCH * S) + 2 * pad
    img = Image.new("RGB", (3 * tile, 2 * tile), (250, 250, 250))
    d = ImageDraw.Draw(img)
    for k, (phones, res) in enumerate(examples):
        ox, oy = (k % 3) * tile + pad, (k // 3) * tile + pad
        def P(x, y): return (ox + (x + PATCH / 2) * S, oy + (PATCH / 2 - y) * S)
        d.rectangle([P(-PATCH / 2, PATCH / 2), P(PATCH / 2, -PATCH / 2)], fill=(236, 220, 190), outline=(120, 100, 70))
        order = sorted(range(len(phones)), key=lambda i: phones[i]["level"])
        for i in order:
            p, r = phones[i], res[i]
            if r["suction"][0.030] and r["fingers_across_width"]:
                col = (60, 160, 70)
            elif r["suction"][0.030]:
                col = (60, 120, 220)
            elif r["fingers_across_width"]:
                col = (230, 160, 40)
            else:
                col = (200, 70, 60)
            d.polygon([P(x, y) for x, y in p["poly"]], fill=col, outline=(30, 30, 30))
    d.text((pad, 2), "Green: cup (30 mm) and fingers both work. Blue: cup only. Orange: fingers only. Red: neither this pass.", fill=(0, 0, 0))
    img.save(os.path.join(OUT, "tool-v1-layouts.png"))
    print("RESULT saved tool-v1-layouts.png", flush=True)
except Exception as exc:
    print(f"RESULT figure failed: {exc}", flush=True)
print("RESULT done.", flush=True)
