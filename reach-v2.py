"""Reach map from the 850 controller's own inverse kinematics (Docker simulator).

For every grid point on the tabletop asks the controller whether the tool
(0.20 m, then 0.10 m, set as the TCP offset) can point straight down there at
pick height, and draws reach-v2-map.png. Takes seconds. Needs the uf_software
container running the 850 (see arm-docker-v1.py).
"""
import math, os
import numpy as np
from xarm.wrapper import XArmAPI
from cell import geometry as G

OUT = os.path.dirname(os.path.abspath(__file__))
GRID_STEP = 0.05
PICK_CLEARANCE = 0.012
TOOLS = (0.20, 0.10)
YAWS = (0.0, 90.0)

api = XArmAPI("127.0.0.1", baud_checkset=False, check_joint_limit=False)
api.motion_enable(True); api.set_mode(0); api.set_state(0)
xs = np.round(np.arange(-1.2, 1.2 + 1e-6, GRID_STEP), 3)
limits = [(-360, 360), (-132, 132), (-242, 3.5), (-360, 360), (-124, 124), (-360, 360)]
results = {}
for tool in TOOLS:
    code = api.set_tcp_offset([0, 0, tool * 1000, 0, 0, 0])
    api.set_state(0)
    reach = {}
    for x in xs:
        for y in xs:
            if abs(x) > G.TABLE_HALF_LENGTH or abs(y) > G.TABLE_HALF_SPAN or math.hypot(x, y) > 1.25:
                continue
            ok = False
            for yaw in YAWS:
                c, q = api.get_inverse_kinematics([x * 1000, y * 1000, PICK_CLEARANCE * 1000, 180, 0, yaw],
                                                  input_is_radian=False, return_is_radian=False)
                if c == 0 and all(lo + 2 <= a <= hi - 2 for a, (lo, hi) in zip(q[:6], limits)):
                    ok = True
                    break
            reach[(float(x), float(y))] = ok
    results[tool] = reach
    n_ok = sum(reach.values())
    radii_ok = [math.hypot(*k) for k, v in reach.items() if v]
    radii_bad_inner = [math.hypot(*k) for k, v in reach.items() if not v and math.hypot(*k) < 0.5]
    print(f"RESULT tool {tool:.2f} m (TCP offset set, code {code}): {n_ok} of {len(reach)} points pickable tool-down, "
          f"about {n_ok * GRID_STEP ** 2:.2f} m2; farthest {max(radii_ok):.2f} m, nearest {min(radii_ok):.2f} m; "
          f"unreachable inner radius up to {max(radii_bad_inner) if radii_bad_inner else 0:.2f} m", flush=True)
    for name, (dx, dy) in (("+x", (1, 0)), ("-x", (-1, 0)), ("+y", (0, 1)), ("-y", (0, -1))):
        line = sorted((k for k, v in reach.items() if v and abs(k[0] * dy - k[1] * dx) < 1e-6 and (k[0] * dx + k[1] * dy) > 0),
                      key=lambda k: math.hypot(*k))
        print(f"RESULT tool {tool:.2f} m along {name}: pickable from {math.hypot(*line[0]):.2f} to {math.hypot(*line[-1]):.2f} m" if line else f"RESULT tool {tool:.2f} m along {name}: none", flush=True)
api.set_tcp_offset([0, 0, 0, 0, 0, 0]); api.set_state(0)
pile_pts = [(x, y) for (x, y) in results[0.20] if abs(x - G.PILE_CENTRE[0]) <= G.PILE_SIZE / 2 and abs(y - G.PILE_CENTRE[1]) <= G.PILE_SIZE / 2]
print(f"RESULT pile patch {G.PILE_SIZE:.2f} m at {G.PILE_CENTRE}: {sum(results[0.20][p] for p in pile_pts)} of {len(pile_pts)} grid points pickable with the 0.20 m tool", flush=True)
zones = G.drop_zones()
print("RESULT drop zones pickable (0.20 m tool): " + ", ".join(
    f"{n}: {'yes' if results[0.20].get((round(round(zx / GRID_STEP) * GRID_STEP, 3), round(round(zy / GRID_STEP) * GRID_STEP, 3)), False) else 'NO'}"
    for n, (zx, zy, _) in zones.items()), flush=True)

from PIL import Image, ImageDraw
S = 260; c0 = int(1.4 * S)
img = Image.new("RGB", (2 * c0, 2 * c0), (245, 245, 245)); d = ImageDraw.Draw(img)
def P(x, y): return (c0 + x * S, c0 - y * S)
for sy in (1, -1):
    yc = sy * G.TABLE_CENTRE_Y
    d.rectangle([P(-G.TABLE_HALF_LENGTH, yc + G.TABLE_WIDTH / 2), P(G.TABLE_HALF_LENGTH, yc - G.TABLE_WIDTH / 2)], fill=(236, 220, 190), outline=(120, 100, 70))
half = GRID_STEP / 2 * 0.9
for k, ok in results[0.20].items():
    ok_short = results[0.10].get(k, False)
    col = (60, 160, 70) if ok else ((230, 180, 40) if ok_short else (200, 70, 60))
    d.rectangle([P(k[0] - half, k[1] + half), P(k[0] + half, k[1] - half)], fill=col)
d.ellipse([P(-G.ARM_REACH, G.ARM_REACH), P(G.ARM_REACH, -G.ARM_REACH)], outline=(30, 30, 30), width=2)
d.rectangle([P(G.PILE_CENTRE[0] - G.PILE_SIZE / 2, G.PILE_CENTRE[1] + G.PILE_SIZE / 2), P(G.PILE_CENTRE[0] + G.PILE_SIZE / 2, G.PILE_CENTRE[1] - G.PILE_SIZE / 2)], outline=(0, 0, 160), width=3)
for n, (zx, zy, zyaw) in zones.items():
    d.ellipse([P(zx - 0.04, zy + 0.04), P(zx + 0.04, zy - 0.04)], outline=(0, 0, 0), width=2)
d.text(P(-1.35, 1.35), "Controller IK, tool straight down at 12 mm. Green: 0.20 m tool. Yellow: only 0.10 m tool. Red: neither. Blue box: pile. Circles: drop zones.", fill=(0, 0, 0))
img.save(os.path.join(OUT, "reach-v2-map.png"))
print("RESULT saved reach-v2-map.png", flush=True)
api.disconnect()
print("RESULT done.", flush=True)
