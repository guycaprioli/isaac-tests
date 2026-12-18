"""Which sort-v5 seeds give a pile with touching coplanar phones (Area 3 step 5 at the wrist).

Builds the cell and, for each seed, the same pile sort-v5.py builds (cell.phones.random_pile
with N_PHONES catalogue phones over G.PILE_SIZE at G.PILE_CENTRE from default_rng(seed)),
lets it settle, and reports from the truth the pairs of uncovered phones at the same height
(within 3 mm) whose footprints come within TOUCH_MM of each other, with their tilts. No arm,
no cameras, no detector: the truth alone. SEEDS=0-19 (a range or a comma list), N_PHONES=10,
TOUCH_MM=6, SETTLE_S=4, HEADLESS=1. Needs the GPU lock (an Isaac run).
"""
import os
from isaacsim import SimulationApp

HEADLESS = os.environ.get("HEADLESS") == "1"
N_PHONES = int(os.environ.get("N_PHONES", "10"))
TOUCH_M = float(os.environ.get("TOUCH_MM", "6")) / 1000.0
SETTLE_S = float(os.environ.get("SETTLE_S", "4"))
spec = os.environ.get("SEEDS", "0-19")
SEEDS = list(range(int(spec.split("-")[0]), int(spec.split("-")[1]) + 1)) if "-" in spec else [int(v) for v in spec.split(",")]
app = SimulationApp({"headless": HEADLESS, "extra_args": ["--/app/window/dpiScaleOverride=2.0"]})

import math, time
import numpy as np
import omni.timeline, omni.usd
from pxr import UsdGeom
from cell import geometry as G
from cell import build as B
from cell import phones as P
from cell import catalogue as C
from cell.perception import GroundTruthPerception
from cell.perception_detector import SIZE_MM


def say(m):
    print(m, flush=True)


stage = omni.usd.get_context().get_stage()
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(stage, 1.0)
B.ensure_physics_scene(stage)
B.build_cell(stage)
omni.timeline.get_timeline_interface().play()
for _ in range(10):
    app.update()
truth = GroundTruthPerception(stage)
MODELS = list(C.CATALOGUE)


def outline(d, n=48):
    """Points round a phone's footprint rectangle in the table plane (its catalogue size)."""
    L, W = (v / 1000.0 for v in SIZE_MM.get(d.model, (d.length * 1000, d.width * 1000)))
    c, s = math.cos(math.radians(d.yaw_deg)), math.sin(math.radians(d.yaw_deg))
    t = np.linspace(0, 4, n, endpoint=False)
    pts = []
    for v in t:
        k, f = int(v), v - int(v)
        a, b = [(-L / 2, -W / 2), (L / 2, -W / 2), (L / 2, W / 2), (-L / 2, W / 2)][k], [(L / 2, -W / 2), (L / 2, W / 2), (-L / 2, W / 2), (-L / 2, -W / 2)][k]
        x, y = a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1])
        pts.append((d.x + x * c - y * s, d.y + x * s + y * c))
    return np.array(pts)


def clear_phones():
    root = stage.GetPrimAtPath("/World/phones")
    if root:
        for p in list(root.GetChildren()):
            stage.RemovePrim(p.GetPath())


summary = []
for seed in SEEDS:
    clear_phones()
    for _ in range(5):
        app.update()
    rng = np.random.default_rng(seed)
    P.random_pile(stage, N_PHONES, G.PILE_SIZE, rng, centre=G.PILE_CENTRE, models=MODELS)
    for _ in range(int(SETTLE_S * 60)):
        app.update()
    dets = truth.find_phones()
    free = [d for d in dets if not d.covered]
    pairs = []
    for i in range(len(free)):
        for j in range(i + 1, len(free)):
            a, b = free[i], free[j]
            if abs(a.z_top - b.z_top) >= 0.003:
                continue
            oa, ob = outline(a), outline(b)
            gap = float(np.min(np.hypot(oa[:, None, 0] - ob[None, :, 0], oa[:, None, 1] - ob[None, :, 1])))
            if gap <= TOUCH_M:
                pairs.append((a, b, gap))
    for a, b, gap in pairs:
        say(f"RESULT   seed {seed}: {a.model} ({a.x:.3f}, {a.y:.3f}) top {a.z_top*1000:.0f} mm tilt {a.tilt_deg:.0f} yaw {a.yaw_deg:.0f} and "
            f"{b.model} ({b.x:.3f}, {b.y:.3f}) top {b.z_top*1000:.0f} mm tilt {b.tilt_deg:.0f} yaw {b.yaw_deg:.0f}: gap {gap*1000:.0f} mm")
    flat = sum(1 for a, b, _ in pairs if a.tilt_deg < 5 and b.tilt_deg < 5)
    say(f"RESULT seed {seed}: {len(dets)} phones, {len(free)} uncovered, {len(pairs)} touching coplanar pairs ({flat} both flat), "
        f"tops {sorted(round(d.z_top * 1000) for d in free)}")
    summary.append((seed, len(pairs), flat))
say(f"RESULT summary: (seed, touching pairs, both flat) {summary}")
say("RESULT done.")
app.close()
