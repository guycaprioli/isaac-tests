"""Phase 1 step 5: where the 850 can pick with the tool straight down, and clearances.

Sweeps a grid over the tabletop in kinematic IK mode (no drive dynamics) and
draws reach-v1-map.png. Clearances are in clearance-v1.py. HEADLESS=1 as usual.
"""
import os
from isaacsim import SimulationApp

HEADLESS = os.environ.get("HEADLESS") == "1"
app = SimulationApp({"headless": HEADLESS,
    "extra_args": ["--/app/window/dpiScaleOverride=2.0"]})

import math, time
import numpy as np
import omni.timeline, omni.usd
import omni.replicator.core as rep
from pxr import Usd, UsdGeom, Gf
import isaacsim.core.experimental.utils.stage as stage_utils
from isaacsim.core.experimental.prims import Articulation
from isaacsim.storage.native import get_assets_root_path
from cell import geometry as G
from cell import build as B
from cell import ik

OUT = os.path.dirname(os.path.abspath(__file__))
TAG = "v1"
TOOL_LENGTHS = (0.20, 0.10)        # flange-to-cup lengths to test
PICK_CLEARANCE = 0.012             # cup tip above the tabletop at the pick (phone 8 mm + 4 mm)
GRID_STEP = 0.10
GRID_MAX = 1.25
POS_TOL = 0.005
ANG_TOL = 2.0

stage = omni.usd.get_context().get_stage()
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(stage, 1.0)
B.build_cell(stage, collide=False)   # geometry only: contacts would fight the kinematic IK
root = get_assets_root_path()
stage_utils.add_reference_to_stage(usd_path=root + "/Isaac/Robots/Ufactory/uf850/uf850.usd", path="/World/uf850")
arm = Articulation("/World/uf850")
link6 = stage.GetPrimAtPath("/World/uf850/link6")
robot = stage.GetPrimAtPath("/World/uf850")

omni.timeline.get_timeline_interface().play()
app.update(); app.update()
arm.set_dof_max_efforts(np.full((1, arm.num_dofs), 1000.0))
jac_row = arm.link_names.index("link6") - 1
lo, hi = (a.numpy()[0].astype(float) for a in arm.get_dof_limits())


def set_joints(q):
    q = np.asarray(q, dtype=float)[None]
    arm.set_dof_positions(q); arm.set_dof_velocities(np.zeros_like(q)); arm.set_dof_position_targets(q)
    for _ in range(3):
        app.update()


q_ready = arm.get_dof_position_targets().numpy()[0].astype(float)   # the asset's ready pose
set_joints(q_ready)
R_down = ik.tool_down_rotation(ik.link_world(link6).ExtractRotationMatrix())


def robot_bbox():
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
    r = cache.ComputeWorldBound(robot).ComputeAlignedRange()
    return r.GetMin(), r.GetMax()


# Clearances against the rings and camera pipes: see clearance-v1.py.

# --- Reach sweep ---------------------------------------------------------------
xs = np.round(np.arange(-1.2, 1.2 + 1e-6, GRID_STEP), 3)   # includes the axes
results = {}
for tool in TOOL_LENGTHS:
    z_flange = PICK_CLEARANCE + tool
    reach = {}
    t_start = time.time()
    # Spiral out from the centre so each point starts from a nearby solution.
    pts = sorted([(x, y) for x in xs for y in xs if math.hypot(x, y) <= GRID_MAX + 1e-6], key=lambda p: math.hypot(*p))
    set_joints(q_ready)
    solved = {}          # grid point -> joints, to seed neighbours
    q_up = q_ready.copy(); q_up[1] = math.radians(-20); q_up[2] = math.radians(-60)   # elbow high
    for (x, y) in pts:
        if abs(x) > G.TABLE_HALF_LENGTH or abs(y) > G.TABLE_HALF_SPAN:
            continue
        # Seeds: the nearest solved neighbours, then two fixed postures, each turned toward the point.
        yaw = math.atan2(y, x)
        seeds = [solved[k] for k in sorted(solved, key=lambda k: math.hypot(k[0] - x, k[1] - y))[:2]]
        for base in (q_ready, q_up):
            s0 = base.copy(); s0[0] = yaw
            seeds.append(s0)
        best = None
        for seed in seeds:
            set_joints(seed)
            res = ik.move_link(app, arm, link6, jac_row, (x, y, z_flange), R_down, kinematic=True,
                               iters=100, step=0.2, damping=0.03, pos_tol=POS_TOL, ang_tol_deg=ANG_TOL)
            if best is None or res["pos_err_m"] < best["pos_err_m"]:
                best = res
            if res["converged"]:
                q = res["joints"]
                if float(np.min(np.minimum(q - lo, hi - q))) > math.radians(2.0):
                    break
        res = best
        ok = res["converged"] and float(np.min(np.minimum(res["joints"] - lo, hi - res["joints"]))) > math.radians(2.0)
        if ok:
            solved[(round(x, 2), round(y, 2))] = res["joints"]
        reach[(round(x, 2), round(y, 2))] = (ok, res["pos_err_m"], res["ang_err_deg"])
    results[tool] = reach
    n_ok = sum(1 for v in reach.values() if v[0])
    area = n_ok * GRID_STEP ** 2
    radii = [math.hypot(*k) for k, v in reach.items() if v[0]]
    inner = [math.hypot(*k) for k, v in reach.items() if not v[0] and math.hypot(*k) < 0.5]
    near_miss = sum(1 for v in reach.values() if not v[0] and v[1] < 0.02)
    print(f"RESULT reach tool {tool:.2f} m: {n_ok} of {len(reach)} grid points pickable, about {area:.2f} m2; "
          f"farthest {max(radii) if radii else 0:.2f} m, nearest {min(radii) if radii else 0:.2f} m; "
          f"unreachable near the base out to {max(inner) if inner else 0:.2f} m; "
          f"{near_miss} failures were within 20 mm (IK, not reach); {time.time() - t_start:.0f} s", flush=True)
    for axis_name, (dx, dy) in (("+x", (1, 0)), ("-x", (-1, 0)), ("+y", (0, 1)), ("-y", (0, -1)), ("diag", (1, 1))):
        far = 0.0
        for k, v in reach.items():
            if v[0] and abs(k[0] * dy - k[1] * dx) < 1e-6 and (k[0] * dx + k[1] * dy) > 0:
                far = max(far, math.hypot(*k))
        print(f"RESULT reach tool {tool:.2f} m: along {axis_name} pickable out to {far:.2f} m", flush=True)
set_joints(q_ready)

# --- Map ----------------------------------------------------------------------
try:
    from PIL import Image, ImageDraw
    S = 260
    c0 = int(1.4 * S)
    img = Image.new("RGB", (2 * c0, 2 * c0), (245, 245, 245))
    d = ImageDraw.Draw(img)
    def P(x, y): return (c0 + x * S, c0 - y * S)
    for sy in (1, -1):
        yc = sy * G.TABLE_CENTRE_Y
        d.rectangle([P(-G.TABLE_HALF_LENGTH, yc + G.TABLE_WIDTH / 2), P(G.TABLE_HALF_LENGTH, yc - G.TABLE_WIDTH / 2)],
                    fill=(236, 220, 190), outline=(120, 100, 70))
    half = GRID_STEP / 2 * 0.9
    long_tool, short_tool = TOOL_LENGTHS
    for k, (ok, pe, ae) in results[long_tool].items():
        ok_short = results[short_tool].get(k, (False,))[0]
        col = (60, 160, 70) if ok else ((230, 180, 40) if ok_short else (200, 70, 60))
        d.rectangle([P(k[0] - half, k[1] + half), P(k[0] + half, k[1] - half)], fill=col)
    for r, col in ((G.ARM_REACH, (30, 30, 30)),):
        d.ellipse([P(-r, r), P(r, -r)], outline=col, width=2)
    for sx in (-1, 1):
        for sy in (-1, 1):
            x, y = sx * G.COLUMN_X, sy * G.COLUMN_Y
            d.ellipse([P(x - 0.03, y + 0.03), P(x + 0.03, y - 0.03)], fill=(90, 90, 90))
    for sy in (1, -1):
        d.line([P(-G.CAMERA_PIPE_LENGTH / 2, sy * G.CAMERA_PIPE_Y), P(G.CAMERA_PIPE_LENGTH / 2, sy * G.CAMERA_PIPE_Y)], fill=(90, 90, 90), width=3)
    d.text(P(-1.35, 1.35), f"Pickable with the tool straight down. Green: {long_tool:.2f} m tool. Yellow: only with a {short_tool:.2f} m tool. Red: neither. Circle: {G.ARM_REACH:.2f} m.", fill=(0, 0, 0))
    img.save(os.path.join(OUT, f"reach-{TAG}-map.png"))
    print(f"RESULT reach map saved reach-{TAG}-map.png", flush=True)
except Exception as exc:
    print(f"RESULT reach map failed: {exc}", flush=True)

print("RESULT done.", flush=True)
app.close()
