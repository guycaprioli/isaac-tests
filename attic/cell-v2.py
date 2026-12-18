"""Phase 1 step 3: what the two D435s and the wrist D405 actually see.

Prints footprints, pixel scale, phone pixel sizes measured in the rendered
images, overlap at the seam, and how much of the arm's reach the overhead
cameras cover. Draws cell-v2-coverage.png (plan view). HEADLESS=1 as usual.
"""
import os
from isaacsim import SimulationApp

HEADLESS = os.environ.get("HEADLESS") == "1"
app = SimulationApp({"headless": HEADLESS,
    "extra_args": ["--/app/window/dpiScaleOverride=2.0"]})

import math
import numpy as np
import omni.timeline, omni.usd
import omni.replicator.core as rep
from pxr import Usd, UsdGeom, Gf
import isaacsim.core.experimental.utils.stage as stage_utils
from isaacsim.storage.native import get_assets_root_path
from isaacsim.core.experimental.utils.semantics import add_labels
from cell import geometry as G
from cell import build as B

OUT = os.path.dirname(os.path.abspath(__file__))
TAG = "v2"

stage = omni.usd.get_context().get_stage()
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(stage, 1.0)
B.build_cell(stage)
root = get_assets_root_path()
stage_utils.add_reference_to_stage(usd_path=root + "/Isaac/Robots/Ufactory/lite6/lite6.usd",
                                   path="/World/lite6")

# Phones at known places: centre of each footprint, the seam, and the edge of reach.
PHONES = {
    "p_cam1_centre": ((0.0, G.CAMERA_PIPE_Y), (0.9, 0.2, 0.2), 0),
    "p_cam2_centre": ((0.0, -G.CAMERA_PIPE_Y), (0.2, 0.2, 0.9), 0),
    "p_seam_east": ((0.60, 0.0), (0.2, 0.7, 0.2), 0),
    "p_reach_x": ((0.85, 0.0), (0.9, 0.9, 0.2), 0),
    "p_reach_ne": ((0.60, 0.60), (0.9, 0.5, 0.1), 45),
    "p_reach_sw": ((-0.60, -0.60), (0.5, 0.1, 0.6), 45),
    "p_far_y": ((0.0, -0.95), (0.1, 0.1, 0.1), 90),
}
for name, (xy, colour, yaw) in PHONES.items():
    prim = B.phone(stage, f"/World/{name}", xy, colour, yaw=yaw).GetPrim()
    add_labels(prim, labels=["phone"], taxonomy="class")   # so the segmentation names it

cams = {}
for name, pos in G.OVERHEAD_CAMERAS.items():
    cams[name] = B.camera(stage, f"/World/{name}", G.D435_HFOV_DEG,
                          Gf.Matrix4d(1.0).SetTranslate(Gf.Vec3d(*pos)))
eef = stage.GetPrimAtPath("/World/lite6/link6/link_eef")
link_world = UsdGeom.Xformable(eef).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
cams["wrist"] = B.camera(stage, str(eef.GetPath()) + "/wrist_cam", G.D405_HFOV_DEG, B.level_local(link_world))

views = {}
for name, (cam, op) in cams.items():
    rp = rep.create.render_product(str(cam.GetPath()), G.CAMERA_RES)
    rgb = rep.AnnotatorRegistry.get_annotator("rgb"); rgb.attach([rp])
    depth = rep.AnnotatorRegistry.get_annotator("distance_to_image_plane"); depth.attach([rp])
    pose = rep.AnnotatorRegistry.get_annotator("camera_params"); pose.attach([rp])
    seg = rep.AnnotatorRegistry.get_annotator("instance_segmentation", init_params={"colorize": False})
    seg.attach([rp])
    views[name] = (rgb, depth, pose, seg)

omni.timeline.get_timeline_interface().play()
for _ in range(200):
    app.update()
wrist_op = cams["wrist"][1]
wrist_op.Set(B.level_local(wrist_op.Get().GetInverse() * B.camera_world(views["wrist"][2])))
for _ in range(10):
    app.update()

W, H = G.CAMERA_RES
z_cam = G.OVERHEAD_CAMERA_Z
fw, fh = G.footprint(G.D435_HFOV_DEG, z_cam)
px_per_m = W / fw
print(f"RESULT D435 at {z_cam:.3f} m: footprint {fw:.2f} x {fh:.2f} m on the tabletop, "
      f"{px_per_m / 1000:.2f} px/mm, expected phone {G.PHONE_SIZE[0] * px_per_m:.0f} x {G.PHONE_SIZE[1] * px_per_m:.0f} px", flush=True)
fw405, fh405 = G.footprint(G.D405_HFOV_DEG, 0.25)
print(f"RESULT D405 at 0.25 m: footprint {fw405:.2f} x {fh405:.2f} m, {W / fw405 / 1000:.2f} px/mm, "
      f"phone {G.PHONE_SIZE[0] * W / fw405:.0f} x {G.PHONE_SIZE[1] * W / fw405:.0f} px", flush=True)

# Measured phone sizes from the instance segmentation of each overhead image.
for name in ("cam1", "cam2", "wrist"):
    rgb, depth, pose, seg = views[name]
    target = os.path.join(OUT, f"cell-{TAG}-{name}.png")
    B.save_rgb(rgb, target)
    data = seg.get_data()
    ids = np.asarray(data["data"])
    labels = data["info"].get("idToLabels", {})
    seen = []
    for sid, label in labels.items():
        label = str(label)
        if "/World/p_" not in label:
            continue
        mask = ids == int(sid)
        if not mask.any():
            continue
        ys, xs = np.nonzero(mask)
        clipped = xs.min() == 0 or ys.min() == 0 or xs.max() == W - 1 or ys.max() == H - 1
        seen.append((label.split("/")[-1], int(mask.sum()), xs.max() - xs.min() + 1, ys.max() - ys.min() + 1, clipped))
    seen.sort()
    desc = "; ".join(f"{n}: {a} px, box {w}x{h}{' (cut by the edge)' if c else ''}" for n, a, w, h, c in seen)
    if not seen:
        desc = f"none (labels were {dict(list(labels.items())[:8])}, ids {np.unique(ids)[:10].tolist()})"
    print(f"RESULT {name}: saved {target}; phones seen: {desc}", flush=True)

# Coverage of the reach disc by the two overhead footprints (plan view, grid).
xs = np.linspace(-1.3, 1.3, 521)
X, Y = np.meshgrid(xs, xs)
reach = np.hypot(X, Y) <= G.ARM_REACH
on_table = (np.abs(X) <= G.TABLE_HALF_LENGTH) & (np.abs(Y) <= G.TABLE_HALF_SPAN)
cover = np.zeros_like(X, dtype=int)
for cx, cy, cz in G.OVERHEAD_CAMERAS.values():
    cover += ((np.abs(X - cx) <= fw / 2) & (np.abs(Y - cy) <= fh / 2)).astype(int)
area = (xs[1] - xs[0]) ** 2
disc = reach & on_table
print(f"RESULT coverage: reach disc (r={G.ARM_REACH:.2f} m) on the table {disc.sum() * area:.2f} m2; "
      f"seen by at least one D435 {100 * (disc & (cover >= 1)).sum() / disc.sum():.1f} %, "
      f"by both {100 * (disc & (cover >= 2)).sum() / disc.sum():.1f} %, "
      f"by neither {100 * (disc & (cover == 0)).sum() / disc.sum():.1f} %", flush=True)
both_band = fh - 2 * G.CAMERA_PIPE_Y
print(f"RESULT coverage: overlap band across the seam {both_band:.2f} m wide (y from {-both_band / 2:.2f} to {both_band / 2:.2f}); "
      f"footprints reach y = +-{G.CAMERA_PIPE_Y + fh / 2:.2f} m and x = +-{fw / 2:.2f} m; "
      f"table edges at +-{G.TABLE_HALF_SPAN:.2f} / +-{G.TABLE_HALF_LENGTH:.2f} m", flush=True)
# Where would the cameras have to be for one of them to see the whole reach disc?
need_h = G.ARM_REACH * 2 / (2 * math.tan(math.radians(G.vfov_deg(G.D435_HFOV_DEG)) / 2))
print(f"RESULT coverage: one D435 would need to be {need_h:.2f} m up to span the reach disc across the seam", flush=True)

# Plan-view coverage map.
try:
    from PIL import Image, ImageDraw
    S = 260  # px per metre
    cx0 = cy0 = int(1.4 * S)
    img = Image.new("RGB", (2 * cx0, 2 * cy0), (245, 245, 245))
    d = ImageDraw.Draw(img)
    def P(x, y): return (cx0 + x * S, cy0 - y * S)
    for sy in (1, -1):
        yc = sy * G.TABLE_CENTRE_Y
        d.rectangle([P(-G.TABLE_HALF_LENGTH, yc + G.TABLE_WIDTH / 2), P(G.TABLE_HALF_LENGTH, yc - G.TABLE_WIDTH / 2)],
                    fill=(236, 220, 190), outline=(120, 100, 70))
    for (name, (cx, cy, cz)), col in zip(G.OVERHEAD_CAMERAS.items(), ((60, 120, 220), (220, 90, 60))):
        d.rectangle([P(cx - fw / 2, cy + fh / 2), P(cx + fw / 2, cy - fh / 2)], outline=col, width=3)
        d.text(P(cx - fw / 2 + 0.03, cy + fh / 2 - 0.03), f"{name} D435 {fw:.2f}x{fh:.2f} m", fill=col)
    for r, col in ((G.ARM_REACH, (30, 30, 30)), (G.ARM_REACH + G.TOOL_LENGTH_MAX, (120, 120, 120))):
        d.ellipse([P(-r, r), P(r, -r)], outline=col, width=2)
    for sx in (-1, 1):
        for sy in (-1, 1):
            x, y = sx * G.COLUMN_X, sy * G.COLUMN_Y
            d.ellipse([P(x - 0.03, y + 0.03), P(x + 0.03, y - 0.03)], fill=(90, 90, 90))
    for sy in (1, -1):
        d.line([P(-G.CAMERA_PIPE_LENGTH / 2, sy * G.CAMERA_PIPE_Y), P(G.CAMERA_PIPE_LENGTH / 2, sy * G.CAMERA_PIPE_Y)], fill=(90, 90, 90), width=3)
    for name, (xy, colour, yaw) in PHONES.items():
        d.rectangle([P(xy[0] - 0.075, xy[1] + 0.0375), P(xy[0] + 0.075, xy[1] - 0.0375)], fill=tuple(int(c * 255) for c in colour))
    d.text(P(-1.35, 1.35), f"Plan view. Reach {G.ARM_REACH:.2f} m (dark) and with a {G.TOOL_LENGTH_MAX:.2f} m tool (grey). Cameras at z={z_cam:.2f} m.", fill=(0, 0, 0))
    img.save(os.path.join(OUT, f"cell-{TAG}-coverage.png"))
    print(f"RESULT coverage map saved cell-{TAG}-coverage.png", flush=True)
except Exception as exc:
    print(f"RESULT coverage map failed: {exc}", flush=True)

if HEADLESS:
    print("RESULT done.", flush=True)
else:
    print("RESULT done. Close the window to exit.", flush=True)
    while app.is_running():
        app.update()
app.close()
