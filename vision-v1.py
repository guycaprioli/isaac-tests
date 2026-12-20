"""Phase 3 step 0 / Phase 2 step 3b: camera-geometry perception against ground truth.

Overhead camera (instance masks as a stand-in detector, real depth and
intrinsics) locates the phones; the wrist camera's depth refines face height
and tilt at the hover. Compares both with GroundTruthPerception on a pile.
HEADLESS=1 N_PHONES=10.
"""
import os
from isaacsim import SimulationApp

HEADLESS = os.environ.get("HEADLESS") == "1"
N_PHONES = int(os.environ.get("N_PHONES", "10"))
app = SimulationApp({"headless": HEADLESS, "extra_args": ["--/app/window/dpiScaleOverride=2.0"]})

import math
import numpy as np
import omni.timeline, omni.usd
from pxr import Usd, UsdGeom, Gf
import isaacsim.core.experimental.utils.stage as stage_utils
from isaacsim.core.experimental.prims import Articulation
from isaacsim.storage.native import get_assets_root_path
from cell import geometry as G
from cell import build as B
from cell import phones as P
from cell.arm_sim import SimArm
from cell.perception import GroundTruthPerception
from cell.perception_vision import SegmentationPerception, WristDepthRefiner

OUT = os.path.dirname(os.path.abspath(__file__))
stage = omni.usd.get_context().get_stage()
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(stage, 1.0)
B.ensure_physics_scene(stage)
root = get_assets_root_path()
stage_utils.add_reference_to_stage(usd_path=root + "/Isaac/Robots/Ufactory/uf850/uf850.usd", path="/World/uf850")
arm = Articulation("/World/uf850")
link6 = stage.GetPrimAtPath("/World/uf850/link6")
sim = SimArm(app, stage, arm, link6, tool_length=0.20)
omni.timeline.get_timeline_interface().play()
app.update(); app.update()
for _ in range(60):
    app.update()
B.build_cell(stage)
cx, cy, cz = G.OVERHEAD_CAMERAS[G.PILE_CAMERA]
B.camera(stage, f"/World/{G.PILE_CAMERA}", G.OVERHEAD_HFOV_DEG, Gf.Matrix4d(1.0).SetTranslate(Gf.Vec3d(cx, cy, cz)))
rig = B.CameraRig({G.PILE_CAMERA: f"/World/{G.PILE_CAMERA}", "wrist": sim.wrist_camera_path()},
                  annotators=("rgb", "distance_to_image_plane", "instance_segmentation", "semantic_segmentation"))
sim.connect(); sim.motion_enable(True); sim.set_mode(0); sim.set_state(0)
sim.attach_ik_oracle()
rng = np.random.default_rng(int(os.environ.get("SEED", "5")))
P.random_pile(stage, N_PHONES, G.PILE_SIZE, rng, centre=G.PILE_CENTRE)
sim.run(4.0)

truth = {d.path: d for d in GroundTruthPerception(stage).find_phones()}
vis = SegmentationPerception(stage, rig, sim._step)
dets = vis.find_phones()
rig.save(sim._step, OUT, "vision-v1-overhead", names=[G.PILE_CAMERA])
errs = []
for d in dets:
    t = truth.get(d.path)
    if t is None:
        continue
    dxy = math.hypot(d.x - t.x, d.y - t.y) * 1000
    dyaw = abs((d.yaw_deg - t.yaw_deg + 90) % 180 - 90)
    dz = (d.z_top - t.z_top) * 1000
    errs.append((dxy, dyaw, dz, d.covered == t.covered, d.model == t.model, abs(d.tilt_deg - t.tilt_deg)))
    print(f"RESULT overhead {d.path.split('/')[-1]}: centre {dxy:.1f} mm off, yaw {dyaw:.1f} deg off, top {dz:+.1f} mm, tilt {d.tilt_deg:.0f} vs {t.tilt_deg:.0f}, "
          f"covered {d.covered} vs {t.covered}, model {d.model} vs {t.model}, {d.length * 1000:.0f} x {d.width * 1000:.0f} mm", flush=True)
e = np.array([x[:3] for x in errs] + [[0, 0, 0]])[:-1] if errs else np.zeros((0, 3))
print(f"RESULT overhead summary: {len(dets)} of {len(truth)} phones seen; centre error mean {e[:, 0].mean():.1f} mm (max {e[:, 0].max():.1f}), "
      f"yaw mean {e[:, 1].mean():.1f} deg (max {e[:, 1].max():.1f}), top height mean {np.abs(e[:, 2]).mean():.1f} mm; "
      f"covered right {sum(x[3] for x in errs)}/{len(errs)}, model right {sum(x[4] for x in errs)}/{len(errs)}", flush=True)

# Wrist refinement over the first three pickable phones
ref = WristDepthRefiner(stage, rig, sim._step)
order = [d for d in sorted(dets, key=lambda d: (d.tilt_deg > 10, -round(d.z_top, 3))) if not d.covered][:3]
for d in order:
    code = sim.move_to_pose_mm(d.x * 1000, d.y * 1000, 250.0, yaw_deg=d.yaw_deg, speed=250, mvacc=2500)
    before = (d.z_top, d.tilt_deg, d.x, d.y)
    d2 = ref.refine(d)
    t = truth[d.path]
    print(f"RESULT wrist {d.path.split('/')[-1]}: move code {code}; top {before[0] * 1000:.1f} -> {d2.z_top * 1000:.1f} mm (truth {t.z_top * 1000:.1f}), "
          f"tilt {before[1]:.1f} -> {d2.tilt_deg:.1f} deg (truth {t.tilt_deg:.1f}), centre {math.hypot(d2.x - t.x, d2.y - t.y) * 1000:.1f} mm off (was {math.hypot(before[2] - t.x, before[3] - t.y) * 1000:.1f})", flush=True)
rig.save(sim._step, OUT, "vision-v1-wrist", names=["wrist"])
print("RESULT done.", flush=True)
app.close()
