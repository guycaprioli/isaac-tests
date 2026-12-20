"""Area 3 memory: does a CameraRig capture cycle leak GPU memory on its own? (results/area-9-gpu-leak.md)

The cell (table, frame, lights) and three cameras (overhead D435, a wrist-like camera, the station), a CameraRig
with rgb and distance_to_image_plane as scenario-v1.py makes it, then CYCLES captures in one of these modes:

  MODE=toggle   rig.capture(): enable the render product, step 8 frames, read, pause again (the loop's way)
  MODE=running  render products left enabled, step 8 frames, read (no enable/disable)
  MODE=steps    no capture at all, 8 frames stepped per cycle (the baseline)

CAMS picks the cameras cycled through (default all three in turn). GPU memory (this pid, the card) every
EVERY cycles: `RESULT probe: cycle N gpu pid P card C MiB`. HEADLESS=1 always.
"""
import os
import sys
import time
from isaacsim import SimulationApp

OUT = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, OUT)
app = SimulationApp({"headless": True})
import numpy as np
import omni.timeline, omni.usd
from pxr import UsdGeom, Gf
from cell import geometry as G
from cell import build as B
from cell.memwatch import gpu_mb_nvidia_smi

MODE = os.environ.get("MODE", "toggle")
CYCLES = int(os.environ.get("CYCLES", "300"))
EVERY = int(os.environ.get("EVERY", "25"))
stage = omni.usd.get_context().get_stage()
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(stage, 1.0)
B.ensure_physics_scene(stage)
omni.timeline.get_timeline_interface().play()
for _ in range(10):
    app.update()
B.build_cell(stage)
cx, cy, cz = G.OVERHEAD_CAMERAS[G.PILE_CAMERA]
B.camera(stage, "/World/over", G.OVERHEAD_HFOV_DEG, Gf.Matrix4d(1.0).SetTranslate(Gf.Vec3d(cx, cy, cz)))
B.camera(stage, "/World/wrist", G.D405_HFOV_DEG, Gf.Matrix4d(1.0).SetTranslate(Gf.Vec3d(G.PILE_CENTRE[0], G.PILE_CENTRE[1], 0.4)))
st = B.station(stage)
cams = {"over": "/World/over", "wrist": "/World/wrist", "station": st["camera"]}
names = os.environ.get("CAMS", ",".join(cams)).split(",")
rig = B.CameraRig({n: cams[n] for n in names}, annotators=("rgb", "distance_to_image_plane"))
if MODE == "running":
    rig.resume()
step = app.update
for _ in range(20):
    step()


def mem(label):
    g = gpu_mb_nvidia_smi()
    print(f"RESULT probe: {MODE} {label} gpu pid {g['pid_mb']} card {g['card_mb']} MiB", flush=True)
    return g


g0 = mem("cycle 0")
t0 = time.time()
for i in range(1, CYCLES + 1):
    n = names[i % len(names)]
    if MODE == "toggle":
        d = rig.capture(step, [n])[n]
    elif MODE == "running":
        for _ in range(8):
            step()
        d = {a: ann.get_data() for a, ann in rig.ann[n].items()}
    else:
        for _ in range(8):
            step()
        d = None
    if d is not None:
        np.asarray(d["rgb"]).sum()
    if i % EVERY == 0:
        mem(f"cycle {i}")
g1 = mem("end")
dp = (g1["pid_mb"] or g1["card_mb"] or 0) - (g0["pid_mb"] or g0["card_mb"] or 0)
print(f"RESULT probe summary: {MODE} cams {names} {CYCLES} cycles in {time.time() - t0:.0f} s: "
      f"{dp:+d} MiB, {dp / CYCLES:+.2f} MiB per cycle", flush=True)
app.close()
