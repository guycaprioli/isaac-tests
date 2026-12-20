"""Area 3 memory, probe 2: GPU memory while the arm moves and the cameras are paused (results/area-9-gpu-leak.md).

memleak-probe-v1 showed that capture toggling on a still scene does not grow. The scenario's growth goes
with time and with fewer captures (more cameras or the pre-scan made it slower), so this probe moves the
uf850 (the loop's SimArm, joint-space transits between two poses over the pile) for MOVES moves, and per
move does one of:

  MODE=toggle   one rig.capture() of the overhead after the move (the loop's way: paused in between)
  MODE=none     no capture (every render product paused for the whole run)
  MODE=running  render products left enabled the whole run (no toggling)
  MODE=fix      as none, with cell.build.CameraRig's idle renderer settings (FIX=1 in CameraRig)

GPU memory (this pid) every EVERY moves: `RESULT probe2: ...`; a summary line with MiB per move and per
simulated second. HEADLESS always.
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
import isaacsim.core.experimental.utils.stage as stage_utils
from isaacsim.core.experimental.prims import Articulation
from isaacsim.storage.native import get_assets_root_path
from cell import geometry as G
from cell import build as B
from cell.arm_sim import SimArm
from cell.memwatch import gpu_mb_nvidia_smi

MODE = os.environ.get("MODE", "none")
if os.environ.get("DUMP") == "1":                 # carb settings whose names speak of memory, eviction or idle frames
    import carb, json
    def _walk(d, path=""):
        if isinstance(d, dict):
            for k, v in d.items():
                yield from _walk(v, f"{path}/{k}")
        else:
            yield path, d
    tree = carb.settings.get_settings().get_settings_dictionary("/").get_dict()
    for k, v in _walk(tree):
        kl = k.lower()
        if any(w in kl for w in ("evict", "purge", "idle", "memory", "budget", "reap", "pool", "transient", "updates", "hydratexture", "resourcemanager")):
            print(f"RESULT setting {k} = {v!r}"[:300], flush=True)
MOVES = int(os.environ.get("MOVES", "60"))
EVERY = int(os.environ.get("EVERY", "10"))
stage = omni.usd.get_context().get_stage()
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(stage, 1.0)
B.ensure_physics_scene(stage)
stage_utils.add_reference_to_stage(usd_path=get_assets_root_path() + "/Isaac/Robots/Ufactory/uf850/uf850.usd", path="/World/uf850")
arm = Articulation("/World/uf850")
sim = SimArm(app, stage, arm, stage.GetPrimAtPath("/World/uf850/link6"), tool_length=0.20)
omni.timeline.get_timeline_interface().play()
app.update(); app.update()
arm.set_dof_max_efforts(np.full((1, arm.num_dofs), 1000.0))
for _ in range(60):
    app.update()
B.build_cell(stage)
cx, cy, cz = G.OVERHEAD_CAMERAS[G.PILE_CAMERA]
B.camera(stage, "/World/over", G.OVERHEAD_HFOV_DEG, Gf.Matrix4d(1.0).SetTranslate(Gf.Vec3d(cx, cy, cz)))
CAMS = os.environ.get("CAMS", "over").split(",")   # the cameras captured after each move, in turn
N_PHONES = int(os.environ.get("PHONES", "0"))       # >0: the heap_covered pile of that many catalogue phones under cam1
if N_PHONES:
    from cell import scenarios as S
    scn = S.SCENARIOS["heap_covered"]
    models = S.models_for(scn)
    phone_prims = S.spawn_layout(stage, scn.layout(N_PHONES, 100, models), asset_root=os.path.join(OUT, "assets", "scenario-dark"), seed=100, models=models)
    sim.run(scn.settle_s)
rig = B.CameraRig({"over": "/World/over", "wrist": sim.wrist_camera_path()}, annotators=("rgb", "distance_to_image_plane"))
sim.connect(); sim.motion_enable(True); sim.set_mode(0); sim.set_state(0)
sim.tune_drives()
if MODE == "running":
    rig.resume()
poses = [((G.PILE_CENTRE[0] - 0.12) * 1000, G.PILE_CENTRE[1] * 1000, 200.0), ((G.PILE_CENTRE[0] + 0.12) * 1000, G.PILE_CENTRE[1] * 1000, 120.0)]
for _ in range(20):
    sim._step()


def mem(label):
    g = gpu_mb_nvidia_smi()
    print(f"RESULT probe2: {MODE} {label} sim {sim.sim_time:.0f} s gpu pid {g['pid_mb']} card {g['card_mb']} MiB", flush=True)
    return g["pid_mb"] or g["card_mb"] or 0


MOVE_PHONES = os.environ.get("MOVE_PHONES") == "1"
rng = np.random.default_rng(1)
m0, s0, t0 = mem("move 0"), sim.sim_time, time.time()
for i in range(1, MOVES + 1):
    x, y, z = poses[i % 2]
    sim.move_joint_space_to_pose_mm(x, y, z, yaw_deg=0.0, speed_deg_s=60.0, mvacc_deg_s2=600.0)
    if MOVE_PHONES and N_PHONES:                  # one phone set down somewhere else on the table (as a pick would), by USD
        p = phone_prims[i % len(phone_prims)]
        op = [o for o in UsdGeom.Xformable(p).GetOrderedXformOps() if o.GetOpType() == UsdGeom.XformOp.TypeTranslate][0]
        op.Set(Gf.Vec3d(float(rng.uniform(-0.4, 0.4)), float(rng.uniform(0.25, 0.65)), 0.05))
        for _ in range(30):
            sim._step()
    if MODE == "toggle":
        n = CAMS[i % len(CAMS)]
        np.asarray(rig.capture(sim._step, [n])[n]["rgb"]).sum()
    if i % EVERY == 0:
        mem(f"move {i}")
m1 = mem("end")
ds = sim.sim_time - s0
print(f"RESULT probe2 summary: {MODE} cams {CAMS} phones {N_PHONES}{' moved' if MOVE_PHONES else ''} {MOVES} moves, {ds:.0f} s simulated, {time.time() - t0:.0f} s wall: {m1 - m0:+d} MiB, "
      f"{(m1 - m0) / MOVES:+.1f} MiB per move, {(m1 - m0) / max(ds, 1e-9):+.1f} MiB per simulated s", flush=True)
app.close()
