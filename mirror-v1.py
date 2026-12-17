"""Control stack step 2: the sorting loop with UFACTORY's controller doing the motion
and Isaac Sim mirroring it (cell/arm_mirror.py).

Needs the uf_software container running the 850 (arm-docker-v1.py). First
checks that the Isaac model lands where the controller says the TCP is, then
sorts a pile through cell.sorting exactly as the sim-only and fake arms do.
N_PHONES=8 HEADLESS=1; saves mirror-v1-<view>-<stage>.png.
"""
import os
from isaacsim import SimulationApp

HEADLESS = os.environ.get("HEADLESS") == "1"
N_PHONES = int(os.environ.get("N_PHONES", "8"))
app = SimulationApp({"headless": HEADLESS, "extra_args": ["--/app/window/dpiScaleOverride=2.0"]})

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
from cell import phones as P
from cell.arm_mirror import MirrorArm
from cell.perception import GroundTruthPerception
from cell.sorting import SortSettings, sort_pile, summarize

OUT = os.path.dirname(os.path.abspath(__file__))
TAG = "v1"

stage = omni.usd.get_context().get_stage()
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(stage, 1.0)
B.ensure_physics_scene(stage)
root = get_assets_root_path()
stage_utils.add_reference_to_stage(usd_path=root + "/Isaac/Robots/Ufactory/uf850/uf850.usd", path="/World/uf850")
arm = Articulation("/World/uf850")
link6 = stage.GetPrimAtPath("/World/uf850/link6")
mirror = MirrorArm(app, stage, arm, link6, ip="127.0.0.1", tool_length=0.20)
omni.timeline.get_timeline_interface().play()
app.update(); app.update()
arm.set_dof_max_efforts(np.full((1, arm.num_dofs), 1000.0))
for _ in range(60):
    app.update()
mirror.connect()
mirror.recover()          # the controller keeps an error across connections; start clean
print(f"RESULT controller errors cleared: err/warn {mirror.get_err_warn_code()}", flush=True)
print(f"RESULT connected: {mirror.connected}, controller state {mirror.get_state()}, joints {np.round(mirror.get_servo_angle()[1][:6], 1).tolist()}", flush=True)
B.build_cell(stage)
zones = G.drop_zones()
for name, (zx, zy, zyaw) in zones.items():
    B.box(stage, f"/World/zones/{name}", (G.DROP_ZONE_SIZE[0], G.DROP_ZONE_SIZE[1], 0.001), (zx, zy, 0.0005), (0.55, 0.65, 0.75), yaw=zyaw)
cams = {}
for name, pos in G.OVERHEAD_CAMERAS.items():
    cams[name] = B.camera(stage, f"/World/{name}", G.D435_HFOV_DEG, Gf.Matrix4d(1.0).SetTranslate(Gf.Vec3d(*pos)))
cams["oblique"] = B.camera(stage, "/World/view_oblique", 60.0, B.look_at((1.3, -2.0, 1.4), (0.0, 0.0, 0.05)))
views = {}
for name, (cam, op) in cams.items():
    rp = rep.create.render_product(str(cam.GetPath()), G.CAMERA_RES)
    rgb = rep.AnnotatorRegistry.get_annotator("rgb"); rgb.attach([rp])
    views[name] = rgb

# Does the model follow the controller? Straight-line moves, then a joint-space transit
# across the base (a straight line there raises controller error 23, shown once).
t_w0, t_s0 = time.time(), mirror.sim_time
for (x, y, z, yaw, joint) in ((500, 100, 150, 0, False), (300, 400, 80, 60, False), (-400, -550, 150, 144, False),
                              (-400, -550, 150, 144, True), (500, 100, 150, 0, True)):
    if joint:
        code = mirror.move_joint_space_to_pose_mm(x, y, z, yaw_deg=yaw)
    else:
        code = mirror.move_to_pose_mm(x, y, z, yaw_deg=yaw, speed=250, mvacc=2500)
    if code > 0 and code not in (41, 100):
        print(f"RESULT controller error {code} on the straight line to ({x}, {y}, {z}): cleared with recover() -> {mirror.recover()}", flush=True)
    mv = mirror.moves[-1]
    c, pos = mirror.get_position()
    isaac = mirror.isaac_tcp_mm()
    print(f"RESULT mirror check ({x}, {y}, {z}) yaw {yaw} {'joint-space' if joint else 'straight'}: code {code}, {mv['sim_s']:.1f} s wall; "
          f"controller TCP ({pos[0]:.1f}, {pos[1]:.1f}, {pos[2]:.1f}), Isaac TCP ({isaac[0]:.1f}, {isaac[1]:.1f}, {isaac[2]:.1f}), "
          f"{math.dist(isaac, pos[:3]):.1f} mm apart, joints {mirror.mirror_error_deg():.2f} deg apart", flush=True)
print(f"RESULT real-time factor of the sim during the checks: {(mirror.sim_time - t_s0) / (time.time() - t_w0):.2f}", flush=True)

rng = np.random.default_rng(int(os.environ.get("SEED", "5")))
prims = P.random_pile(stage, N_PHONES, G.PILE_SIZE, rng, centre=G.PILE_CENTRE)
mirror.run(4.0)
perception = GroundTruthPerception(stage)


def snapshot(label):
    mirror.run(0.5)
    for name, rgb in views.items():
        B.save_rgb(rgb, os.path.join(OUT, f"mirror-{TAG}-{name}-{label}.png"))


snapshot("before")
print(f"RESULT start: {N_PHONES} phones, {len(zones)} zones; the controller moves, Isaac mirrors", flush=True)
stacks = {name: 0 for name in zones}
t_wall = time.time()
results = sort_pile(mirror, perception, zones, SortSettings(max_picks=int(os.environ.get("MAX_PICKS", "24"))), log=lambda m: print(m, flush=True), stacks=stacks)
snapshot("after")
left = [d for d in perception.find_phones() if math.hypot(d.x - G.PILE_CENTRE[0], d.y - G.PILE_CENTRE[1]) < G.PILE_SIZE]
print(f"RESULT summary: {summarize(results)} (wall clock, controller in real time); {len(left)} phones still in the pile; "
      f"stacks {stacks}; worst mirror lag {mirror.max_mirror_error_deg:.1f} deg, worst replay backlog {mirror.max_backlog_s:.1f} s; "
      f"{(time.time() - t_wall) / 60:.1f} min", flush=True)
for r in results:
    if not r.ok:
        print(f"RESULT failure detail: {r.path} ({r.model}): {r.note}", flush=True)
mirror.move_to_pose_mm(500, 0, 250, yaw_deg=0, speed=250, mvacc=2500)
mirror.disconnect()
print("RESULT done.", flush=True)
app.close()
