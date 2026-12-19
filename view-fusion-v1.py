"""Does fusing snapshot depth views from several angles tell which phone of a tall mound is on top?

One scene: a PILE=high mound of N_PHONES (default 40) catalogue phones at G.PILE_CENTRE (under cam1),
seed SEED (default 11), settled SETTLE_S (default 6) s with the uf850 parked out of the way. Cameras,
rendered once each (RGB and distance_to_image_plane, 1280 x 720):
  cam1      straight down at its real position (0, 0.457, 1.64), D435
  obl_ne    NE upright, 1.2 m above the table, aimed at the pile centre, D435
  obl_nw    NW upright, 1.2 m, D435
  obl_n     north top-rail middle, 1.4 m, D435
  obl_s     on the south camera pipe at x = 0, 1.3 m, looking north over the arm base, D435
  wrist_0..2  a wrist-style D405 pre-scan: three straight-down poses 0.35 m over the mound top
  showcase  RGB only, for the figure
then the arm is moved over the pile centre at the hover height and the D435s are rendered again.

Two modes in one file:
  capture (default; Isaac, GPU lock): HEADLESS=1 python view-fusion-v1.py
      writes runs/view-fusion-v1/seed<SEED>.npz (exact depth, RGB, camera matrices and the phones' poses)
  analyse (plain numpy + scipy + matplotlib, no GPU): ANALYSE=runs/view-fusion-v1/seed11.npz python view-fusion-v1.py
      applies the D435 / D405 noise model per pixel (cell.depth_noise), fuses each camera set, estimates
      topness from depth alone (cell.view_fusion), scores it against the truth from the physics poses,
      prints RESULT lines and draws view-fusion-v1.png and view-fusion-v1-cameras.png.
  summary across scenes: SUMMARY=1 python view-fusion-v1.py  (reads results/view-fusion/seed*.json, draws view-fusion-v1-seeds.png)
Scenes other than seed 11 write their figures to runs/view-fusion-v1/view-fusion-v1-seed<N>*.png.
results/area-3-view-fusion.md has the numbers and the method.
"""
import os
import sys

OUT = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, OUT)
ANALYSE = os.environ.get("ANALYSE", "")
SEED = int(os.environ.get("SEED", "11"))
N_PHONES = int(os.environ.get("N_PHONES", "40"))
PILE = os.environ.get("PILE", "high")
SETTLE_S = float(os.environ.get("SETTLE_S", "6"))
RUN_DIR = os.path.join(OUT, "runs", "view-fusion-v1")


def say(m):
    print(m, flush=True)


def capture():
    from isaacsim import SimulationApp
    app = SimulationApp({"headless": os.environ.get("HEADLESS") == "1", "extra_args": ["--/app/window/dpiScaleOverride=2.0"]})
    import math, time
    import numpy as np
    import omni.timeline, omni.usd
    from pxr import Usd, UsdGeom, Gf
    import isaacsim.core.experimental.utils.stage as stage_utils
    from isaacsim.core.experimental.prims import Articulation
    from isaacsim.storage.native import get_assets_root_path
    from cell import geometry as G
    from cell import build as B
    from cell import phones as P
    from cell import catalogue as C
    from cell.arm_sim import SimArm, DT
    from cell.perception_vision import CameraModel
    from cell import view_fusion as VF

    t0 = time.time()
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

    px, py = G.PILE_CENTRE
    cams, hfov, profile = {}, {}, {}

    def add(name, world, fov, prof):
        B.camera(stage, f"/World/vf_{name}", fov, world)
        cams[name], hfov[name], profile[name] = f"/World/vf_{name}", fov, prof

    cx, cy, cz = G.OVERHEAD_CAMERAS["cam1"]
    add("cam1", Gf.Matrix4d(1.0).SetTranslate(Gf.Vec3d(cx, cy, cz)), G.D435_HFOV_DEG, "D435")
    target = (px, py, 0.03)
    for name, pos in VF.OBLIQUE_POSITIONS.items():
        add(name, Gf.Matrix4d(*VF.lookat(pos, target).flatten().tolist()), G.D435_HFOV_DEG, "D435")
    add("showcase", Gf.Matrix4d(*VF.lookat(VF.SHOWCASE_EYE, VF.SHOWCASE_TARGET).flatten().tolist()), VF.SHOWCASE_HFOV, "none")

    sim.connect(); sim.motion_enable(True); sim.set_mode(0); sim.set_state(0)
    oracle = sim.attach_ik_oracle()
    say(f"RESULT IK oracle: {'attached' if oracle else 'not available (' + str(sim.ik_oracle_error) + '), straight-line moves'}")
    sim.tune_drives()

    def goto(x, y, z, joint=True):
        f = sim.move_joint_space_to_pose_mm if joint else sim.move_to_pose_mm
        code = f(x * 1000, y * 1000, z * 1000, tool_down=True, wait=True)
        tcp = sim._tcp_pose_sdk()
        say(f"RESULT   arm to ({x:.3f}, {y:.3f}, {z:.3f}) m: code {code}, TCP at ({tcp[0]:.0f}, {tcp[1]:.0f}, {tcp[2]:.0f}) mm")
        return code

    # Park before the pile exists, so no motion touches it.
    for way in VF.PARK_WAY:
        goto(*way)
    goto(*VF.PARK)

    rng = np.random.default_rng(SEED)
    P.pile_by_kind(stage, PILE, N_PHONES, rng, list(C.CATALOGUE), G.PILE_CENTRE, G.PILE_SIZE)
    for _ in range(int(SETTLE_S / DT)):
        sim._step()
    phones = read_phones(stage, np, UsdGeom, Usd)
    top = max(VF.box_corners(p["centre"], p["R"], p["size"])[:, 2].max() for p in phones)
    on_table = sum(1 for p in phones if math.hypot(p["centre"][0] - px, p["centre"][1] - py) < 0.30)
    say(f"RESULT pile: {PILE}, {len(phones)} phones, seed {SEED}, settled {SETTLE_S:.0f} s; mound top {top * 1000:.0f} mm; "
        f"{on_table} within 0.30 m of the pile centre")

    wrist_z = top + VF.WRIST_RANGE_M
    for i, (dx, dy) in enumerate(VF.WRIST_OFFSETS):
        add(f"wrist_{i}", Gf.Matrix4d(1.0).SetTranslate(Gf.Vec3d(px + dx, py + dy, wrist_z)), G.D405_HFOV_DEG, "D405")

    from cell.build import CameraRig
    rig = CameraRig(cams, annotators=("rgb", "distance_to_image_plane"))
    models = {n: CameraModel(stage, p, hfov[n]) for n, p in cams.items()}
    data = {}

    def grab(names, tag):
        shot = rig.capture(sim._step, names, warmup=10)
        for n in names:
            rgb = np.asarray(shot[n]["rgb"])[:, :, :3].astype(np.uint8)
            dep = np.asarray(shot[n]["distance_to_image_plane"], dtype=np.float32)
            data[f"{tag}{n}_rgb"] = rgb
            data[f"{tag}{n}_depth"] = dep
            data[f"{tag}{n}_M"] = models[n].matrix()
            ok = np.isfinite(dep) & (dep > 0)
            say(f"RESULT   {tag}{n}: {models[n].position().round(3).tolist()} hfov {hfov[n]}, depth {dep[ok].min() if ok.any() else 0:.3f} "
                f"to {dep[ok].max() if ok.any() else 0:.3f} m")

    grab(list(cams), "")
    # The poses again after the parked renders (the renders step physics): the truth must match the images.
    phones_parked = read_phones(stage, np, UsdGeom, Usd)
    moved = max(float(np.linalg.norm(a["centre"] - b["centre"])) for a, b in zip(phones, phones_parked))
    say(f"RESULT pile moved at most {moved * 1000:.1f} mm during the parked renders")

    hover_z = max(VF.HOVER_Z, top + VF.HOVER_CLEAR_M)
    goto(px, py, hover_z + 0.15)
    goto(px, py, hover_z, joint=False)
    tcp = sim._tcp_pose_sdk()
    d435 = [n for n in cams if profile[n] == "D435"] + ["showcase"]
    grab(d435, "hover_")
    phones_hover = read_phones(stage, np, UsdGeom, Usd)
    moved_h = max(float(np.linalg.norm(a["centre"] - b["centre"])) for a, b in zip(phones_parked, phones_hover))
    say(f"RESULT arm at the hover: TCP ({tcp[0]:.0f}, {tcp[1]:.0f}, {tcp[2]:.0f}) mm (hover {hover_z * 1000:.0f} mm, mound top {top * 1000:.0f} mm); "
        f"pile moved at most {moved_h * 1000:.1f} mm")

    os.makedirs(RUN_DIR, exist_ok=True)
    path = os.path.join(RUN_DIR, f"seed{SEED}.npz")
    meta = dict(seed=SEED, n_phones=N_PHONES, pile=PILE, settle_s=SETTLE_S, mound_top=top, hover_z=hover_z, tcp_hover_mm=list(tcp[:3]),
                wrist_z=wrist_z, cams=list(cams), hfov=hfov, profile=profile, oracle=bool(oracle))
    import json
    np.savez_compressed(path, meta=np.array(json.dumps(meta, default=float)), phones=np.array(json.dumps(VF.phones_to_lists(phones_parked))),
                        phones_hover=np.array(json.dumps(VF.phones_to_lists(phones_hover))), **data)
    say(f"RESULT saved {path} ({os.path.getsize(path) / 1e6:.0f} MB); capture took {(time.time() - t0) / 60:.1f} min")
    app.close()


def read_phones(stage, np, UsdGeom, Usd):
    out = []
    root = stage.GetPrimAtPath("/World/phones")
    for prim in root.GetChildren():
        if not prim.GetAttribute("phone:model"):
            continue
        m = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        M = np.array([[m[i][j] for j in range(4)] for i in range(4)], dtype=float)
        R = M[:3, :3].T.copy()                       # columns: the phone's local axes in world (row-vector layout transposed)
        R /= np.linalg.norm(R, axis=0, keepdims=True)
        size = prim.GetAttribute("phone:size").Get()
        out.append({"path": str(prim.GetPath()), "model": str(prim.GetAttribute("phone:model").Get()),
                    "centre": M[3, :3].copy(), "R": R, "size": np.array([float(v) for v in size])})
    return out


if __name__ == "__main__":
    if os.environ.get("SUMMARY") == "1":
        from cell import view_fusion as VF
        VF.summary(OUT)
    elif ANALYSE:
        from cell import view_fusion as VF
        seed = int(os.path.basename(ANALYSE).split("seed")[-1].split(".")[0].split("-")[0])
        if seed == 11 and "park-sw" not in ANALYSE:
            VF.main(ANALYSE, OUT)
        else:                                            # other scenes: figures under runs/, scores in results/view-fusion/
            VF.main(ANALYSE, OUT, suffix=f"-seed{seed}", fig_dir=RUN_DIR)
    else:
        capture()
