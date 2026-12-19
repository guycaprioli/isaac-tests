"""View fusion, part 2: a lower overhead camera, four overhead cameras, the D435's native depth FOV, OAK-D Pro.

The same six scenes as view-fusion-v1.py (PILE=high, 40 catalogue phones, seeds 11 to 16, settled 6 s with the
uf850 parked due west), captured in ONE Isaac session: each scene on a fresh stage built in the same order as
v1 (physics scene, arm, play, cell, cameras, park, pile, settle), so scene generation is v1's. Cameras, all
1280 x 720, rendered with the arm parked and again with the arm at the hover (the wrist poses parked only):
  cam1                 straight down at (0, 0.457, 1.64), 69.4 deg, D435      (v1's cam1, same name: same noise draws)
  d87_164              the same at 87 deg (D435 native depth stream; the 16:9 prim gives 87 x 56.2 deg)
  d69_120, d87_120     straight down at 1.2 m, 69.4 and 87 deg
  d69_100, d87_100     straight down at 1.0 m
  obl_ne, obl_nw, obl_n   v1's obliques, now at 87 deg (v1 had them at 69.4), D435
  q164_ne/nw/se/sw     a quad: four straight-down D435s at (+-0.55, +-0.457, 1.64), 87 deg
  q120_ne/nw/se/sw     the same quad at 1.2 m
  oak_down             straight down at (0, 0.457, 1.64), 80 deg, OAKDPRO profile
  oak_ne, oak_nw, oak_n   the three oblique positions, 80 deg, OAKDPRO profile
  wrist_0..2           v1's D405 pre-scan poses, 87 deg, D405
Render products are made per group (two groups of about 12) and destroyed after each group's frames: the card
never holds all 24 at once (about 270 MB each).

Modes:
  capture (Isaac, GPU lock): HEADLESS=1 python view-fusion-v2.py   -> runs/view-fusion-v2/seed<N>.npz (SEEDS=11,12,...)
  analyse (no GPU):          ANALYSE=runs/view-fusion-v2/seed11.npz python view-fusion-v2.py  (cell.view_fusion_v2)
  summary over scenes:       SUMMARY=1 python view-fusion-v2.py
results/area-3-view-fusion-v2.md has the numbers and the method.
"""
import os
import re
import sys

OUT = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, OUT)
ANALYSE = os.environ.get("ANALYSE", "")
SEEDS = [int(s) for s in os.environ.get("SEEDS", "11,12,13,14,15,16").split(",") if s.strip()]
N_PHONES = int(os.environ.get("N_PHONES", "40"))
PILE = os.environ.get("PILE", "high")
SETTLE_S = float(os.environ.get("SETTLE_S", "6"))
RUN_DIR = os.path.join(OUT, "runs", "view-fusion-v2")
V1_RUN_DIR = os.path.join(OUT, "runs", "view-fusion-v1")

QUAD_XY = {"ne": (0.55, 0.457), "nw": (-0.55, 0.457), "se": (0.55, -0.457), "sw": (-0.55, -0.457)}
RGB_KEEP = ("cam1", "d87_164", "d87_120", "d87_100", "obl_ne", "obl_nw", "obl_n", "q164_ne", "q164_nw", "q164_se",
            "q164_sw", "q120_ne", "q120_nw", "q120_se", "q120_sw", "oak_down", "wrist_0")   # parked RGB saved for these


def say(m):
    print(m, flush=True)


def camera_specs(G, VF):
    """name -> (kind, position, hfov, profile, group); kind 'down' (straight down) or 'look' (at the pile centre)."""
    px, py = G.PILE_CENTRE
    cx, cy, _ = G.OVERHEAD_CAMERAS["cam1"]
    D87, OAK = G.D435_DEPTH_HFOV_DEG, G.OAKDPRO_DEPTH_HFOV_DEG
    s = {"cam1": ("down", (cx, cy, 1.64), G.D435_HFOV_DEG, "D435", "A")}
    s["d87_164"] = ("down", (cx, cy, 1.64), D87, "D435", "A")
    for h, tag in ((1.2, "120"), (1.0, "100")):
        s[f"d69_{tag}"] = ("down", (cx, cy, h), G.D435_HFOV_DEG, "D435", "A")
        s[f"d87_{tag}"] = ("down", (cx, cy, h), D87, "D435", "A")
    for n in ("obl_ne", "obl_nw", "obl_n"):
        s[n] = ("look", VF.OBLIQUE_POSITIONS[n], D87, "D435", "A")
    for h, tag in ((1.64, "164"), (1.2, "120")):
        for q, (x, y) in QUAD_XY.items():
            s[f"q{tag}_{q}"] = ("down", (x, y, h), D87, "D435", "B")
    s["oak_down"] = ("down", (cx, cy, 1.64), OAK, "OAKDPRO", "B")
    for n in ("ne", "nw", "n"):
        s[f"oak_{n}"] = ("look", VF.OBLIQUE_POSITIONS[f"obl_{n}"], OAK, "OAKDPRO", "B")
    return s


def v1_truth_lines(seed):
    """phone name -> (model, free, cover %, top mm, tilt deg) from v1's analysis log (the npz files are gone)."""
    path = os.path.join(OUT, "view-fusion-v1.log" if seed == 11 else f"view-fusion-v1-seed{seed}.log")
    out = {}
    if not os.path.exists(path):
        return out, path
    pat = re.compile(r"RESULT   truth (phone_\d+) \((\S+)\): (free|covered), cover (\d+)%, top (-?\d+) mm, tilt (\d+) deg")
    for line in open(path):
        m = pat.search(line)
        if m:
            out[m.group(1)] = (m.group(2), m.group(3) == "free", int(m.group(4)), int(m.group(5)), int(m.group(6)))
    return out, path


def v1_cam1_depth(seed):
    """v1's logged cam1 depth range (parked, hover), metres, 3 decimals."""
    path = os.path.join(OUT, "view-fusion-v1-capture.log" if seed == 11 else f"view-fusion-v1-capture-seed{seed}.log")
    got = {}
    if os.path.exists(path):
        for line in open(path):
            m = re.search(r"RESULT   (hover_)?cam1: .* depth ([\d.]+) to ([\d.]+) m", line)
            if m:
                got["hover" if m.group(1) else "parked"] = (float(m.group(2)), float(m.group(3)))
    return got


def gpu_mem_mb():
    try:
        import subprocess
        r = subprocess.run(["nvidia-smi", "--query-gpu=memory.used", "--format=csv,noheader,nounits"], capture_output=True, text=True, timeout=10)
        return int(r.stdout.strip().splitlines()[0])
    except Exception:
        return -1


def destroy_rig(rig):
    for name, rp in rig.rps.items():
        for ann in rig.ann[name].values():
            try:
                ann.detach()
            except Exception as exc:
                say(f"RESULT   warning: detach {name}: {exc}")
        try:
            if hasattr(rp, "destroy"):
                rp.destroy()
            else:
                rp.hydra_texture.destroy()
        except Exception as exc:
            say(f"RESULT   warning: destroy {name}: {exc}")


def capture():
    import json, math, time
    from isaacsim import SimulationApp
    app = SimulationApp({"headless": os.environ.get("HEADLESS") == "1", "extra_args": ["--/app/window/dpiScaleOverride=2.0"]})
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
    from cell.build import CameraRig
    from cell import view_fusion as VF

    t_hold = time.time()
    tl = omni.timeline.get_timeline_interface()
    specs = camera_specs(G, VF)
    os.makedirs(RUN_DIR, exist_ok=True)
    say(f"RESULT view-fusion-v2 capture: seeds {SEEDS}, {len(specs)} fixed cameras + 3 wrist poses; GPU memory at start {gpu_mem_mb()} MB")
    summary = []

    for seed in SEEDS:
        t0 = time.time()
        try:
            if tl.is_playing():
                tl.stop()
            for _ in range(5):
                app.update()
            omni.usd.get_context().new_stage()
            for _ in range(5):
                app.update()
            stage = omni.usd.get_context().get_stage()
            # --- as view-fusion-v1.py capture(), step for step ---
            UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
            UsdGeom.SetStageMetersPerUnit(stage, 1.0)
            B.ensure_physics_scene(stage)
            stage_utils.add_reference_to_stage(usd_path=get_assets_root_path() + "/Isaac/Robots/Ufactory/uf850/uf850.usd", path="/World/uf850")
            arm = Articulation("/World/uf850")
            sim = SimArm(app, stage, arm, stage.GetPrimAtPath("/World/uf850/link6"), tool_length=0.20)
            tl.play()
            app.update(); app.update()
            arm.set_dof_max_efforts(np.full((1, arm.num_dofs), 1000.0))
            for _ in range(60):
                app.update()
            B.build_cell(stage)
            px, py = G.PILE_CENTRE
            cams, hfov, profile, group = {}, {}, {}, {}
            target = (px, py, 0.03)
            ops = {}

            def add(name, world, fov, prof, grp):
                _, ops[name] = B.camera(stage, f"/World/vf_{name}", fov, world)
                cams[name], hfov[name], profile[name], group[name] = f"/World/vf_{name}", fov, prof, grp

            for name, (kind, pos, fov, prof, grp) in specs.items():
                if kind == "down":
                    world = Gf.Matrix4d(1.0).SetTranslate(Gf.Vec3d(*pos))
                else:
                    world = Gf.Matrix4d(*VF.lookat(pos, target).flatten().tolist())
                add(name, world, fov, prof, grp)

            sim.connect(); sim.motion_enable(True); sim.set_mode(0); sim.set_state(0)
            oracle = sim.attach_ik_oracle()
            say(f"RESULT seed {seed}: IK oracle {'attached' if oracle else 'not available (' + str(sim.ik_oracle_error) + ')'}")
            sim.tune_drives()

            def goto(x, y, z, joint=True):
                f = sim.move_joint_space_to_pose_mm if joint else sim.move_to_pose_mm
                code = f(x * 1000, y * 1000, z * 1000, tool_down=True, wait=True)
                tcp = sim._tcp_pose_sdk()
                say(f"RESULT   arm to ({x:.3f}, {y:.3f}, {z:.3f}) m: code {code}, TCP at ({tcp[0]:.0f}, {tcp[1]:.0f}, {tcp[2]:.0f}) mm")
                return code

            for way in VF.PARK_WAY:
                goto(*way)
            goto(*VF.PARK)

            rng = np.random.default_rng(seed)
            P.pile_by_kind(stage, PILE, N_PHONES, rng, list(C.CATALOGUE), G.PILE_CENTRE, G.PILE_SIZE)
            for _ in range(int(SETTLE_S / DT)):
                sim._step()
            phones = read_phones(stage, np, UsdGeom, Usd)
            top = max(VF.box_corners(p["centre"], p["R"], p["size"])[:, 2].max() for p in phones)
            on_table = sum(1 for p in phones if math.hypot(p["centre"][0] - px, p["centre"][1] - py) < 0.30)
            say(f"RESULT seed {seed} pile: {PILE}, {len(phones)} phones, settled {SETTLE_S:.0f} s; mound top {top * 1000:.0f} mm; "
                f"{on_table} within 0.30 m of the pile centre")
            check_against_v1(seed, phones, np, VF)

            wrist_z = top + VF.WRIST_RANGE_M
            for i, (dx, dy) in enumerate(VF.WRIST_OFFSETS):
                add(f"wrist_{i}", Gf.Matrix4d(1.0).SetTranslate(Gf.Vec3d(px + dx, py + dy, wrist_z)), G.D405_HFOV_DEG, "D405", "A")
            models = {n: CameraModel(stage, p, hfov[n]) for n, p in cams.items()}
            data = {}

            def grab(names, tag):
                for grp in ("A", "B"):
                    sub = [n for n in names if group[n] == grp]
                    if not sub:
                        continue
                    t1 = time.time()
                    rig = CameraRig({n: cams[n] for n in sub}, annotators=("rgb", "distance_to_image_plane"))
                    shot = rig.capture(sim._step, sub, warmup=10)
                    mem = gpu_mem_mb()
                    for n in sub:
                        dep = np.asarray(shot[n]["distance_to_image_plane"], dtype=np.float32)
                        data[f"{tag}{n}_depth"] = dep
                        data[f"{tag}{n}_M"] = models[n].matrix()
                        if tag == "" and n in RGB_KEEP:
                            data[f"{tag}{n}_rgb"] = np.asarray(shot[n]["rgb"])[:, :, :3].astype(np.uint8)
                        ok = np.isfinite(dep) & (dep > 0)
                        say(f"RESULT   {tag}{n}: {models[n].position().round(3).tolist()} hfov {hfov[n]} {profile[n]}, depth "
                            f"{dep[ok].min() if ok.any() else 0:.3f} to {dep[ok].max() if ok.any() else 0:.3f} m")
                    destroy_rig(rig)
                    for _ in range(2):
                        app.update()
                    say(f"RESULT   {tag or 'parked_'}group {grp}: {len(sub)} render products, {time.time() - t1:.1f} s, GPU memory {mem} MB with them")

            grab(list(cams), "")
            phones_parked = read_phones(stage, np, UsdGeom, Usd)
            moved = max(float(np.linalg.norm(a["centre"] - b["centre"])) for a, b in zip(phones, phones_parked))
            say(f"RESULT seed {seed}: pile moved at most {moved * 1000:.1f} mm during the parked renders")

            hover_z = max(VF.HOVER_Z, top + VF.HOVER_CLEAR_M)
            goto(px, py, hover_z + 0.15)
            goto(px, py, hover_z, joint=False)
            tcp = sim._tcp_pose_sdk()
            grab([n for n in cams if not n.startswith("wrist_")], "hover_")
            phones_hover = read_phones(stage, np, UsdGeom, Usd)
            moved_h = max(float(np.linalg.norm(a["centre"] - b["centre"])) for a, b in zip(phones_parked, phones_hover))
            say(f"RESULT seed {seed}: arm at the hover: TCP ({tcp[0]:.0f}, {tcp[1]:.0f}, {tcp[2]:.0f}) mm (hover {hover_z * 1000:.0f} mm); "
                f"pile moved at most {moved_h * 1000:.1f} mm")
            v1d = v1_cam1_depth(seed)
            for mode, key in (("parked", "cam1_depth"), ("hover", "hover_cam1_depth")):
                d = data[key]; ok = np.isfinite(d) & (d > 0)
                say(f"RESULT seed {seed}: cam1 {mode} depth {d[ok].min():.3f} to {d[ok].max():.3f} m; v1 log "
                    f"{'%.3f to %.3f m' % v1d[mode] if mode in v1d else 'not found'}")

            path = os.path.join(RUN_DIR, f"seed{seed}.npz")
            meta = dict(seed=seed, n_phones=N_PHONES, pile=PILE, settle_s=SETTLE_S, mound_top=top, hover_z=hover_z, tcp_hover_mm=list(tcp[:3]),
                        wrist_z=wrist_z, cams=list(cams), hfov=hfov, profile=profile, oracle=bool(oracle), version="v2")
            np.savez_compressed(path, meta=np.array(json.dumps(meta, default=float)), phones=np.array(json.dumps(VF.phones_to_lists(phones_parked))),
                                phones_hover=np.array(json.dumps(VF.phones_to_lists(phones_hover))), **data)
            say(f"RESULT seed {seed}: saved {path} ({os.path.getsize(path) / 1e6:.0f} MB); scene took {(time.time() - t0) / 60:.1f} min; "
                f"GPU memory {gpu_mem_mb()} MB")
            summary.append((seed, "ok"))
            if oracle and getattr(sim, "oracle", None) is not None:
                try:
                    sim.oracle.disconnect()
                except Exception:
                    pass
        except Exception as exc:
            import traceback
            traceback.print_exc()
            say(f"RESULT seed {seed}: FAILED {type(exc).__name__}: {exc}")
            summary.append((seed, "failed"))
        if (time.time() - t_hold) > 50 * 60:
            say("RESULT stopping: 50 min of the hold used")
            break
    say(f"RESULT capture done: {summary}; hold (Isaac start to here) {(time.time() - t_hold) / 60:.1f} min")
    try:
        tl.stop()
    except Exception:
        pass
    app.close()


def check_against_v1(seed, phones, np, VF):
    """The scene must be v1's. v1's npz (exact poses) when present; else v1's logged per-phone truth (model, free,
    cover, top height and tilt to 1 mm / 1 deg), which is what survives of it."""
    v1 = os.path.join(V1_RUN_DIR, f"seed{seed}.npz")
    if os.path.exists(v1):
        import json
        z = np.load(v1, allow_pickle=False)
        ref = VF.phones_from_lists(json.loads(str(z["phones"])))
        d = max(float(np.linalg.norm(a["centre"] - b["centre"])) for a, b in zip(ref, phones))
        say(f"RESULT seed {seed}: scene vs v1 npz: max phone position difference {d * 1000:.2f} mm over {len(phones)} phones")
        return
    ref, path = v1_truth_lines(seed)
    if not ref:
        say(f"RESULT seed {seed}: scene vs v1: no v1 npz and no v1 log ({path}); not checked")
        return
    truth = VF.truth_topness(phones)
    dtop, dtilt, dcov, flips, models = 0.0, 0, 0, 0, 0
    for p, t in zip(phones, truth):
        name = p["path"].split("/")[-1]
        if name not in ref:
            continue
        m, free, cov, topmm, tilt = ref[name]
        models += int(m != p["model"])
        dtop = max(dtop, abs(t["top_z"] * 1000 - topmm))
        dtilt = max(dtilt, abs(round(t["tilt_deg"]) - tilt))
        dcov = max(dcov, abs(round(t["cover"] * 100) - cov))
        flips += int(free != t["free"])
    say(f"RESULT seed {seed}: scene vs v1 (v1 npz gone; v1 log {os.path.basename(path)}, 1 mm / 1 deg / 1 % resolution): "
        f"max top-height difference {dtop:.2f} mm (0.5 is rounding), max tilt difference {dtilt} deg, max cover difference {dcov} %, "
        f"free/covered flips {flips}, model mismatches {models}, over {len(ref)} phones")


def read_phones(stage, np, UsdGeom, Usd):
    out = []
    root = stage.GetPrimAtPath("/World/phones")
    for prim in root.GetChildren():
        if not prim.GetAttribute("phone:model"):
            continue
        m = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        M = np.array([[m[i][j] for j in range(4)] for i in range(4)], dtype=float)
        R = M[:3, :3].T.copy()
        R /= np.linalg.norm(R, axis=0, keepdims=True)
        size = prim.GetAttribute("phone:size").Get()
        out.append({"path": str(prim.GetPath()), "model": str(prim.GetAttribute("phone:model").Get()),
                    "centre": M[3, :3].copy(), "R": R, "size": np.array([float(v) for v in size])})
    return out


if __name__ == "__main__":
    if os.environ.get("SUMMARY") == "1":
        from cell import view_fusion_v2 as VF2
        VF2.summary(OUT)
    elif ANALYSE:
        from cell import view_fusion_v2 as VF2
        VF2.main(ANALYSE, OUT)
    else:
        capture()
