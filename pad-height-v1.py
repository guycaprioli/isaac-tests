"""Pad stack height from the drop camera: capture stacks on the brand pads in Isaac, then score cell.pad_height.

Capture (Isaac, GPU lock, one session):
  scripts/with-gpu-lock.sh pad-height-v1 env HEADLESS=1 python pad-height-v1.py      -> runs/pad-height-v1/seed<N>.npz
Each seed: a fresh stage with the cell (no arm: it is parked out of cam2's view in the loop), stacks of
0, 1, 2, 3, 5 and 8 catalogue phones on the six brand pads (counts shuffled over the pads per seed). Phones are
dropped in rounds, one per pad per round, each from 15 to 40 mm above the stack's current top with its own
offset (sigma 6 mm, clipped at 20), yaw (pad yaw + sigma 5 deg, either face up), and a start tilt of up to 6 deg
about both horizontal axes, then settled 1 s, as the sorter leaves them (results/area-4-motion.md: 2 to 5 mm off
centre in a good run, tens of mm in a bad one). Per seed one disorder case on top: seed % 3 == 1 the top phone
of the 3-stack lands 45 mm along the pad (hangs over the end of the one below), seed % 3 == 2 the 2-stack's
phones lie side by side across the pad (40 mm each side of the centre). Rendered with exact depth
(distance_to_image_plane) from three straight-down cameras over the pads at cam2's x, y:
  c164   1.64 m, 69.4 deg (the current cam2, depth aligned to colour)
  c164w  1.64 m, 87 deg (the D435's native depth stream)
  c120   1.20 m, 87 deg (one camera of the quad at 1.2 m, PLAN.md decision of 2026-12-19)
then again with an occluder: a carried-phone box 0.30 m over one pad and a forearm-sized block 0.45 m over another.

Analyse (CPU):  ANALYSE=1 python pad-height-v1.py   (K noise draws per frame, D435 model, cell.depth_noise)
Results: results/area-3-pad-height.md.
"""
import json
import math
import os
import sys
import time

OUT = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, OUT)
RUN_DIR = os.path.join(OUT, "runs", "pad-height-v1")
SEEDS = [int(s) for s in os.environ.get("SEEDS", "1,2,3,4,5,6").split(",") if s.strip()]
COUNTS = (0, 1, 2, 3, 5, 8)
K_DRAWS = int(os.environ.get("K_DRAWS", "20"))
CAMS = {   # name: (z, hfov)
    "c164": (1.64, 69.4),
    "c164w": (1.64, 87.0),
    "c120": (1.20, 87.0),
}
NOMINAL_T = 0.008     # geometry.PHONE_SIZE thickness


def say(m):
    print(m, flush=True)


# --- truth (pure numpy) ----------------------------------------------------------------------
def pad_frame(pad, xy):
    x, y, yaw = pad
    a = math.radians(yaw)
    dx, dy = xy[0] - x, xy[1] - y
    return dx * math.cos(a) + dy * math.sin(a), -dx * math.sin(a) + dy * math.cos(a)


def top_face(p):
    """(centre of the upward face, its unit normal, its corners) of a phone box."""
    import numpy as np
    R, size, c = np.asarray(p["R"]), np.asarray(p["size"]), np.asarray(p["centre"])
    k = int(np.argmax(np.abs(R[2, :])))           # the box axis nearest vertical
    n = R[:, k] * np.sign(R[2, k])
    fc = c + n * size[k] / 2
    others = [i for i in range(3) if i != k]
    corners = [fc + sa * R[:, others[0]] * size[others[0]] / 2 + sb * R[:, others[1]] * size[others[1]] / 2
               for sa in (-1, 1) for sb in (-1, 1)]
    return fc, n, np.array(corners)


def truth_for_pads(phones, pads, margin=0.06):
    """pad -> {n, top_max (highest corner of any phone on it), top_centre (top phone's top plane at the pad centre,
    kept inside its face's z range, as the estimator reports), top_phone, tilt_deg}; and phones on no pad."""
    import numpy as np
    from cell import geometry as G
    out = {name: {"phones": []} for name in pads}
    stray = []
    for p in phones:
        best = None
        for name, pad in pads.items():
            u, v = pad_frame(pad, p["centre"])
            if abs(u) <= G.DROP_ZONE_SIZE[0] / 2 + margin and abs(v) <= G.DROP_ZONE_SIZE[1] / 2 + margin:
                best = name
        if best is None:
            stray.append(p["path"])
        else:
            out[best]["phones"].append(p)
    for name, d in out.items():
        ph = d.pop("phones")
        d["n"] = len(ph)
        if not ph:
            d.update(top_max=0.0, top_centre=0.0, top_phone=None, tilt_deg=0.0, models=[])
            continue
        faces = [top_face(p) for p in ph]
        d["top_max"] = float(max(f[2][:, 2].max() for f in faces))
        j = int(np.argmax([f[0][2] for f in faces]))
        fc, n, corners = faces[j]
        x, y, _ = pads[name]
        zc = fc[2] - (n[0] * (x - fc[0]) + n[1] * (y - fc[1])) / n[2]
        d["top_centre"] = float(min(max(zc, corners[:, 2].min()), corners[:, 2].max()))
        d["top_phone"] = ph[j]["path"]
        d["tilt_deg"] = float(math.degrees(math.acos(min(1.0, abs(n[2])))))
        d["models"] = [p["model"] for p in ph]
        d["thick_sum"] = float(sum(float(np.min(p["size"])) for p in ph))
    return out, stray


# --- capture (Isaac) -------------------------------------------------------------------------
def capture():
    from isaacsim import SimulationApp
    app = SimulationApp({"headless": os.environ.get("HEADLESS") == "1", "extra_args": ["--/app/window/dpiScaleOverride=2.0"]})
    import importlib.util
    import numpy as np
    import omni.timeline, omni.usd
    from pxr import Usd, UsdGeom, Gf
    from cell import geometry as G
    from cell import build as B
    from cell import phones as P
    from cell import catalogue as C
    from cell import view_fusion as VF
    from cell.build import CameraRig
    from cell.perception_vision import CameraModel
    spec = importlib.util.spec_from_file_location("vf2script", os.path.join(OUT, "view-fusion-v2.py"))
    vf2 = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(vf2)          # read_phones, destroy_rig, gpu_mem_mb: reused, not rewritten

    t_hold = time.time()
    tl = omni.timeline.get_timeline_interface()
    os.makedirs(RUN_DIR, exist_ok=True)
    pads = G.pad_layout()
    cx, cy, _ = G.OVERHEAD_CAMERAS[G.DROP_CAMERA]
    models = list(C.CATALOGUE)
    say(f"RESULT pad-height-v1 capture: seeds {SEEDS}, counts {COUNTS}, cameras {CAMS}, {len(models)} catalogue models "
        f"({min(m.size_mm[2] for m in models)} to {max(m.size_mm[2] for m in models)} mm thick); GPU memory {vf2.gpu_mem_mb()} MB")
    summary = []

    def step(n=1):
        for _ in range(n):
            app.update()

    for seed in SEEDS:
        t0 = time.time()
        try:
            if tl.is_playing():
                tl.stop()
            step(5)
            omni.usd.get_context().new_stage()
            step(5)
            stage = omni.usd.get_context().get_stage()
            UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
            UsdGeom.SetStageMetersPerUnit(stage, 1.0)
            B.ensure_physics_scene(stage)
            B.build_cell(stage)
            cams, hfov = {}, {}
            for name, (z, fov) in CAMS.items():
                B.camera(stage, f"/World/ph_{name}", fov, Gf.Matrix4d(1.0).SetTranslate(Gf.Vec3d(cx, cy, z)))
                cams[name], hfov[name] = f"/World/ph_{name}", fov
            stage.DefinePrim("/World/phones", "Xform")
            tl.play()
            step(30)

            rng = np.random.default_rng(seed)
            names = list(pads)
            counts = dict(zip(names, [int(c) for c in rng.permutation(COUNTS)]))
            case = ("normal", "hang", "side")[seed % 3]
            hang_pad = next(n for n in names if counts[n] == 3)
            side_pad = next(n for n in names if counts[n] == 2)
            placed = {n: [] for n in names}
            plan = []
            k_phone = 0
            for rnd in range(max(COUNTS)):
                for name in names:
                    if counts[name] <= rnd:
                        continue
                    x, y, yaw = pads[name]
                    m = models[int(rng.integers(0, len(models)))]
                    T = m.size_m[2]
                    du = float(np.clip(rng.normal(0, 0.006), -0.02, 0.02))
                    dv = float(np.clip(rng.normal(0, 0.006), -0.02, 0.02))
                    tag = ""
                    if case == "hang" and name == hang_pad and rnd == counts[name] - 1:
                        du += 0.045 * (1 if rng.uniform() < 0.5 else -1); tag = "hang"
                    if case == "side" and name == side_pad:
                        dv = -0.04 if rnd == 0 else 0.04; tag = "side"
                    pyaw = yaw + float(rng.normal(0, 5.0))
                    face_up = bool(rng.uniform() < 0.5)
                    roll, pitch = float(rng.uniform(-6, 6)), float(rng.uniform(-6, 6))
                    # current top under this phone (truth from the prims, for the drop height only)
                    cur = vf2.read_phones(stage, np, UsdGeom, Usd)
                    on = [p for p in cur if p["path"] in placed[name]]
                    if tag == "side" and rnd == 1:
                        on = []
                    top = max((VF.box_corners(p["centre"], p["R"], p["size"])[:, 2].max() for p in on), default=0.0)
                    drop = float(rng.uniform(0.015, 0.04))
                    a = math.radians(yaw)
                    px, py = x + du * math.cos(a) - dv * math.sin(a), y + du * math.sin(a) + dv * math.cos(a)
                    pz = top + drop + T / 2 + 0.5 * m.size_m[0] * math.sin(math.radians(max(abs(roll), abs(pitch))))
                    rot = Gf.Rotation(Gf.Vec3d(1, 0, 0), roll) * Gf.Rotation(Gf.Vec3d(0, 1, 0), pitch)
                    if not face_up:
                        rot = Gf.Rotation(Gf.Vec3d(1, 0, 0), 180.0) * rot
                    rot = rot * Gf.Rotation(Gf.Vec3d(0, 0, 1), pyaw)
                    path = f"/World/phones/phone_{k_phone:02d}"
                    P.spawn_phone(stage, path, m.name, (px, py, pz), pyaw, face_up, seed=int(rng.integers(0, 3)), rotation=rot)
                    placed[name].append(path)
                    plan.append(dict(path=path, pad=name, round=rnd, model=m.name, thick_mm=m.size_mm[2], du=du, dv=dv,
                                     yaw=pyaw, face_up=face_up, roll=roll, pitch=pitch, drop=drop, tag=tag))
                    k_phone += 1
                step(60)
            step(120)
            phones = vf2.read_phones(stage, np, UsdGeom, Usd)
            truth, stray = truth_for_pads(phones, pads)
            for name in names:
                t = truth[name]
                say(f"RESULT seed {seed} {name}: placed {counts[name]}, on pad {t['n']}, top max {t['top_max'] * 1000:.1f} mm, "
                    f"top at centre {t['top_centre'] * 1000:.1f} mm, top tilt {t['tilt_deg']:.1f} deg, "
                    f"count x 8 mm {counts[name] * 8} mm{' (' + case + ')' if (case, name) in (('hang', hang_pad), ('side', side_pad)) else ''}")
            if stray:
                say(f"RESULT seed {seed}: {len(stray)} phones on no pad: {stray}")

            models_c = {n: CameraModel(stage, p, hfov[n]) for n, p in cams.items()}
            data = {}
            rig = CameraRig(cams, annotators=("rgb", "distance_to_image_plane"))
            shot = rig.capture(step, list(cams), warmup=10)
            for n in cams:
                data[f"{n}_depth"] = np.asarray(shot[n]["distance_to_image_plane"], dtype=np.float32)
                data[f"{n}_M"] = models_c[n].matrix()
                data[f"{n}_rgb"] = np.asarray(shot[n]["rgb"])[:, :, :3].astype(np.uint8)
                d = data[f"{n}_depth"]; ok = np.isfinite(d) & (d > 0)
                say(f"RESULT   {n}: {models_c[n].position().round(3).tolist()} hfov {hfov[n]}, depth {d[ok].min():.3f} to {d[ok].max():.3f} m")
            # occluders: a carried phone 0.30 m over one pad, a forearm-sized block 0.45 m over another
            occ_pads = [names[int(i)] for i in rng.choice(len(names), 2, replace=False)]
            (x1, y1, w1), (x2, y2, w2) = pads[occ_pads[0]], pads[occ_pads[1]]
            B.box(stage, "/World/occ/carried", (0.15, 0.075, 0.008), (x1, y1, 0.30), (0.1, 0.1, 0.1), yaw=w1)
            B.box(stage, "/World/occ/forearm", (0.09, 0.40, 0.09), (x2, y2, 0.45), (0.8, 0.8, 0.8), yaw=w2)
            shot = rig.capture(step, list(cams), warmup=10)
            for n in cams:
                data[f"occl_{n}_depth"] = np.asarray(shot[n]["distance_to_image_plane"], dtype=np.float32)
            stage.RemovePrim("/World/occ")
            vf2.destroy_rig(rig)
            step(2)
            phones_after = vf2.read_phones(stage, np, UsdGeom, Usd)
            moved = max(float(np.linalg.norm(a["centre"] - b["centre"])) for a, b in zip(phones, phones_after))
            meta = dict(seed=seed, counts=counts, case=case, hang_pad=hang_pad, side_pad=side_pad, occ_pads=occ_pads, cams=CAMS,
                        hfov=hfov, pads={k: list(v) for k, v in pads.items()}, plan=plan, truth=truth, stray=stray, moved_mm=moved * 1000,
                        version="v1")
            path = os.path.join(RUN_DIR, f"seed{seed}.npz")
            np.savez_compressed(path, meta=np.array(json.dumps(meta, default=float)),
                                phones=np.array(json.dumps(VF.phones_to_lists(phones))), **data)
            say(f"RESULT seed {seed}: case {case}, {k_phone} phones, stacks settled moved at most {moved * 1000:.1f} mm during renders; "
                f"saved {path} ({os.path.getsize(path) / 1e6:.0f} MB) in {(time.time() - t0) / 60:.1f} min")
            summary.append((seed, "ok"))
        except Exception as exc:
            import traceback
            traceback.print_exc()
            say(f"RESULT seed {seed}: FAILED {type(exc).__name__}: {exc}")
            summary.append((seed, "failed"))
        if time.time() - t_hold > 25 * 60:
            say("RESULT stopping: 25 min of the hold used")
            break
    say(f"RESULT capture done: {summary}; hold {(time.time() - t_hold) / 60:.1f} min")
    try:
        tl.stop()
    except Exception:
        pass
    app.close()


# --- analysis (CPU) --------------------------------------------------------------------------
def analyse():
    import glob
    import numpy as np
    from cell import pad_height as PH
    from cell.depth_noise import realsense_like
    files = sorted(glob.glob(os.path.join(RUN_DIR, "seed*.npz")))
    if not files:
        say(f"RESULT no captures in {RUN_DIR}"); return
    rows, occl_rows, times = [], [], {c: [] for c in CAMS}
    for f in files:
        z = np.load(f, allow_pickle=False)
        meta = json.loads(str(z["meta"]))
        seed = meta["seed"]
        pads = {k: tuple(v) for k, v in meta["pads"].items()}
        truth = meta["truth"]
        counts = meta["counts"]
        thick = {p["path"]: p["thick_mm"] / 1000 for p in meta["plan"]}
        for cam, (cz, fov) in CAMS.items():
            pc = PH.PadCamera(z[f"{cam}_M"], fov, "D435")
            est = PH.PadHeightEstimator({cam: pc}, pads)
            exact = np.where(np.isfinite(z[f"{cam}_depth"]), z[f"{cam}_depth"], 0.0)
            draws = [("exact", None)] + [(k, k) for k in range(K_DRAWS)]
            for tag, k in draws:
                d = exact if k is None else realsense_like(exact, "D435", np.random.default_rng([seed, sum(map(ord, cam)), k]))
                est.update({cam: d})
                res, dt = PH.timed_measure_all(est)
                if k is not None:
                    times[cam].append(dt)
                for pad, r in res.items():
                    t = truth[pad]
                    rows.append(dict(seed=seed, cam=cam, draw=tag, pad=pad, placed=counts[pad], n=t["n"], case=case_of(meta, pad),
                                     truth_max=t["top_max"], truth_centre=t["top_centre"], truth_tilt=t["tilt_deg"],
                                     top=r.top_m, top_max=r.top_max_m, tilt=r.tilt_deg, method=r.method, conf=r.confidence,
                                     n_points=r.n_points, expected=r.expected_points,
                                     dr_nominal=counts[pad] * NOMINAL_T, dr_next=counts[pad] * (t.get("thick_sum", 0) / max(t["n"], 1) if t["n"] else NOMINAL_T)))
            # occluded frames: 5 draws
            occ = np.where(np.isfinite(z[f"occl_{cam}_depth"]), z[f"occl_{cam}_depth"], 0.0)
            for k in range(5):
                est.update({cam: realsense_like(occ, "D435", np.random.default_rng([seed, sum(map(ord, cam)), 100 + k]))})
                for pad, r in est.measure_all().items():
                    t = truth[pad]
                    occl_rows.append(dict(seed=seed, cam=cam, pad=pad, occluder=("carried" if pad == meta["occ_pads"][0] else "forearm" if pad == meta["occ_pads"][1] else ""),
                                          truth_max=t["top_max"], truth_centre=t["top_centre"], top=r.top_m, top_max=r.top_max_m, method=r.method,
                                          conf=r.confidence, occ=r.occluded_frac, n_points=r.n_points))
        say(f"RESULT analysed {os.path.basename(f)}: case {meta['case']}, counts {counts}, stray {len(meta['stray'])}")
    os.makedirs(RUN_DIR, exist_ok=True)
    with open(os.path.join(RUN_DIR, "analysis.json"), "w") as fh:
        json.dump(dict(rows=rows, occl=occl_rows, times={c: list(v) for c, v in times.items()}), fh, default=float)
    report(rows, occl_rows, times)


def case_of(meta, pad):
    """The disorder case a pad carries: "hang" on the hang pad of a hang seed, "side" on the side pad of a side seed."""
    if meta["case"] == "hang" and pad == meta["hang_pad"]:
        return "hang"
    if meta["case"] == "side" and pad == meta["side_pad"]:
        return "side"
    return "normal"


def pct(a, q):
    import numpy as np
    return float(np.percentile(a, q)) if len(a) else float("nan")


def report(rows, occl_rows, times):
    import numpy as np
    say(f"RESULT rows {len(rows)} (pads x frames x draws), occluded rows {len(occl_rows)}")
    for cam in CAMS:
        R = [r for r in rows if r["cam"] == cam and r["draw"] != "exact"]
        E = [r for r in rows if r["cam"] == cam and r["draw"] == "exact"]
        ok = [r for r in R if r["top"] is not None]
        ec = np.array([(r["top"] - r["truth_centre"]) * 1000 for r in ok])
        em = np.array([(r["top_max"] - r["truth_max"]) * 1000 for r in ok])
        under_c = np.array([(r["truth_max"] - r["top"]) * 1000 for r in ok])      # how far the true highest point is above top_m
        under_m = np.array([(r["truth_max"] - r["top_max"]) * 1000 for r in ok])
        dr = np.array([(r["dr_nominal"] - r["truth_max"]) * 1000 for r in R])
        drn = np.array([(r["dr_next"] - r["truth_max"]) * 1000 for r in R])
        say(f"RESULT {cam}: {len(R)} pad measurements, {len(R) - len(ok)} without a height; methods "
            f"{ {m: sum(1 for r in R if r['method'] == m) for m in sorted(set(r['method'] for r in R))} }")
        say(f"RESULT {cam}: top_m - truth at centre (mm): median {np.median(ec):+.1f}, |err| median {np.median(np.abs(ec)):.1f}, "
            f"p90 {pct(np.abs(ec), 90):.1f}, p99 {pct(np.abs(ec), 99):.1f}, worst {np.abs(ec).max():.1f}")
        say(f"RESULT {cam}: top_max_m - truth highest point (mm): median {np.median(em):+.1f}, |err| p90 {pct(np.abs(em), 90):.1f}, "
            f"worst under {(-em).max():.1f}, worst over {em.max():.1f}")
        say(f"RESULT {cam}: true highest point above top_m (mm): p50 {pct(under_c, 50):.1f}, p99 {pct(under_c, 99):.1f}, max {under_c.max():.1f}; "
            f"above top_max_m: p50 {pct(under_m, 50):.1f}, p99 {pct(under_m, 99):.1f}, p99.9 {pct(under_m, 99.9):.1f}, max {under_m.max():.1f}")
        say(f"RESULT {cam}: dead reckoning count x 8 mm - truth highest point (mm): median {np.median(dr):+.1f}, |err| p90 {pct(np.abs(dr), 90):.1f}, "
            f"worst under {(-dr).max():.1f}, worst over {dr.max():.1f}; count x the stack's mean thickness: worst under {(-drn).max():.1f}")
        ece = np.array([(r["top"] - r["truth_centre"]) * 1000 for r in E if r["top"] is not None])
        say(f"RESULT {cam}: exact depth (no noise): |top_m - truth| median {np.median(np.abs(ece)):.1f}, worst {np.abs(ece).max():.1f} mm")
        for n in sorted(set(r["placed"] for r in R)):
            S = [r for r in ok if r["placed"] == n]
            e = np.array([(r["top"] - r["truth_centre"]) * 1000 for r in S])
            u = np.array([(r["truth_max"] - r["top_max"]) * 1000 for r in S])
            d = np.array([(r["dr_nominal"] - r["truth_max"]) * 1000 for r in R if r["placed"] == n])
            npts = np.array([r["n_points"] for r in R if r["placed"] == n])
            say(f"RESULT {cam}   placed {n}: |top err| median {np.median(np.abs(e)) if len(e) else float('nan'):.1f} p90 {pct(np.abs(e), 90):.1f} worst {np.abs(e).max() if len(e) else float('nan'):.1f} mm; "
                f"highest point above top_max p99 {pct(u, 99):.1f} max {u.max() if len(u) else float('nan'):.1f} mm; dead-reckoned err median {np.median(d):+.1f} worst {np.abs(d).max():.1f} mm; "
                f"points median {np.median(npts):.0f}; methods {[r['method'] for r in R if r['placed'] == n].count('empty')} empty")
        for case in ("hang", "side"):
            S = [r for r in ok if r["case"] == case]
            if S:
                e = np.array([(r["top"] - r["truth_centre"]) * 1000 for r in S]); u = np.array([(r["truth_max"] - r["top_max"]) * 1000 for r in S])
                say(f"RESULT {cam}   case {case}: {len(S)} measurements, |top err| median {np.median(np.abs(e)):.1f} worst {np.abs(e).max():.1f} mm, highest point above top_max max {u.max():.1f} mm")
        # what the sorter would act on: measurements with confidence >= 0.5 (PadHeight.ok()), else dead reckoning
        okc = [r for r in ok if r["conf"] >= 0.5]
        u_max = np.array([(r["truth_max"] - r["top_max"]) * 1000 for r in okc])
        u_top = np.array([(r["truth_max"] - r["top"]) * 1000 for r in okc])
        say(f"RESULT {cam}: confidence >= 0.5 on {len(okc)} of {len(R)} ({len(okc) / max(len(R), 1):.1%}); on those the true highest point is above "
            f"top_max_m by p99 {pct(u_max, 99):.1f}, p99.9 {pct(u_max, 99.9):.1f}, max {u_max.max():.1f} mm, above top_m by p99 {pct(u_top, 99):.1f}, max {u_top.max():.1f} mm")
        for drop in (5, 10, 15):
            say(f"RESULT {cam}:   release {drop} mm over top_max_m: phone bottom meets the stack early in {np.mean(u_max > drop):.2%}; over top_m: {np.mean(u_top > drop):.2%}; "
                f"over count x 8 mm: {np.mean(-dr > drop):.2%}; mean drop actually travelled {np.mean(drop - u_max):.1f} mm (camera, top_max) vs {np.mean(drop + dr):.1f} mm (dead reckoning)")
        tt = np.array(times[cam]) * 1000
        say(f"RESULT {cam}: measure_all over 6 pads: median {np.median(tt):.0f} ms, max {tt.max():.0f} ms")
        O = [r for r in occl_rows if r["cam"] == cam]
        for kind in ("carried", "forearm"):
            S = [r for r in O if r["occluder"] == kind]
            got = [r for r in S if r["top"] is not None]
            err = [abs(r["top"] - r["truth_centre"]) * 1000 for r in got]
            acc = [r for r in got if r["conf"] >= 0.5]
            say(f"RESULT {cam}   occluder {kind}: confidence >= 0.5 on {len(acc)} of {len(S)}, |err| max {max([abs(r['top'] - r['truth_centre']) * 1000 for r in acc], default=float('nan')):.1f} mm, "
                f"true highest point above top_max max {max([(r['truth_max'] - r['top_max']) * 1000 for r in acc], default=float('nan')):.1f} mm")
            say(f"RESULT {cam}   occluder {kind}: {len(S)} frames, {len(S) - len(got)} refused ({sorted(set(r['method'] for r in S))}), "
                f"measured {len(got)} with |err| max {max(err) if err else float('nan'):.1f} mm, confidence median {np.median([r['conf'] for r in got]) if got else float('nan'):.2f}")


if __name__ == "__main__":
    if os.environ.get("REPORT") == "1":       # re-print from runs/pad-height-v1/analysis.json
        with open(os.path.join(RUN_DIR, "analysis.json")) as fh:
            a = json.load(fh)
        report(a["rows"], a["occl"], a["times"])
    elif os.environ.get("ANALYSE") == "1":
        analyse()
    else:
        capture()
