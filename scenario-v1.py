"""PLAN-v2 area 11: one edge-case scenario through the same pipeline as the headline benchmark.

SCENARIO=<name> picks it (cell/scenarios.py SCENARIOS lists all 21: screens_up backs_up on_edge tight_stack
reach_edge off_camera clutter dark_backs glare dim noise_x2 noise_x4 calib_off drop_30 suction_leak
controller_error stuck_pair heap_covered dumped_spill pads_full sixty). Every scenario runs sort-bench-v1's PERCEPTION=detector
ZONES=brand configuration (pads from cell.geometry.pad_layout, pile under cam1): catalogue phones, the YOLO detector on the overhead with the overhead camera's depth noise (OVERHEAD_CAMERA_MODEL=D435|D455, cell/geometry.py),
the wrist refiner at D405 noise, the brand classifier (CLASSIFIER, default runs/classify-v2), the
under-view station, brand pads plus the unknown bin. No ground truth reaches the loop; truth is read
from the stage only to score the end state. What a scenario changes is data in cell/scenarios.py: the
pile or the scene (lamp, dome, extra objects), the depth-noise factor, an error in the overhead pose
the perception uses, a SortSettings override, a drop rate or seal-failure rate on the arm, a
controller error injected after a number of grips.

FIDUCIALS=1 (issue #142) puts all 23 AprilTags of cell.fiducials on the table (14 overhead of 130 mm, beyond the arm's reach, and nine 50 mm wrist tags; FIDUCIALS_TAGS=overhead
leaves out the wrist tags) and checks the two overhead cameras' extrinsics against them on the first pile-camera capture and every FIDUCIALS_EVERY-th
(default 5) and at the end: one `RESULT fiducials:` line per camera (height h, checks, tags seen, worst deviation at the table, flags), the same in the row's
"fiducials". It renders two extra cameras at FID.OVERHEAD_Z (1.2 m). Owner decision 2026-12-21: the tags stay on the table for every camera (FIDUCIALS_VISIBLE=1, the
default; 0 hides them from the loop's cameras) and the loop's detector gets a fixture mask (FIDUCIALS_MASK=1, the default; 0 shows what it does without): a detection that is
flat on a plate (cell.fiducials.plate_mask) is not reported by the pile perception or the clean-up scan; a phone on a plate still is. The mask filters detections,
it moves nothing and changes no threshold; the number of drops is in the log.

Knobs: SCENARIO, SEED (the pile's seed, default 100), N_PHONES (default per scenario), HEADLESS=1,
STATION=1, CLASSIFIER, THRESHOLD, DETECTOR, CONF, TOOL (a cell.tools name: cup30, fingers, bio, ...; unset: SimArm's
default cup, unchanged; set: the files carry @tool-<name>@v3 and the jaw and fouling figures of issue #167), WRIST_MOUNT
(x: the D405 60 mm along the tool x, the default; y: across it, a jaw-tool study), DROP_RATE and SEAL_FAIL_RATE (override the
scenario's), WALL_BUDGET_S (default 1380: stop the loop between picks, score what is there and write the
row, so a shell `timeout 1500` never loses a run). Output: the usual RESULT lines, one
`RESULT scenario: ...` summary line, results/scenarios/<name>-<seed>.json and the overhead frame before
and after as results/scenarios/<name>-<seed>-{before,after}-cam1.png.

Relative paths (runs/, assets/) resolve in this folder first and then in the main checkout
(ISAAC_TESTS_MAIN, default /home/guy/code/isaac-tests), since runs/ is not in git and a worktree has none.
"""
import os
import sys
from isaacsim import SimulationApp

HEADLESS = os.environ.get("HEADLESS") == "1"
SCENARIO = os.environ.get("SCENARIO", "")
SEED = int(os.environ.get("SEED", "100"))
STATION = os.environ.get("STATION", "1") == "1"
STATION_RULE = os.environ.get("STATION_RULE", "fused")
OUT = os.path.dirname(os.path.abspath(__file__))
MAIN = os.environ.get("ISAAC_TESTS_MAIN", "/home/guy/code/isaac-tests")
sys.path.insert(0, OUT)
RES_DIR = os.path.join(OUT, "results", "scenarios")
os.makedirs(RES_DIR, exist_ok=True)


def find(rel):
    """A repo-relative path here, else in the main checkout (runs/ is untracked)."""
    if os.path.isabs(rel):
        return rel
    for root in (OUT, MAIN):
        if os.path.exists(os.path.join(root, rel)):
            return os.path.join(root, rel)
    return os.path.join(OUT, rel)


CLASSIFIER = find(os.environ.get("CLASSIFIER", "runs/classify-v2"))
DETECTOR = find(os.environ.get("DETECTOR", "runs/phone-detector-v2/weights/best.pt"))

app = SimulationApp({"headless": HEADLESS, "extra_args": ["--/app/window/dpiScaleOverride=2.0"] + os.environ.get("KIT_ARGS", "").split()})   # KIT_ARGS: extra Kit settings for an experiment
if os.environ.get("CARB_SETTINGS"):                  # "key=value;key=value": renderer settings for an experiment (results/area-9-gpu-leak.md)
    import carb, json as _json
    for _kv in os.environ["CARB_SETTINGS"].split(";"):
        _k, _v = _kv.split("=", 1)
        try:
            _v = _json.loads(_v)
        except ValueError:
            pass
        carb.settings.get_settings().set(_k, _v)
        print(f"RESULT carb setting {_k} = {carb.settings.get_settings().get(_k)!r}", flush=True)
from cell import scenarios as S                      # after SimulationApp: cell.scenarios imports pxr, and a pxr loaded before Kit starts clashes with Kit's own (symbol lookup errors, exit 127)

if SCENARIO not in S.SCENARIOS:
    print(f"RESULT error: SCENARIO={SCENARIO!r}; choose one of {', '.join(S.ORDER)}", flush=True)
    sys.exit(2)
scn = S.SCENARIOS[SCENARIO]
N_PHONES = int(os.environ.get("N_PHONES", str(scn.default_n)))
WALL_BUDGET_S = float(os.environ.get("WALL_BUDGET_S", "1380"))
DROP_RATE = float(os.environ.get("DROP_RATE", str(scn.drop_rate)))
SEAL_FAIL_RATE = float(os.environ.get("SEAL_FAIL_RATE", str(scn.seal_fail_rate)))

import json, math, re, signal, subprocess, time
from collections import Counter
from functools import partial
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
from cell.brand import BrandClassifier
from cell.loop_detector import DetectorLoop
from cell.perception import GroundTruthPerception
from cell.perception_vision import CameraModel, StationView
from cell.sorting import SortSettings, brand_zone_of, sort_pile, summarize


class WallBudget(BaseException):
    """Raised between picks (or by SIGTERM from `timeout`) to end the run and still score it."""


def _on_term(sig, frm):
    raise WallBudget(f"signal {sig}")


t_wall = time.time()
git_sha = subprocess.run(["git", "rev-parse", "--short", "HEAD"], cwd=OUT, capture_output=True, text=True).stdout.strip()
PRESCAN = os.environ.get("PRESCAN", "")           # 1: the wrist pre-scan before every round (SortSettings.prescan), triggered: scan once and rescan on a trigger (prescan_mode, cell/prescan_plan.py), 0: off; empty: the scenario's own setting
PRESCAN_CAP = int(os.environ.get("PRESCAN_CAP", "0"))   # triggered: most picks on one scan (0: no cap)
TAG = os.environ.get("TAG", "@prescan" if PRESCAN == "1" and not scn.settings.get("prescan") else "@triggered" if PRESCAN == "triggered" else "")   # a variant of a scenario (a switch set by env): its files and its table row carry the tag
from cell import tools as T                       # issue #167: TOOL=<cell.tools name> builds SimArm with that spec (unset: the default cup)
TOOL = os.environ.get("TOOL", "")
WRIST_MOUNT = os.environ.get("WRIST_MOUNT", "x")  # x: the D405 60 mm along the tool x (G.WRIST_CAMERA_OFFSET, unchanged); y: 60 mm along the tool y
if TOOL and TOOL not in T.TOOLS:
    print(f"RESULT error: TOOL={TOOL!r}; choose one of {', '.join(T.TOOLS)}", flush=True)
    sys.exit(2)
if WRIST_MOUNT not in ("x", "y", "pad", "standback"):
    print(f"RESULT error: WRIST_MOUNT={WRIST_MOUNT!r}; x, y, pad (over an off-axis TCP) or standback (the real stand behind the BIO body)", flush=True)
    sys.exit(2)
TOOL_BODY = os.environ.get("TOOL_BODY", "shown")    # hidden: a jaw tool's palm box invisible to the cameras (a bound: the camera where the body cannot shade it)
if TOOL_BODY not in ("shown", "hidden"):
    print(f"RESULT error: TOOL_BODY={TOOL_BODY!r}; shown or hidden", flush=True)
    sys.exit(2)
SPEC = T.TOOLS[TOOL] if TOOL else None
if TOOL and "@tool-" not in TAG:
    TAG += (f"@tool-{TOOL}" + ("" if WRIST_MOUNT == "x" else f"@cam{WRIST_MOUNT}") + ("@bodyhidden" if TOOL_BODY == "hidden" else "")
            + "@v3")
base = f"{SCENARIO}{TAG}-{SEED}"
row = {"scenario": SCENARIO + TAG, "seed": SEED, "n_phones": N_PHONES, "git": git_sha, "summary_text": scn.summary, "expect": scn.expect}


def write_row(extra):
    row.update(extra)
    with open(os.path.join(RES_DIR, f"{base}.json"), "w") as fh:
        json.dump(row, fh, indent=1, default=str)


# --- A scenario that needs something this checkout's loop does not have yet ---
stage = omni.usd.get_context().get_stage()
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(stage, 1.0)
B.ensure_physics_scene(stage)
root = get_assets_root_path()
stage_utils.add_reference_to_stage(usd_path=root + "/Isaac/Robots/Ufactory/uf850/uf850.usd", path="/World/uf850")
arm = Articulation("/World/uf850")
link6 = stage.GetPrimAtPath("/World/uf850/link6")
FT = os.environ.get("FT", "0") == "1"             # the F/T sensor model on (area 4, force set-down): read in both paths
GUARDED = os.environ.get("GUARDED", "0") == "1"   # the force backstop on the set-down and the pick (SortSettings.guarded_setdown, guarded_pick)
CUP_CONTACT = os.environ.get("CUP_CONTACT", "0") == "1"   # the cup gets a compliant collider (SimArm.cup_contact)
sim = SimArm(app, stage, arm, link6, tool_length=0.20, cup_contact=CUP_CONTACT, **({"tool": SPEC} if SPEC is not None else {}),
             **({"wrist_camera_offset": {"y": (0.0, 0.06), "pad": ((SPEC.tcp_xyz[0], SPEC.tcp_xyz[1]) if SPEC is not None else (0.0, 0.0)),
                                         "standback": (0.009, -0.0515)}[WRIST_MOUNT]} if WRIST_MOUNT != "x" else {}),
             tool_body_visible=(TOOL_BODY != "hidden"))
print(f"RESULT tool: {T.describe(sim.tool)}; wrist camera along the tool {WRIST_MOUNT}; tool body {TOOL_BODY}", flush=True)
row["stack"] = sim.stack.name                    # issue #168: STACK=legacy (default) | stand (cell.tools.ToolStack)
row["stand_physics"] = os.environ.get("STAND_PHYSICS", "collide") if sim.stack.stand else None   # #168 -913 test switch
print(f"RESULT tool stack: {sim.stack.name}, tool {sim.tool_length * 1000:.1f} mm flange to TCP, wrist camera at "
      f"({', '.join(f'{v * 1000:.1f}' for v in sim.stack.camera_offset)}) mm yaw {sim.stack.camera_yaw_deg:.0f} deg"
      f"{', stand physics ' + row['stand_physics'] if row['stand_physics'] else ''}", flush=True)
if "drops" in scn.needs or DROP_RATE > 0:
    if not hasattr(sim, "set_drops"):                 # an older checkout without the drop-recovery merge
        msg = "SimArm has no set_drops (the drop-recovery branch is not merged here)"
        print(f"RESULT scenario: {SCENARIO} seed {SEED}: SKIPPED, {msg}", flush=True)
        write_row({"skipped_reason": msg, "wall_min": (time.time() - t_wall) / 60})
        app.close()
        sys.exit(0)
    sim.set_drops(DROP_RATE, SEED)
    print(f"RESULT drop injection: rate {DROP_RATE}", flush=True)
TILT_PICK = os.environ.get("TILT_PICK", "1") == "1"     # issue #21: align the tool to the face (SortSettings.tilt_approach, on by default); 0: the vertical loop
STIFF_SEAL = os.environ.get("STIFF_SEAL", "1") == "1"   # issue #21: the stiff cup's tilt-limited seal in the sim (SimArm.tilt_seal, on by default); 0: seals at any tilt
VERBOSE = os.environ.get("VERBOSE", "0") == "1"         # print every loop line (the try, wrist refine, tilted pick and after-lift lines tilt-stats bins)
sim.set_tilt_seal(STIFF_SEAL, SEED)
print(f"RESULT tilt: approach {'on' if TILT_PICK else 'off'}, stiff seal {'on' if STIFF_SEAL else 'off'} "
      f"(full {sim.tool.seal_full_deg} / none {sim.tool.seal_none_deg} deg)", flush=True)
if SEAL_FAIL_RATE > 0:
    sim.set_seal_failures(SEAL_FAIL_RATE, SEED)
    print(f"RESULT seal failure injection: rate {SEAL_FAIL_RATE}", flush=True)
omni.timeline.get_timeline_interface().play()
app.update(); app.update()
arm.set_dof_max_efforts(np.full((1, arm.num_dofs), 1000.0))
for _ in range(60):
    app.update()
B.build_cell(stage, even_light=scn.even_light, dome_intensity=scn.dome_intensity)
if scn.lamp:
    S.add_lamp(stage, **scn.lamp)
zones = G.pad_layout()
for name, (zx, zy, zyaw) in zones.items():
    B.box(stage, B.zone_path(name), (G.zone_size(name)[0], G.zone_size(name)[1], 0.001), (zx, zy, 0.0005), (0.55, 0.65, 0.75), yaw=zyaw)
cx, cy, cz = G.OVERHEAD_CAMERAS[G.PILE_CAMERA]
B.camera(stage, f"/World/{G.PILE_CAMERA}", G.OVERHEAD_HFOV_DEG, Gf.Matrix4d(1.0).SetTranslate(Gf.Vec3d(cx, cy, cz)))
_fw, _fh = G.footprint(G.OVERHEAD_HFOV_DEG, cz)
print(f"RESULT overhead camera model: {G.OVERHEAD_CAMERA_MODEL} ({G.OVERHEAD_HFOV_DEG:g} deg, depth profile {G.overhead_depth_profile()}) at {cz:.2f} m: "
      f"{G.PILE_CAMERA} footprint x {cx - _fw / 2:+.3f}..{cx + _fw / 2:+.3f}, y {cy - _fh / 2:+.3f}..{cy + _fh / 2:+.3f} m ({_fw:.2f} x {_fh:.2f}); "
      f"pads in view: {sum(1 for _n, (_zx, _zy, _) in zones.items() if G.in_camera_view(_zx, _zy, G.PILE_CAMERA))} of {len(zones)}", flush=True)
row["overhead_camera"] = G.OVERHEAD_CAMERA_MODEL
row["overhead_camera_z"] = G.OVERHEAD_CAMERA_Z
cams = {G.PILE_CAMERA: f"/World/{G.PILE_CAMERA}", "wrist": sim.wrist_camera_path()}
st = B.station(stage, light_intensity=float(os.environ.get("LIGHT", "4000")))
cams[B.STATION_CAMERA_NAME] = st["camera"]
FIDUCIALS = os.environ.get("FIDUCIALS", "0") == "1"      # issue #142: AprilTags on the table and the extrinsics check on the overhead captures (reports only, never moves the arm)
FIDUCIALS_EVERY = int(os.environ.get("FIDUCIALS_EVERY", "5"))   # a check on the first capture of the pile camera and on every Nth
fid = None
if FIDUCIALS:
    from cell import fiducials as FID
    # FIDUCIALS_TAGS: "all" (default, the owner's decision) the 14 overhead tags and the nine wrist tags, three of which stand 35 to 45 mm from the pile patch;
    # "overhead": only the 14 beyond the arm's reach (results/area-6-fiducials.md: the overhead detector reads unmasked tags as extra objects)
    _tags = os.environ.get("FIDUCIALS_TAGS", "all")
    B.fiducial_tags(stage, os.path.join(OUT, "logs", "fiducial-textures"),
                    layout={i: t for i, t in FID.LAYOUT.items() if _tags == "all" or t.role == "overhead"})
    FIDUCIALS_VISIBLE = os.environ.get("FIDUCIALS_VISIBLE", "1") == "1"   # 1 (default): the tags stand on the table for every camera (the real cell: the loop's detector sees them); 0: only for the fiducial cameras
    FIDUCIALS_MASK = os.environ.get("FIDUCIALS_MASK", "1") == "1"         # 1 (default): the loop's detector ignores flat detections on a tag plate (the fixture mask); 0: it does not
    if not FIDUCIALS_VISIBLE:
        UsdGeom.Imageable(stage.GetPrimAtPath("/World/fiducials")).MakeInvisible()
    print(f"RESULT fiducials: camera height h = {FID.OVERHEAD_Z:.2f} m; tags on the table: {_tags} ({'all 23: ids 0 to 22' if _tags == 'all' else 'ids 0 to 13'}), {'visible to every camera' if FIDUCIALS_VISIBLE else 'shown to the fiducial cameras only'}, fixture mask {'on' if FIDUCIALS_MASK and FIDUCIALS_VISIBLE else 'off'}, check every {FIDUCIALS_EVERY} captures", flush=True)
    for _n in G.OVERHEAD_CAMERAS:      # two extra render-only cameras at the overhead pipe positions, FID.OVERHEAD_Z = 1.2 m up (issue #162; geometry.py still says 1.64 until that branch lands), with the D455's field of view: the loop's cam1 is untouched
        _x, _y, _z = FID.overhead_xyz(_n)
        B.camera(stage, f"/World/fid_{_n}", FID.D455_HFOV_DEG, Gf.Matrix4d(1.0).SetTranslate(Gf.Vec3d(_x, _y, _z)))
        cams[f"fid_{_n}"] = f"/World/fid_{_n}"
VIEW = os.environ.get("VIEW", "down")             # down | oblique | corners | wrist_prescan: the source of the topness ranking
OBLIQUE_POS = {"obl_ne": (1.03, 1.03, 1.2), "obl_nw": (-1.03, 1.03, 1.2),     # the pick side's two uprights (the columns stand at 1.117 m: 85 mm in from them so the lens is not inside the pipe), 1.2 m up
               "obl_n": (0.0, 1.117, 1.4),                                         # the north top rail, middle, 1.4 m
               "obl_s": (0.0, 0.05, 1.3)}                                          # between the pile and the arm base, 1.3 m, aimed north-down
OBL_ORDER = ["obl_ne", "obl_nw", "obl_n", "obl_s"]
obl_names = {"oblique": OBL_ORDER[:1], "corners": OBL_ORDER[:2], "three": OBL_ORDER[:3], "four": OBL_ORDER[:4]}.get(VIEW, [])
from cell import topness as TP
for _n in obl_names:
    B.camera(stage, f"/World/{_n}", G.D435_HFOV_DEG, Gf.Matrix4d(*TP.lookat_matrix(OBLIQUE_POS[_n], (G.PILE_CENTRE[0], G.PILE_CENTRE[1], 0.02)).flatten().tolist()))
    cams[_n] = f"/World/{_n}"
    print(f"RESULT view camera {_n} at {OBLIQUE_POS[_n]}: elevation {TP.elevation_deg(OBLIQUE_POS[_n], (G.PILE_CENTRE[0], G.PILE_CENTRE[1], 0.02)):.0f} deg", flush=True)
rig = B.CameraRig(cams, annotators=("rgb", "distance_to_image_plane"))
if FIDUCIALS:
    fid = FID.RunCheck(FID.overhead_K(FID.D455_HFOV_DEG), every=FIDUCIALS_EVERY, log=lambda m: print(m, flush=True))
    _orig_capture = rig.capture

    def _fid_nominal(cam):
        """The pose of the fiducial camera the loop's calibration implies: the design pose at FID.OVERHEAD_Z. (The loop's own cam1 model is at geometry.py's height, so it is not the reference here.)"""
        return FID.nominal_pose(cam)

    def _capture_with_fiducials(step, names=None, warmup=None, keep_running=False):
        """The loop's capture of the pile camera is followed, on a check frame, by the two fiducial cameras.
        FIDUCIALS_VISIBLE=1: the tags are always on the table, for every camera; the fiducial cameras are rendered in the loop's own capture
        (the same warm-up steps, no extra simulation time). Default: the tags are invisible except while the fiducial cameras render, in a capture
        of their own (one more warm-up of simulation steps per check), so the loop's cameras, detector and clean-up scan never see them."""
        check = names is not None and G.PILE_CAMERA in names and fid.due()
        if check and FIDUCIALS_VISIBLE:
            names = list(names) + [f"fid_{n}" for n in G.OVERHEAD_CAMERAS]
        out = _orig_capture(step, names, warmup, keep_running)
        if check:
            if FIDUCIALS_VISIBLE:
                frames = {n: out.pop(f"fid_{n}") for n in G.OVERHEAD_CAMERAS}
            else:
                UsdGeom.Imageable(stage.GetPrimAtPath("/World/fiducials")).MakeVisible()
                frames = _orig_capture(step, [f"fid_{n}" for n in G.OVERHEAD_CAMERAS], warmup, False)
                UsdGeom.Imageable(stage.GetPrimAtPath("/World/fiducials")).MakeInvisible()
                frames = {n: frames[f"fid_{n}"] for n in G.OVERHEAD_CAMERAS}
            for n in G.OVERHEAD_CAMERAS:
                fid.add(n, np.asarray(frames[n]["rgb"])[:, :, :3], _fid_nominal(n))
        return out
    rig.capture = _capture_with_fiducials
sim.connect(); sim.motion_enable(True); sim.set_mode(0); sim.set_state(0)
print(f"RESULT IK oracle: {'attached' if sim.attach_ik_oracle() else 'not available, straight-line transits'}", flush=True)
sim.tune_drives()
if sim.tool.tcp_offset:                             # issue #167: where the off-axis TCP sits against the flange (checks cell.jaw_check's frame)
    _p6, _R6 = sim._flange()
    _pt, _ = sim._tcp()
    _yaw = sim._tcp_pose_sdk()[5]
    _d = (_pt - _p6)
    print(f"RESULT tool frame: TCP - flange = ({_d[0] * 1000:.0f}, {_d[1] * 1000:.0f}, {_d[2] * 1000:.0f}) mm at SDK yaw {_yaw:.1f}; "
          f"cell.jaw_check expects ({1000 * SPEC.tcp_xyz[1] * math.sin(math.radians(_yaw)):.0f}, {-1000 * SPEC.tcp_xyz[1] * math.cos(math.radians(_yaw)):.0f}) in x, y", flush=True)
if sim.tool.kind == "jaws":                         # issue #167: the jaws enabled and open before the first look
    sim.set_gripper_enable(True)
    sim.set_gripper_position(sim.tool.open_pulses, wait=True)
    print(f"RESULT jaws: opened to {sim.jaw_opening_mm():.1f} mm (stroke {sim.tool.stroke_mm:.0f}, mount {sim.tool.mount or 'fixed'})", flush=True)
if FT or GUARDED:
    sim.set_ft_sensor_enable(1)
    print(f"RESULT F/T sensor model on (guarded {GUARDED}, cup contact {CUP_CONTACT})", flush=True)

clf = BrandClassifier.from_dir(CLASSIFIER, os.environ.get("CLASSIFIER_DEVICE") or None)   # CLASSIFIER_DEVICE=cpu keeps torch off the GPU
clf.threshold = float(os.environ.get("THRESHOLD", clf.threshold))
THRESHOLD = clf.threshold
truth = GroundTruthPerception(stage)                # scoring only: the loop is given the detector's perception
restore_noise = S.scale_noise_profiles(scn.noise_factor) if scn.noise_factor != 1.0 else (lambda: None)
loop = DetectorLoop(stage, rig, sim._step, sim, truth, classifier=clf, weights=DETECTOR,
                    conf=float(os.environ.get("CONF", "0.25")), device=os.environ.get("DETECTOR_DEVICE", "cpu"), noise=True, seed=SEED,
                    log=lambda m: None)
perception, hooks = loop.perception, loop.hooks()
view_stats = {"view": VIEW, "rounds": 0, "extra_sim_s": 0.0, "extra_wall_s": 0.0, "gpu_mb_max": 0}


def gpu_mb():
    """GPU memory this process holds (nvidia-smi compute apps, by pid), MiB; the whole card's use when the pid is not listed."""
    try:
        out = subprocess.run(["nvidia-smi", "--query-compute-apps=pid,used_memory", "--format=csv,noheader,nounits"], capture_output=True, text=True, timeout=10).stdout
        for line in out.strip().splitlines():
            pid, mb = [t.strip() for t in line.split(",")]
            if int(pid) == os.getpid():
                return int(mb)
        out = subprocess.run(["nvidia-smi", "--query-gpu=memory.used", "--format=csv,noheader,nounits"], capture_output=True, text=True, timeout=10).stdout
        return int(out.strip().splitlines()[0])
    except Exception:
        return 0


view_stats["gpu_mb_start"] = gpu_mb()
if obl_names:
    from cell.perception_vision import CameraModel
    from cell.depth_noise import realsense_like, sigma as depth_sigma
    obl_models = {n: CameraModel(stage, cams[n], G.D435_HFOV_DEG) for n in obl_names}
    obl_rng = np.random.default_rng(SEED + 7)

    def oblique_points():
        t0, tw = time.time(), None
        pts = []
        for n in obl_names:
            data = rig.capture(sim._step, [n])[n]
            depth = realsense_like(np.asarray(data["distance_to_image_plane"], dtype=float), "D435", obl_rng)
            vv, uu = np.mgrid[0:depth.shape[0]:2, 0:depth.shape[1]:2]
            d = depth[::2, ::2]
            ok = np.isfinite(d) & (d > 0.3)
            w = obl_models[n].pixels_to_world(uu[ok], vv[ok], d[ok])
            near = (np.hypot(w[:, 0] - G.PILE_CENTRE[0], w[:, 1] - G.PILE_CENTRE[1]) < 0.30) & (w[:, 2] > 0.003) & (w[:, 2] < 0.15)
            pts.append(w[near])
        view_stats["rounds"] += 1
        view_stats["extra_wall_s"] += time.time() - t0
        view_stats["gpu_mb_max"] = max(view_stats["gpu_mb_max"], gpu_mb())
        return np.vstack(pts) if pts else None

    sig = 0.67 * float(depth_sigma(1.7, "D435")) * 1.12                # the heights' scatter at about 1.7 m, along a 42 degree ray
    perception = TP.RankedPerception(perception, oblique_points, sigma_m=sig)
station_view = StationView(stage, rig, sim._step, clf).view
if scn.keep == "wide":
    loop.in_pile = S.wide_keep
    loop.perception.keep = S.wide_keep
mask_drops, mask_tall = {}, {}
if FIDUCIALS and FIDUCIALS_VISIBLE and FIDUCIALS_MASK:       # the fixture mask (issue #142): a perception filter on the detections, layered on whatever keep each perception has
    from cell import fiducials as FID
    _mask = FID.plate_mask(layout={i: t for i, t in FID.LAYOUT.items() if _tags == "all" or t.role == "overhead"},
                           on_drop=lambda det, tid: mask_drops.__setitem__(tid, mask_drops.get(tid, 0) + 1),
                           on_tall=lambda det, tid: mask_tall.setdefault(tid, []).append(round(det.z_top * 1000, 1)))
    loop.perception.keep = FID.and_keep(loop.perception.keep, _mask)
    loop.scan_perception.keep = FID.and_keep(loop.scan_perception.keep, _mask)

    def _overhead_all_masked():
        """DetectorLoop.overhead_all (the clean-up's whole-table overhead frame) swaps the pile filter for `z_top < 0.10`; the mask rides along."""
        keep, loop.perception.keep = loop.perception.keep, FID.and_keep(lambda det: det.z_top < 0.10, _mask)
        try:
            return loop.perception.find_phones()
        finally:
            loop.perception.keep = keep
    loop.overhead_all = _overhead_all_masked           # the clean-up hooks are taken from the loop after this point (scan_hooks)
calib_note = ""
if scn.calib:
    true_m = loop.frames.model.matrix()
    az = float(np.random.default_rng([SEED, 5]).uniform(0, 360))
    bad = S.perturb_matrix(true_m, scn.calib["trans_mm"], scn.calib["rot_deg"], az)
    dt, da = S.pose_error(true_m, bad)
    loop.frames.model = CameraModel.from_matrix(bad, G.OVERHEAD_HFOV_DEG)       # the perception's model; the render is untouched
    calib_note = f"; overhead pose used by perception off by {dt:.1f} mm and {da:.2f} deg (azimuth {az:.0f} deg)"
    print(f"RESULT calibration error: {dt:.1f} mm, {da:.2f} deg at azimuth {az:.0f}", flush=True)

zone_of = partial(brand_zone_of, lookup=None, threshold=THRESHOLD)
settings = SortSettings(max_picks=2 * N_PHONES + 6,
                        fast=(float(os.environ.get("FAST_MM_S", "250")), float(os.environ.get("FAST_MM_S2", "2500"))),
                        slow=(float(os.environ.get("SLOW_MM_S", "80")), float(os.environ.get("SLOW_MM_S2", "1000"))),
                        transit_deg_s=float(os.environ.get("TRANSIT_DEG_S", "60")), transit_deg_s2=float(os.environ.get("TRANSIT_DEG_S2", "600")),
                        station=STATION, station_threshold=THRESHOLD, station_rule=STATION_RULE, **loop.settings_kwargs())
# issue #137: one threshold source (the classifier as loaded; THRESHOLD= stays a sim switch) and the models' identity
from cell import recorder as REC  # noqa: E402
from cell.sorting import check_thresholds  # noqa: E402
check_thresholds(settings, clf, zone_of=zone_of, allow_override=True)
row["models"] = REC.model_identity(DETECTOR, REC.detector_classes(loop.boxes), classifier=clf)
print(f"RESULT models: detector {row['models']['detector'] and row['models']['detector']['sha256']}, classifier "
      f"{row['models']['classifier']['weights']['sha256']}, calibration {row['models']['classifier']['calibration']['sha256']}", flush=True)
HOLD_WATCH = os.environ.get("HOLD_WATCH", "1") != "0"      # 0: the old behaviour (the hold is read after each segment, no locator, no early exit)
settings.hold_watch = settings.locate_drops = settings.cleanup_early_exit = HOLD_WATCH
if os.environ.get("UNIT_SET_BACK_FIRST", "0") == "1":    # issue #158 (FMEA S4): every first unit-check refusal set back once before the reject area
    settings.unit_set_back_first = True
    print("RESULT unit check: every first refusal is set back in the pile once (UNIT_SET_BACK_FIRST=1)", flush=True)
if os.environ.get("BUDGET_ATTEMPTS_ONLY", "0") == "1":   # issue #158 (FMEA S5): skips at the hover do not spend max_picks (3 x max_picks rows in all)
    settings.budget_attempts_only = True
    print("RESULT pick budget: attempts only (BUDGET_ATTEMPTS_ONLY=1)", flush=True)
if os.environ.get("PILE_TOP", "1") == "0":           # issues #114, #161: 0 runs the fixed heights (no pile top wired, nothing checked)
    settings.pile_top_fn = None
for k, v in scn.settings.items():
    if not hasattr(settings, k):
        raise SystemExit(f"RESULT error: SortSettings has no {k!r} (scenario {SCENARIO})")
    setattr(settings, k, v)
if os.environ.get("CEILING_Z_M"):                  # area 3 quad: check every planned joint transit against this world z (cell.link_watch, results/area-3-quad-ceiling.md)
    settings.ceiling_z_m = float(os.environ["CEILING_Z_M"])
choices = []                                      # one entry per pick attempt in the pile: was the phone chosen under another while a free one lay in the pile (truth)


def score_choice(det):
    try:
        now = [t for t in truth.find_phones() if math.hypot(t.x - G.PILE_CENTRE[0], t.y - G.PILE_CENTRE[1]) < S.LEFT_RADIUS_M + 0.1 and t.z_centre < 0.2
               and S.pad_of(t.x, t.y, zones) is None]
        near = sorted(now, key=lambda t: math.hypot(t.x - det.x, t.y - det.y))
        if not near or math.hypot(near[0].x - det.x, near[0].y - det.y) > 0.06:
            return
        chosen = near[0]
        free = [t for t in now if not t.covered and t is not chosen]
        choices.append({"under": bool(chosen.covered), "free_available": len(free), "path": chosen.path})
    except Exception as e:                        # scoring only: never let it stop the loop
        print(f"RESULT   choice scoring failed ({e})", flush=True)


settings.attempt_hook = score_choice
settings.tilt_approach = TILT_PICK
if GUARDED:
    settings.guarded_setdown = settings.guarded_pick = True


# --- area 4 force set-down: truth for each guarded/unguarded descent (scoring only, the loop never reads it) ---
from pxr import Usd as _Usd
_bbox = UsdGeom.BBoxCache(_Usd.TimeCode.Default(), [UsdGeom.Tokens.default_], useExtentsHint=False)
_guard_ctx = {}


def _phone_prims():
    return [d.path for d in truth.find_phones()]


def _world_top(path):
    _bbox.Clear()
    return _bbox.ComputeWorldBound(stage.GetPrimAtPath(path)).ComputeAlignedRange().GetMax()[2]


def _frame(path):
    """(centre, axes as rows (world), half extents) of a phone prim, from its local bound."""
    prim = stage.GetPrimAtPath(path)
    _bbox.Clear()
    b = _bbox.ComputeUntransformedBound(prim)      # in the prim's own frame (ComputeLocalBound already carries the prim's transform)
    rng = b.GetRange()
    M = b.GetMatrix() * UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(_Usd.TimeCode.Default())
    lo, hi = rng.GetMin(), rng.GetMax()
    c_local = (lo + hi) / 2
    half = [(hi[i] - lo[i]) / 2 * Gf.Vec3d(*[M[i][k] for k in range(3)]).GetLength() for i in range(3)]
    axes = [Gf.Vec3d(*[M[i][k] for k in range(3)]).GetNormalized() for i in range(3)]
    return M.Transform(c_local), axes, half


def true_top_at(x, y, skip=None):
    """The highest phone face over (x, y) m: the top plane of every phone whose footprint holds the point."""
    best = None
    for path in _phone_prims():
        if path == skip:
            continue
        try:
            c, axes, half = _frame(path)
        except Exception:
            continue
        k = min(range(3), key=lambda i: half[i])          # the thickness axis
        n = axes[k] * (1.0 if axes[k][2] >= 0 else -1.0)
        if abs(n[2]) < 0.2:
            continue                                       # on its edge: use its bound below
        f = c + n * half[k]
        z = f[2] - (n[0] * (x - f[0]) + n[1] * (y - f[1])) / n[2]
        p = Gf.Vec3d(x, y, z) - c
        if all(abs(p * axes[i]) <= half[i] + 1e-4 for i in range(3) if i != k):
            best = z if best is None else max(best, z)
    return best


def pad_true_top(pad, skip=None):
    tops = [_world_top(d.path) for d in truth.find_phones() if d.path != skip and S.pad_of(d.x, d.y, zones) == pad]
    return max(tops) if tops else 0.0


def guard_hook(kind, info):
    rec = {"kind": kind}
    rec.update({k: (round(v, 2) if isinstance(v, float) else v) for k, v in info.items()})
    if kind == "pick_plan":
        t = true_top_at(info["x_mm"] / 1000, info["y_mm"] / 1000)
        _guard_ctx["pick_true"] = None if t is None else t * 1000
        return
    if kind == "pick":
        tt = _guard_ctx.pop("pick_true", None)
        rec["true_top_mm"] = None if tt is None else round(tt, 2)
        rec["depth_mm"] = None if tt is None else round(tt - info["z_stop_mm"], 2)     # cup tip below the true face: pressed in
    elif kind == "setdown_plan":
        _guard_ctx["pad_true"] = pad_true_top(info["pad"], skip=info.get("held")) * 1000
        held = info.get("held")
        if held and stage.GetPrimAtPath(held):          # the held phone's true lowest point under the TCP (the loop's carry is an estimate)
            _bbox.Clear()
            low = _bbox.ComputeWorldBound(stage.GetPrimAtPath(held)).ComputeAlignedRange().GetMin()[2] * 1000
            tcp_z = sim.get_position()[1][2]
            _guard_ctx["true_carry"] = round(tcp_z - low, 2)
        return
    elif kind == "setdown":
        tt = _guard_ctx.pop("pad_true", None)
        rec["true_top_mm"] = None if tt is None else round(tt, 2)
        low = info["z_stop_mm"] - info["carry_mm"]                                     # the held phone's lowest point at the stop
        rec["depth_mm"] = None if tt is None else round(tt - low, 2)
        rec["est_err_mm"] = None if tt is None else round(info["est_top_mm"] - tt, 2)
        tc = _guard_ctx.pop("true_carry", None)
        rec["true_carry_mm"] = tc
        if tc is not None and tt is not None:
            rec["true_depth_mm"] = round(tt - (info["z_stop_mm"] - tc), 2)        # with the held phone's true lowest point
    elif kind == "released":
        held = info.get("held")
        if held and stage.GetPrimAtPath(held):
            c, axes, half = _frame(held)
            k = min(range(3), key=lambda i: half[i])
            rec["offset_mm"] = round(math.hypot(c[0] * 1000 - info["x_mm"], c[1] * 1000 - info["y_mm"]), 1)
            rec["tilt_deg"] = round(math.degrees(math.acos(min(1.0, abs(axes[k][2])))), 1)
            rec["top_now_mm"] = round(pad_true_top(info["pad"]) * 1000, 2)
    print("RESULT   guard " + json.dumps(rec, default=str), flush=True)


if FT or GUARDED:
    settings.guard_hook = guard_hook


# --- issue #167: per pick, the target's condition and the neighbours the pick moved (truth, scoring only) ---
from cell import jaw_check as JC
REF_JAW = SPEC if SPEC is not None and SPEC.kind == "jaws" else T.FINGERS     # the strips "touching a long edge" is measured with


class PickWatch:
    """Truth for each try: the condition of the phone aimed at (flat, tilted, stacked, a long edge touching a neighbour),
    what the jaw pre-check says on an ideal cloud from the stage, and the neighbours the pick moved: during the descent
    (from the "pick_plan" hook to the "pick" hook, before the close) and after it (the close, the lift and everything up to
    the next try), the phone that was held and phones now on a pad left out. Never read by the loop."""
    MOVED_MM = 5.0

    def __init__(self):
        self.try_no, self.per_try, self.cur = 0, {}, None

    def on_log(self, m):
        mt = re.match(r"RESULT (?:clean-up )?try (\d+):", m)
        if mt:
            self.try_no = int(mt.group(1))

    def _snap(self):
        return {d.path: (d.x, d.y, d.z_centre) for d in truth.find_phones()}

    def _moved(self, before, after, exclude=()):
        out = []
        for path, (x, y, z) in before.items():
            if path in exclude or path not in after:
                continue
            a = after[path]
            if S.pad_of(a[0], a[1], zones) is not None:
                continue
            dd = 1000.0 * math.sqrt((a[0] - x) ** 2 + (a[1] - y) ** 2 + (a[2] - z) ** 2)
            if dd > self.MOVED_MM:
                out.append((path.rsplit("/", 1)[-1], round(dd, 1)))
        return out

    def on_attempt(self, det):
        rec = self.per_try.setdefault(self.try_no, {})
        try:
            now = [t for t in truth.find_phones() if t.z_centre < 0.2 and S.pad_of(t.x, t.y, zones) is None]
            near = sorted(now, key=lambda t: math.hypot(t.x - det.x, t.y - det.y))
            if not near or math.hypot(near[0].x - det.x, near[0].y - det.y) > 0.06:
                rec["condition"] = "?"
                return
            t = near[0]
            low = t.z_centre - (t.z_top - t.z_centre)          # an estimate of the lowest point for a flat phone
            try:
                _bbox.Clear()
                low = _bbox.ComputeWorldBound(stage.GetPrimAtPath(t.path)).ComputeAlignedRange().GetMin()[2]
            except Exception:
                pass
            pts = [JC.table_points((t.x, t.y), radius_m=0.11)]
            for o in now:
                if math.hypot(o.x - t.x, o.y - t.y) > 0.25:
                    continue
                c, axes, half = _frame(o.path)
                pts.append(JC.box_surface_points(np.array(c), np.array([list(a) for a in axes]), np.array(half)))
            cloud = np.vstack(pts)
            ref = JC.jaw_access(cloud, (t.x, t.y), t.yaw_deg, t.width, t.z_top, t.thickness, REF_JAW)
            touch = any(q.blocked and q.gap_mm <= 2.0 for q in ref.sides)
            cond = ("stacked" if low > 0.003 else "tilted" if t.tilt_deg > 5.0 else "edge_touch" if touch else "flat")
            rec.update(condition=cond, truth_path=t.path, truth_width_mm=round(t.width * 1000, 1), truth_tilt_deg=round(t.tilt_deg, 1),
                       truth_low_mm=round(low * 1000, 1), edge_touch=bool(touch), truth_access=ref.kind,
                       truth_gap_mm=(None if ref.min_gap_mm == float("inf") else round(ref.min_gap_mm, 1)))
        except Exception as e:                    # scoring only: never let it stop the loop
            rec["condition"] = "?"
            print(f"RESULT   pick watch failed ({type(e).__name__}: {e})", flush=True)

    def _finish(self):
        cur, self.cur = self.cur, None
        if cur is None:
            return
        held = {str(e.get("object")) for e in sim.grip_events[cur["ev"]:] if e.get("object")}
        rec = self.per_try.setdefault(cur["try"], {})
        rec["after_moved"] = self._moved(cur["after_descent"] or cur["before"], self._snap(), exclude=held | {cur["target"]})

    def hook(self, kind, info):
        try:
            if kind == "pick_plan":
                self._finish()
                before = self._snap()
                tx, ty = info["x_mm"] / 1000, info["y_mm"] / 1000
                target = min(before, key=lambda p: math.hypot(before[p][0] - tx, before[p][1] - ty)) if before else ""
                self.cur = {"try": self.try_no, "before": before, "after_descent": None, "ev": len(sim.grip_events), "target": target}
            elif kind == "pick" and self.cur is not None:
                snap = self._snap()
                self.cur["after_descent"] = snap
                rec = self.per_try.setdefault(self.cur["try"], {})
                rec["descent_moved"] = self._moved(self.cur["before"], snap, exclude={self.cur["target"]})
                tb, ta = self.cur["before"].get(self.cur["target"]), snap.get(self.cur["target"])
                if tb and ta:
                    rec["target_pushed_mm"] = round(1000.0 * math.dist(tb, ta), 1)
        except Exception as e:
            print(f"RESULT   pick watch hook failed ({type(e).__name__}: {e})", flush=True)


watch = PickWatch()
_prev_guard = settings.guard_hook


def _chained_hook(kind, info):
    watch.hook(kind, info)
    if _prev_guard is not None:
        _prev_guard(kind, info)


settings.guard_hook = _chained_hook
settings.attempt_hook = lambda det: (score_choice(det), watch.on_attempt(det))
settings.jaw_access_hook = loop.jaw_access          # the jaw pre-check on the wrist cloud (the cup path never calls it)
AUDIT = os.environ.get("AUDIT", "0") == "1"        # issue #52: the post-run auditor (cell/run_audit.py); passive, default off for now
auditor = None
if AUDIT:
    from cell.audit_sim import AuditRecorder
    auditor = AuditRecorder(sim, stage, phone_paths=_phone_prims, pads=zones, pad_size=G.DROP_ZONE_SIZE).attach(settings)
    print(f"RESULT audit recorder: on (F/T passive {'yes' if auditor.ft_ok else 'no'})", flush=True)
if os.environ.get("TOPNESS", "1") == "0":              # the old pick order (height alone) for a before/after run
    from cell.perception import Perception as _Perception
    _Perception.RANK_BY_TOPNESS = False
    settings.prefer_on_top = False
settings.expected_phones = N_PHONES               # the clean-up pass counts "not seen" as the shortfall against this
hooks.update(loop.scan_hooks())                   # the clean-up pass's wrist scan and overhead frame
if DROP_RATE > 0:                                 # the clean-up's own carries can drop too, at the same rate (CLEANUP_DROP_RATE)
    settings.on_cleanup_start = lambda: setattr(sim, "drop_rate", float(os.environ.get("CLEANUP_DROP_RATE", DROP_RATE)))

# the controller error: injected after the Kth sealed grip, left standing
if scn.error_after_grips:
    orig_grip, grips = sim.set_vacuum_gripper, [0]

    def grip_then_fail(on, *a, **k):
        code = orig_grip(on, *a, **k)
        if on and code == 0:
            grips[0] += 1
            if grips[0] == scn.error_after_grips:
                sim.inject_error(scn.error_code)
                print(f"RESULT injected: controller error {scn.error_code} after grip {grips[0]}", flush=True)
        return code
    sim.set_vacuum_gripper = grip_then_fail


class Recorder:
    """What the loop's hooks saw per pick (the prim the cup held, the detection aimed at), for the truth of each pick."""

    def __init__(self, identify, refine):
        self._identify, self._refine = identify, refine
        self.held, self.aimed, self.per_pick = None, None, []

    def identify(self, held, current, intended):
        if held is not None and str(held).startswith("/World/"):
            self.held = held
        return self._identify(held, current, intended)

    def refine(self, det):
        if self.aimed is None:
            self.aimed = (det.x, det.y)
        return self._refine(det)

    def on_log(self, m):
        if m.startswith("RESULT pick "):
            self.per_pick.append((self.held, self.aimed))
            self.held, self.aimed = None, None


recorder = Recorder(hooks["identify"], hooks["refine"])
hooks["identify"], hooks["refine"] = recorder.identify, recorder.refine

print(f"RESULT scenario setup: {SCENARIO} seed {SEED}, {N_PHONES} phones; {scn.summary}; expect: {scn.expect}", flush=True)
print(f"RESULT layout: zones brand {list(zones)}; phones catalogue; threshold {THRESHOLD:.3f}; perception detector: {loop.describe()}"
      f"{calib_note}; noise factor {scn.noise_factor:g}; lamp {scn.lamp or 'none'}; dome {scn.dome_intensity:g}; classifier {CLASSIFIER}; "
      f"station {'on, rule ' + STATION_RULE if STATION else 'off'}; git {git_sha}", flush=True)

# --- the pile ---
model_list = S.models_for(scn)
layout = scn.layout(N_PHONES, SEED, model_list)
prims = S.spawn_layout(stage, layout, asset_root=os.path.join(OUT, "assets", "scenario-dark"), seed=SEED, models=model_list)
sim.run(scn.settle_s)
t0 = sim.sim_time
truth_before = {d.path: d for d in truth.find_phones()}
print(f"RESULT start: {len(truth_before)} phones, {len(layout.clutter)} non-phone objects; {layout.notes}; by brand "
      f"{dict(Counter(d.brand or '?' for d in truth_before.values()))}; {sum(1 for d in truth_before.values() if d.face_up)} face up, "
      f"{sum(1 for d in truth_before.values() if d.tilt_deg > 45)} tilted over 45 deg", flush=True)
_in_pile = [d for d in truth_before.values() if math.hypot(d.x - G.PILE_CENTRE[0], d.y - G.PILE_CENTRE[1]) < 0.25]
_support = getattr(layout, "support", None)
row["pile_top_truth_m"] = round(max([d.z_max for d in _in_pile] + [_support[3] if _support else 0.0]), 4)
print(f"RESULT pile height at setup: top {row['pile_top_truth_m']:.3f} m (truth: highest phone point within 0.25 m of the pile centre"
      f"{f', support block {_support[3]:.3f} m' if _support else ''}), {sum(1 for d in _in_pile if d.z_max > 0.10)} phones reach above 0.10 m, "
      f"{sum(1 for d in _in_pile if d.z_max > 0.20)} above 0.20 m", flush=True)
rig.save(sim._step, RES_DIR, f"{base}-before", names=[G.PILE_CAMERA])
first = perception.find_phones()
_, first_line = loop.first_frame_report(first, N_PHONES)
print(first_line or "RESULT first frame: no detections", flush=True)

pick_lines, all_lines = [], []
phases = {}
n_grip0 = len(sim.grip_events)


from cell.memwatch import MemWatch
MEMWATCH = os.environ.get("MEMWATCH", "0") == "1"   # opt-in (issue 4)       # a `RESULT memory:` line per pick; every MEMWATCH_EVERY picks what grew (results/area-9-gpu-leak.md)
memwatch = MemWatch(stage, track={"loop": loop, "perception": loop.perception, "frames": loop.frames, "depth_refiner": loop.depth_refiner,
                                  "brand_refiner": loop.brand_refiner, "boxes": loop.boxes, "scan_perception": loop.scan_perception,
                                  "sim": sim, "rig": rig, "classifier": clf},
                    every=int(os.environ.get("MEMWATCH_EVERY", "10")), tracemalloc_frames=int(os.environ.get("TRACEMALLOC", "0")),
                    log=lambda m: print(m, flush=True),
                    counters=lambda: {"captures": sum(rig.captures.values()), **{f"cap_{k}": v for k, v in rig.captures.items()}}) if MEMWATCH else None

if memwatch is not None and os.environ.get("MEMWATCH_ATTRIB") == "1":   # GPU memory change per call of the loop's main steps (slow: diagnosis only)
    memwatch.attribute(rig, ["capture"], "rig")
    memwatch.attribute(loop.boxes, ["boxes"], "detector")
    memwatch.attribute(clf, ["probabilities"], "classifier")
    memwatch.attribute(loop.depth_refiner, ["refine", "held_phone", "held_unit"], "wrist")
    memwatch.attribute(loop.perception, ["find_phones"], "overhead")
    memwatch.attribute(sim, ["move_joint_space_to_pose_mm", "set_position", "set_servo_angle", "set_vacuum_gripper", "run", "get_position"], "sim")
    hooks = {k: memwatch.wrap(f, f"hook.{k}") for k, f in hooks.items()}
    station_view = memwatch.wrap(station_view, "station.view")
if memwatch is not None and os.environ.get("MEMWATCH_TRACE") == "1":   # GPU memory at each stage of every capture (diagnosis)
    _trace_rows = []

    def _trace(label):
        _trace_rows.append((label, memwatch.gpu_probe().get("pid_mb")))
        if label == "paused":
            print("RESULT capture trace: " + " ".join(f"{l} {m}" for l, m in _trace_rows), flush=True)
            _trace_rows.clear()
    rig.trace = _trace


# Pile disturbance per pick (issues #114, #161): the truth positions of the phones within 0.30 m of the pile centre at each
# "try" line against the same phones at its "pick" line, the picked (or aimed) phone left out. A phone that moved more than
# PILE_MOVED_MM counts: neighbours dragged or knocked by the tool or the carried phone, and the pile slumping when a phone
# is taken from under others (both trees see the second alike). Reads the stage only: changes nothing in the run.
PILE_MOVED_MM = 20.0
_pile_snap = {}
pile_disturb = {"picks": 0, "moved": 0, "picks_with_moves": 0, "max_mm": 0.0, "per_pick": []}


def _pile_positions():
    return {d.path: (d.x, d.y, d.z_top) for d in truth.find_phones()
            if math.hypot(d.x - G.PILE_CENTRE[0], d.y - G.PILE_CENTRE[1]) < 0.30}


def _pile_disturbance(m):
    global _pile_snap
    if m.startswith(("RESULT try ", "RESULT clean-up try ")):
        _pile_snap = _pile_positions()
    elif m.startswith("RESULT pick ") and _pile_snap:
        mm = re.match(r"RESULT pick (\d+): (\S+) ", m)
        aimed = re.search(r"\(aimed at (\S+?)\)", m)
        skip = {mm.group(2) if mm else None, aimed.group(1) if aimed else None}
        now = {d.path: (d.x, d.y, d.z_top) for d in truth.find_phones()}
        moved = [(p, 1000 * math.dist(xyz, now[p])) for p, xyz in _pile_snap.items() if p not in skip and p in now]
        moved = [(p, d) for p, d in moved if d > PILE_MOVED_MM]
        pile_disturb["picks"] += 1
        pile_disturb["moved"] += len(moved)
        pile_disturb["picks_with_moves"] += int(bool(moved))
        pile_disturb["max_mm"] = max([pile_disturb["max_mm"]] + [d for _, d in moved])
        pile_disturb["per_pick"].append({"pick": int(mm.group(1)) if mm else 0, "moved": len(moved), "max_mm": round(max([0.0] + [d for _, d in moved]), 1)})
        _pile_snap = {}


def log(m):
    recorder.on_log(m)
    watch.on_log(m)
    all_lines.append(m)
    try:
        _pile_disturbance(m)
    except Exception as exc:                          # a measurement, never the run's end
        pile_disturb["error"] = f"{type(exc).__name__}: {exc}"
    if m.startswith("RESULT pick "):
        pick_lines.append(m)
        if memwatch is not None:
            memwatch.sample(f"pick {len(pick_lines)}")
    if m.startswith(("RESULT pick", "RESULT skip", "RESULT stop", "RESULT STOP", "RESULT   set-down fault", "RESULT   dropped", "RESULT clean-up", "RESULT   clean-up",
                     "RESULT   stray", "RESULT operator", "RESULT   drop injected", "RESULT   free phones all held", "RESULT   wrist: covered", "RESULT accounting", "RESULT   warning", "RESULT   prescan",
                     "RESULT   early contact", "RESULT   set-down at pad", "RESULT   pick descent", "RESULT   guarded",
                     "RESULT   tilted pick", "RESULT   tilt", "RESULT   last phone", "RESULT   pile heights", "RESULT   transit refused",
                     "RESULT   jaw", "RESULT   wrist: phone moved", "RESULT   wrist: the split")) or VERBOSE:
        print(m, flush=True)
    if time.time() - t_wall > WALL_BUDGET_S and m.startswith("RESULT pick "):
        raise WallBudget(f"wall budget {WALL_BUDGET_S:.0f} s used")


signal.signal(signal.SIGTERM, _on_term)
if auditor is not None:
    log = auditor.wrap_log(log)
    _prev_cleanup = settings.on_cleanup_start

    def _audit_checkpoint():
        """The pile's picks audited when the clean-up starts (a later crash keeps this; the end of the run overwrites it)."""
        try:
            from cell import run_audit as RA
            c_state, c_recs = auditor.checkpoint(f"scenario-{base}", log_path=os.path.join("logs", f"scenario-{base}.log"))
            c_rep = RA.audit_run(c_state, c_recs, auditor.settings)
            print(c_rep.result_lines()[0].replace("RESULT audit:", "RESULT audit checkpoint:", 1), flush=True)
            c_rep.write_sidecar(os.path.join(OUT, "logs", f"scenario-{base}.audit.json"))
            RA.save_records(os.path.join(OUT, "logs", f"scenario-{base}.audit-records.json"), c_state, c_recs)
        except Exception as e:
            print(f"RESULT audit checkpoint failed: {type(e).__name__}: {e}", flush=True)
        if _prev_cleanup is not None:
            _prev_cleanup()
    settings.on_cleanup_start = _audit_checkpoint


from cell.sorting import prescan_mode
if VIEW == "wrist_prescan" or PRESCAN == "1":       # VIEW=wrist_prescan (the campaign's name) is SortSettings.prescan
    settings.prescan, settings.prescan_mode = True, "every_round"
elif PRESCAN == "triggered":
    settings.prescan, settings.prescan_mode, settings.prescan_cap = True, "triggered", PRESCAN_CAP
elif PRESCAN == "0":
    settings.prescan, settings.prescan_mode = False, "off"
elif PRESCAN:
    print(f"RESULT error: PRESCAN={PRESCAN!r}; expected 0, 1 or triggered", flush=True)
    sys.exit(2)
if prescan_mode(settings) != "off":
    from cell.sorting import now_s
    perception = loop.use_prescan(settings, sim_time=lambda: now_s(sim))
    loop.prescan.log = log
    if memwatch is not None:
        memwatch.track.update(prescan=loop.prescan, ranked=perception)
    if prescan_mode(settings) == "triggered":
        print(f"RESULT prescan: triggered, {settings.prescan_poses} wrist poses {1000 * TP.PRESCAN_RANGE_M:.0f} mm over the mound top on a full scan, "
              f"one on a local rescan; cap {settings.prescan_cap or 'off'}; check: target {settings.plan_height_tol_mm:.0f} mm, "
              f"match {settings.plan_match_mm:.0f} mm / {settings.plan_yaw_deg:.0f} deg, cells {settings.plan_cell_mm:.0f} mm changed by "
              f"{settings.plan_cell_change_mm:.0f} mm over {settings.plan_area_m2:.4f} m2, top {settings.plan_top_tol_mm:.0f} mm, local radius "
              f"{1000 * settings.plan_local_radius_m:.0f} mm", flush=True)
    else:
        print(f"RESULT prescan: on, {settings.prescan_poses} wrist poses {1000 * TP.PRESCAN_RANGE_M:.0f} mm over the mound top before each round", flush=True)


def top_face_visibility():
    """Share of the pile's phones whose top-face centre each camera sees (exact depth), the arm parked and then over the pile;
    and the share seen by at least one of the first k oblique cameras, k = 1 .. all (the marginal gain of each added camera)."""
    out = {}
    now = [t for t in truth.find_phones() if math.hypot(t.x - G.PILE_CENTRE[0], t.y - G.PILE_CENTRE[1]) < 0.3 and t.z_centre < 0.2]
    centres = np.array([[t.x, t.y, t.z_top] for t in now])
    models = {G.PILE_CAMERA: CameraModel(stage, cams[G.PILE_CAMERA], G.OVERHEAD_HFOV_DEG)}
    models.update(obl_models)
    for state in ("parked", "over_pile"):
        if state == "over_pile":
            sim.move_joint_space_to_pose_mm(G.PILE_CENTRE[0] * 1000, G.PILE_CENTRE[1] * 1000, settings.hover_mm, yaw_deg=0.0,
                                            speed_deg_s=settings.transit_deg_s, mvacc_deg_s2=settings.transit_deg_s2)
        flags = {}
        for n in [G.PILE_CAMERA] + obl_names:
            depth = np.asarray(rig.capture(sim._step, [n])[n]["distance_to_image_plane"], dtype=float)
            flags[n] = TP.visible_flags(centres, models[n].world_to_pixel, depth)
        union, cumulative = np.zeros(len(centres), dtype=bool), []
        for n in obl_names:
            union = union | flags[n]
            cumulative.append(round(float(union.mean()), 3) if len(centres) else None)
        out[state] = {"n_phones": len(now), "per_camera": {n: round(float(f.mean()), 3) for n, f in flags.items()},
                      "oblique_union_cumulative": cumulative, "oblique_order": list(obl_names),
                      "oblique_plus_down": round(float((union | flags[G.PILE_CAMERA]).mean()), 3) if len(centres) else None}
    if settings.park_mm is not None:
        sim.move_joint_space_to_pose_mm(*settings.park_mm, yaw_deg=0.0, speed_deg_s=settings.transit_deg_s, mvacc_deg_s2=settings.transit_deg_s2)
    return out


if obl_names:
    try:
        view_stats["visibility"] = top_face_visibility()
        print(f"RESULT view visibility: {view_stats['visibility']}", flush=True)
    except Exception as e:
        print(f"RESULT view visibility failed: {type(e).__name__}: {e}", flush=True)
results, cut_short, exc = None, "", None
if memwatch is not None:
    memwatch.sample("start")
if int(os.environ.get("MEM_PROBE_MOVES", "0")) > 0:      # diagnosis (results/area-9-gpu-leak.md): memleak-probe-v2's move-and-capture loop in this scene, no picks
    _cams = os.environ.get("MEM_PROBE_CAMS", f"{G.PILE_CAMERA},wrist").split(",")
    _poses = [((G.PILE_CENTRE[0] - 0.12) * 1000, G.PILE_CENTRE[1] * 1000, 200.0), ((G.PILE_CENTRE[0] + 0.12) * 1000, G.PILE_CENTRE[1] * 1000, 120.0)]
    for _i in range(1, int(os.environ["MEM_PROBE_MOVES"]) + 1):
        sim.move_joint_space_to_pose_mm(*_poses[_i % 2], yaw_deg=0.0, speed_deg_s=60.0, mvacc_deg_s2=600.0)
        if os.environ.get("MEM_PROBE_STATION") == "1" and _i % 5 == 0:
            station_view.__self__.capture() if hasattr(station_view, "__self__") else None
        _n = _cams[_i % len(_cams)]
        np.asarray(rig.capture(sim._step, [_n])[_n]["rgb"]).sum()
        if _i % 5 == 0:
            memwatch.sample(f"probe move {_i}")
    app.close()
    sys.exit(0)
try:
    results = sort_pile(sim, perception, zones, settings, log=log, zone_of=zone_of, station_view=station_view, **hooks)
except WallBudget as e:
    cut_short = str(e)
    print(f"RESULT cut short: {cut_short}; scoring what is on the table", flush=True)
except Exception as e:                                # a crash in the loop is itself a finding: score the stage, keep the traceback
    import traceback
    exc = f"{type(e).__name__}: {e}"
    print("RESULT exception in sort_pile: " + exc, flush=True)
    traceback.print_exc()
signal.signal(signal.SIGTERM, signal.SIG_DFL)
sim_s = sim.sim_time - t0
ceil = getattr(sim, "ceiling_check", None)
if ceil is not None:
    print("RESULT " + ceil.summary(), flush=True)
    for lab, z in sorted(ceil.by_label.items(), key=lambda kv: -kv[1]):
        print(f"RESULT ceiling phase {lab}: highest planned point {z:.3f} m", flush=True)
    row["ceiling"] = {"ceiling_z_m": ceil.ceiling, "transits": ceil.checked, "crossings": ceil.crossings, "highest_z": ceil.highest[0],
                      "highest_part": ceil.highest[1], "highest_phase": ceil.highest[2], "highest_xyz": ceil.highest[3],
                      "by_phase": {k: round(v, 4) for k, v in ceil.by_label.items()}, "events": ceil.events}
stopped = bool(results) and any(r.stopped for r in results)
if not stopped and not cut_short and exc is None:
    if fid is not None:
        fid.force = True                          # the last frame of the run is checked too
    rig.save(sim._step, RES_DIR, f"{base}-after", names=[G.PILE_CAMERA])
if fid is not None:
    for _l in fid.summary_lines():
        print(_l, flush=True)
    row["fiducials"] = fid.as_dict()
    _vis = FIDUCIALS_VISIBLE
    row["fiducials"]["mask"] = {"on": bool(_vis and FIDUCIALS_MASK), "visible": bool(_vis), "tags": _tags, "drops_by_tag": {str(k): v for k, v in sorted(mask_drops.items())}, "drops": sum(mask_drops.values()),
                              "kept_on_plate_z_mm": {str(k): v for k, v in sorted(mask_tall.items())}}
    print(f"RESULT fiducials: h={FID.OVERHEAD_Z:.2f} m tags {_tags} visible={int(_vis)} mask={'on' if _vis and FIDUCIALS_MASK else 'off'}: {sum(mask_drops.values())} detections dropped on a plate"
          f"{' (' + ', '.join(f'id {k}: {v}' for k, v in sorted(mask_drops.items())) + ')' if mask_drops else ''}; "
          f"{sum(len(v) for v in mask_tall.values())} on a plate but over {FID.MASK_MAX_Z_M * 1000:.0f} mm, kept"
          f"{' (z_top mm ' + ', '.join(f'id {k}: {v[:8]}' for k, v in sorted(mask_tall.items())) + ')' if mask_tall else ''}", flush=True)

# --- scoring against the stage (truth is read here, never by the loop) ---
rows = S.rows_from_results(results) if results is not None else [r for r in (S.parse_pick_line(l) for l in pick_lines) if r]
after = {d.path: d for d in truth.find_phones()}
finals = {}
for path, t in truth_before.items():
    a = after.get(path)
    x, y, z = (a.x, a.y, a.z_centre) if a is not None else (t.x, t.y, -9.0)
    finals[path] = {"state": S.classify_final(x, y, z, (t.x, t.y), zones), "brand": t.brand, "model": t.model, "face_up": t.face_up,
                    "xyz": (round(x, 3), round(y, 3), round(z, 3))}
grips = [e for e in sim.grip_events[n_grip0:] if e.get("kind") == "grip"]
held_ever = {str(e["object"]) for e in grips if e.get("object")}
cl_finals = {}
for spec in layout.clutter:
    p = stage.GetPrimAtPath(f"{S.CLUTTER_PREFIX}/{spec.name}")
    if p and p.IsValid():
        tr = UsdGeom.Xformable(p).ComputeLocalToWorldTransform(Usd.TimeCode.Default()).ExtractTranslation()
        cl_finals[spec.kind] = {"state": S.classify_final(tr[0], tr[1], tr[2], (spec.x, spec.y), zones), "xyz": (round(tr[0], 3), round(tr[1], 3), round(tr[2], 3))}
clutter_gripped = sum(1 for o in held_ever if o.startswith(S.CLUTTER_PREFIX))
summ = S.summarize_outcome(rows, finals, zones, held_ever=held_ever, clutter_finals=cl_finals, clutter_gripped=clutter_gripped, welded=S.welded_names(layout))
pad_stacks = {}
for path, f in finals.items():
    if f["state"].startswith("pad:"):
        s = pad_stacks.setdefault(f["state"][4:], {"n": 0, "max_z_m": -1.0})
        s["n"] += 1
        s["max_z_m"] = max(s["max_z_m"], f["xyz"][2])
leaks = sum(1 for e in grips if e.get("leak"))

# per pick records with the truth of the phone the cup held
records = []
if results is not None:
    for i, r in enumerate(results):
        held, aimed = recorder.per_pick[i] if i < len(recorder.per_pick) else (None, None)
        t = truth_before.get(held) if held else None
        if t is None and aimed is not None:
            cand, dist = loop.nearest_truth(*aimed)
            t = truth_before.get(cand.path) if cand is not None and dist < 0.05 else None
        verdict = "skipped" if r.skipped else "rejected" if r.zone == G.REJECT_ZONE else "unknown" if r.zone == G.UNKNOWN_ZONE else "?" if t is None else (
            "right" if r.zone == (t.brand if t.brand in zones else "other") else "wrong")
        records.append({"pick": i + 1, "held": held, "truth_model": t.model if t else None, "truth_brand": t.brand if t else None,
                        "face": None if t is None else ("up" if t.face_up else "down"), "views": r.brand_views, "confidence": r.brand_confidence,
                        "brand": r.brand, "detour": r.station_used, "pad": r.zone, "verdict": verdict, "ok": r.ok, "skipped": r.skipped,
                        "cycle_s": r.cycle_s, "fault": S.fault_of(r), "note": r.note, "codes": list(r.codes),
                        "pick_tilt_deg": round(getattr(r, "pick_tilt_deg", 0.0), 2), "tilted": getattr(r, "tilted", False),
                        "tool_tilt_deg": round(getattr(r, "tool_tilt_deg", 0.0), 2), "residual_deg": round(getattr(r, "residual_deg", 0.0), 2),
                        "deferred_tilt": getattr(r, "deferred_tilt", False), "nudged": getattr(r, "nudged", False), "gripped": getattr(r, "gripped", False),
                        "dropped": r.dropped, "jaw_refused": r.jaw_refused, "jaw": r.jaw, "cleanup": r.cleanup,
                        **{k: v for k, v in watch.per_try.get(i + 1, {}).items()}})
        print(f"RESULT record: pick {i + 1}: {records[-1]['truth_model'] or '?'} {records[-1]['truth_brand'] or '?'} face {records[-1]['face'] or '?'}; "
              f"views {r.brand_views or '-'} -> {r.brand or '?'}; detour {'yes' if r.station_used else 'no'}; pad {r.zone}: {verdict}; "
              f"{'OK' if r.ok else 'FAILED ' + S.fault_of(r)} {r.cycle_s:.1f} s", flush=True)

extra = []
if cut_short:
    extra.append(f"CUT SHORT ({cut_short})")
if exc:
    extra.append(f"EXCEPTION ({exc})")
if stopped:
    extra.append(f"loop stopped on controller error {next(r.error_code for r in results if r.stopped)}")
elif results is not None and getattr(results, "stop_reason", ""):     # a stop with no pick in progress (issue #98: pads full)
    _pf = getattr(results, "pads_full_stop", {}) or {}
    extra.append(f"loop stopped: {results.stop_reason}" + (f", {_pf['left']} phone(s) left in the {_pf['where']}" if _pf else ""))
if clutter_gripped:
    extra.append(f"gripped {clutter_gripped} non-phone object(s)")
if leaks:
    extra.append(f"seal leaks injected {leaks}")
drop_events = getattr(sim, "drop_events", None) or []
if drop_events:
    extra.append(f"drops injected {len(drop_events)}")
lr = S.loop_report(results) if results is not None else {}
if lr.get("operator_items"):
    extra.append(f"loop reports {len(lr['operator_items'])} operator item(s)")
if lr.get("strays_found") or lr.get("cleanup_ran"):
    extra.append(f"clean-up found {lr['strays_found']} strays, re-sorted {lr['strays_sorted']}")
drop_stats = {}
if results is not None and (results.drops or drop_events):
    ds = list(results.drops)
    delays = []                                   # simulated seconds from the hold being lost to the loop knowing about it
    for e, d in zip(sorted((e for e in drop_events if e.get("t_lost") is not None), key=lambda e: e["t_lost"]), sorted(ds, key=lambda d: d["t"])):
        delays.append(round((d["t"] - e["t_lost"]) if d.get("detect") == "step" else (e["t_move_end"] - e["t_lost"]), 3))
    dr_pred_err = []
    for d in ds:
        if d.get("seen_at") is None:
            continue
        near = [e for e in drop_events if e.get("rest")]
        if near:
            e = min(near, key=lambda e: math.hypot(e["rest"][0] / 1000 - d["seen_at"][0], e["rest"][1] / 1000 - d["seen_at"][1]))
            dr_pred_err.append(round(1000 * math.hypot(e["rest"][0] / 1000 - d["seen_at"][0], e["rest"][1] / 1000 - d["seen_at"][1])))
    drop_stats = {"hold_watch": HOLD_WATCH, "drops_injected": len(drop_events), "drops_seen_by_loop": len(ds),
                  "detected_by_step": sum(1 for d in ds if d.get("detect") == "step"), "detected_by_segment": sum(1 for d in ds if d.get("detect") == "segment"),
                  "detect_delay_s": delays, "mean_detect_delay_s": (round(sum(delays) / len(delays), 3) if delays else None),
                  "seen_by_wrist_at_loss": sum(1 for d in ds if d.get("seen_at")), "seen_vs_rest_mm": dr_pred_err,
                  "found_at_predicted_spot": getattr(results, "drops_found_predicted", 0), "found_by_full_scan": getattr(results, "drops_found_full", 0),
                  "cleanup_s": (lr.get("cleanup_log") or {}).get("total_s"), "full_scan_skipped": (lr.get("cleanup_log") or {}).get("full_scan_skipped")}
    print(f"RESULT drops: {drop_stats}", flush=True)
cov = S.cover_stats(rows, all_lines)
# --- issue #167: the tool-v3 figures (per run; the per-pick ones are in records) ---
tool_v3 = {}
try:
    watch._finish()
except Exception as e:
    print(f"RESULT   pick watch finish failed ({type(e).__name__}: {e})", flush=True)
if results is not None:
    try:
        pile = [rec for rec in records if not rec.get("cleanup")]
        jaws_on = sim.tool.kind == "jaws"
        tried = [rec for rec in pile if not rec["skipped"]]
        by_cond = {}
        for rec in pile:
            cnd = rec.get("condition", "?")
            b = by_cond.setdefault(cnd, {"tries": 0, "attempted": 0, "ok": 0, "refused": 0, "cycle_s": []})
            b["tries"] += 1
            b["refused"] += bool(rec.get("jaw_refused"))
            if not rec["skipped"]:
                b["attempted"] += 1
                if rec["ok"]:
                    b["ok"] += 1
                    b["cycle_s"].append(rec["cycle_s"])
        for b in by_cond.values():
            b["cycle_s"] = round(sum(b["cycle_s"]) / len(b["cycle_s"]), 2) if b["cycle_s"] else None
        refusals = Counter(rec["jaw_refused"] for rec in pile if rec.get("jaw_refused"))
        reasons = [rec["note"] for rec in pile if rec.get("jaw_refused")]
        checks = Counter((rec.get("jaw") or {}).get("read_check") for rec in tried if (rec.get("jaw") or {}).get("read_check"))
        w_err = {"wrist": [], "overhead": []}
        for rec in pile:
            jd, tw = rec.get("jaw") or {}, rec.get("truth_width_mm")
            if not jd or tw is None:
                continue
            if jd.get("wrist_width_mm") is not None:
                w_err["wrist"].append(round(jd["wrist_width_mm"] - tw, 1))
            if jd.get("overhead_width_mm") is not None:
                w_err["overhead"].append(round(jd["overhead_width_mm"] - tw, 1))
        srcs = Counter((rec.get("jaw") or {}).get("width_source") for rec in pile if (rec.get("jaw") or {}).get("width_source"))
        unseen = sum(((rec.get("jaw") or {}).get("access") or {}).get("unseen_sides", 0) for rec in pile)
        checked = sum(1 for rec in pile if (rec.get("jaw") or {}).get("access"))
        descent_fouls = [rec for rec in tried if rec.get("descent_moved")]
        after_fouls = [rec for rec in tried if rec.get("after_moved")]
        no_reach = sum(1 for rec in tried if "could not reach the pick pose" in (rec.get("note") or ""))
        nothing = sum(1 for rec in tried if any(c == 41 for c in rec.get("codes", [])))

        def _stats(v):
            if not v:
                return None
            a = np.asarray(v, dtype=float)
            return {"n": int(a.size), "mean": round(float(a.mean()), 2), "sd": round(float(a.std()), 2), "min": float(a.min()), "max": float(a.max())}
        tool_v3 = {"tool": sim.tool.name, "kind": sim.tool.kind, "wrist_mount": WRIST_MOUNT, "tries": len(pile), "attempted": len(tried),
                   "ok": sum(1 for rec in tried if rec["ok"]), "by_condition": by_cond, "refusals": dict(refusals), "refusal_notes": reasons[:40],
                   "prechecks": checked, "unseen_sides": unseen, "width_source": dict(srcs),
                   "width_err_mm": {k: _stats(v) for k, v in w_err.items()}, "read_checks": dict(checks),
                   "closes_on_nothing": nothing if jaws_on else None, "blocked_descends": no_reach,
                   "descent_fouls": len(descent_fouls), "descent_moved_phones": sum(len(rec["descent_moved"]) for rec in descent_fouls),
                   "after_fouls": len(after_fouls), "after_moved_phones": sum(len(rec["after_moved"]) for rec in after_fouls),
                   "target_pushed_over_5mm": sum(1 for rec in tried if (rec.get("target_pushed_mm") or 0) > 5.0),
                   "drops": sum(1 for rec in pile if rec.get("dropped")),
                   "cycle_s_ok": round(float(np.mean([rec["cycle_s"] for rec in tried if rec["ok"]])), 2) if any(rec["ok"] for rec in tried) else None}
        print(f"RESULT tool-v3: {json.dumps({k: v for k, v in tool_v3.items() if k != 'refusal_notes'}, default=str)}", flush=True)
    except Exception as e:                            # the figures are scoring: a bug here must not lose the row
        import traceback
        traceback.print_exc()
        print(f"RESULT tool-v3: failed ({type(e).__name__}: {e})", flush=True)
view_stats["gpu_mb_end"] = gpu_mb()
view_stats["gpu_mb_max"] = max(view_stats["gpu_mb_max"], view_stats["gpu_mb_end"])
if loop.prescan is not None:
    view_stats.update({"prescan_rounds": loop.prescan.rounds, "prescan_poses_ok": loop.prescan.poses_ok, "prescan_poses_failed": loop.prescan.poses_failed,
                       "extra_sim_s": loop.prescan.sim_s, "extra_wall_s": loop.prescan.wall_s, "rounds": loop.prescan.rounds})
    print(f"RESULT {loop.prescan.summary()}", flush=True)
    from cell import prescan_plan as PP
    _pile = [r for r in rows if r.status in ("ok", "failed", "skipped", "stopped")]      # the PickRows: also when the run was cut short
    _ok = sum(1 for r in _pile if r.status == "ok")
    _planner = getattr(loop.prescan, "planner", None)
    if _planner is not None:
        view_stats["prescan_plan"] = _planner.stats(_ok)
        view_stats["prescan_scans"] = _planner.scan_log
        print(f"RESULT {_planner.summary(_ok)}", flush=True)
    else:
        view_stats["prescan_plan"] = {"mode": prescan_mode(settings), "scans": loop.prescan.rounds, "local_scans": 0, "picks": len(_pile),
                                      "prescan_arm_s": loop.prescan.sim_s}
        print(f"RESULT {PP.every_round_summary(loop.prescan, len(_pile), _ok)}", flush=True)
if VIEW != "down" or loop.prescan is not None:
    view_stats["cloud_flags"] = getattr(perception, "cloud_flags", None)
    view_stats["cloud_blind"] = getattr(perception, "cloud_blind", None)
print(f"RESULT view: {view_stats}", flush=True)
cov["choices_scored"] = len(choices)
cov["under_another"] = sum(1 for c in choices if c["under"] and c["free_available"] > 0)     # chosen under another phone while an uncovered one was in the pile (truth)
cov["under_another_any"] = sum(1 for c in choices if c["under"])
if cov["under_another"]:
    extra.append(f"picks under another phone {cov['under_another']} of {cov['choices_scored']} while a free one was there")
if cov["covered_skips"] or cov["fallback_rounds"]:
    extra.append(f"covered skips {cov['covered_skips']} of {cov['hovers']} hovers, fallback rounds {cov['fallback_rounds']}")
causes = S.failure_causes(rows, summ, extra)
wall_min = (time.time() - t_wall) / 60

print(f"RESULT summary: {summarize(results) if results else 'no picks returned (' + (cut_short or exc or 'none') + ')'}; {sim_s:.0f} s simulated", flush=True)
print(f"RESULT pads: by truth {summ['placed']} placed on a pad, {summ['unknown']} on unknown {summ['unknown_models']}, {summ['wrong_pad']} on a wrong pad "
      f"{summ['wrong_pad_detail']}; pad stacks {pad_stacks}", flush=True)
where = S.where_summary(finals)
print(f"RESULT where phones ended: {len(finals)} phones: pad {where['pad']}, in the pile patch {where['pile']} ({where['pile_under_another']} under another phone), "
      f"loose in cam1's view {len(where['loose_in_cam1_view'])}, loose outside cam1's view {len(where['loose_outside_cam1'])}, off the table {len(where['off_table'])}, "
      f"still in the cup {len(where['held'])}; loose in view {[(p.rsplit('/', 1)[-1], round(x, 2), round(y, 2)) for p, x, y, z in where['loose_in_cam1_view']]}; "
      f"outside {[(p.rsplit('/', 1)[-1], round(x, 2), round(y, 2)) for p, x, y, z in where['loose_outside_cam1']]}; off table {[p.rsplit('/', 1)[-1] for p, *_ in where['off_table']]}", flush=True)
print(f"RESULT final states: {summ['states']}; left {[p.rsplit('/', 1)[-1] for p in summ['left_paths']]}; clutter {cl_finals}", flush=True)
print(f"RESULT pile disturbance: {pile_disturb['moved']} pile phones moved more than {PILE_MOVED_MM:.0f} mm over {pile_disturb['picks']} picks "
      f"({pile_disturb['picks_with_moves']} picks moved at least one), largest {pile_disturb['max_mm']:.0f} mm{'; error ' + pile_disturb['error'] if pile_disturb.get('error') else ''}", flush=True)
_ph = getattr(results, "pile_heights", None) if results else None
_pts = getattr(loop, "pile_top", None)
if _pts is not None:
    _tall = [r for r in (_ph or []) if r.get("tall")]
    _hov = [r["hover_mm"] for r in (_ph or [])]
    print(f"RESULT pile top: wired {settings.pile_top_fn is not None}; {_pts.frames} overhead frames, {_pts.invalid_frames} without a valid top; "
          f"first {_ph[0]['top_m'] if _ph else float('nan'):.3f} m, highest filter {getattr(loop, 'z_keep_max', loop.z_keep):.3f} m; "
          f"{len(_tall)} of {len(_ph or [])} picks at derived heights, hover {min(_hov) if _hov else 0:.0f} to {max(_hov) if _hov else 0:.0f} mm; "
          f"{sum(r.get('raises', 0) for r in (_ph or []))} transits raised to the floor; "
          f"{sum(1 for l in all_lines if l.startswith('RESULT   transit refused'))} refused under the top", flush=True)
    row["pile_heights"] = _ph
    row["pile_top_frames"] = {"frames": _pts.frames, "invalid": _pts.invalid_frames}
row["pile_disturbance"] = pile_disturb
print(f"RESULT seals: grips {len(grips)}, sealed {sum(1 for e in grips if e.get('code') == 0)}, timed out {sum(1 for e in grips if e.get('code') not in (0, None))}, "
      f"leaks {leaks}, on a non-phone {sum(1 for e in grips if e.get('on_other'))}", flush=True)
print(f"RESULT loop report: {lr}; cover {cov}", flush=True)
print(f"RESULT perception: {loop.stats()}", flush=True)
print(S.result_line(SCENARIO, SEED, summ, wall_min, causes), flush=True)
audit_col = None
if auditor is not None:                               # issue #52: the audit block, the sidecar, an issue when asked
    from cell import run_audit as RA
    try:
        a_state, a_recs = auditor.finish(f"scenario-{base}", results, log_path=os.path.join("logs", f"scenario-{base}.log"))
        a_rep = RA.audit_run(a_state, a_recs, auditor.settings)
        os.makedirs(os.path.join(OUT, "logs"), exist_ok=True)
        RA.save_records(os.path.join(OUT, "logs", f"scenario-{base}.audit-records.json"), a_state, a_recs)
        for _l in a_rep.result_lines():
            print(_l, flush=True)
        print(f"RESULT audit sidecar: {a_rep.write_sidecar(os.path.join(OUT, 'logs', f'scenario-{base}.audit.json'))}", flush=True)
        RA.open_issues(a_rep, dry_run=os.environ.get("AUDIT_ISSUES", "0") != "1")
        audit_col = a_rep.column()
    except Exception as e:                            # the audit is a finding about the run, never the end of it
        import traceback
        traceback.print_exc()
        audit_col = f"audit failed: {type(e).__name__}: {e}"
        print(f"RESULT audit: failed: {type(e).__name__}: {e}", flush=True)
write_row({"memory": memwatch.samples if memwatch is not None else None, "summary": summ, "audit": audit_col, "failure_causes": causes, "wall_min": wall_min, "sim_s": sim_s, "cut_short": cut_short, "exception": exc,
           "stopped": stopped, "pad_stacks": pad_stacks, "finals": finals, "clutter_finals": cl_finals, "records": records,
           "rows": [r.__dict__ for r in rows], "layout_notes": layout.notes, "threshold": THRESHOLD, "classifier": CLASSIFIER,
           "loop_report": lr, "where": where, "cover": cov, "view": view_stats, "drops_injected": len(drop_events), "drop_stats": drop_stats, "noise_factor": scn.noise_factor, "drop_rate": DROP_RATE, "seal_fail_rate": SEAL_FAIL_RATE, "loop_stats": loop.stats(),
           "tilt_pick": TILT_PICK, "stiff_seal": STIFF_SEAL, "tilt_unsealed": getattr(sim, "tilt_unsealed", 0),
           "setdown_faults": sum(1 for l in all_lines if l.startswith("RESULT   set-down fault")),
           "tool": sim.tool.name, "wrist_mount": WRIST_MOUNT, "tool_body": TOOL_BODY, "tool_v3": tool_v3})
restore_noise()
loop.close()
print("RESULT done.", flush=True)
app.close()
