"""A demo video for the office screen: the sort-brand-v2 loop (catalogue pile, under-view
station on, classifier runs/classify-v2, no ground truth in the loop) recorded as 1920 x 1080
showcase frames and encoded to H.264.

Each frame: a three-quarter oblique camera over the arm, pile, station and the six brand pads
under the even (dome) light; the overhead camera and the wrist camera as 480 x 270 insets in
the top corners and a "standing view, south side" camera (eye 1.6 m above the floor, 1.75 m
south of the table, looking slightly down at the arm and frame) as a third inset in the
bottom-left corner above the caption bar; a caption bar with the project name, the current pick (phone found, brand
read with its confidence, "checking the underside" during a station detour, the pad chosen),
the running totals (sorted, unknown, phones per hour) and the simulated clock.

The under-view station is built with its outside housing (a lens-hood shell with grip rings on a
camera-body slab, a shutter button, an emissive rim strip and a red record dot); its indicator lights is dark normally and switches on
when the station frame is taken (cell.build.station_indicator), staying lit for 0.8 simulated
seconds after (switched off from the step hook with sim.sim_time). INDICATOR=1 forces it on in
PREVIEW mode. The inside of the box and the station camera's frame are unchanged.

Capture: every EVERY simulation steps (3 at the sim's 1/60 s step: 20 frames per simulated
second), the showcase and inset render products are switched on for the last WARM steps of
the period and read on the last one, so the renderer only pays for the frames the video
keeps; frames whose image did not change count as duplicates and, when more than 40 % of the
first 40 are duplicates, the products stay on (CAPTURE=always forces that). Frames are
composed with PIL in a thread pool and written as PNG to demo/frames-<TAG>/, then encoded with
ffmpeg (libx264, yuv420p, 24 fps, CRF 20: 20 simulated frames per 24 video frames, so the
video runs 1.2 x simulated time); without ffmpeg, imageio-ffmpeg if `uv pip check` stays
clean, else an MJPEG AVI through cv2. A JSON beside the video carries the run's numbers for
the console (demo-play-v1.py), and demo/poster.jpg is one frame under 300 kB.

  HEADLESS=1 PREVIEW=1 python demo-record-v1.py      one composed frame to demo/preview-frame.png, no sort
  HEADLESS=1 python demo-record-v1.py                the full 10-phone pile -> demo/phone-sort-full.mp4,
                                                     plus demo/phone-sort-highlight.mp4 (first three picks)
                                                     when the full cut runs over 3 minutes

Knobs: N_PHONES=10 MAX_PICKS=30 SEED=5 CLASSIFIER=runs/classify-v2 EVERY=3 WARM=2 TAG=full
EYE="-1.0,0.86,1.28" TARGET="0.14,0.09,0.11" HFOV=74 KEEP_FRAMES=0 CAPTURE=always|pulse (pulse gave empty reads).
Needs the GPU lock: scripts/with-gpu-lock.sh <owner> env HEADLESS=1 python demo-record-v1.py.
"""
import os
from isaacsim import SimulationApp

HEADLESS = os.environ.get("HEADLESS", "1") == "1"
PREVIEW = os.environ.get("PREVIEW") == "1"
N_PHONES = int(os.environ.get("N_PHONES", "10"))
MAX_PICKS = int(os.environ.get("MAX_PICKS", str(3 * N_PHONES)))   # at least three tries per phone
PILE = os.environ.get("PILE", "default")        # default | each | high | scattered | dumped
STATION_RULE = os.environ.get("STATION_RULE", "fused")
LIGHT = float(os.environ.get("LIGHT", "4000"))
EVERY = int(os.environ.get("EVERY", "3"))
WARM = max(1, min(EVERY, int(os.environ.get("WARM", "2"))))
SCENARIO = os.environ.get("SCENARIO", "")       # SCENARIO=<name>: the edge-case scenario of cell/scenarios.py, set up as scenario-v1.py does (PERCEPTION=detector)
if SCENARIO:
    os.environ.setdefault("SEED", "100")
    os.environ.setdefault("PERCEPTION", "detector")
TAG = os.environ.get("TAG", f"scn-{SCENARIO}" if SCENARIO else "full")
T_SCRIPT0 = __import__("time").time()
VIDEO_FPS = 24
app = SimulationApp({"headless": HEADLESS, "extra_args": ["--/app/window/dpiScaleOverride=2.0"]})

import glob  # noqa: E402
import json  # noqa: E402
import math  # noqa: E402
import re  # noqa: E402
import shutil  # noqa: E402
import subprocess  # noqa: E402
import sys  # noqa: E402
import time  # noqa: E402
from concurrent.futures import ThreadPoolExecutor  # noqa: E402
from functools import partial  # noqa: E402
import numpy as np  # noqa: E402
from PIL import Image, ImageDraw, ImageFont  # noqa: E402
import omni.timeline, omni.usd  # noqa: E402
from pxr import Gf, Usd, UsdGeom  # noqa: E402
import isaacsim.core.experimental.utils.stage as stage_utils  # noqa: E402
from isaacsim.core.experimental.prims import Articulation  # noqa: E402
from isaacsim.storage.native import get_assets_root_path  # noqa: E402
from cell import geometry as G  # noqa: E402
from cell import build as B  # noqa: E402
from cell import phones as P  # noqa: E402
from cell.arm_sim import SimArm, DT  # noqa: E402
from cell.brand import BrandClassifier  # noqa: E402
from cell.perception import GroundTruthPerception  # noqa: E402
from cell.perception_vision import SegmentationPerception, StationView, WristBrandRefiner, WristDepthRefiner  # noqa: E402
from cell.sorting import SortSettings, brand_zone_of, sort_pile, summarize  # noqa: E402

# --- SCENARIO block 1: the scenario's own defaults (one block with 2 and 3 below; nothing here runs without SCENARIO)
SCN = None
if SCENARIO:
    from cell import scenarios as S  # noqa: E402  (after SimulationApp: it imports pxr)
    if SCENARIO not in S.SCENARIOS:
        print(f"RESULT error: SCENARIO={SCENARIO!r}; choose one of {', '.join(S.ORDER)}", flush=True)
        sys.exit(2)
    SCN = S.SCENARIOS[SCENARIO]
    N_PHONES = int(os.environ.get("N_PHONES", str(SCN.default_n)))
    MAX_PICKS = int(os.environ.get("MAX_PICKS", str(2 * N_PHONES + 6)))
    SCN_DROP = float(os.environ.get("DROP_RATE", str(SCN.drop_rate)))
    SCN_SEAL = float(os.environ.get("SEAL_FAIL_RATE", str(SCN.seal_fail_rate)))
OUT = os.path.dirname(os.path.abspath(__file__))
DEMO = os.path.join(OUT, "demo")
# The tree this recording is made on (issue #90): the review page files a recording under Archived when its
# commit is missing or older than the current layout, or a newer recording of the same scene exists.
GIT_SHA = subprocess.run(["git", "rev-parse", "--short", "HEAD"], cwd=OUT, capture_output=True, text=True).stdout.strip() or None
os.makedirs(DEMO, exist_ok=True)
CLASSIFIER = os.environ.get("CLASSIFIER", "runs/classify-v2")
if not os.path.isdir(CLASSIFIER):            # runs/ is gitignored: a worktree borrows the main checkout's
    _main = os.path.join("/home/guy/code/isaac-tests", CLASSIFIER)
    if os.path.isdir(_main):
        CLASSIFIER = _main
SIM_FPS = 1.0 / (EVERY * DT)
FONT_DIR = "/usr/share/fonts/truetype/dejavu"
W, H = 1920, 1080
INSET = (480, 270)
# a person standing on the floor south of the table (-y), eye 1.6 m above the floor, looking slightly down at the arm
STAND_EYE = tuple(float(v) for v in os.environ.get("STAND_EYE", f"0.35,{-G.TABLE_HALF_SPAN - 1.75:.3f},{G.FLOOR_Z + 1.6:.3f}").split(","))
STAND_TARGET = tuple(float(v) for v in os.environ.get("STAND_TARGET", "0.0,-0.2,0.30").split(","))
BAR_H = 118
PROJECT = "Vision-guided phone sorting cell"
SUBTITLE = "UFactory 850, RealSense D435 overhead and D405 on the wrist, under-view station; Isaac Sim replay"
if SCN is not None:
    SUBTITLE = f"scenario: {SCENARIO.replace('_', ' ')}, {SCN.summary}"[:125]


def vec(env, default):
    v = os.environ.get(env)
    return tuple(float(x) for x in v.split(",")) if v else default


EYE = vec("EYE", (0.02, 0.98, 1.50))   # demo-frame-v1.py: arm, pile, station, 18 pads and the reject area clear of the insets (layout of 2026-12-19)
TARGET = vec("TARGET", (-0.05, 0.13, 0.12))
HFOV = float(os.environ.get("HFOV", "81"))


def font(kind, size):
    name = {"sans": "DejaVuSans.ttf", "bold": "DejaVuSans-Bold.ttf", "mono": "DejaVuSansMono.ttf"}[kind]
    try:
        return ImageFont.truetype(os.path.join(FONT_DIR, name), size)
    except Exception:
        return ImageFont.load_default()


FONTS = {"title": font("bold", 30), "sub": font("sans", 17), "action": font("bold", 34), "line": font("sans", 24),
         "label": font("sans", 18), "clock": font("mono", 30)}


def compose(show, cam1, wrist, stand, cap, sim_t, path):
    """One video frame from the three images and the caption state; writes PNG, returns path."""
    img = Image.fromarray(show).convert("RGB")
    if img.size != (W, H):
        img = img.resize((W, H), Image.BILINEAR)
    d = ImageDraw.Draw(img, "RGBA")
    y_ins = 18 + 30            # the insets sit in the top corners, where the frame shows only wall and table
    y_low = H - BAR_H - 14 - INSET[1] - 4       # the third inset sits in the bottom-left corner above the caption bar
    for arr, label, x, y_ins in ((cam1, "overhead camera 1, pick area", 18, y_ins), (wrist, "wrist camera, D405 on the flange", W - 18 - INSET[0], y_ins),
                                 (stand, "standing view, south side", 18, y_low)):
        if arr is not None and arr.size:
            ins = Image.fromarray(arr).convert("RGB")
            if ins.size != INSET:
                ins = ins.resize(INSET, Image.BILINEAR)
            d.rectangle((x - 4, y_ins - 32, x + INSET[0] + 4, y_ins + INSET[1] + 4), fill=(8, 12, 18, 200))
            img.paste(ins, (x, y_ins))
            d = ImageDraw.Draw(img, "RGBA")
            d.text((x + 6, y_ins - 28), label, fill=(220, 226, 232, 255), font=FONTS["label"])
    d.rectangle((0, H - BAR_H, W, H), fill=(10, 14, 20, 225))
    d.text((24, H - BAR_H + 10), PROJECT, fill=(230, 237, 243, 255), font=FONTS["title"])
    d.text((24 + d.textlength(PROJECT, font=FONTS["title"]) + 22, H - BAR_H + 22), SUBTITLE, fill=(139, 148, 158, 255), font=FONTS["sub"])
    clock = f"sim {int(sim_t // 60):02d}:{sim_t % 60:04.1f}"
    d.text((W - 24 - d.textlength(clock, font=FONTS["clock"]), H - BAR_H + 12), clock, fill=(88, 166, 255, 255), font=FONTS["clock"])
    d.text((24, H - BAR_H + 52), cap.get("action", ""), fill=(255, 255, 255, 255), font=FONTS["action"])
    totals = cap.get("totals", "")
    d.text((W - 24 - d.textlength(totals, font=FONTS["line"]), H - BAR_H + 64), totals, fill=(63, 185, 80, 255), font=FONTS["line"])
    img.save(path, compress_level=1)
    return path


class Recorder:
    """Hooks SimArm._step: every EVERY steps reads the showcase and inset render products and
    hands the frame to a thread pool to compose and write. Caption state is updated by the
    log parser and the move hooks below."""

    def __init__(self, sim, show_rig, inset_rig, frames_dir):
        self.sim, self.show_rig, self.inset_rig, self.dir = sim, show_rig, inset_rig, frames_dir
        self.k, self.frames, self.dups, self.empty = 0, 0, 0, 0
        self.mode = os.environ.get("CAPTURE", "always")   # pulse read back empty frames on the 19:29 run: 0 of 2565
        self.active = False
        self.t0 = 0.0
        self.last_sig = None
        self.pool = ThreadPoolExecutor(max_workers=6)
        self.pending = []
        self.cap = {"action": "starting up", "totals": "", "pick": 0, "sorted": 0, "unknown": 0, "brand": "", "conf": None, "pad": "", "model": ""}
        self.marks = {}          # name -> frame index (poster, end of pick n)
        self.t_sort = None
        os.makedirs(frames_dir, exist_ok=True)
        self._enable(self.mode == "always")

    def _enable(self, on):
        for rig in (self.show_rig, self.inset_rig):
            rig.set_enabled(on)

    def start(self):
        self.active, self.t0, self.k = True, self.sim.sim_time, 0
        if self.mode == "always":
            self._enable(True)

    def on_step(self):
        if not self.active:
            return
        phase = self.k % EVERY
        self.k += 1
        if self.mode == "pulse" and phase == EVERY - WARM:
            self._enable(True)
        if phase == EVERY - 1:
            self.grab()
            if self.mode == "pulse":
                self._enable(False)

    def grab(self):
        show = np.asarray(self.show_rig.ann["show"]["rgb"].get_data())
        if show.size == 0:
            self.empty += 1
            if self.mode == "pulse" and self.empty >= 8 and self.frames == 0:
                print(f"RESULT capture: {self.empty} empty reads and no frame in pulse mode; render products stay on from here", flush=True)
                self.mode = "always"
                self._enable(True)
            return None
        show = show[:, :, :3].copy()
        cam1 = np.asarray(self.inset_rig.ann["cam1"]["rgb"].get_data())
        wrist = np.asarray(self.inset_rig.ann["wrist"]["rgb"].get_data())
        stand = np.asarray(self.inset_rig.ann["stand"]["rgb"].get_data())
        stand = stand[:, :, :3].copy() if stand.size else None
        cam1 = cam1[:, :, :3].copy() if cam1.size else None
        wrist = wrist[:, :, :3].copy() if wrist.size else None
        sig = show[::61, ::67, 1].tobytes()
        if sig == self.last_sig:
            self.dups += 1
        self.last_sig = sig
        idx = self.frames
        self.frames += 1
        if idx == 40 and self.mode == "pulse" and self.dups > 16:
            print(f"RESULT capture: {self.dups} of 40 frames were duplicates with WARM={WARM}; render products stay on from here", flush=True)
            self.mode = "always"
            self._enable(True)
        self.update_totals()
        cap = dict(self.cap)
        path = os.path.join(self.dir, f"{idx:06d}.png")
        self.pending.append(self.pool.submit(compose, show, cam1, wrist, stand, cap, self.sim.sim_time - self.t0, path))
        if len(self.pending) > 64:
            self.pending = [f for f in self.pending if not f.done()]
        return path

    def update_totals(self):
        c = self.cap
        rate = ""
        if c["sorted"] and self.t_sort is not None and self.sim.sim_time > self.t_sort:
            rate = f"   {3600 * c['sorted'] / (self.sim.sim_time - self.t_sort):.0f} phones/h"
        c["totals"] = f"sorted {c['sorted']}   unknown {c['unknown']}" + (f"   rejected {c['rejected']}" if c.get("rejected") else "") + (f"   pads full {c['pads_full']}" if c.get("pads_full") else "") + f"{rate}" + (f"   dropped {c['dropped']}" if c.get("dropped") else "")

    def finish(self):
        for f in self.pending:
            f.result()
        self.pool.shutdown(wait=True)

    # --- caption hooks
    def log(self, line):
        print(line, flush=True)
        c = self.cap
        if self.drop_caption(line):
            return
        m = re.match(r"RESULT try (\d+): \S+ \((.+?)\) at \(([-\d.]+), ([-\d.]+)\)", line)
        if m:
            label = m.group(2)
            parts = label.split(" -> ")
            c.update(pick=int(m.group(1)), model=parts[0], brand="", conf=None, pad=parts[1] if len(parts) > 1 else "")
            c["action"] = f"pick {c['pick']}: phone found at ({float(m.group(3)):.2f}, {float(m.group(4)):.2f}) m, overhead says {parts[-1]}"
            if self.t_sort is None:
                self.t_sort = self.sim.sim_time
            return
        if line.startswith("RESULT   not a phone:"):
            c["why"] = "not a phone"
            c["action"] = f"pick {c['pick']}: not a phone, to the reject area"
            return
        if line.startswith("RESULT   unit check:") and ("NOT ONE PHONE" in line or "to the reject area" in line):
            c["why"] = "not one phone"
            c["action"] = f"pick {c['pick']}: not one phone, to the reject area"
            return
        m = re.match(r"RESULT   wrist brand: (\S+) -> (\w+) ([\d.?]+)", line)
        if m:
            conf = m.group(3)
            c["brand"], c["conf"] = m.group(2), (None if conf == "?" else float(conf))
            sure = c["conf"] is not None and c["conf"] >= THRESHOLD
            c["action"] = (f"pick {c['pick']}: brand read from overhead + wrist: {c['brand']} ({conf} confidence)"
                           + ("" if sure else ", not sure yet"))
            return
        m = re.match(r"RESULT   re-routed after the wrist view: [\w-]+ -> ([\w-]+)", line)
        if m:
            c["pad"] = m.group(1)
            return
        m = re.match(r"RESULT   station: (\S+) -> (\w+) ([\d.?]+) -> ([\w-]+), detour", line)
        if m:
            c["brand"], c["pad"] = m.group(2), m.group(4)
            c["conf"] = None if m.group(3) == "?" else float(m.group(3))
            c["action"] = f"pick {c['pick']}: underside read at the station: {c['brand']} ({m.group(3)} confidence), to the {c['pad']} pad"
            self.marks.setdefault("poster", self.frames)
            return
        m = re.match(r"RESULT pick (\d+): \S+ \((\S+)\) -> ([\w-]+): (OK|FAILED|SKIPPED at the hover|STOPPED), ([\d.]+) s", line)
        if m:
            n, pad, status, cyc = int(m.group(1)), m.group(3), m.group(4), float(m.group(5))
            if status == "OK" and pad == G.REJECT_ZONE:
                c["rejected"] = c.get("rejected", 0) + 1
                c["action"] = f"pick {n}: " + ("not a phone, to the reject area" if "not a phone" in line else "not one phone, to the reject area") + f" ({cyc:.1f} s)"
            elif status == "OK":
                c["sorted"] += 1
                if G.brand_of_pad(pad) == G.UNKNOWN_ZONE:
                    c["unknown"] += 1
                c["action"] = f"pick {n}: placed on the {pad} pad in {cyc:.1f} s"
            elif status.startswith("SKIPPED"):
                c["action"] = f"pick {n}: covered by another phone, left for later"
            else:
                c["action"] = f"pick {n}: {status.lower()} ({pad} pad)"
            self.marks[f"pick{n}"] = self.frames
            return
        m = re.match(r"RESULT skip \S+: pads full for (\w+)", line)
        if m:
            c["pads_full"] = c.get("pads_full", 0) + 1
            c["action"] = f"{m.group(1)}: all three pads full, phone left for the operator"
            return
        if line.startswith("RESULT stop:"):
            c["action"] = "pile sorted"

    # --- drop recovery captions (PLAN.md 2026-12-18): one block, kept apart from the rest of the log parser
    def drop_caption(self, line):
        c = self.cap
        m = re.match(r"RESULT   drop detected in carry at \(([-\d.]+), ([-\d.]+), ([-\d.]+)\) mm", line)
        if m:
            c["drop_at"] = f"({float(m.group(1)) / 1000:.2f}, {float(m.group(2)) / 1000:.2f}) m"
            c["action"] = f"pick {c['pick']}: phone dropped at {c['drop_at']}, will collect at the end"
            return True
        m = re.match(r"RESULT   drop locator: the wrist camera sees a phone at \(([-\d.]+), ([-\d.]+)\)", line)
        if m:
            c["drop_at"] = f"({float(m.group(1)):.2f}, {float(m.group(2)):.2f}) m"
            c["action"] = f"pick {c['pick']}: phone dropped at {c['drop_at']} (seen by the wrist camera), will collect at the end"
            return True
        if line.startswith("RESULT   dropped in transit"):
            c["dropped"] = c.get("dropped", 0) + 1
            c["action"] = f"phone dropped at {c.get('drop_at', 'in transit')}, will collect at the end"
            return True
        if line.startswith("RESULT pick") and "DROPPED" in line:
            n = re.match(r"RESULT pick (\d+)", line)
            if n:
                self.marks[f"pick{n.group(1)}"] = self.frames
            return True
        if line.startswith("RESULT clean-up: starting"):
            c["action"] = "clean-up: scanning the table with the wrist camera"
            return True
        m = re.match(r"RESULT clean-up: re-picking (\S+) / (\w+)", line)
        if m:
            c["action"] = f"clean-up: re-picking a dropped {m.group(2) if m.group(2) != 'None' else ''} phone".replace("  ", " ")
            return True
        m = re.match(r"RESULT clean-up try (\d+): \S+ \((.+?)\)", line)
        if m:
            c.update(pick=int(m.group(1)), model=m.group(2).split(" -> ")[0], brand="", conf=None)
            return True
        if line.startswith("RESULT operator:"):
            c["action"] = "operator: " + line.split(":", 2)[1].strip()
            return True
        return False

    def on_transit(self, x_mm, y_mm, z_mm):
        c = self.cap
        hx, hy, _ = G.station_hover()
        if math.hypot(x_mm / 1000 - hx, y_mm / 1000 - hy) < 0.06:
            c["action"] = f"pick {c['pick']}: {c['brand'] or 'brand'} unsure, checking the underside at the station"
            self.marks.setdefault("poster", self.frames)
            return
        for name, (zx, zy, _) in ZONES.items():
            if math.hypot(x_mm / 1000 - zx, y_mm / 1000 - zy) < 0.08:
                c["pad"] = name
                conf = "" if c["conf"] is None else f" ({c['conf']:.2f})"
                if name == G.REJECT_ZONE:
                    c["action"] = f"pick {c['pick']}: {c.get('why', 'not a phone')}, to the reject area"
                    return
                c["action"] = f"pick {c['pick']}: {c['brand'] or '?'}{conf}, carrying to the {name} pad"
                return
        if math.hypot(x_mm / 1000 - PILE_AT[0], y_mm / 1000 - PILE_AT[1]) < G.PILE_SIZE and c["pick"]:
            c["action"] = f"pick {c['pick']}: moving over the {c['model']} for a wrist view"

    def on_vacuum(self, on, code):
        c = self.cap
        if on and code == 0:
            c["action"] = f"pick {c['pick']}: gripped, lifting"
            self.marks.setdefault("lift", self.frames)
        elif not on and c["pad"] == G.REJECT_ZONE:
            c["action"] = f"pick {c['pick']}: {c.get('why', 'not a phone')}, set down in the reject area"
        elif not on and c["pad"]:
            c["action"] = f"pick {c['pick']}: released on the {c['pad']} pad"


# --- the scene, as sort-brand-v2.py builds it -----------------------------------------------
clf = BrandClassifier.from_dir(CLASSIFIER)
THRESHOLD = float(os.environ.get("THRESHOLD", clf.threshold))
clf.threshold = THRESHOLD
from cell import catalogue as C  # noqa: E402
MODELS = list(C.CATALOGUE)

stage = omni.usd.get_context().get_stage()
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(stage, 1.0)
B.ensure_physics_scene(stage)
root = get_assets_root_path()
stage_utils.add_reference_to_stage(usd_path=root + "/Isaac/Robots/Ufactory/uf850/uf850.usd", path="/World/uf850")
arm = Articulation("/World/uf850")
link6 = stage.GetPrimAtPath("/World/uf850/link6")
sim = SimArm(app, stage, arm, link6, tool_length=0.20)
DROP_RATE = SCN_DROP if SCN is not None else float(os.environ.get("DROP_RATE", "0"))          # carries that let go of the phone (drop injection, PLAN.md 2026-12-18)
if DROP_RATE > 0:
    sim.set_drops(DROP_RATE, int(os.environ.get("SEED", "5")))
    print(f"RESULT drop injection: rate {DROP_RATE}", flush=True)
_orig_step = sim._step
rec = None
_station_tick = lambda: None   # noqa: E731  replaced once the station indicator exists


def _step():
    _orig_step()
    _station_tick()
    if rec is not None:
        rec.on_step()


sim._step = _step
omni.timeline.get_timeline_interface().play()
app.update(); app.update()
for _ in range(60):
    app.update()
if SCN is not None:
    B.build_cell(stage, even_light=SCN.even_light, dome_intensity=SCN.dome_intensity)
    if SCN.lamp:
        S.add_lamp(stage, **SCN.lamp)
else:
    B.build_cell(stage)                       # even light: the dome light
ZONES = G.pad_layout()
for name, (zx, zy, zyaw) in ZONES.items():
    B.box(stage, B.zone_path(name), (G.zone_size(name)[0], G.zone_size(name)[1], 0.001), (zx, zy, 0.0005), (0.55, 0.65, 0.75), yaw=zyaw)
st = B.station(stage, light_intensity=LIGHT, style="slr")
cx, cy, cz = G.OVERHEAD_CAMERAS[G.PILE_CAMERA]
B.camera(stage, f"/World/{G.PILE_CAMERA}", G.OVERHEAD_HFOV_DEG, Gf.Matrix4d(1.0).SetTranslate(Gf.Vec3d(cx, cy, cz)))
B.camera(stage, "/World/view_show", HFOV, B.look_at(EYE, TARGET), res=(W, H))
rig = B.CameraRig({G.PILE_CAMERA: f"/World/{G.PILE_CAMERA}", "wrist": sim.wrist_camera_path(), B.STATION_CAMERA_NAME: st["camera"]},
                  annotators=("rgb", "distance_to_image_plane", "instance_segmentation", "semantic_segmentation"))
show_rig = B.CameraRig({"show": "/World/view_show"}, res=(W, H), annotators=("rgb",))
B.camera(stage, "/World/view_stand", 70.0, B.look_at(STAND_EYE, STAND_TARGET), res=INSET)
inset_rig = B.CameraRig({G.PILE_CAMERA: f"/World/{G.PILE_CAMERA}", "wrist": sim.wrist_camera_path(), "stand": "/World/view_stand"}, res=INSET, annotators=("rgb",))

sim.connect(); sim.motion_enable(True); sim.set_mode(0); sim.set_state(0)
oracle = sim.attach_ik_oracle()
print(f"RESULT IK oracle (UFACTORY controller at 127.0.0.1): {'attached' if oracle else 'not available, straight-line transits'}", flush=True)
sim.tune_drives()
if SCN is not None and SCN_SEAL > 0:
    sim.set_seal_failures(SCN_SEAL, int(os.environ.get("SEED", "5")))
rng = np.random.default_rng(int(os.environ.get("SEED", "5")))
if SCN is not None:                       # the scenario's pile and scene, as scenario-v1.py builds them
    _models = S.models_for(SCN)
    LAYOUT = SCN.layout(N_PHONES, int(os.environ["SEED"]), _models)
    S.spawn_layout(stage, LAYOUT, asset_root=os.path.join(OUT, "assets", "scenario-dark"), seed=int(os.environ["SEED"]), models=_models)
    PILE_AT = tuple(G.PILE_CENTRE)        # the scenario layouts are built round the pile centre; notes is a string
    sim.run(SCN.settle_s)
else:
    _prims, PILE_AT = P.pile_by_kind(stage, PILE, N_PHONES, rng, MODELS, G.PILE_CENTRE, G.PILE_SIZE)
    sim.run(6.0 if PILE in ("high", "dumped") else 3.0)    # the heap settles before the first frame

frames_dir = os.path.join(DEMO, f"frames-{TAG}")
if os.path.isdir(frames_dir):
    shutil.rmtree(frames_dir)
rec = Recorder(sim, show_rig, inset_rig, frames_dir)
rec.cap["action"] = f"{N_PHONES} phones arrive loose; the overhead camera finds them"

# hooks on the arm for the caption
_orig_transit = sim.move_joint_space_to_pose_mm
_orig_vac = sim.set_vacuum_gripper


def _transit(x, y, z, *args, **kw):
    rec.on_transit(x, y, z)
    return _orig_transit(x, y, z, *args, **kw)


def _vac(on, *args, **kw):
    code = _orig_vac(on, *args, **kw)
    rec.on_vacuum(on, code)
    return code


sim.move_joint_space_to_pose_mm = _transit
INDICATOR_HOLD_S = 0.8
_ind = {"off_at": None, "on": False}


def _indicator(on, light=True):
    B.station_indicator(stage, st, on, light)
    _ind["on"] = on


_indicator(False)


def _station_tick_impl():
    """Recorder on_step hook: turn the indicator off INDICATOR_HOLD_S simulated seconds after the last view."""
    if _ind["on"] and _ind["off_at"] is not None and sim.sim_time >= _ind["off_at"]:
        _indicator(False)


_station_tick = _station_tick_impl
sim.set_vacuum_gripper = _vac

# --- PERCEPTION=detector (default: segmentation): the benchmark's detector perception with the clean-up wrist scan hooks.
# One separated block: DETECTOR_LOOP is None with the default, so nothing else in this file changes.
DETECTOR_LOOP, DETECTOR_KW = None, {}
if os.environ.get("PERCEPTION", "segmentation") == "detector":
    from cell.loop_detector import DetectorLoop
    _w = os.environ.get("DETECTOR", "runs/phone-detector-v2/weights/best.pt")
    if not os.path.exists(_w):                 # runs/ is gitignored: a worktree borrows the main checkout's
        _w = os.path.join("/home/guy/code/isaac-tests", _w)
    _truth = GroundTruthPerception(stage)
    _restore_noise = S.scale_noise_profiles(SCN.noise_factor) if SCN is not None and SCN.noise_factor != 1.0 else (lambda: None)
    DETECTOR_LOOP = DetectorLoop(stage, rig, sim._step, sim, _truth, classifier=clf, weights=_w, conf=float(os.environ.get("CONF", "0.25")),
                                 device=os.environ.get("DETECTOR_DEVICE", "cpu"), noise=os.environ.get("DEPTH_NOISE", "realsense") not in ("", "none", "0"),
                                 seed=int(os.environ["SEED"]) if SCN is not None else 0, log=lambda m: rec.log(m))
    if SCN is not None and SCN.keep == "wide":
        DETECTOR_LOOP.in_pile = S.wide_keep
        DETECTOR_LOOP.perception.keep = S.wide_keep
    if SCN is not None and SCN.calib:
        from cell.perception_vision import CameraModel
        _true_m = DETECTOR_LOOP.frames.model.matrix()
        _az = float(np.random.default_rng([int(os.environ["SEED"]), 5]).uniform(0, 360))
        DETECTOR_LOOP.frames.model = CameraModel.from_matrix(S.perturb_matrix(_true_m, SCN.calib["trans_mm"], SCN.calib["rot_deg"], _az), G.OVERHEAD_HFOV_DEG)
    DETECTOR_KW = {**DETECTOR_LOOP.hooks(), **DETECTOR_LOOP.scan_hooks()}
    print(f"RESULT perception: detector, {DETECTOR_LOOP.describe()}", flush=True)

if PREVIEW:
    show_rig.set_enabled(True); inset_rig.set_enabled(True)
    for _ in range(8):
        sim._step()
    rec.active = False
    rec.cap["action"] = "pick 1: brand read from overhead + wrist: motorola (0.20 confidence), not sure yet"
    rec.cap["totals"] = "sorted 3   unknown 0   280 phones/h"
    if os.environ.get("INDICATOR") == "1":
        _indicator(True)
        for _ in range(8):
            sim._step()
    if DETECTOR_LOOP is not None:              # prove the detector perception loads and sees the pile
        _d = DETECTOR_LOOP.perception.find_phones()
        print(f"RESULT preview: detector perception found {len(_d)} phones in the pile; wrist scan hooks {sorted(k for k in DETECTOR_KW if k.startswith(('scan', 'over')))}", flush=True)
    rec.start(); rec.active = False
    p = rec.grab()
    rec.finish()
    out = os.path.join(DEMO, "preview-frame.png")
    shutil.move(p, out)
    print(f"RESULT preview: {out} from eye {EYE} target {TARGET} hfov {HFOV}; wall {time.time():.0f}", flush=True)
    print("RESULT done.", flush=True)
    app.close()
    sys.exit(0)

perception = DETECTOR_LOOP.perception if DETECTOR_LOOP is not None else SegmentationPerception(stage, rig, sim._step, brand_classifier=clf)
truth = GroundTruthPerception(stage)
depth_refiner = WristDepthRefiner(stage, rig, sim._step)
brand_refiner = WristBrandRefiner(stage, rig, sim._step, clf)
station_view = StationView(stage, rig, sim._step, clf, save_dir=None)
_view = station_view.view


DWELL_BEFORE_S, DWELL_FLASH_S, DWELL_AFTER_S = 0.6, 0.25, 0.5


def _hold(seconds):
    """Step the simulation for `seconds` of simulated time; the arm's drives hold the pose and the recorder keeps capturing."""
    t_end = sim.sim_time + seconds
    while sim.sim_time < t_end:
        sim._step()


def indicated_view(det, pose, data=None):
    """Arm over the up-facing camera: hold still, fire the flash, take the station frame a moment later, keep the
    indicator lit while the arm still holds, then switch it off and let the loop carry on."""
    rec.cap["action"] = f"pick {rec.cap['pick']}: holding still for the underside picture"
    _hold(DWELL_BEFORE_S)
    rec.cap["action"] = f"pick {rec.cap['pick']}: flash, underside picture"
    _ind["off_at"] = None
    _indicator(True, light=False)        # the flash window, strip and LED come on
    _hold(DWELL_FLASH_S)
    out = _view(det, pose, data)         # the frame is taken without the table glow
    _indicator(True)                     # the flash's glow on the table comes on after the frame, so the read is not lit by it
    _hold(DWELL_AFTER_S)
    _indicator(False)
    return out


def refine(det):
    data = depth_refiner.capture()
    det = depth_refiner.refine(det, data=data)
    before = det.brand_confidence
    det = brand_refiner.refine_brand_from_wrist(det, data=data)
    rec.log(f"RESULT   wrist brand: {'+'.join(det.brand_views or [])} -> {det.brand} "
            f"{'?' if det.brand_confidence is None else f'{det.brand_confidence:.2f}'} (overhead alone {'?' if before is None else f'{before:.2f}'})")
    return det


t_w0 = time.time()
rec.start()
sim.run(1.0)                                   # a second of the still pile before the first pick
t_s0 = sim.sim_time
truth_by_path = {d.path: d for d in truth.find_phones()}
print(f"RESULT start: {N_PHONES} phones (catalogue, pile {PILE}) at {PILE_AT}; station on, rule {STATION_RULE}; classifier {CLASSIFIER} "
      f"threshold {THRESHOLD:.3f}; capture every {EVERY} steps ({SIM_FPS:.1f} frames per simulated second), warm {WARM}, mode {rec.mode}; "
      f"showcase eye {EYE} target {TARGET} hfov {HFOV}", flush=True)
zone_of = partial(brand_zone_of, lookup=None, threshold=THRESHOLD)
stacks = {name: 0 for name in ZONES}
_scn_speeds = {}
if SCN is not None:                       # the speeds scenario-v1.py runs at
    _scn_speeds = dict(fast=(float(os.environ.get("FAST_MM_S", "250")), float(os.environ.get("FAST_MM_S2", "2500"))),
                       slow=(float(os.environ.get("SLOW_MM_S", "80")), float(os.environ.get("SLOW_MM_S2", "1000"))),
                       transit_deg_s=float(os.environ.get("TRANSIT_DEG_S", "60")), transit_deg_s2=float(os.environ.get("TRANSIT_DEG_S2", "600")))
settings = SortSettings(hold_watch=os.environ.get("HOLD_WATCH", "1") != "0", max_picks=MAX_PICKS, station=True, station_threshold=THRESHOLD, station_rule=STATION_RULE, **_scn_speeds,
                        **(DETECTOR_LOOP.settings_kwargs() if DETECTOR_LOOP is not None else {}))
settings.expected_phones = N_PHONES
# issue #137: one threshold source (the classifier as loaded; THRESHOLD= stays a sim switch) and the models' identity
from cell import recorder as REC  # noqa: E402
from cell.sorting import check_thresholds  # noqa: E402
check_thresholds(settings, clf, zone_of=zone_of, allow_override=True)
MODELS = REC.model_identity(DETECTOR_LOOP.boxes.weights if DETECTOR_LOOP is not None else None,
                            REC.detector_classes(DETECTOR_LOOP.boxes) if DETECTOR_LOOP is not None else None, classifier=clf)
if SCN is not None:
    for _k, _v in SCN.settings.items():
        if not hasattr(settings, _k):
            raise SystemExit(f"RESULT error: SortSettings has no {_k!r} (scenario {SCENARIO})")
        setattr(settings, _k, _v)
    if SCN_DROP > 0:                      # the clean-up's own carries can drop too, at the same rate
        settings.on_cleanup_start = lambda: setattr(sim, "drop_rate", float(os.environ.get("CLEANUP_DROP_RATE", SCN_DROP)))
    if SCN.error_after_grips:             # the controller error: injected after the Kth sealed grip, left standing
        _og, _grips = sim.set_vacuum_gripper, [0]

        def _grip_then_fail(on, *a, **k):
            code = _og(on, *a, **k)
            if on and code == 0:
                _grips[0] += 1
                if _grips[0] == SCN.error_after_grips:
                    sim.inject_error(SCN.error_code)
            return code
        sim.set_vacuum_gripper = _grip_then_fail
    _n_grip0 = len(sim.grip_events)
# The wrist pre-scan (SortSettings.prescan, results/area-3-view-fusion.md): on in the demo, PRESCAN=0 turns it off.
settings.prescan = os.environ.get("PRESCAN", "1") == "1"
if settings.prescan:
    if DETECTOR_LOOP is not None:
        perception = DETECTOR_LOOP.use_prescan(settings, sim_time=lambda: sim.sim_time)
        DETECTOR_LOOP.prescan.log = rec.log
    else:                                       # the segmentation perception: the same pre-scan on the wrist camera of the rig
        from cell import topness as _TP
        from cell.perception_vision import CameraModel as _CM
        from cell.sorting import tool_of as _tool_of
        perception = _TP.RankedPerception(perception, lambda: _prescan.points())
        _prescan = _TP.WristPrescan(sim, lambda: rig.capture(sim._step, ["wrist"])["wrist"], _CM(stage, sim.wrist_camera_path(), G.D405_HFOV_DEG),
                                    G.PILE_CENTRE, _tool_of(sim).tool_length, n_poses=settings.prescan_poses, speed_deg_s=settings.transit_deg_s,
                                    acc_deg_s2=settings.transit_deg_s2, park_mm=settings.park_mm or tuple(1000 * v for v in G.station_hover()),
                                    top_fn=lambda: perception.last_top,
                                    sim_time=lambda: sim.sim_time, log=rec.log)
        settings.prescan = _prescan
    print(f"RESULT prescan: on ({settings.prescan_poses} wrist poses before each round)", flush=True)
_hooks = {"refine": refine, **DETECTOR_KW} if DETECTOR_LOOP is None else dict(DETECTOR_KW)   # the detector loop's refine takes the wrist look for both refiners
AUDITOR = None                                 # issue #52: AUDIT=1, the post-run auditor (passive; default off for now)
_sort_log = rec.log
if os.environ.get("AUDIT", "0") == "1":
    from cell.audit_sim import AuditRecorder
    AUDITOR = AuditRecorder(sim, stage, phone_paths=lambda: [d.path for d in truth.find_phones()], pads=ZONES,
                            pad_size=G.DROP_ZONE_SIZE).attach(settings)
    _sort_log = AUDITOR.wrap_log(rec.log)
    print(f"RESULT audit recorder: on (F/T passive {'yes' if AUDITOR.ft_ok else 'no'})", flush=True)
results = sort_pile(sim, perception, ZONES, settings, log=_sort_log, stacks=stacks, zone_of=zone_of, station_view=indicated_view, **_hooks)
if callable(settings.prescan) and hasattr(settings.prescan, "summary"):
    print(f"RESULT {settings.prescan.summary()}", flush=True)
rec.cap["action"] = f"pile sorted: {rec.cap['sorted']} phones on their pads"
rec.update_totals()
sim.run(3.0)                                   # hold the finished layout
t_sort_wall = time.time() - t_w0
sim_s = sim.sim_time - rec.t0
rec.active = False
rec.finish()
show_rig.set_enabled(False); inset_rig.set_enabled(False)
print(f"RESULT summary: {summarize(results)} (simulated time); stacks {stacks}", flush=True)
print(f"RESULT recording: {rec.frames} frames ({rec.dups} duplicates, {rec.empty} empty reads) over {sim_s:.1f} simulated s in {t_sort_wall / 60:.1f} min wall: "
      f"real-time factor {sim_s / t_sort_wall:.2f}; capture mode at the end {rec.mode}", flush=True)

# scoring against truth, as sort-brand-v2 does
after = {d.path: d for d in truth.find_phones()}


def pad_of(d):
    for name, (px, py, _) in ZONES.items():
        if math.hypot(d.x - px, d.y - py) < (0.15 if name == G.REJECT_ZONE else G.zone_size(name)[0] / 2 + 0.01):
            return name
    return None


placed, wrong, unknown, rejected_in_zone = 0, 0, 0, 0
for path, d in after.items():
    pad = pad_of(d)
    if pad is None:
        continue
    if pad == G.REJECT_ZONE:
        rejected_in_zone += 1
        continue
    t = truth_by_path.get(path)
    placed += 1
    if G.brand_of_pad(pad) == G.UNKNOWN_ZONE:
        unknown += 1
    elif t is not None and G.brand_of_pad(pad) != (t.brand if t.brand in G.BRAND_ZONES else "other"):
        wrong += 1
ok = [r for r in results if r.ok]
det_res = [r for r in results if r.station_used]
cyc = [r.cycle_s for r in ok]
mean_cycle = float(np.mean(cyc)) if cyc else float("nan")
print(f"RESULT pads: {placed} placed, {unknown} unknown, {wrong} on the wrong pad, {rejected_in_zone} phone(s) in the reject area; detours {len(det_res)}; cycle {mean_cycle:.1f} s", flush=True)

# --- SCENARIO block 3: score the stage as scenario-v1.py does and print the same RESULT scenario: line
SCN_LINE = None
if SCN is not None:
    _rows = S.rows_from_results(results)
    _finals = {}
    for _p, _t in truth_by_path.items():
        _a = after.get(_p)
        _x, _y, _z = (_a.x, _a.y, _a.z_centre) if _a is not None else (_t.x, _t.y, -9.0)
        _finals[_p] = {"state": S.classify_final(_x, _y, _z, (_t.x, _t.y), ZONES), "brand": _t.brand, "model": _t.model, "face_up": _t.face_up, "xyz": (round(_x, 3), round(_y, 3), round(_z, 3))}
    _grips = [e for e in sim.grip_events[_n_grip0:] if e.get("kind") == "grip"]
    _held = {str(e["object"]) for e in _grips if e.get("object")}
    _cl = {}
    for _sp in LAYOUT.clutter:
        _pr = stage.GetPrimAtPath(f"{S.CLUTTER_PREFIX}/{_sp.name}")
        if _pr and _pr.IsValid():
            _tr = UsdGeom.Xformable(_pr).ComputeLocalToWorldTransform(Usd.TimeCode.Default()).ExtractTranslation()
            _cl[_sp.kind] = {"state": S.classify_final(_tr[0], _tr[1], _tr[2], (_sp.x, _sp.y), ZONES), "xyz": (round(_tr[0], 3), round(_tr[1], 3), round(_tr[2], 3))}
    _cg = sum(1 for o in _held if o.startswith(S.CLUTTER_PREFIX))
    SCN_SUMM = S.summarize_outcome(_rows, _finals, ZONES, held_ever=_held, clutter_finals=_cl, clutter_gripped=_cg, welded=S.welded_names(LAYOUT))
    _extra = []
    if any(r.stopped for r in results):
        _extra.append(f"loop stopped on controller error {next(r.error_code for r in results if r.stopped)}")
    if _cg:
        _extra.append(f"gripped {_cg} non-phone object(s)")
    _lr = S.loop_report(results)
    if _lr.get("operator_items"):
        _extra.append(f"loop reports {len(_lr['operator_items'])} operator item(s)")
    if _lr.get("strays_found") or _lr.get("cleanup_ran"):
        _extra.append(f"clean-up found {_lr['strays_found']} strays, re-sorted {_lr['strays_sorted']}")
    SCN_LINE = S.result_line(SCENARIO, int(os.environ["SEED"]), SCN_SUMM, (time.time() - T_SCRIPT0) / 60, S.failure_causes(_rows, SCN_SUMM, _extra))
    print(f"RESULT final states: {SCN_SUMM['states']}; left {[p.rsplit('/', 1)[-1] for p in SCN_SUMM['left_paths']]}; clutter {_cl}", flush=True)
    print(SCN_LINE, flush=True)
    _restore_noise()

# --- encode ------------------------------------------------------------------------------------
pattern = os.path.join(frames_dir, "%06d.png")
n_frames = len(glob.glob(os.path.join(frames_dir, "*.png")))
clip = os.path.join(DEMO, f"phone-sort-{TAG}.mp4")
encoder = None
t_enc = time.time()
if shutil.which("ffmpeg"):
    cmd = ["ffmpeg", "-y", "-v", "error", "-framerate", str(VIDEO_FPS), "-i", pattern, "-c:v", "libx264", "-pix_fmt", "yuv420p",
           "-crf", "20", "-preset", "medium", "-movflags", "+faststart", clip]
    r = subprocess.run(cmd, capture_output=True, text=True)
    encoder = "ffmpeg libx264" if r.returncode == 0 else None
    if r.returncode != 0:
        print(f"RESULT ffmpeg failed: {r.stderr.strip()[-400:]}", flush=True)
if encoder is None:
    try:
        import imageio_ffmpeg  # noqa: F401
        have = True
    except Exception:
        have = False
        uv = shutil.which("uv") or os.path.expanduser("~/.local/bin/uv")
        if subprocess.run([uv, "pip", "check", "--python", sys.executable], capture_output=True, text=True).returncode == 0:
            inst = subprocess.run([uv, "pip", "install", "--python", sys.executable, "imageio-ffmpeg"], capture_output=True, text=True)
            have = inst.returncode == 0 and subprocess.run([uv, "pip", "check", "--python", sys.executable], capture_output=True).returncode == 0
            print(f"RESULT imageio-ffmpeg installed into the Isaac venv: {have}", flush=True)
    if have:
        import imageio
        with imageio.get_writer(clip, fps=VIDEO_FPS, codec="libx264", quality=None, pixelformat="yuv420p", output_params=["-crf", "20"]) as wr:
            for f in sorted(glob.glob(os.path.join(frames_dir, "*.png"))):
                wr.append_data(np.asarray(Image.open(f)))
        encoder = "imageio-ffmpeg libx264"
    else:
        import cv2
        clip = os.path.join(DEMO, f"phone-sort-{TAG}.avi")
        wr = cv2.VideoWriter(clip, cv2.VideoWriter_fourcc(*"MJPG"), VIDEO_FPS, (W, H))
        for f in sorted(glob.glob(os.path.join(frames_dir, "*.png"))):
            wr.write(np.asarray(Image.open(f))[:, :, ::-1])
        wr.release()
        encoder = "cv2 MJPEG"
duration = n_frames / VIDEO_FPS
size_mb = os.path.getsize(clip) / 1e6
print(f"RESULT video: {clip} {duration:.1f} s ({n_frames} frames at {VIDEO_FPS} fps, {SIM_FPS:.0f} simulated frames per second: "
      f"{VIDEO_FPS / SIM_FPS:.2f} x simulated time), {size_mb:.1f} MB, {encoder}, encoded in {time.time() - t_enc:.0f} s", flush=True)

# poster: the first station view (or lift), under 300 kB
poster_idx = min(n_frames - 1, rec.marks.get("poster", rec.marks.get("lift", int(20 * SIM_FPS))) + int(2.5 * SIM_FPS))
poster = os.path.join(DEMO, "poster.jpg" if TAG == "full" else f"poster-{TAG}.jpg")
src = Image.open(os.path.join(frames_dir, f"{poster_idx:06d}.png")).convert("RGB")
for size, q in (((1920, 1080), 85), ((1920, 1080), 70), ((1280, 720), 85), ((1280, 720), 70), ((960, 540), 75)):
    src.resize(size, Image.LANCZOS).save(poster, quality=q, optimize=True)
    if os.path.getsize(poster) < 300_000:
        break
print(f"RESULT poster: {poster} from frame {poster_idx}, {os.path.getsize(poster) / 1000:.0f} kB", flush=True)

# highlight: the first three picks when the full cut is over 3 minutes
highlight = None
_pick_marks = sorted(v for k, v in rec.marks.items() if k.startswith("pick"))   # skipped picks leave no mark
if duration > 180 and len(_pick_marks) >= 3 and encoder.startswith("ffmpeg"):
    end_s = (_pick_marks[2] + int(1.5 * SIM_FPS)) / VIDEO_FPS
    highlight = os.path.join(DEMO, ("phone-sort-highlight.mp4" if TAG == "full" else f"phone-sort-highlight-{TAG}.mp4"))
    r = subprocess.run(["ffmpeg", "-y", "-v", "error", "-i", clip, "-t", f"{end_s:.2f}", "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "20",
                        "-movflags", "+faststart", highlight], capture_output=True, text=True)
    if r.returncode == 0:
        print(f"RESULT highlight: {highlight} {end_s:.1f} s, {os.path.getsize(highlight) / 1e6:.1f} MB (first three picks)", flush=True)
    else:
        highlight = None

numbers = {"clip": os.path.basename(clip), "recorded": time.strftime("%Y-%m-%d %H:%M"), "picks": len(results), "picks_ok": len(ok),
           "skipped": sum(1 for r in results if r.skipped), "unknown": unknown, "wrong_pad": wrong, "placed": placed,
           "detours": len(det_res), "detour_s": float(np.mean([r.detour_s for r in det_res])) if det_res else 0.0,
           "cycle_s": mean_cycle, "phones_per_hour": 3600 / mean_cycle if cyc else 0.0, "sim_s": sim_s, "wall_s": t_sort_wall,
           "real_time_factor": sim_s / t_sort_wall, "sim_fps": SIM_FPS, "sim_start_s": 0.0, "video_fps": VIDEO_FPS, "frames": n_frames,
           "duration_s": duration, "size_mb": size_mb, "encoder": encoder, "capture_mode": rec.mode, "duplicates": rec.dups,
           "n_phones": N_PHONES, "classifier": CLASSIFIER, "threshold": THRESHOLD, "eye": EYE, "target": TARGET, "hfov": HFOV,
           "highlight": os.path.basename(highlight) if highlight else None, "marks": rec.marks,
           "commit": GIT_SHA, "models": MODELS, "layout": f"reject-{len(ZONES) - (1 if G.REJECT_ZONE in ZONES else 0)}pads-cap{settings.max_stack}",
           "commit_note": "tree of this checkout when the recording started (git rev-parse --short HEAD); layout = pad layout profile"}
if SCN is not None:
    numbers.update(scenario=SCENARIO, seed=int(os.environ["SEED"]), scenario_line=SCN_LINE, scenario_summary=SCN_SUMM, subtitle=SUBTITLE)
with open(os.path.splitext(clip)[0] + ".json", "w") as f:
    json.dump(numbers, f, indent=1)
if highlight:
    with open(os.path.splitext(highlight)[0] + ".json", "w") as f:
        json.dump(dict(numbers, clip=os.path.basename(highlight)), f, indent=1)
if AUDITOR is not None:                        # the audit block and the sidecar, with the recording's frame marks
    from cell import run_audit as RA
    try:
        _run = os.path.splitext(os.path.basename(clip))[0]
        _st, _recs = AUDITOR.finish(_run, results, marks=rec.marks, video_fps=VIDEO_FPS, log_path=f"logs/demo-record-{TAG}.log")
        _rep = RA.audit_run(_st, _recs, AUDITOR.settings)
        os.makedirs(os.path.join(OUT, "logs"), exist_ok=True)
        RA.save_records(os.path.join(OUT, "logs", _run + ".audit-records.json"), _st, _recs)
        for _l in _rep.result_lines():
            print(_l, flush=True)
        print(f"RESULT audit sidecar: {_rep.write_sidecar(os.path.join(OUT, 'logs', _run + '.audit.json'))}", flush=True)
        RA.open_issues(_rep, dry_run=os.environ.get("AUDIT_ISSUES", "0") != "1")
    except Exception as _e:                    # never lose the video over the audit
        print(f"RESULT audit: failed: {type(_e).__name__}: {_e}", flush=True)
if os.environ.get("KEEP_FRAMES", "0") != "1":
    shutil.rmtree(frames_dir, ignore_errors=True)
print(f"RESULT numbers: {os.path.splitext(clip)[0] + '.json'}; frames {'kept' if os.environ.get('KEEP_FRAMES') == '1' else 'removed'}", flush=True)
print("RESULT done.", flush=True)
app.close()
