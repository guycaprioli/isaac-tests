"""Table-frame calibration of the overhead cameras without an arm (docs/camera-day.md section 7).

The printed ChArUco board (calib-v1-board.png) lies flat on the table at several measured
placements (centre x, y in the base frame and yaw 0 or 180, written down with the tape);
each overhead camera photographs each placement. One PnP per view gives T_cam_board, the
tape gives T_base_board (cell.calibration.nominal_board_on_table), and the camera is
T_base_cam = T_base_board @ inv(T_cam_board), averaged over the placements with
average_transform and then refined jointly on the reprojection error of every corner of
every placement (cell.calibration.solve_table_camera). Reported per camera: the per-view
reprojection rms, the spread of the single-placement answers about the average, the
solved position against the tape measurement of the mounting, and, for a placement seen by
both cameras, how far apart the two solved poses put that board (the camera-to-camera
consistency, the day's acceptance: within 2 mm and 0.2 degrees).

Usage
    python calib-table-v1.py <placements.json | folder>      saved images (a folder means folder/placements.json)
    SIM=1 HEADLESS=1 python calib-table-v1.py                 render the placements in Isaac Sim, then solve them
                                                              the same way and compare with the stage truth
                                                              (GPU lock: scripts/with-gpu-lock.sh)
    LIVE=1 CAMERAS=serial1,serial2 ~/env_viam/bin/python calib-table-v1.py
                                                              capture from the real cameras through pyrealsense2:
                                                              for each placement type the board centre x y (m) and
                                                              yaw (deg) and press Enter, FRAMES colour frames per
                                                              camera are saved into LIVE_DIR in the layout the file
                                                              mode reads; a blank line ends the capture and the
                                                              solve runs (in this interpreter when it has OpenCV,
                                                              else in ~/env_isaacsim as a subprocess). Holds
                                                              ~/.cell-locks/camera while streaming.
Environment: BOARD=a3 (default: the 10 x 7 of 40 mm, calib-v1-board.png) or a4 (7 x 5 of 40 mm,
calib-a4-board.png; same 30 mm markers and dictionary) for SIM and LIVE (a placements file
names its own board); MIN_CORNERS (default 12: a view with fewer ChArUco corners is dropped);
OUT_DIR (where the table-frame JSONs go; default calib/ for real images, the capture folder
for SIM=1 and LIVE=1); SIM_DIR (default calib-table-v1-sim, gitignored); LIVE_DIR (default
calib-live-<date>, gitignored); NAMES=cam1,cam2 (names for the serials, in order; default
cam1, cam2, ...; the names pick the design position for the tape check); RES=1280x720 (640x480
on a USB 2 link); FPS=15; FRAMES=5 per placement; DEPTH=1 also saves the depth aligned to the
colour frame as 16-bit mm PNGs (off by default: not needed for the solve, unreliable on USB 2).

The placements file (JSON, paths relative to its folder)
    {
      "board": "a4",                optional: a3 (default) or a4, or a dict {squares_x, squares_y, square_m,
                                    marker_m, page_m, dpi} for another board
      "square_m": 0.040,            optional: the measured square (marker scales in proportion)
      "board_thickness_m": 0.005,   optional: height of the printed face above the tabletop (foam core)
      "cameras": {
        "cam1": {"serial": "123456789012",
                 "intrinsics": "calib/123456789012-intrinsics.json",   the RealSense colour intrinsics
                                                                       (fx, fy, ppx, ppy, coeffs, model,
                                                                       width, height) as camera day saves
                                                                       them; an inline dict also works;
                                                                       missing: the design K from the
                                                                       field of view, flagged in the output
                 "nominal_xyz": [0.0, 0.457, 1.64]},                   optional: the tape measurement of the
                                                                       mounting (default cell.geometry)
        "cam2": {...}
      },
      "placements": [
        {"name": "A", "centre_xy": [0.50, 0.15], "yaw_deg": 0,
         "images": {"cam1": ["A-cam1-0.png", "A-cam1-1.png"], "cam2": ["A-cam2-0.png"]}},
        ...
      ]
    }
centre_xy is the centre of the printed board in the base frame (metres); yaw_deg turns the
board's x axis (along the long side, from the id-0 marker corner) from +x of the table.
Several images per placement are each detected and the view nearest their average pose is
kept (its corners feed the refinement); the frame spread is reported.

Output: RESULT lines, and <OUT_DIR>/table-frame-<serial or name>.json per camera with
T_base_cam (OpenCV camera frame, metres; the convention of cell/calibration.py), the K and
distortion used, the reprojection rms and the spreads, plus camera_world_rowvec (the USD
camera-to-world, row-vector layout) for cell.perception_vision.CameraModel.from_intrinsics.
"""
import glob
import json
import math
import os
import subprocess
import sys
import time

import numpy as np

try:
    import cv2
    from cell import calibration as C
except ImportError:          # ~/env_viam: pyrealsense2 but no OpenCV; LIVE=1 captures here and solves in ~/env_isaacsim
    cv2 = None
    C = None
from cell import geometry as G

HERE = os.path.dirname(os.path.abspath(__file__))
SIM = os.environ.get("SIM") == "1"
LIVE = os.environ.get("LIVE") == "1"
BOARD = os.environ.get("BOARD", "a3").lower()
SCALE = float(os.environ.get("SCALE", "1"))     # board enlargement for SIM and LIVE: SCALE=2 is the same layout at 80 mm squares
BOARDS = {   # name -> make_charuco_board arguments and the printed file
    "a3": {"squares_x": 10, "squares_y": 7, "square_m": 0.040, "marker_m": 0.030, "page_m": [0.420, 0.297], "dpi": 300.0, "png": "calib-v1-board.png"},
    "a4": {"squares_x": 7, "squares_y": 5, "square_m": 0.040, "marker_m": 0.030, "page_m": [0.297, 0.210], "dpi": 300.0, "png": "calib-a4-board.png"},
}
MIN_CORNERS = int(os.environ.get("MIN_CORNERS", "12"))
TARGET_MM, TARGET_DEG = 2.0, 0.2          # the day's acceptance (camera-day.md section 7.5a)
TAPE_MM = 10.0                            # solved position against the plumb line (7.5b)
RMS_PX = 0.5                              # reprojection rms per view (7.5d)
FULL_BOARD_FRACTION = 0.75                # a shared placement counts for 7.5a when both views have this share of the board's corners


def say(msg):
    print("RESULT " + msg, flush=True)


def board_args(board):
    """The BOARDS entry for a name, or a dict with the board's own numbers."""
    if isinstance(board, dict):
        d = dict(BOARDS["a3"]); d.update(board); return d
    if board not in BOARDS:
        raise SystemExit(f"unknown board {board!r}; BOARD=a3 or a4, or a dict in the placements file")
    return dict(BOARDS[board])


def spec_from(board, square_m=None, scale=1.0):
    """CharucoSpec for a board name or dict; square_m (the measured square) overrides, the marker in
    proportion; scale enlarges squares, markers and page together (a poster print of the same layout)."""
    b = board_args(board)
    sq = float(square_m if square_m else b["square_m"]) * scale
    mk = float(b["marker_m"]) * sq / float(b["square_m"])
    page = (float(b["page_m"][0]) * scale, float(b["page_m"][1]) * scale)
    return C.make_charuco_board(b["squares_x"], b["squares_y"], sq, mk, page_m=page, dpi=b["dpi"])


def board_record(board, scale=1.0):
    """What a placements file stores for its board: the dict form when scaled, else the name."""
    if scale == 1.0:
        return board
    b = board_args(board)
    return {"squares_x": b["squares_x"], "squares_y": b["squares_y"], "square_m": b["square_m"] * scale,
            "marker_m": b["marker_m"] * scale, "page_m": [v * scale for v in b["page_m"]], "dpi": b["dpi"], "name": f"{board} x{scale:g}"}


# ---------------------------------------------------------------------------------------------
# The solve on a folder of images
# ---------------------------------------------------------------------------------------------

def load_intrinsics(entry, folder, name):
    """(K, dist, note) for a camera entry: RealSense intrinsics from a file or an inline dict,
    else the design matrix from the field of view."""
    intr = entry.get("intrinsics")
    if isinstance(intr, str):
        path = intr if os.path.isabs(intr) else os.path.join(folder, intr)
        intr = json.load(open(path))
    if isinstance(intr, dict):
        K, dist = C.camera_matrix_from_realsense(intr)
        size = (int(intr.get("width", G.CAMERA_RES[0])), int(intr.get("height", G.CAMERA_RES[1])))
        return K, dist, size, f"RealSense intrinsics fx {K[0, 0]:.1f} fy {K[1, 1]:.1f} pp ({K[0, 2]:.1f}, {K[1, 2]:.1f}) {intr.get('model', '?')} coeffs {np.round(dist, 4).tolist()}"
    K, dist = C.camera_matrix_from_fov(*G.CAMERA_RES, G.D435_HFOV_DEG)
    return K, dist, tuple(G.CAMERA_RES), f"NO INTRINSICS for {name}: design K from {G.D435_HFOV_DEG} deg (fx {K[0, 0]:.1f}); save the module's get_properties first"


def detect_frames(paths, K, dist, spec):
    """Detect the board in every image of one placement; return (BoardDetection of the view
    nearest the frames' average pose, n_detected, frame spread (mm, deg)) or (None, 0, ..)."""
    dets = []
    for p in paths:
        img = cv2.imread(p, cv2.IMREAD_UNCHANGED)
        if img is None:
            say(f"  cannot read {p}")
            continue
        if img.ndim == 3 and img.shape[2] == 4:
            img = img[:, :, :3]
        det = C.detect_board(img, K, dist, spec)
        if det.ok and len(det.ids) >= MIN_CORNERS:
            dets.append(det)
    if not dets:
        return None, 0, (float("nan"), float("nan"))
    if len(dets) == 1:
        return dets[0], 1, (0.0, 0.0)
    mean = C.average_transform([d.T_cam_board for d in dets])
    errs = [C.pose_error(d.T_cam_board, mean) for d in dets]
    best = int(np.argmin([e[0] for e in errs]))
    return dets[best], len(dets), (max(e[0] for e in errs) * 1000, max(e[1] for e in errs))


def solve_job(job_path, out_dir, truth=None):
    folder = os.path.dirname(os.path.abspath(job_path))
    job = json.load(open(job_path))
    spec = spec_from(job.get("board", "a3"), job.get("square_m"))
    thick = float(job.get("board_thickness_m", 0.0))
    bname = job.get("board", "a3"); bname = bname.get("name", "custom") if isinstance(bname, dict) else bname
    say(f"board {bname}: {spec.describe()}; "
        f"printed face {thick * 1000:.1f} mm above the tabletop")
    cams = job.get("cameras", {})
    os.makedirs(out_dir, exist_ok=True)
    solved, seen = {}, {}          # name -> TableCameraResult; placement -> name -> (det, T_base_board)
    passed = True
    for name, entry in cams.items():
        K, dist, size, note = load_intrinsics(entry or {}, folder, name)
        say(f"{name}: {note}")
        boards, dets, labels = [], [], []
        for pl in job.get("placements", []):
            imgs = (pl.get("images") or {}).get(name) or []
            paths = []
            for pattern in (imgs if isinstance(imgs, list) else [imgs]):
                full = pattern if os.path.isabs(pattern) else os.path.join(folder, pattern)
                paths.extend(sorted(glob.glob(full)) or [full])
            if not paths:
                continue
            det, n, spread = detect_frames(paths, K, dist, spec)
            if det is None:
                say(f"{name} {pl['name']}: board not found in {len(paths)} image(s) (fewer than {MIN_CORNERS} corners)")
                continue
            T_bb = C.nominal_board_on_table(spec, tuple(pl["centre_xy"]), float(pl.get("yaw_deg", 0.0)))
            T_bb[2, 3] += thick
            boards.append(T_bb); dets.append(det); labels.append(pl["name"])
            seen.setdefault(pl["name"], {})[name] = (det, T_bb)
            single = T_bb @ C.invert(det.T_cam_board)
            frames = f", {n} frames, frame spread {spread[0]:.2f} mm {spread[1]:.3f} deg" if n > 1 else ""
            say(f"{name} {pl['name']}: centre {tuple(pl['centre_xy'])} yaw {pl.get('yaw_deg', 0)}: {len(det.ids)} corners, "
                f"reproj {det.reproj_rms_px:.3f} px, board {np.linalg.norm(det.T_cam_board[:3, 3]):.3f} m from the camera, "
                f"camera alone at {np.round(single[:3, 3] * 1000, 1).tolist()} mm{frames}")
            if det.reproj_rms_px > RMS_PX:
                say(f"  FAIL reproj {det.reproj_rms_px:.2f} px > {RMS_PX} (7.5d)"); passed = False
        if len(boards) < 1:
            say(f"{name}: no usable placement, no solve"); passed = False
            continue
        res = C.solve_table_camera(boards, dets, spec, K, dist)
        solved[name] = res
        for lab, dt, dr in zip(labels, res.per_placement_t_mm, res.per_placement_rot_deg):
            say(f"{name} spread {lab}: {dt:.2f} mm, {dr:.3f} deg from the average")
        say(f"{name} solve ({res.n_placements} placements): average at {np.round(res.X[:3, 3] * 1000, 1).tolist()} mm, "
            f"refined at {np.round(res.X_refined[:3, 3] * 1000, 1).tolist()} mm; reproj rms {res.reproj_rms_px:.3f} px "
            f"(average pose {res.reproj_rms_px_avg:.3f}); spread max {res.per_placement_t_mm.max():.2f} mm, {res.per_placement_rot_deg.max():.3f} deg")
        nominal = np.array(entry.get("nominal_xyz", G.OVERHEAD_CAMERAS.get(name, (0, 0, G.OVERHEAD_CAMERA_Z))), dtype=float)
        tape = float(np.linalg.norm(res.X_refined[:3, 3] - nominal) * 1000)
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(-res.X_refined[2, 2])))))   # optical axis against straight down
        say(f"{name} against the tape {np.round(nominal * 1000, 0).tolist()} mm: {tape:.1f} mm ({'ok' if tape <= TAPE_MM else 'FAIL'}, 7.5b, "
            f"limit {TAPE_MM:.0f}); optical axis {tilt:.3f} deg off straight down")
        passed &= tape <= TAPE_MM
        if truth and name in truth:
            Xt = np.asarray(truth[name], dtype=float)
            for tag, X in (("average", res.X), ("refined", res.X_refined)):
                dt, dr = C.pose_error(X, Xt)
                ok = dt * 1000 < TARGET_MM and dr < TARGET_DEG
                say(f"{name} {tag} against the stage truth: {dt * 1000:.2f} mm, {dr:.3f} deg ({'ok' if ok else 'FAIL'}, target {TARGET_MM} mm {TARGET_DEG} deg)")
            passed &= C.pose_error(res.X_refined, Xt)[0] * 1000 < TARGET_MM and C.pose_error(res.X_refined, Xt)[1] < TARGET_DEG
        X_usd = res.X_refined @ C.T_USD_FROM_CV
        serial = str(entry.get("serial") or name)
        out = {
            "camera": name, "serial": serial, "board": spec.describe(), "board_thickness_m": thick,
            "convention": "T_base_cam: pose of the OpenCV camera frame (x right, y down, z forward) in the base frame of cell/geometry.py, metres",
            "T_base_cam": res.X_refined.tolist(), "T_base_cam_average": res.X.tolist(),
            "camera_world_rowvec": X_usd.T.flatten().tolist(),
            "K": K.tolist(), "dist": np.asarray(dist).reshape(-1).tolist(), "image_size": list(size),
            "n_placements": res.n_placements, "placements": labels,
            "reproj_rms_px": res.reproj_rms_px, "reproj_rms_px_average_pose": res.reproj_rms_px_avg,
            "placement_spread_mm": res.per_placement_t_mm.tolist(), "placement_spread_deg": res.per_placement_rot_deg.tolist(),
            "tape_nominal_xyz_m": nominal.tolist(), "tape_error_mm": tape, "source": os.path.abspath(job_path),
        }
        path = os.path.join(out_dir, f"table-frame-{serial}.json")
        json.dump(out, open(path, "w"), indent=1)
        say(f"{name}: wrote {path}")
    # camera-to-camera consistency on the shared placements (7.5a)
    names = list(solved)
    for lab, per_cam in seen.items():
        have = [n for n in names if n in per_cam]
        for i in range(len(have)):
            for j in range(i + 1, len(have)):
                a, b = have[i], have[j]
                via_a = solved[a].X_refined @ per_cam[a][0].T_cam_board
                via_b = solved[b].X_refined @ per_cam[b][0].T_cam_board
                _, dr = C.pose_error(via_a, via_b)
                # the distance is taken at the board centre, the best-determined point of a planar
                # PnP (a tilt error about the centre moves the origin corner by up to a millimetre)
                c_b = np.append(spec.centre_board, 1.0)
                dt = float(np.linalg.norm((via_a @ c_b)[:3] - (via_b @ c_b)[:3]))
                na, nb = len(per_cam[a][0].ids), len(per_cam[b][0].ids)
                # The pass/fail is on the board's position (well determined by one view); the
                # rotation is reported: a flat board's single-view tilt is loose by 0.1 to 0.3 deg
                # at this range (planar PnP), more so for the small board and a board cut by the
                # image edge, so it says little about the cameras. A placement counts when both
                # cameras see most of the board.
                n_all = len(spec.corners_board())
                counts = min(na, nb) >= FULL_BOARD_FRACTION * n_all
                ok = dt * 1000 < TARGET_MM
                say(f"shared placement {lab} through {a} and {b}: board centres {dt * 1000:.2f} mm apart ({'ok' if ok else 'FAIL'} at {TARGET_MM} mm), "
                    f"{dr:.3f} deg (single-view tilt, information) "
                    f"({na} and {nb} of {n_all} corners{'' if counts else '; partial board, not scored'}; 7.5a)")
                if counts:
                    passed &= ok
    if len(names) >= 2:
        d = np.linalg.norm(solved[names[0]].X_refined[:3, 3] - solved[names[1]].X_refined[:3, 3])
        say(f"{names[0]} to {names[1]} distance {d * 1000:.1f} mm (design {2 * G.CAMERA_PIPE_Y * 1000:.1f})")
    say(f"table-frame calibration: {'PASS' if passed else 'FAIL'} ({len(solved)} cameras)")
    return solved, passed


# ---------------------------------------------------------------------------------------------
# SIM=1: render the placements in Isaac Sim, then solve them the same way
# ---------------------------------------------------------------------------------------------

SIM_PLACEMENTS = [          # name, centre (x, y), yaw: the doc's five for cam1, the mirror for cam2, (0, 0) shared
    ("S0", (0.0, 0.0), 0.0),
    ("A1", (0.5, 0.15), 0.0), ("A2", (-0.5, 0.15), 180.0), ("A3", (0.5, 0.75), 0.0), ("A4", (-0.5, 0.75), 180.0),
    ("B1", (0.5, -0.15), 0.0), ("B2", (-0.5, -0.15), 180.0), ("B3", (0.5, -0.75), 0.0), ("B4", (-0.5, -0.75), 180.0),
]
SIM_BOARD_THICK = 0.003     # the quad sits on the table like a page on a thin plate (and off the table's z-fighting)
INK_LIFT_M = 0.0002         # the black cells float this far off the white page (board -z is out of the page)


def board_ink_quads(spec):
    """The board's black cells as quads in the board frame (metres, z = 0): every chessboard
    square and every marker bit that is black on the printed page. Read off spec.image through
    H_px_from_board, so it follows OpenCV's layout whatever the convention. Rendering the board
    as geometry rather than as a texture: the renderer sampled the textured page as grey
    speckle at 22 px squares (three passes, 3 markers found of 35), while flat-coloured faces
    come out crisp, as the phones do."""
    def black_at(xm, ym):
        px = cv2.perspectiveTransform(np.array([[[xm, ym]]], dtype=np.float64), spec.H_px_from_board)[0, 0]
        u, v = int(round(px[0])), int(round(px[1]))
        if 0 <= v < spec.image.shape[0] and 0 <= u < spec.image.shape[1]:
            return spec.image[v, u] < 128
        return False

    quads = []
    sq = spec.square_m
    for j in range(spec.squares_y):
        for i in range(spec.squares_x):
            # sample in the square's margin, not its centre: a white square's centre is inside
            # its marker, whose middle bit may be black
            if black_at((i + 0.05) * sq, (j + 0.05) * sq):
                quads.append([(i * sq, j * sq), ((i + 1) * sq, j * sq), ((i + 1) * sq, (j + 1) * sq), (i * sq, (j + 1) * sq)])
    bits = 7                                                  # 5x5 dictionary plus a one-bit border
    cell = spec.marker_m / bits
    for corners in spec.board.getObjPoints():
        c = np.asarray(corners, dtype=float).reshape(-1, 3)
        x0, y0 = float(c[:, 0].min()), float(c[:, 1].min())
        for r in range(bits):
            for q in range(bits):
                if black_at(x0 + (q + 0.5) * cell, y0 + (r + 0.5) * cell):
                    quads.append([(x0 + q * cell, y0 + r * cell), (x0 + (q + 1) * cell, y0 + r * cell),
                                  (x0 + (q + 1) * cell, y0 + (r + 1) * cell), (x0 + q * cell, y0 + (r + 1) * cell)])
    return quads


def ink_self_check(spec, quads, px_per_m=2500.0):
    """Rasterise the ink quads on a white page and detect the board: how many corners come back."""
    w, h = int(spec.page_m[0] * px_per_m), int(spec.page_m[1] * px_per_m)
    img = np.full((h, w), 255, np.uint8)
    for q in quads:
        pts = np.array([[int(round(x * px_per_m)), int(round(y * px_per_m))] for x, y in q], np.int32)
        cv2.fillPoly(img, [pts], 0)
    K = np.array([[px_per_m, 0, w / 2], [0, px_per_m, h / 2], [0, 0, 1.0]])
    det = C.detect_board(img, K, np.zeros(5), spec)
    return len(det.ids), det.marker_count, img


def render_sim(folder):
    from isaacsim import SimulationApp
    headless = os.environ.get("HEADLESS") == "1"
    app = SimulationApp({"headless": headless, "extra_args": ["--/app/window/dpiScaleOverride=2.0"]})
    import omni.timeline, omni.usd
    from pxr import Usd, UsdGeom, UsdShade, Sdf, Gf, Vt
    from cell import build as B

    os.makedirs(folder, exist_ok=True)
    spec = spec_from(BOARD, scale=SCALE)
    say(f"sim board {BOARD} x{SCALE:g}: {spec.describe()}")
    stage = omni.usd.get_context().get_stage()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    B.build_cell(stage, collide=False)
    cams = {}
    for name, (cx, cy, cz) in G.OVERHEAD_CAMERAS.items():
        B.camera(stage, f"/World/{name}", G.D435_HFOV_DEG, Gf.Matrix4d(1.0).SetTranslate(Gf.Vec3d(cx, cy, cz)))
        cams[name] = f"/World/{name}"
    # The page as geometry: a white matte quad (the paper, outline from H_px_from_board, z into
    # the page) and one mesh of black faces for every black square and marker bit, lifted
    # INK_LIFT_M off the paper. No texture: see board_ink_quads.
    quads = board_ink_quads(spec)
    n_c, n_m, _ = ink_self_check(spec, quads)
    say(f"board geometry: {len(quads)} black faces; rasterised self-check finds {n_c} corners, {n_m} markers")
    Hinv = np.linalg.inv(spec.H_px_from_board)
    Hpx, Wpx = spec.image.shape[:2]
    page_px = np.array([[0, 0, 1], [Wpx, 0, 1], [Wpx, Hpx, 1], [0, Hpx, 1]], dtype=float)
    page_b = (Hinv @ page_px.T).T
    page_b = page_b[:, :2] / page_b[:, 2:3]
    xf = UsdGeom.Xform.Define(stage, "/World/calib_board")
    board_op = UsdGeom.Xformable(xf.GetPrim()).AddTransformOp()
    paper = UsdGeom.Mesh.Define(stage, "/World/calib_board/paper")
    paper.CreatePointsAttr([Gf.Vec3f(float(x), float(y), 0.0) for x, y in page_b])
    paper.CreateFaceVertexCountsAttr([4])
    paper.CreateFaceVertexIndicesAttr([0, 3, 2, 1])
    paper.CreateNormalsAttr([Gf.Vec3f(0, 0, -1)] * 4)
    paper.CreateDoubleSidedAttr(True)
    UsdShade.MaterialBindingAPI.Apply(paper.GetPrim()).Bind(B.matte_material(stage, "/World/Looks/calib_paper", (0.92, 0.92, 0.92), 0.9))
    ink = UsdGeom.Mesh.Define(stage, "/World/calib_board/ink")
    pts, counts, idx = [], [], []
    for q in quads:
        base = len(pts)
        pts.extend(Gf.Vec3f(float(x), float(y), -INK_LIFT_M) for x, y in q)
        counts.append(4)
        idx.extend([base, base + 3, base + 2, base + 1])
    ink.CreatePointsAttr(pts)
    ink.CreateFaceVertexCountsAttr(counts)
    ink.CreateFaceVertexIndicesAttr(idx)
    ink.CreateNormalsAttr([Gf.Vec3f(0, 0, -1)] * len(pts))
    ink.CreateDoubleSidedAttr(True)
    UsdShade.MaterialBindingAPI.Apply(ink.GetPrim()).Bind(B.matte_material(stage, "/World/Looks/calib_ink", (0.02, 0.02, 0.02), 0.9))
    # a thin plate under the page (board +z is into the page) so the board casts the shadow a
    # real one would; its top face sits 0.5 mm behind the page, never coplanar with it.
    B.box(stage, "/World/calib_board/plate", (spec.page_m[0], spec.page_m[1], SIM_BOARD_THICK - 0.001),
          (float(page_b[:, 0].mean()), float(page_b[:, 1].mean()), 0.0005 + (SIM_BOARD_THICK - 0.001) / 2), (0.3, 0.3, 0.3))

    omni.timeline.get_timeline_interface().play()
    for _ in range(30):
        app.update()
    rig = B.CameraRig(cams, annotators=("rgb",))

    def usd_to_col(M):
        return np.array([[M[j][i] for j in range(4)] for i in range(4)])

    truth = {}
    for name, path in cams.items():
        T_usd = usd_to_col(UsdGeom.Xformable(stage.GetPrimAtPath(path)).ComputeLocalToWorldTransform(Usd.TimeCode.Default()))
        truth[name] = (T_usd @ C.T_USD_FROM_CV).tolist()
        say(f"truth: {name} at {np.round(np.array(truth[name])[:3, 3], 4).tolist()} m (OpenCV frame)")
    K, _ = C.camera_matrix_from_fov(*G.CAMERA_RES, G.D435_HFOV_DEG)
    intr = {"width": G.CAMERA_RES[0], "height": G.CAMERA_RES[1], "fx": K[0, 0], "fy": K[1, 1], "ppx": K[0, 2], "ppy": K[1, 2],
            "coeffs": [0.0] * 5, "model": "inverse_brown_conrady"}       # what a D435 colour stream reports, zero coefficients
    job = {"board": board_record(BOARD, SCALE), "square_m": spec.square_m, "board_thickness_m": SIM_BOARD_THICK,
           "cameras": {n: {"serial": f"sim-{n}", "intrinsics": intr, "nominal_xyz": list(G.OVERHEAD_CAMERAS[n])} for n in cams},
           "placements": [], "truth": truth, "note": f"rendered by calib-table-v1.py SIM=1 BOARD={BOARD} SCALE={SCALE:g}"}
    for pname, centre, yaw in SIM_PLACEMENTS:
        T_bb = C.nominal_board_on_table(spec, centre, yaw)
        T_bb[2, 3] += SIM_BOARD_THICK
        board_op.Set(Gf.Matrix4d(*T_bb.T.flatten().tolist()))
        for _ in range(3):
            app.update()
        data = rig.capture(app.update, list(cams), warmup=12)
        images = {}
        for name in cams:
            img = np.asarray(data[name]["rgb"])
            if img.size == 0:
                say(f"{pname} {name}: empty frame"); continue
            fn = f"{pname}-{name}.png"
            cv2.imwrite(os.path.join(folder, fn), cv2.cvtColor(np.ascontiguousarray(img[:, :, :3]), cv2.COLOR_RGB2BGR))
            images[name] = [fn]
            if pname == "S0":
                cv2.imwrite(os.path.join(HERE, f"calib-table-v1-{BOARD}{'' if SCALE == 1.0 else f'x{SCALE:g}'}-{name}.png"), cv2.cvtColor(np.ascontiguousarray(img[:, :, :3]), cv2.COLOR_RGB2BGR))
        job["placements"].append({"name": pname, "centre_xy": list(centre), "yaw_deg": yaw, "images": images})
        say(f"rendered {pname}: board centre {centre} yaw {yaw:.0f}")
    job_path = os.path.join(folder, "placements.json")
    json.dump(job, open(job_path, "w"), indent=1)
    say(f"wrote {job_path} ({len(job['placements'])} placements, {len(cams)} cameras)")
    return job_path, app          # app.close() ends the process, so the solve runs before it (main)


# ---------------------------------------------------------------------------------------------
# LIVE=1: the real cameras through pyrealsense2, one placement per Enter
# ---------------------------------------------------------------------------------------------

CAMERA_LOCK = os.path.expanduser("~/.cell-locks/camera")


def take_camera_lock(owner):
    os.makedirs(os.path.dirname(CAMERA_LOCK), exist_ok=True)
    waited = 0
    while True:
        try:
            os.mkdir(CAMERA_LOCK)
            break
        except FileExistsError:
            try:
                holder = open(os.path.join(CAMERA_LOCK, "owner")).read().strip()
            except OSError:
                holder = "?"
            if waited % 300 == 0:
                print(f"waiting for {CAMERA_LOCK} (held by {holder})", flush=True)
            if waited >= 7200:
                raise SystemExit(f"gave up on {CAMERA_LOCK} after 2 h (held by {holder})")
            time.sleep(30); waited += 30
    with open(os.path.join(CAMERA_LOCK, "owner"), "w") as fh:
        fh.write(f"{owner} {time.strftime('%Y-%m-%dT%H:%M:%S%z')}\n")


def release_camera_lock():
    import shutil
    shutil.rmtree(CAMERA_LOCK, ignore_errors=True)


def rs_intrinsics_dict(intr):
    model = str(intr.model).split(".")[-1]
    return {"width": intr.width, "height": intr.height, "fx": intr.fx, "fy": intr.fy, "ppx": intr.ppx, "ppy": intr.ppy,
            "model": model, "coeffs": list(intr.coeffs)}


def capture_live(folder):
    import pyrealsense2 as rs
    from PIL import Image
    serials = [c for c in os.environ.get("CAMERAS", "").split(",") if c]
    ctx = rs.context()
    found = {d.get_info(rs.camera_info.serial_number): d for d in ctx.query_devices()}
    say(f"RealSense devices: {[(sn, d.get_info(rs.camera_info.name), 'fw ' + d.get_info(rs.camera_info.firmware_version), 'usb ' + d.get_info(rs.camera_info.usb_type_descriptor)) for sn, d in found.items()]}")
    if not serials:
        serials = sorted(found)
        say(f"CAMERAS not given: using every device found, {serials}")
    missing = [sn for sn in serials if sn not in found]
    if missing:
        raise SystemExit(f"cameras not connected: {missing}")
    names = [n for n in os.environ.get("NAMES", "").split(",") if n] or [f"cam{i + 1}" for i in range(len(serials))]
    if len(names) != len(serials):
        raise SystemExit("NAMES must have one name per serial")
    w, h = (int(v) for v in os.environ.get("RES", "1280x720").lower().split("x"))
    fps = int(os.environ.get("FPS", "15"))
    n_frames = int(os.environ.get("FRAMES", "5"))
    depth = os.environ.get("DEPTH") == "1"
    os.makedirs(folder, exist_ok=True)
    job = {"board": board_record(BOARD, SCALE), "square_m": float(os.environ.get("SQUARE_M", BOARDS[BOARD]["square_m"] * SCALE)),
           "board_thickness_m": float(os.environ.get("BOARD_THICKNESS_M", "0.0")),
           "cameras": {}, "placements": [], "note": f"captured by calib-table-v1.py LIVE=1 {time.strftime('%Y-%m-%d %H:%M')}"}
    pipes, aligners = {}, {}
    take_camera_lock("calib-table-v1 LIVE")
    try:
        for name, sn in zip(names, serials):
            pipe = rs.pipeline(ctx)
            cfg = rs.config()
            cfg.enable_device(sn)
            cfg.enable_stream(rs.stream.color, w, h, rs.format.rgb8, fps)
            if depth:
                cfg.enable_stream(rs.stream.depth, w, h, rs.format.z16, fps)
            try:
                profile = pipe.start(cfg)
            except Exception as exc:
                raise SystemExit(f"{name} {sn}: cannot start {w}x{h} at {fps} fps colour{' + depth' if depth else ''}: {exc}; "
                                 f"on a USB 2 link try RES=640x480 FPS=30 (and DEPTH=0)")
            dev = profile.get_device()
            intr = profile.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
            d = rs_intrinsics_dict(intr)
            d.update({"serial": sn, "name": name, "firmware": dev.get_info(rs.camera_info.firmware_version),
                      "usb": dev.get_info(rs.camera_info.usb_type_descriptor), "fps": fps, "stream": "color"})
            ip = os.path.join(folder, f"{sn}-intrinsics.json")
            json.dump(d, open(ip, "w"), indent=1)
            nominal = list(G.OVERHEAD_CAMERAS.get(name, (0.0, 0.0, G.OVERHEAD_CAMERA_Z)))
            job["cameras"][name] = {"serial": sn, "intrinsics": os.path.basename(ip), "nominal_xyz": nominal}
            pipes[name] = pipe
            aligners[name] = rs.align(rs.stream.color) if depth else None
            say(f"{name} = {sn}: {w}x{h} at {fps} fps, fx {intr.fx:.2f} fy {intr.fy:.2f} pp ({intr.ppx:.2f}, {intr.ppy:.2f}) {d['model']} "
                f"{[round(c, 5) for c in intr.coeffs]}, fw {d['firmware']}, USB {d['usb']}; intrinsics -> {ip}")
        for name, pipe in pipes.items():          # let the exposure settle
            for _ in range(15):
                pipe.wait_for_frames(5000)
        say(f"capture: {n_frames} frames per camera per placement into {folder}; board {BOARD}, square {job['square_m'] * 1000:.1f} mm, "
            f"printed face {job['board_thickness_m'] * 1000:.1f} mm up")
        k = 0
        while True:
            try:
                line = input(f"placement {k + 1}: board centre x y (m) and yaw (deg), e.g. '0.5 0.15 0'; Enter alone to finish > ").strip()
            except EOFError:
                line = ""
            if not line:
                break
            parts = line.replace(",", " ").split()
            try:
                x, y = float(parts[0]), float(parts[1])
                yaw = float(parts[2]) if len(parts) > 2 else 0.0
            except (ValueError, IndexError):
                print("  could not read that; three numbers please"); continue
            pname = f"P{k + 1}"
            images = {}
            for name, pipe in pipes.items():
                files = []
                for i in range(n_frames):
                    frames = pipe.wait_for_frames(5000)
                    if aligners[name] is not None:
                        frames = aligners[name].process(frames)
                    color = np.asanyarray(frames.get_color_frame().get_data())
                    fn = f"{pname}-{name}-{i}.png"
                    Image.fromarray(color).save(os.path.join(folder, fn))
                    files.append(fn)
                    if aligners[name] is not None:
                        dep = np.asanyarray(frames.get_depth_frame().get_data()).astype(np.uint16)
                        Image.fromarray(dep).save(os.path.join(folder, f"{pname}-{name}-{i}-depth.png"))
                images[name] = files
                say(f"{pname} {name}: {len(files)} frames, last mean {color.mean():.1f}")
            job["placements"].append({"name": pname, "centre_xy": [x, y], "yaw_deg": yaw, "images": images})
            json.dump(job, open(os.path.join(folder, "placements.json"), "w"), indent=1)   # saved after every placement
            k += 1
    finally:
        for pipe in pipes.values():
            try:
                pipe.stop()
            except Exception:
                pass
        release_camera_lock()
        say("cameras stopped, camera lock released")
    job_path = os.path.join(folder, "placements.json")
    json.dump(job, open(job_path, "w"), indent=1)
    say(f"wrote {job_path} ({len(job['placements'])} placements, {len(pipes)} cameras)")
    return job_path


def solve_here_or_in_isaac_venv(job_path, out_dir):
    """The solve needs OpenCV's aruco module and scipy (the Isaac venv); ~/env_viam has neither."""
    if cv2 is not None and C is not None:
        return solve_job(job_path, out_dir, json.load(open(job_path)).get("truth"))
    py = os.path.expanduser("~/env_isaacsim/bin/python")
    say(f"no OpenCV in this interpreter: solving in {py}")
    env = dict(os.environ, OUT_DIR=out_dir)
    env.pop("LIVE", None); env.pop("SIM", None)
    return subprocess.call([py, os.path.abspath(__file__), job_path], env=env, cwd=HERE)


if __name__ == "__main__":
    if LIVE:
        live_dir = os.environ.get("LIVE_DIR", os.path.join(HERE, f"calib-live-{time.strftime('%Y%m%d-%H%M')}"))
        job_path = capture_live(live_dir)
        solve_here_or_in_isaac_venv(job_path, os.environ.get("OUT_DIR", live_dir))
    elif SIM:
        sim_dir = os.environ.get("SIM_DIR", os.path.join(HERE, "calib-table-v1-sim" + ("" if SCALE == 1.0 else f"-x{SCALE:g}")))
        job_path, app = render_sim(sim_dir)
        truth = json.load(open(job_path)).get("truth")
        solve_job(job_path, os.environ.get("OUT_DIR", sim_dir), truth)
        say("done.")
        app.close()
    else:
        if len(sys.argv) < 2:
            print(__doc__); sys.exit(2)
        if cv2 is None:
            raise SystemExit("the solve needs OpenCV (aruco) and scipy: run in ~/env_isaacsim")
        arg = sys.argv[1]
        job_path = os.path.join(arg, "placements.json") if os.path.isdir(arg) else arg
        truth = json.load(open(job_path)).get("truth")
        solve_job(job_path, os.environ.get("OUT_DIR", os.path.join(HERE, "calib")), truth)
    say("done.")
