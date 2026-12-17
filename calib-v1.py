"""calib-v1: the cell's camera calibration routine proved on synthetic data.

Ground-truth transforms are chosen close to the cell's design (overhead D435
at (0, 0.457, 1.64) looking down, D405 60 mm from the flange looking along the
tool), flange poses come from cell.calibration.plan_calibration_poses using the
*design* values (as they would on the real cell), and the board is observed
two ways:
  1. corners projected with cv2.projectPoints plus Gaussian pixel noise, PnP;
  2. the page rendered with cv2.warpPerspective and run through detect_board.
Both calibrations are solved and compared with the ground truth. Nothing here
touches Isaac Sim; the sim owner swaps in rendered images for step 2 and the
real cell swaps in RealSense captures.

Run: python calib-v1.py 2>&1 | tee calib-v1.log | grep -E "RESULT|Error|Traceback"
Outputs: calib-v1-board.png (print at 100 %), calib-v1-poses.png,
calib-v1-poses.json (xArm-style pose lists), calib-v1-{overhead,wrist}-render.png.
"""
import json
import math
import os
import sys
import time

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from cell import calibration as C, geometry as G  # noqa: E402

OUT = os.path.splitext(os.path.basename(__file__))[0]
N_POSES = int(os.environ.get("POSES", 15))
NOISE_PX = float(os.environ.get("NOISE", 0.3))
SEEDS = int(os.environ.get("SEEDS", 20))
TARGET_MM, TARGET_DEG = 2.0, 0.2


def log(msg):
    print(msg, flush=True)


# --- ground truth, a little off the design values ----------------------------
spec = C.make_charuco_board()
K435, dist435 = C.camera_matrix_from_fov(*G.CAMERA_RES, G.D435_HFOV_DEG)
K405, dist405 = C.camera_matrix_from_fov(*G.CAMERA_RES, G.D405_HFOV_DEG)

T_base_cam_true = C.nominal_overhead_camera("cam1") @ C.transform(C.rot_x(1.2) @ C.rot_y(-0.8) @ C.rot_z(0.5), [0.004, -0.003, 0.006])
T_flange_board_true = C.nominal_board_on_flange(spec) @ C.transform(C.rot_z(3.0) @ C.rot_x(0.7), [0.002, -0.0015, 0.001])
T_flange_cam_true = C.nominal_wrist_camera() @ C.transform(C.rot_z(2.0) @ C.rot_x(1.0) @ C.rot_y(-0.6), [0.0005, 0.001, 0.012])
T_base_board_true = C.nominal_board_on_table(spec, (0.56, 0.02), 4.0)

log(spec.describe())
log(f"board page -> pixel homography fit rms {spec.H_fit_rms_px:.2f} px")
log(f"D435 K fx {K435[0, 0]:.1f} cx {K435[0, 2]:.1f}; D405 K fx {K405[0, 0]:.1f}")
log("truth overhead camera (xArm-style, mm deg): " + str([round(v, 2) for v in C.xarm_pose_from_matrix(T_base_cam_true)]))
log("truth wrist camera in flange (mm deg): " + str([round(v, 2) for v in C.xarm_pose_from_matrix(T_flange_cam_true)]))

# --- poses planned from the design values --------------------------------------
t0 = time.time()
poses_over = C.plan_calibration_poses("overhead", spec, K435, n=N_POSES)
poses_wrist = C.plan_calibration_poses("wrist", spec, K405, n=N_POSES)
log(f"planned {len(poses_over)} overhead and {len(poses_wrist)} wrist poses in {time.time() - t0:.2f} s; "
    f"rotation spread {C.rotation_spread_deg(poses_over):.0f} / {C.rotation_spread_deg(poses_wrist):.0f} deg")


def board_in_cam(kind, T_base_flange):
    if kind == "overhead":
        return C.invert(T_base_cam_true) @ T_base_flange @ T_flange_board_true
    return C.invert(T_base_flange @ T_flange_cam_true) @ T_base_board_true


# Keep only poses where the true (perturbed) geometry still shows the whole board.
for kind, poses, K in (("overhead", poses_over, K435), ("wrist", poses_wrist, K405)):
    keep = [T for T in poses if C.board_in_view(spec, board_in_cam(kind, T), K, G.CAMERA_RES)]
    if len(keep) != len(poses):
        log(f"{kind}: {len(poses) - len(keep)} planned poses lose the board under the true transforms; dropped")
    poses[:] = keep

obj = spec.corners_board()


def observe_projected(kind, poses, K, dist, rng, noise_px, flange_noise=None):
    """Board poses in the camera from projected + noisy corners; optionally
    perturb the reported flange poses too (mm, deg) to mimic arm repeatability."""
    Tcb, Tf_reported, obs = [], [], []
    ids = np.arange(len(obj))
    for Tf in poses:
        px, _ = C.project_board(spec, board_in_cam(kind, Tf), K)
        px = px + rng.normal(0.0, noise_px, px.shape)
        Tcb.append(C.board_pose_from_points(obj, px, K, dist)[0])
        obs.append((px, ids))
        if flange_noise:
            dmm, ddeg = flange_noise
            dR = cv2.Rodrigues(rng.normal(0, math.radians(ddeg), 3))[0]
            Tf_reported.append(Tf @ C.transform(dR, rng.normal(0, dmm / 1000.0, 3)))
        else:
            Tf_reported.append(Tf)
    return Tf_reported, Tcb, obs


def observe_rendered(kind, poses, K, dist, save_example=None):
    Tcb, used, dets, n_corners, pnp_err = [], [], [], [], []
    for i, Tf in enumerate(poses):
        T_true = board_in_cam(kind, Tf)
        img = C.render_board_view(spec, T_true, K, G.CAMERA_RES)
        det = C.detect_board(img, K, dist, spec)
        if not det.ok:
            log(f"  {kind} render {i}: board not detected ({len(det.ids)} corners, {det.marker_count} markers)")
            continue
        Tcb.append(det.T_cam_board)
        used.append(Tf)
        dets.append(det)
        n_corners.append(len(det.ids))
        pnp_err.append(C.pose_error(det.T_cam_board, T_true))
        if save_example is not None and i == 0:
            colour = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
            cv2.aruco.drawDetectedCornersCharuco(colour, det.corners.reshape(-1, 1, 2).astype(np.float32),
                                                 det.ids.reshape(-1, 1).astype(np.int32), (0, 0, 255))
            cv2.imwrite(save_example, colour)
    pnp_err = np.array(pnp_err) if pnp_err else np.zeros((0, 2))
    return used, Tcb, dets, n_corners, pnp_err


def errors(kind, r):
    if kind == "overhead":
        return C.pose_error(r.X, T_base_cam_true), C.pose_error(r.Y, T_flange_board_true)
    return C.pose_error(r.X, T_flange_cam_true), C.pose_error(r.Y, T_base_board_true)


def solve(kind, poses, Tcb, method="shah", obs=None, K=None, dist=None):
    """Closed-form solve; with `obs` also the reprojection refinement. Returns
    (result, camera error, board error) for the best available answer, plus
    the closed-form (result, camera error) for comparison."""
    r0 = C.solve_overhead_camera(poses, Tcb, method) if kind == "overhead" else C.solve_wrist_camera(poses, Tcb, method)
    ex0, ey0 = errors(kind, r0)
    if obs is None:
        return r0, ex0, ey0, r0, ex0
    r = C.refine_hand_eye(kind, poses, obs, spec, K, dist, r0.X, r0.Y)
    ex, ey = errors(kind, r)
    return r, ex, ey, r0, ex0


def fmt(e):
    return f"{e[0] * 1000:.2f} mm {e[1]:.3f} deg"


summary = {}
for kind, poses, K, dist, what in (("overhead", poses_over, K435, dist435, "D435 camera-to-base"),
                                   ("wrist", poses_wrist, K405, dist405, "D405 camera-to-flange")):
    log(f"\n=== {kind}: {what}, {len(poses)} poses ===")
    # 1. projected corners, several noise draws, main figure = mean and worst over seeds
    for noise, n_use, flange_noise, tag in ((NOISE_PX, len(poses), None, "main"),
                                             (NOISE_PX, min(8, len(poses)), None, "8 poses"),
                                             (1.0, len(poses), None, "1.0 px"),
                                             (NOISE_PX, len(poses), (0.05, 0.01), "flange noise 0.05 mm 0.01 deg")):
        errs_x, errs_y, errs_x0, reproj = [], [], [], []
        for seed in range(SEEDS):
            rng = np.random.default_rng(seed)
            Tf, Tcb, obs = observe_projected(kind, poses[:n_use], K, dist, rng, noise, flange_noise)
            r, ex, ey, r0, ex0 = solve(kind, Tf, Tcb, obs=obs, K=K, dist=dist)
            errs_x.append(ex)
            errs_y.append(ey)
            errs_x0.append(ex0)
            reproj.append(r.reproj_rms_px)
        ex, ey, ex0 = np.array(errs_x), np.array(errs_y), np.array(errs_x0)
        ok = ex[:, 0].max() * 1000 < TARGET_MM and ex[:, 1].max() < TARGET_DEG
        line = (f"RESULT {kind} {tag}: {n_use} poses, {noise} px noise, {SEEDS} draws: camera error mean "
                f"{ex[:, 0].mean() * 1000:.2f} mm {ex[:, 1].mean():.3f} deg, worst {ex[:, 0].max() * 1000:.2f} mm "
                f"{ex[:, 1].max():.3f} deg (closed form alone: mean {ex0[:, 0].mean() * 1000:.2f} mm {ex0[:, 1].mean():.3f} deg, "
                f"worst {ex0[:, 0].max() * 1000:.2f} mm {ex0[:, 1].max():.3f} deg); board error mean "
                f"{ey[:, 0].mean() * 1000:.2f} mm {ey[:, 1].mean():.3f} deg; reprojection rms {np.mean(reproj):.3f} px"
                + (f" [worst case {'within' if ok else 'OUTSIDE'} {TARGET_MM} mm / {TARGET_DEG} deg]" if tag == "main" else ""))
        log(line)
        if tag == "main":
            summary[kind] = dict(mean_mm=float(ex[:, 0].mean() * 1000), mean_deg=float(ex[:, 1].mean()),
                                 worst_mm=float(ex[:, 0].max() * 1000), worst_deg=float(ex[:, 1].max()))
    # method comparison on one draw
    rng = np.random.default_rng(0)
    Tf, Tcb, _ = observe_projected(kind, poses, K, dist, rng, NOISE_PX)
    parts = []
    for m in ("shah", "li", "tsai", "park", "horaud", "daniilidis"):
        try:
            r, ex, ey, _, _ = solve(kind, Tf, Tcb, m)
            parts.append(f"{m} {fmt(ex)}")
        except cv2.error as e:   # noqa: PERF203
            parts.append(f"{m} failed")
    log(f"RESULT {kind} methods (seed 0): " + "; ".join(parts))
    # 2. rendered images through the real detector
    t0 = time.time()
    used, Tcb_r, dets, n_corners, pnp_err = observe_rendered(kind, poses, K, dist, f"{OUT}-{kind}-render.png")
    if len(used) >= 3:
        r, ex, ey, r0, ex0 = solve(kind, used, Tcb_r, obs=dets, K=K, dist=dist)
        log(f"RESULT {kind} rendered: {len(used)}/{len(poses)} boards detected, {min(n_corners)}-{max(n_corners)} corners, "
            f"per-view PnP error mean {pnp_err[:, 0].mean() * 1000:.2f} mm {pnp_err[:, 1].mean():.3f} deg; "
            f"camera error {fmt(ex)} (closed form {fmt(ex0)}); board error {fmt(ey)}; reprojection rms "
            f"{r.reproj_rms_px:.3f} px ({time.time() - t0:.1f} s)")
        # Report the solved camera the way the arm program will consume it.
        log(f"  solved {what} (xArm-style, mm deg): " + str([round(v, 2) for v in C.xarm_pose_from_matrix(r.X)]))
    else:
        log(f"RESULT {kind} rendered: only {len(used)} boards detected, no solve")

# --- outputs --------------------------------------------------------------------
spec.save_png(f"{OUT}-board.png")
with open(f"{OUT}-poses.json", "w") as f:
    json.dump({
        "note": "T_base_flange as xArm SDK [x, y, z, roll, pitch, yaw] in mm and degrees, "
                "R = Rz(yaw) Ry(pitch) Rx(roll); planned from the design transforms, reach sphere only",
        "board": spec.describe(),
        "overhead_cam1": [[round(v, 3) for v in C.xarm_pose_from_matrix(T)] for T in poses_over],
        "wrist": [[round(v, 3) for v in C.xarm_pose_from_matrix(T)] for T in poses_wrist],
        "board_on_flange_nominal": [round(v, 3) for v in C.xarm_pose_from_matrix(C.nominal_board_on_flange(spec))],
        "board_on_table_nominal": [round(v, 3) for v in C.xarm_pose_from_matrix(C.nominal_board_on_table(spec))],
    }, f, indent=1)

try:
    from PIL import Image, ImageDraw

    S = 260  # px per metre
    W, H = int(2.8 * S), int(2.0 * S)
    im = Image.new("RGB", (W * 2, H), "white")
    dr = ImageDraw.Draw(im)

    def plan(x, y):
        return (W / 2 + x * S, H / 2 - y * S)

    def side(x, z):
        return (W + W / 2 + x * S, H - 20 - z * S)

    dr.text((10, 10), "plan (x right, y up)", fill="black")
    dr.text((W + 10, 10), "side (x right, z up)", fill="black")
    # table and reach
    dr.rectangle([plan(-G.TABLE_HALF_LENGTH, G.TABLE_HALF_SPAN), plan(G.TABLE_HALF_LENGTH, -G.TABLE_HALF_SPAN)], outline="grey")
    dr.line([plan(-G.TABLE_HALF_LENGTH, 0), plan(G.TABLE_HALF_LENGTH, 0)], fill="grey")
    dr.ellipse([plan(-G.ARM_REACH, G.ARM_REACH), plan(G.ARM_REACH, -G.ARM_REACH)], outline="lightgrey")
    dr.line([side(-G.TABLE_HALF_LENGTH, 0), side(G.TABLE_HALF_LENGTH, 0)], fill="grey")
    dr.ellipse([side(-0.03, 0.03), side(0.03, -0.03)], fill="black")
    for name, (x, y, z) in G.OVERHEAD_CAMERAS.items():
        dr.rectangle([plan(x - 0.045, y + 0.0125), plan(x + 0.045, y - 0.0125)], fill="blue")
        dr.rectangle([side(x - 0.045, z + 0.0125), side(x + 0.045, z - 0.0125)], fill="blue")
    bw, bh = spec.size_m
    c = T_base_board_true[:3, :3] @ spec.centre_board + T_base_board_true[:3, 3]
    dr.rectangle([plan(c[0] - bw / 2, c[1] + bh / 2), plan(c[0] + bw / 2, c[1] - bh / 2)], outline="green", width=2)
    for T in poses_over:   # board centre carried by the flange, with its normal
        p = T @ np.array([0, 0, 0.01, 1.0])
        nrm = T[:3, 2]
        dr.ellipse([plan(p[0] - 0.012, p[1] + 0.012), plan(p[0] + 0.012, p[1] - 0.012)], fill="red")
        dr.line([plan(p[0], p[1]), plan(p[0] + 0.1 * nrm[0], p[1] + 0.1 * nrm[1])], fill="red")
        dr.ellipse([side(p[0] - 0.012, p[2] + 0.012), side(p[0] + 0.012, p[2] - 0.012)], fill="red")
        dr.line([side(p[0], p[2]), side(p[0] + 0.1 * nrm[0], p[2] + 0.1 * nrm[2])], fill="red")
    for T in poses_wrist:  # wrist camera with its optical axis
        Tc = T @ C.nominal_wrist_camera()
        p, a = Tc[:3, 3], Tc[:3, 2]
        dr.ellipse([plan(p[0] - 0.012, p[1] + 0.012), plan(p[0] + 0.012, p[1] - 0.012)], fill="orange")
        dr.line([plan(p[0], p[1]), plan(p[0] + 0.1 * a[0], p[1] + 0.1 * a[1])], fill="orange")
        dr.ellipse([side(p[0] - 0.012, p[2] + 0.012), side(p[0] + 0.012, p[2] - 0.012)], fill="orange")
        dr.line([side(p[0], p[2]), side(p[0] + 0.1 * a[0], p[2] + 0.1 * a[2])], fill="orange")
    dr.text((10, H - 60), "blue D435s, red board-on-flange poses (overhead run), orange wrist camera poses, green board on table", fill="black")
    im.save(f"{OUT}-poses.png")
except Exception as e:  # noqa: BLE001
    log(f"figure skipped: {e}")

for kind in ("overhead", "wrist"):
    s = summary[kind]
    log(f"RESULT {kind} summary: camera error {s['mean_mm']:.2f} mm {s['mean_deg']:.3f} deg (mean of {SEEDS}), "
        f"worst {s['worst_mm']:.2f} mm {s['worst_deg']:.3f} deg")
log(f"RESULT opencv {cv2.__version__} numpy {np.__version__}; outputs {OUT}-board.png {OUT}-poses.png {OUT}-poses.json "
    f"{OUT}-overhead-render.png {OUT}-wrist-render.png")
