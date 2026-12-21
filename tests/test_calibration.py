"""Tests for cell/calibration.py: transform helpers, board detection on a
rendered image, and both synthetic hand-eye solves. Run in the Isaac venv:
    source ~/env_isaacsim/bin/activate && python -m pytest tests/test_calibration.py -q
"""
import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from cell import calibration as C, geometry as G  # noqa: E402

TARGET_MM, TARGET_DEG = 2.0, 0.2


@pytest.fixture(scope="module")
def spec():
    return C.make_charuco_board()


@pytest.fixture(scope="module")
def k435():
    return C.camera_matrix_from_fov(*G.CAMERA_RES, G.D435_HFOV_DEG)


@pytest.fixture(scope="module")
def k_overhead():
    """The overhead pair's intrinsics: the field of view of G.OVERHEAD_CAMERA_MODEL (issue #152; 87 deg at 1.2 m for a D455)."""
    return C.camera_matrix_from_fov(*G.CAMERA_RES, G.OVERHEAD_HFOV_DEG)


@pytest.fixture(scope="module")
def k405():
    return C.camera_matrix_from_fov(*G.CAMERA_RES, G.D405_HFOV_DEG)


# --- transforms -----------------------------------------------------------------

def test_invert_and_compose_round_trip():
    T = C.transform(C.rot_z(37) @ C.rot_x(-12), [0.3, -0.2, 1.1])
    assert np.allclose(C.compose(T, C.invert(T)), np.eye(4), atol=1e-12)
    assert np.allclose(C.invert(C.invert(T)), T, atol=1e-12)
    A, B, D = T, C.transform(C.rot_y(80), [0, 0, 1]), C.transform(None, [1, 2, 3])
    assert np.allclose(C.compose(A, B, D), A @ B @ D)


def test_rvec_tvec_round_trip():
    T = C.transform(C.rot_x(170) @ C.rot_y(20), [0.1, 0.2, 0.3])
    r, t = C.to_rvec_tvec(T)
    assert np.allclose(C.from_rvec_tvec(r, t), T, atol=1e-10)
    assert math.isclose(np.linalg.norm(r), math.radians(C.rotation_angle_deg(T[:3, :3])), rel_tol=1e-9)


def test_xarm_pose_convention_tool_down():
    # The SDK's usual tool-down pose: roll 180, pitch 0, yaw 0 -> flange z along -z, x along +x.
    T = C.matrix_from_xarm_pose([300, -50, 400, 180, 0, 0])
    assert np.allclose(T[:3, 3], [0.3, -0.05, 0.4])
    assert np.allclose(T[:3, 2], [0, 0, -1], atol=1e-12)
    assert np.allclose(T[:3, 0], [1, 0, 0], atol=1e-12)
    # yaw turns about the base z: R = Rz(yaw) Ry(pitch) Rx(roll)
    T = C.matrix_from_xarm_pose([0, 0, 0, 180, 0, 90])
    assert np.allclose(T[:3, 0], [0, 1, 0], atol=1e-12)
    assert np.allclose(T[:3, 2], [0, 0, -1], atol=1e-12)


@pytest.mark.parametrize("rpy", [(0, 0, 0), (180, 0, 0), (-170, 15, 95), (10, -80, 170), (45, 89.9, -30), (0, 90, 0)])
def test_xarm_pose_round_trip(rpy):
    pose = [123.4, -56.7, 890.1, *rpy]
    T = C.matrix_from_xarm_pose(pose)
    back = C.xarm_pose_from_matrix(T)
    T2 = C.matrix_from_xarm_pose(back)
    assert np.allclose(T2, T, atol=1e-9)            # the pose, not the angles, must round-trip
    assert np.allclose(back[:3], pose[:3])


def test_average_rotation_and_transform():
    base = C.rot_z(30) @ C.rot_x(10)
    Rs = [base @ C.rot_y(d) for d in (-2, -1, 0, 1, 2)]
    assert C.rotation_angle_deg(base.T @ C.average_rotation(Rs)) < 1e-6
    Ts = [C.transform(R, [i, 0, 0]) for i, R in enumerate(Rs)]
    assert np.allclose(C.average_transform(Ts)[:3, 3], [2, 0, 0])


def test_usd_from_cv_is_half_turn_about_x():
    assert np.allclose(C.T_USD_FROM_CV[:3, :3], C.rot_x(180))
    assert np.allclose(C.T_USD_FROM_CV @ C.T_USD_FROM_CV, np.eye(4))


def test_look_at_cv_points_z_at_target():
    T = C.look_at_cv([0.2, 0.1, 0.9], [0.5, 0.0, 0.0], roll_deg=33)
    d = np.array([0.5, 0.0, 0.0]) - T[:3, 3]
    assert np.allclose(T[:3, 2], d / np.linalg.norm(d))
    assert np.allclose(T[:3, :3] @ T[:3, :3].T, np.eye(3), atol=1e-12)
    assert np.linalg.det(T[:3, :3]) > 0


# --- intrinsics -------------------------------------------------------------------

def test_camera_matrix_from_fov(k435):
    K, dist = k435
    assert math.isclose(C.hfov_deg_from_camera_matrix(K, 1280), G.D435_HFOV_DEG, abs_tol=1e-9)
    assert K[0, 0] == K[1, 1] and K[0, 2] == 640 and K[1, 2] == 360
    assert np.all(dist == 0)
    # the sim's px/mm at the table agrees with the Phase 1 figure (0.56 px/mm at 1.64 m)
    assert math.isclose(K[0, 0] / 1.64 / 1000, 0.56, abs_tol=0.01)


def test_camera_matrix_from_realsense():
    K, dist = C.camera_matrix_from_realsense(dict(width=1280, height=720, fx=910.1, fy=909.8, ppx=641.2, ppy=358.7,
                                                  coeffs=[0.1, -0.2, 0.001, 0.002, 0.05], model="brown_conrady"))
    assert K[0, 0] == 910.1 and K[1, 1] == 909.8 and K[0, 2] == 641.2 and K[1, 2] == 358.7
    assert np.allclose(dist, [0.1, -0.2, 0.001, 0.002, 0.05])
    K, dist = C.camera_matrix_from_realsense(dict(fx=1, fy=1, ppx=0, ppy=0, coeffs=[0] * 5, model="inverse_brown_conrady"))
    assert np.all(dist == 0)
    with pytest.raises(ValueError):
        C.camera_matrix_from_realsense(dict(fx=1, fy=1, ppx=0, ppy=0, coeffs=[0.1, 0, 0, 0, 0], model="inverse_brown_conrady"))


# --- board and detection ---------------------------------------------------------

def test_board_fits_a3_and_page_fit(spec):
    w, h = spec.size_m
    assert w <= C.A3_M[0] and h <= C.A3_M[1]
    assert spec.image.dtype == np.uint8 and spec.image.shape == (3508, 4961)
    assert spec.H_fit_rms_px < 1.0
    assert spec.corners_board().shape == (54, 3)


def test_detect_board_on_flat_render(spec, k435):
    K, dist = k435
    # Camera 0.9 m in front of the printed face (the board's -z side), straight on.
    T_cam_board = C.transform(np.eye(3), [-spec.centre_board[0], -spec.centre_board[1], 0.9])
    img = C.render_board_view(spec, T_cam_board, K, G.CAMERA_RES)
    det = C.detect_board(img, K, dist, spec)
    assert det.ok and len(det.ids) == 54 and det.marker_count >= 30
    dt, dr = C.pose_error(det.T_cam_board, T_cam_board)
    # A fronto-parallel planar target has a weak tilt direction (the classic
    # planar PnP ambiguity); 0.1 to 0.2 deg from a single view is expected here.
    assert dt < 0.002 and dr < 0.3
    assert det.reproj_rms_px < 0.3


def test_detect_board_on_oblique_render(spec, k405):
    K, dist = k405
    T_board_cam = C.look_at_cv([0.12, -0.05, -0.45], spec.centre_board, up=(0, -1, 0), roll_deg=25)
    T_cam_board = C.invert(T_board_cam)
    assert C.board_in_view(spec, T_cam_board, K, G.CAMERA_RES)
    det = C.detect_board(C.render_board_view(spec, T_cam_board, K, G.CAMERA_RES), K, dist, spec)
    assert det.ok and len(det.ids) >= 50
    dt, dr = C.pose_error(det.T_cam_board, T_cam_board)
    assert dt < 0.002 and dr < 0.1


def test_detect_board_rejects_blank_and_mirrored(spec, k435):
    K, dist = k435
    blank = np.full((720, 1280), 120, np.uint8)
    assert not C.detect_board(blank, K, dist, spec).ok
    # Seen from behind the page (the board's +z side) the pattern is mirrored: no markers decode.
    T_cam_board = C.invert(C.look_at_cv([0.0, 0.0, 0.9], spec.centre_board, up=(0, -1, 0)))
    assert not C.detect_board(C.render_board_view(spec, T_cam_board, K, G.CAMERA_RES), K, dist, spec).ok
    assert not C.board_in_view(spec, T_cam_board, K, G.CAMERA_RES)


def test_nominal_boards_face_their_cameras(spec, k_overhead, k405):
    Tcb = C.invert(C.nominal_overhead_camera()) @ C.transform(np.eye(3), [0, 0.457, 0.7]) @ C.nominal_board_on_flange(spec)
    assert np.allclose(Tcb[:3, :3], np.eye(3), atol=1e-12) and Tcb[2, 3] > 0
    assert C.board_in_view(spec, Tcb, k_overhead[0], G.CAMERA_RES)
    Tf = C.matrix_from_xarm_pose([550, 0, 400, 180, 0, 0])
    Tcb = C.invert(Tf @ C.nominal_wrist_camera()) @ C.nominal_board_on_table(spec)
    assert np.allclose(Tcb[:3, :3], np.eye(3), atol=1e-12) and Tcb[2, 3] > 0
    assert C.board_in_view(spec, Tcb, k405[0], G.CAMERA_RES)


# --- pose planning ----------------------------------------------------------------

@pytest.mark.parametrize("kind", ["overhead", "wrist"])
def test_plan_calibration_poses(spec, k_overhead, k405, kind):
    K = (k_overhead if kind == "overhead" else k405)[0]
    poses = C.plan_calibration_poses(kind, spec, K, n=15)
    assert 12 <= len(poses) <= 15
    for T in poses:
        assert np.linalg.norm(T[:3, 3]) <= G.ARM_REACH
        assert T[2, 3] > 0.1
        assert np.allclose(T[:3, :3] @ T[:3, :3].T, np.eye(3), atol=1e-9)
    assert C.rotation_spread_deg(poses) > 30
    if kind == "overhead":
        Tcb = [C.invert(C.nominal_overhead_camera()) @ T @ C.nominal_board_on_flange(spec) for T in poses]
    else:
        Tcb = [C.invert(T @ C.nominal_wrist_camera()) @ C.nominal_board_on_table(spec) for T in poses]
    assert all(C.board_in_view(spec, T, K, G.CAMERA_RES) for T in Tcb)


# --- synthetic hand-eye solves ----------------------------------------------------

def _synthetic(kind, spec, K, dist, X_true, Y_true, noise_px, seed, n=15):
    poses = C.plan_calibration_poses(kind, spec, K, n=n)
    rng = np.random.default_rng(seed)
    obj = spec.corners_board()
    Tcb, dets, kept = [], [], []
    for Tf in poses:
        Tc = C.invert(X_true) @ Tf @ Y_true if kind == "overhead" else C.invert(Tf @ X_true) @ Y_true
        if not C.board_in_view(spec, Tc, K, G.CAMERA_RES):
            continue
        px, _ = C.project_board(spec, Tc, K)
        px = px + rng.normal(0, noise_px, px.shape)
        Tcb.append(C.board_pose_from_points(obj, px, K, dist)[0])
        dets.append((px, np.arange(len(obj))))
        kept.append(Tf)
    return kept, Tcb, dets


def test_solve_overhead_camera(spec, k_overhead):
    K, dist = k_overhead
    X_true = C.nominal_overhead_camera() @ C.transform(C.rot_x(1.2) @ C.rot_y(-0.8), [0.004, -0.003, 0.006])
    Y_true = C.nominal_board_on_flange(spec) @ C.transform(C.rot_z(3.0), [0.002, -0.0015, 0.001])
    poses, Tcb, dets = _synthetic("overhead", spec, K, dist, X_true, Y_true, 0.0, 0)
    exact = C.solve_overhead_camera(poses, Tcb)
    assert C.pose_error(exact.X, X_true)[0] < 1e-5 and C.pose_error(exact.X, X_true)[1] < 1e-4
    assert C.pose_error(exact.Y, Y_true)[0] < 1e-5
    worst = (0.0, 0.0)
    for seed in range(5):
        poses, Tcb, dets = _synthetic("overhead", spec, K, dist, X_true, Y_true, 0.3, seed)
        assert len(poses) >= 12
        r0 = C.solve_overhead_camera(poses, Tcb)
        r = C.refine_hand_eye("overhead", poses, dets, spec, K, dist, r0.X, r0.Y)
        dt, dr = C.pose_error(r.X, X_true)
        worst = (max(worst[0], dt), max(worst[1], dr))
        assert r.reproj_rms_px < 0.4
        assert C.pose_error(r0.X, X_true)[0] < 0.005          # closed form alone within 5 mm
    assert worst[0] * 1000 < TARGET_MM and worst[1] < TARGET_DEG


def test_solve_wrist_camera(spec, k405):
    K, dist = k405
    X_true = C.nominal_wrist_camera() @ C.transform(C.rot_z(2.0) @ C.rot_x(1.0), [0.0005, 0.001, 0.012])
    Y_true = C.nominal_board_on_table(spec, (0.56, 0.02), 4.0)
    poses, Tcb, dets = _synthetic("wrist", spec, K, dist, X_true, Y_true, 0.0, 0)
    exact = C.solve_wrist_camera(poses, Tcb)
    assert C.pose_error(exact.X, X_true)[0] < 1e-5 and C.pose_error(exact.X, X_true)[1] < 1e-4
    assert C.pose_error(exact.Y, Y_true)[0] < 1e-5
    worst = (0.0, 0.0)
    for seed in range(5):
        poses, Tcb, dets = _synthetic("wrist", spec, K, dist, X_true, Y_true, 0.3, seed)
        assert len(poses) >= 12
        r0 = C.solve_wrist_camera(poses, Tcb)
        r = C.refine_hand_eye("wrist", poses, dets, spec, K, dist, r0.X, r0.Y)
        dt, dr = C.pose_error(r.X, X_true)
        worst = (max(worst[0], dt), max(worst[1], dr))
        assert r.reproj_rms_px < 0.4
    assert worst[0] * 1000 < TARGET_MM and worst[1] < TARGET_DEG


def test_solve_methods_agree_without_noise(spec, k405):
    K, dist = k405
    X_true = C.nominal_wrist_camera() @ C.transform(C.rot_z(2.0), [0.0, 0.001, 0.012])
    Y_true = C.nominal_board_on_table(spec)
    poses, Tcb, _ = _synthetic("wrist", spec, K, dist, X_true, Y_true, 0.0, 0)
    for m in ("shah", "li", "tsai", "park", "horaud", "daniilidis"):
        r = C.solve_wrist_camera(poses, Tcb, m)
        dt, dr = C.pose_error(r.X, X_true)
        assert dt < 1e-4 and dr < 1e-3, m


def test_solve_rejects_bad_input(spec, k405):
    with pytest.raises(ValueError):
        C.solve_wrist_camera([np.eye(4)] * 3, [np.eye(4)] * 2)
    with pytest.raises(ValueError):
        C.solve_overhead_camera([np.eye(4)] * 2, [np.eye(4)] * 2)
    with pytest.raises(ValueError):
        C.solve_overhead_camera([np.eye(4)] * 3, [np.eye(4)] * 3, method="nope")


def test_rendered_end_to_end_wrist(spec, k405):
    """Render the page for every planned pose, detect, solve: the path the sim owner will drive."""
    K, dist = k405
    X_true = C.nominal_wrist_camera() @ C.transform(C.rot_z(2.0) @ C.rot_x(1.0), [0.0005, 0.001, 0.012])
    Y_true = C.nominal_board_on_table(spec, (0.56, 0.02), 4.0)
    poses, Tcb, dets = [], [], []
    for Tf in C.plan_calibration_poses("wrist", spec, K, n=12):
        Tc = C.invert(Tf @ X_true) @ Y_true
        det = C.detect_board(C.render_board_view(spec, Tc, K, G.CAMERA_RES), K, dist, spec)
        if det.ok:
            poses.append(Tf)
            Tcb.append(det.T_cam_board)
            dets.append(det)
    assert len(poses) >= 10
    r0 = C.solve_wrist_camera(poses, Tcb)
    r = C.refine_hand_eye("wrist", poses, dets, spec, K, dist, r0.X, r0.Y)
    for res in (r0, r):
        dt, dr = C.pose_error(res.X, X_true)
        assert dt * 1000 < TARGET_MM and dr < TARGET_DEG


# --- the table-frame solve without an arm (docs/camera-day.md section 7, calib-table-v1) ------
def test_solve_table_camera_on_rendered_placements(spec, k_overhead):
    """Boards rendered at five tape-measured places under a camera 1 mm and 0.3 deg off its
    design pose; the solve must find the camera within the day's acceptance from the renders."""
    K, dist = k_overhead
    X_true = C.nominal_overhead_camera("cam1") @ C.transform(C.rot_x(0.3) @ C.rot_z(0.2), [0.001, -0.001, 0.0005])
    places = [((0.0, 0.0), 0.0), ((0.5, 0.15), 0.0), ((-0.5, 0.15), 180.0), ((0.5, 0.75), 0.0), ((-0.5, 0.75), 180.0)]
    boards, dets = [], []
    for centre, yaw in places:
        Tb = C.nominal_board_on_table(spec, centre, yaw)
        det = C.detect_board(C.render_board_view(spec, C.invert(X_true) @ Tb, K, G.CAMERA_RES), K, dist, spec)
        assert det.ok and len(det.ids) >= 30, (centre, yaw)
        boards.append(Tb); dets.append(det)
    res = C.solve_table_camera(boards, dets, spec, K, dist)
    assert res.n_placements == 5 and len(res.per_placement_X) == 5
    for X in (res.X, res.X_refined):
        dt, dr = C.pose_error(X, X_true)
        assert dt * 1000 < TARGET_MM and dr < TARGET_DEG, (dt * 1000, dr)
    assert res.reproj_rms_px < 0.5 and res.reproj_rms_px <= res.reproj_rms_px_avg + 1e-9
    assert res.per_placement_t_mm.max() < 5.0 and res.per_placement_rot_deg.max() < 0.3
    # a placement seen by a second camera lands at the same place through both solved poses
    X2_true = C.nominal_overhead_camera("cam2")
    det2 = C.detect_board(C.render_board_view(spec, C.invert(X2_true) @ boards[0], K, G.CAMERA_RES), K, dist, spec)
    assert det2.ok
    via1 = res.X_refined @ dets[0].T_cam_board
    via2 = X2_true @ det2.T_cam_board
    dt, dr = C.pose_error(via1, via2)
    assert dt * 1000 < TARGET_MM and dr < TARGET_DEG


def test_solve_table_camera_rejects_bad_input(spec, k435):
    K, dist = k435
    with pytest.raises(ValueError):
        C.solve_table_camera([], [], spec, K, dist)
    Tb = C.nominal_board_on_table(spec, (0.5, 0.15), 0.0)
    det = C.detect_board(C.render_board_view(spec, C.invert(C.nominal_overhead_camera()) @ Tb, K, G.CAMERA_RES), K, dist, spec)
    with pytest.raises(ValueError):
        C.solve_table_camera([Tb, Tb], [det], spec, K, dist)


def test_detect_board_upsample_pass_maps_corners_back_exactly(spec, k435):
    """The small-marker pass (image enlarged twice) must give the same pose as the direct pass on
    a view both can read: the corner mapping back to the original pixels is the thing under test."""
    K, dist = k435
    T_cam_board = C.invert(C.nominal_overhead_camera("cam1")) @ C.nominal_board_on_table(spec, (0.3, 0.3), 0.0)
    img = C.render_board_view(spec, T_cam_board, K, G.CAMERA_RES)
    direct = C.detect_board(img, K, dist, spec, upsample_if_fewer=0)
    forced = C.detect_board(img, K, dist, spec, upsample_if_fewer=10 ** 6)      # always take the second pass
    assert direct.ok and forced.ok and len(forced.ids) >= len(direct.ids) - 2
    dt, dr = C.pose_error(forced.T_cam_board, direct.T_cam_board)
    assert dt * 1000 < 0.5 and dr < 0.15, (dt * 1000, dr)      # the planar tilt ambiguity moves with sub-pixel noise; the pixel check below is the mapping test
    dt, dr = C.pose_error(forced.T_cam_board, T_cam_board)
    assert dt * 1000 < 2.0 and dr < 0.2
    common = sorted(set(direct.ids) & set(forced.ids))
    a = np.array([direct.corners[list(direct.ids).index(i)] for i in common])
    b = np.array([forced.corners[list(forced.ids).index(i)] for i in common])
    assert np.abs(a - b).max() < 0.3          # same pixels, no half-pixel shift
