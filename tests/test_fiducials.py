"""cell.fiducials on synthetic frames (CPU only): the layout's promises, detection, the pose solve, the drift
thresholds, a missing tag, a tag under a phone, a tag that was moved, and the camera nudged 5 mm and 0.5 degrees."""
import math

import numpy as np
import pytest

from cell import calibration as C
from cell import fiducials as F
from cell import geometry as G

K = F.overhead_K(87.0)                    # the D455 pair
K_WRIST = F.overhead_K(G.D405_HFOV_DEG)
WRIST_H = 0.35


def nudged(T, dx_mm=0.0, dy_mm=0.0, tilt_deg=0.0, axis="y"):
    """The camera moved by (dx, dy) mm and tilted about its own axis (a knock to the pipe)."""
    out = T.copy()
    out[0, 3] += dx_mm / 1000.0
    out[1, 3] += dy_mm / 1000.0
    out[:3, :3] = T[:3, :3] @ (C.rot_y(tilt_deg) if axis == "y" else C.rot_x(tilt_deg))
    return out


def check(T_true, cam="cam1", T_nominal=None, **kw):
    img = F.render_frame(T_true, K, **kw)
    return F.check_frame(img, K, F.nominal_pose(cam) if T_nominal is None else T_nominal, cam)


# --- layout ----------------------------------------------------------------------------------------------------------
def test_ids_are_unique_36h11_codes():
    assert len(F.LAYOUT) == len(F.OVERHEAD_IDS) + len(F.WRIST_IDS) == 23
    assert max(F.LAYOUT) < 587                     # AprilTag 36h11 has 587 codes
    assert set(F.OVERHEAD_IDS).isdisjoint(F.WRIST_IDS)


def test_corner_order_is_top_left_clockwise_and_yaw_turns_it():
    t = F.Tag(0, 0.5, 0.2, 0.0, 0.1, "overhead")
    c = t.corners()
    assert np.allclose(c[0, :2], [0.45, 0.25]) and np.allclose(c[1, :2], [0.55, 0.25])      # top edge toward +y
    assert np.allclose(c[2, :2], [0.55, 0.15]) and np.allclose(c[3, :2], [0.45, 0.15])
    c90 = F.Tag(0, 0.5, 0.2, 90.0, 0.1, "overhead").corners()
    assert np.allclose(c90[0, :2], [0.45, 0.15])                                              # a quarter turn counter-clockwise


def test_every_overhead_tag_lies_beyond_the_arms_reach_and_clear_of_the_footprints():
    for i in F.OVERHEAD_IDS:
        t = F.LAYOUT[i]
        half = F.plate_size_m(t) / 2
        assert math.hypot(t.x, t.y) - half * math.sqrt(2) > G.ARM_REACH            # even the plate's corner is outside the reach circle
        assert max(abs(t.x), abs(t.y)) + half < G.TABLE_HALF_LENGTH                  # on the table
        assert abs(t.y) - half > 0.05                                                # not across the seam (the tables may shift)
    for i, t in F.LAYOUT.items():
        half = F.plate_size_m(t) / 2
        assert abs(t.x - G.PILE_CENTRE[0]) - half > G.PILE_SIZE / 2 or abs(t.y - G.PILE_CENTRE[1]) - half > G.PILE_SIZE / 2   # not on the pile patch
        assert math.hypot(t.x - G.STATION[0], t.y - G.STATION[1]) - half * math.sqrt(2) > 0.2      # not on the station box
    # the pads exactly: the tag plate's centre is at least half a pad diagonal plus its own half-diagonal from every pad centre
    for i, t in F.LAYOUT.items():
        half = F.plate_size_m(t) / 2
        for n, (x, y, _) in G.pad_layout().items():
            w, h = G.zone_size(n)
            assert math.hypot(t.x - x, t.y - y) > math.hypot(w, h) / 2 + half * math.sqrt(2) - 0.0, (i, n)


def test_each_overhead_camera_expects_seven_at_1_2_m_and_none_is_shared():
    assert F.OVERHEAD_Z == 1.2                                   # the layout is designed for it (issue #162); FIDUCIALS_CAMERA_Z overrides
    seen = {cam: F.expected_ids(F.nominal_pose(cam), K, G.CAMERA_RES, F.OVERHEAD_IDS) for cam in ("cam1", "cam2")}
    assert seen["cam1"] == [0, 1, 2, 6, 7, 8, 9] and seen["cam2"] == [3, 4, 5, 10, 11, 12, 13]
    assert not set(seen["cam1"]) & set(seen["cam2"])             # at 1.2 m the footprints (2.28 x 1.28 m) meet at the seam without overlapping
    assert F.nominal_pose("cam1")[2, 3] == 1.2 and F.nominal_pose("cam1", 1.64)[2, 3] == 1.64


def test_the_wrist_sees_a_tag_over_the_pile_and_over_an_outer_pad():
    px, py = G.PILE_CENTRE
    cam = np.array([px, py + 0.06, WRIST_H])                  # tool x along +y: the camera 60 mm out from the tool axis
    T = C.transform(C.rot_z(90.0) @ C.rot_x(180.0), cam)
    assert F.expected_ids(T, K_WRIST, G.CAMERA_RES, F.WRIST_IDS) == [16]
    x, y, _ = G.pad_layout()["google-3"]
    a = math.atan2(y, x)
    T = C.transform(C.rot_z(math.degrees(a)) @ C.rot_x(180.0), [x + 0.06 * math.cos(a), y + 0.06 * math.sin(a), WRIST_H])
    assert F.expected_ids(T, K_WRIST, G.CAMERA_RES, F.WRIST_IDS) == [19]


# --- images and detection ---------------------------------------------------------------------------------------------
def test_tag_plate_decodes_as_its_id():
    import cv2
    for i in (0, 7, 18):
        plate = F.tag_plate(i, 20)
        assert plate.shape == (200, 200)
        det = cv2.aruco.ArucoDetector(F.dictionary(), cv2.aruco.DetectorParameters())
        _, ids, _ = det.detectMarkers(cv2.copyMakeBorder(plate, 100, 100, 100, 100, cv2.BORDER_CONSTANT, value=200))
        assert ids is not None and int(ids.ravel()[0]) == i


def test_detect_finds_every_expected_tag_at_the_nominal_pose():
    for cam in ("cam1", "cam2"):
        T = F.nominal_pose(cam)
        det = F.detect_tags(F.render_frame(T, K), F.OVERHEAD_IDS)
        assert sorted(det) == F.expected_ids(T, K, G.CAMERA_RES, F.OVERHEAD_IDS)


def test_detect_ignores_ids_outside_the_requested_set():
    T = F.nominal_pose("cam1")
    img = F.render_frame(T, K)
    assert set(F.detect_tags(img, [0, 1])) <= {0, 1}


def test_pose_from_usd_matches_the_nominal_overhead_pose():
    M = np.eye(4)
    M[3, :3] = F.overhead_xyz("cam1")                     # a USD camera straight down: identity rotation, translation in the last row
    assert np.allclose(F.pose_from_usd(M), F.nominal_pose("cam1"))


# --- the check ---------------------------------------------------------------------------------------------------------
def test_nominal_frames_pass_within_a_millimetre_and_a_half():
    for cam in ("cam1", "cam2"):
        rep = check(F.nominal_pose(cam), cam)
        assert rep.status == "ok" and not rep.flagged
        assert len(rep.seen) == 7 and rep.missing == [] and rep.dropped == []
        assert rep.table_mm < 1.5 and rep.reproj_rms_px < 1.0


def test_a_solved_pose_is_the_rendered_pose():
    T = F.nominal_pose("cam1")
    T = nudged(T, 7.0, -4.0, 0.3, "x")
    rep = check(T, "cam1", T_nominal=F.nominal_pose("cam1"))
    assert np.linalg.norm(rep.T_table_cam[:3, 3] - T[:3, 3]) < 0.002
    assert C.rotation_angle_deg(rep.T_table_cam[:3, :3].T @ T[:3, :3]) < 0.1


def test_the_5_mm_and_half_a_degree_nudge_is_flagged():
    for cam in ("cam1", "cam2"):
        T = nudged(F.nominal_pose(cam), 5.0, 0.0, 0.5)
        rep = check(T, cam)
        assert rep.flagged and rep.status in ("drift", "refuse")
        assert rep.table_mm > F.DRIFT_MM
        assert rep.d_trans_mm == pytest.approx(5.0, abs=2.0) and rep.d_rot_deg == pytest.approx(0.5, abs=0.15)


def test_thresholds_one_mm_ok_four_mm_drift_twenty_mm_refuse():
    T0 = F.nominal_pose("cam2")
    assert check(nudged(T0, 1.0), "cam2").status == "ok"
    assert check(nudged(T0, 4.5), "cam2").status == "drift"
    r = check(nudged(T0, 0.0, 20.0), "cam2")
    assert r.status == "refuse" and r.table_mm > F.REFUSE_MM
    assert check(nudged(T0, 0.0, 0.0, 0.05), "cam2").status == "ok"       # 0.05 degree is 1.4 mm at 1.64 m: under the 3 mm flag
    assert check(nudged(T0, 0.0, 0.0, 0.2), "cam2").status == "drift"     # 0.2 degree is 5.7 mm


def test_pixel_noise_does_not_flag_a_good_camera():
    for seed in range(10):
        rep = check(F.nominal_pose("cam1"), "cam1", noise_px=0.3, seed=seed)
        assert rep.status == "ok", (seed, rep.line())


def test_two_missing_tags_still_solve_and_are_listed():
    T = F.nominal_pose("cam1")
    img = F.render_frame(T, K, ids=[i for i in F.LAYOUT if i not in (0, 9)])
    rep = F.check_frame(img, K, T, "cam1")
    assert rep.status == "ok" and rep.missing == [0, 9] and len(rep.seen) == 5


def test_fewer_than_three_tags_is_a_status_not_a_number_and_not_an_error():
    T = F.nominal_pose("cam1")
    img = F.render_frame(T, K, ids=[1, 2])
    rep = F.check_frame(img, K, T, "cam1")
    assert rep.status == "too_few_tags" and rep.flagged and math.isnan(rep.table_mm)
    blank = np.full((720, 1280, 3), 140, np.uint8)
    assert F.check_frame(blank, K, T, "cam1").status == "too_few_tags"


def test_a_tag_under_a_phone_is_missing_and_the_rest_still_pass():
    T = F.nominal_pose("cam2")
    img = F.render_frame(T, K, covered=[4])
    rep = F.check_frame(img, K, T, "cam2")
    assert 4 not in rep.seen and 4 in rep.missing and rep.status == "ok"
    # and a drifted camera is still caught with that tag covered
    img = F.render_frame(nudged(T, 6.0), K, covered=[4])
    assert F.check_frame(img, K, T, "cam2").flagged


def test_a_tag_that_was_moved_is_dropped_by_the_outlier_test_and_does_not_flag_the_camera():
    T = F.nominal_pose("cam1")
    moved = dict(F.LAYOUT)
    t = F.LAYOUT[2]
    moved[2] = F.Tag(2, t.x + 0.03, t.y, t.yaw_deg, t.size, t.role)             # a 30 mm shift of the sticker
    img = F.render_frame(T, K, ids=F.OVERHEAD_IDS, layout=moved)
    rep = F.check_frame(img, K, T, "cam1")
    assert rep.dropped == [2] and rep.status == "ok" and 2 in rep.seen


def test_wrist_check_with_one_tag_in_view():
    px, py = G.PILE_CENTRE
    T = C.transform(C.rot_z(90.0) @ C.rot_x(180.0), [px, py + 0.06, WRIST_H])
    img = F.render_frame(T, K_WRIST)
    rep = F.check_frame(img, K_WRIST, T, "wrist", ids=F.WRIST_IDS, min_tags=1, probe=(0.3, 0.15))
    assert rep.seen == [16] and rep.table_mm < 3.0          # one 50 mm tag: the solve's own floor is a couple of mm even on a clean render
    T_off = nudged(T, 0.0, 8.0)
    flagged = F.check_frame(F.render_frame(T_off, K_WRIST), K_WRIST, T, "wrist", ids=F.WRIST_IDS, min_tags=1, drift_mm=5.0, probe=(0.3, 0.15))
    assert flagged.flagged and flagged.table_mm > 5.0


def test_table_deviation_is_zero_for_equal_poses_and_scales_with_range():
    T = F.nominal_pose("cam1")
    assert F.table_deviation_mm(T, T, K)[0] == pytest.approx(0.0, abs=1e-6)
    mx, rms = F.table_deviation_mm(T, nudged(T, 5.0), K)
    assert mx == pytest.approx(5.0, abs=0.01) and rms == pytest.approx(5.0, abs=0.01)
    assert F.table_deviation_mm(T, nudged(T, 0.0, 0.0, 0.5), K)[0] == pytest.approx(1640 * math.tan(math.radians(0.5)), rel=0.3)


# --- the check over a run ----------------------------------------------------------------------------------------------
def test_run_check_schedule_totals_and_flag_lines():
    logged = []
    rc = F.RunCheck(K, every=3, log=logged.append)
    assert [rc.due() for _ in range(7)] == [True, False, False, True, False, False, True]
    rc.force = True
    assert rc.due() is True and rc.due() is False
    T = F.nominal_pose("cam1")
    rc.add("cam1", F.render_frame(T, K), T)
    rc.add("cam1", F.render_frame(T, K, covered=[0]), T)
    assert logged == []                                                   # nothing flagged, nothing printed
    rc.add("cam1", F.render_frame(nudged(T, 6.0), K), T)
    assert len(logged) == 1 and "RESULT fiducials flag" in logged[0]
    rc.add("cam2", F.render_frame(F.nominal_pose("cam2"), K), F.nominal_pose("cam2"))
    d = rc.as_dict()
    assert d["cam1"]["checks"] == 3 and d["cam1"]["flags"] == 1 and d["cam1"]["status"] == {"ok": 2, "drift": 1}
    assert d["cam1"]["seen_min"] == 6 and d["cam1"]["seen_max"] == 7 and d["cam1"]["missing_ids"] == [0]
    assert d["cam2"]["flags"] == 0 and d["cam2"]["worst_table_mm"] < 1.5
    lines = rc.summary_lines()
    assert len(lines) == 2 and lines[0].startswith("RESULT fiducials: h=1.20 m cam1: 3 checks")


# --- the fixture mask --------------------------------------------------------------------------------------------------
class _Det:
    def __init__(self, x, y, z_top):
        self.x, self.y, self.z_top = x, y, z_top


def test_mask_drops_a_flat_detection_on_a_plate_and_keeps_the_rest():
    keep = F.plate_mask()
    t = F.LAYOUT[0]
    assert not keep(_Det(t.x, t.y, 0.0))                       # the plate itself
    assert not keep(_Det(t.x + 0.06, t.y - 0.05, 0.001))       # a loose box centre, inside plate + margin
    assert keep(_Det(t.x + 0.15, t.y, 0.0))                    # beyond the margin: not this plate
    assert keep(_Det(0.0, 0.457, 0.0))                         # the pile patch: no tag there


def test_mask_keeps_a_phone_lying_on_a_plate():
    keep = F.plate_mask()
    t = F.LAYOUT[4]
    assert keep(_Det(t.x, t.y, 0.0075))                        # a 7.5 mm phone on the plate is still seen
    assert keep(_Det(t.x + 0.03, t.y, 0.012))


def test_mask_counts_its_drops_and_composes_with_the_pile_filter():
    seen = []
    keep = F.and_keep(lambda d: d.z_top < 0.10, F.plate_mask(on_drop=lambda d, i: seen.append(i)), None)
    t = F.LAYOUT[6]
    assert not keep(_Det(t.x, t.y, 0.0)) and seen == [6]
    assert not keep(_Det(0.0, 0.0, 0.2))                       # the pile filter still drops what it dropped
    assert keep(_Det(0.0, 0.0, 0.01))


def test_mask_respects_a_plate_yaw():
    lay = {0: F.Tag(0, 0.0, 0.0, 45.0, 0.1, "overhead")}
    assert F.on_plate(0.04, 0.04, lay, margin=0.0) is None     # an axis-aligned square would hold it; the turned one's corner is at 0.0707 on the diagonal
    assert F.on_plate(0.03, 0.03, lay, margin=0.0) == 0
    assert F.on_plate(0.0, 0.075, lay, margin=0.0) is None and F.on_plate(0.0, 0.065, {0: F.Tag(0, 0.0, 0.0, 0.0, 0.1, "overhead")}, margin=0.02) == 0


def test_the_mask_leaves_every_pad_and_the_pile_unmasked():
    for name, (x, y, _yaw) in G.pad_layout().items():
        assert F.on_plate(x, y) is None, name                    # no pad centre lies on a plate or its margin
    assert F.on_plate(*G.PILE_CENTRE) is None
