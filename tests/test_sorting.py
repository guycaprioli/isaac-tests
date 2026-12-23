"""cell.sorting on the fake arm and a scripted perception: the loop logic without a simulator."""
import math
import pytest
from functools import partial

import numpy as np

from cell.arm_fake import FakeArm
from cell.perception import Detection, Perception
from cell.sorting import (BRAND_THRESHOLD, SortSettings, brand_zone_of, model_zone_of, pick_and_place,
                          sort_pile, summarize)
from cell import geometry as G


class ScriptedPerception(Perception):
    """Hands out a fixed list; the n-th phone counts as placed in its zone once the
    arm has released the cup n times (the loop picks them in list order)."""
    def __init__(self, dets, zones, arm, zone_of=model_zone_of):
        self.dets, self.zones, self.arm, self.zone_of = dets, zones, arm, zone_of

    @property
    def placed(self):
        releases = sum(1 for c in self.arm.calls
                       if (c.get("name") if isinstance(c, dict) else c[0]) == "set_vacuum_gripper"
                       and not (c.get("on") if isinstance(c, dict) else c[1].get("on")))
        return {d.path for d in self.dets[:releases]}

    def find_phones(self):
        out = []
        for d in self.dets:
            if d.path in self.placed:
                zx, zy, _ = self.zones[self.zone_of(d)]
                out.append(Detection(d.path, d.model, zx, zy, d.z_top, d.z_centre, d.yaw_deg, d.face_up,
                                     brand=d.brand, brand_confidence=d.brand_confidence))
            else:
                out.append(d)
        return out

    def pick_order(self):
        order = super().pick_order()
        return [d for d in order if d.path not in self.placed]

    def classify(self, det):
        return det.model


def ready_fake():
    arm = FakeArm()
    arm.connect(); arm.motion_enable(True); arm.set_mode(0); arm.set_state(0)
    arm.object_under_cup = True
    return arm


def test_pick_and_place_sequence_on_fake_arm():
    arm = ready_fake()
    det = Detection("/World/phones/p0", "bravo", 0.5, -0.2, 0.008, 0.004, 30.0, True)
    zone = G.drop_zones()["bravo"]
    res = pick_and_place(arm, det, zone, 0.0, SortSettings())
    assert res.ok, res.note
    names = [c["name"] for c in arm.calls] if arm.calls and isinstance(arm.calls[0], dict) else [c[0] for c in arm.calls]
    assert names.count("set_position") == 6 and names.count("set_vacuum_gripper") == 2
    code, pose = arm.get_position()
    assert code == 0 and abs(pose[0] - zone[0] * 1000) < 1e-3 and abs(pose[2] - 150.0) < 1e-3


def test_sort_pile_places_every_phone_and_stacks():
    arm = ready_fake()
    zones = G.drop_zones()
    dets = [Detection(f"/World/phones/p{i}", m, 0.5 + 0.02 * i, -0.1 * i, 0.008, 0.004, 10.0 * i, True)
            for i, m in enumerate(("alpha", "alpha", "golf"))]
    per = ScriptedPerception(dets, zones, arm)
    stacks = {}
    results = sort_pile(arm, per, zones, SortSettings(), log=lambda m: None, stacks=stacks)
    assert len(results) == 3 and all(r.ok for r in results), [r.note for r in results]
    assert stacks == {"alpha": 2, "golf": 1}
    assert "3 of 3" in summarize(results)


def test_failed_grip_is_reported_not_placed():
    arm = ready_fake()
    arm.object_under_cup = False
    det = Detection("/World/phones/p0", "echo", 0.5, 0.0, 0.008, 0.004, 0.0, True)
    res = pick_and_place(arm, det, G.drop_zones()["echo"], 0.0, SortSettings())
    assert not res.ok and "no grip" in res.note


# --- brand zones and the unknown bin (PLAN-v2 area 1 step 2) ------------------
def _det(model, brand=None, conf=None):
    return Detection("/World/phones/p0", model, 0.5, 0.0, 0.008, 0.004, 0.0, True, brand=brand, brand_confidence=conf)


def test_brand_zone_of_confident_brand_goes_to_its_zone():
    assert brand_zone_of(_det("iphone_6", "apple", 0.97)) == "apple"
    assert brand_zone_of(_det("galaxy_s7", "samsung", None)) == "samsung"      # not scored (ground truth) counts as sure
    assert brand_zone_of(_det("pixel_3", "google", BRAND_THRESHOLD)) == "google"   # at the threshold is confident


def test_brand_zone_of_unsure_brand_goes_to_unknown():
    assert brand_zone_of(_det("iphone_6", "apple", 0.3)) == G.UNKNOWN_ZONE
    assert brand_zone_of(_det("iphone_6", "apple", 0.3), threshold=0.2) == "apple"
    assert brand_zone_of(_det("iphone_6", "apple", 0.95), threshold=0.99) == G.UNKNOWN_ZONE


def test_brand_zone_of_without_brand_uses_the_model_lookup():
    lookup = {"iphone_6": "apple", "moto_g": "motorola", "nokia_3310": "other"}
    assert brand_zone_of(_det("iphone_6"), lookup) == "apple"
    assert brand_zone_of(_det("moto_g"), lookup) == "motorola"
    assert brand_zone_of(_det("nokia_3310"), lookup) == "other"
    assert brand_zone_of(_det("iphone_6", ""), lookup) == "apple"             # an empty brand is no brand


def test_brand_zone_of_nothing_known_goes_to_unknown():
    assert brand_zone_of(_det("iphone_6")) == G.UNKNOWN_ZONE
    assert brand_zone_of(_det("iphone_6"), {"pixel_3": "google"}) == G.UNKNOWN_ZONE
    assert brand_zone_of(_det(None)) == G.UNKNOWN_ZONE


def test_brand_zone_of_brand_without_a_zone_lands_in_other():
    assert brand_zone_of(_det("lumia_920", "nokia", 0.99)) == "other"
    assert brand_zone_of(_det("lumia_920"), {"lumia_920": "nokia"}) == "other"


def test_every_brand_zone_of_answer_has_a_pad():
    zones = G.legacy_pad_layout()
    for brand in ("apple", "samsung", "google", "motorola", "other", "nokia", None):
        assert brand_zone_of(_det("m", brand, 0.9)) in zones
        assert brand_zone_of(_det("m", brand, 0.1)) in zones


def test_sort_pile_by_brand_stacks_per_brand_and_fills_the_unknown_bin():
    arm = ready_fake()
    zones = G.legacy_pad_layout()
    zone_of = partial(brand_zone_of, lookup={"hotel": "motorola"}, threshold=0.8)
    dets = [Detection(f"/World/phones/p{i}", m, 0.02 * i, 0.40 + 0.05 * i, 0.008, 0.004, 10.0 * i, True,
                      brand=b, brand_confidence=c)
            for i, (m, b, c) in enumerate((("iphone_6", "apple", 0.95), ("iphone_11", "apple", None),
                                            ("galaxy_s7", "samsung", 0.5), ("hotel", None, None)))]
    per = ScriptedPerception(dets, zones, arm, zone_of)
    stacks = {}
    results = sort_pile(arm, per, zones, SortSettings(), log=lambda m: None, stacks=stacks, zone_of=zone_of)
    assert len(results) == 4 and all(r.ok for r in results), [r.note for r in results]
    assert stacks == {"apple": 2, "unknown": 1, "motorola": 1}
    assert [r.zone for r in results] == ["apple", "apple", "unknown", "motorola"]
    assert [r.model for r in results] == ["iphone_6", "iphone_11", "galaxy_s7", "hotel"]
    # the unsure Samsung really went to the unknown pad, not the samsung one
    unknown_x, unknown_y, _ = zones["unknown"]
    landed = next(d for d in per.find_phones() if d.path == "/World/phones/p2")
    assert abs(landed.x - unknown_x) < 1e-9 and abs(landed.y - unknown_y) < 1e-9


def test_sort_pile_default_zone_of_is_the_model():
    arm = ready_fake()
    zones = G.drop_zones()
    dets = [Detection("/World/phones/p0", "bravo", 0.5, 0.0, 0.008, 0.004, 0.0, True, brand="apple", brand_confidence=0.99)]
    per = ScriptedPerception(dets, zones, arm)
    results = sort_pile(arm, per, zones, SortSettings(), log=lambda m: None)
    assert results[0].ok and results[0].zone == "bravo" and results[0].model == "bravo"


def test_pick_and_place_default_zone_name_is_the_model():
    arm = ready_fake()
    det = Detection("/World/phones/p0", "echo", 0.5, 0.0, 0.008, 0.004, 0.0, True)
    res = pick_and_place(arm, det, G.drop_zones()["echo"], 0.0, SortSettings())
    assert res.ok and res.zone == "echo"


# --- the under-view station detour (PLAN-v2 area 1 step 6) -----------------------
from cell.brand import fuse as _fuse  # noqa: E402
from cell.sorting import wants_station  # noqa: E402
import pytest  # noqa: E402

T = 0.826
SCREEN = [0.55, 0.25, 0.10, 0.05, 0.05]       # a face-up phone from above: apple-ish, not sure
BACK = [0.97, 0.01, 0.01, 0.005, 0.005]       # the station sees the logo


def _scored(path, model, probs, x=0.5, y=0.0):
    d = Detection(path, model, x, y, 0.008, 0.004, 20.0, True)
    d.brand_probs, d.brand_views = [list(probs)], ["cam1"]
    brand, conf, fused = _fuse(d.brand_probs, T)
    d.brand, d.brand_confidence = brand or G.BRAND_ZONES[int(max(range(5), key=lambda i: fused[i]))], conf
    return d


class FakeStation:
    """The station_view callback: records the pose it was given and adds one view."""
    def __init__(self, answer):
        self.answer, self.poses = answer, []

    def __call__(self, det, pose):
        self.poses.append(pose)
        det.brand_probs.append(list(self.answer)); det.brand_views.append("station")
        brand, conf, fused = _fuse(det.brand_probs, T)
        det.brand = brand or G.BRAND_ZONES[int(max(range(5), key=lambda i: fused[i]))]
        det.brand_confidence = conf
        return det


def test_wants_station_only_for_scored_unsure_detections():
    assert wants_station(_scored("/p", "m", SCREEN), T)
    assert not wants_station(_scored("/p", "m", BACK), T)
    assert not wants_station(Detection("/p", "m", 0.5, 0, 0.008, 0.004, 0, True, brand="apple"), T)   # ground truth


def test_station_detour_reroutes_an_unsure_phone_to_its_brand():
    arm = ready_fake()
    zones = G.legacy_pad_layout()
    zone_of = partial(brand_zone_of, threshold=T)
    det = _scored("/World/phones/p0", "iphone_6", SCREEN)
    assert zone_of(det) == G.UNKNOWN_ZONE                      # before the station it would go to unknown
    station = FakeStation(BACK)
    stacks = {k: 0 for k in zones}
    res = pick_and_place(arm, det, zones[zone_of(det)], 0.0, SortSettings(station=True, station_threshold=T),
                         zones=zones, stacks=stacks, zone_of=zone_of, station_view=station)
    assert res.ok, res.note
    assert res.station_used and res.detour_s > 0.0
    assert res.zone == "apple" and res.brand == "apple" and res.brand_confidence > T
    assert res.brand_views == "cam1+station"
    hx, hy, hz = G.station_hover()
    pose = station.poses[0]
    assert pose["x"] == pytest.approx(hx, abs=1e-6) and pose["y"] == pytest.approx(hy, abs=1e-6)
    assert pose["z_bottom"] == pytest.approx(hz - det.thickness, abs=1e-6) and pose["yaw_deg"] == 20.0
    code, pos = arm.get_position()
    assert code == 0 and abs(pos[0] - zones["apple"][0] * 1000) < 1e-3 and abs(pos[1] - zones["apple"][1] * 1000) < 1e-3


def test_station_detour_that_stays_unsure_goes_to_unknown():
    arm = ready_fake()
    zones = G.legacy_pad_layout()
    zone_of = partial(brand_zone_of, threshold=T)
    det = _scored("/World/phones/p0", "iphone_6", SCREEN)
    station = FakeStation([0.2, 0.2, 0.2, 0.2, 0.2])
    res = pick_and_place(arm, det, zones[G.UNKNOWN_ZONE], 0.0, SortSettings(station=True, station_threshold=T),
                         zones=zones, zone_of=zone_of, station_view=station)
    assert res.ok and res.station_used and res.zone == G.UNKNOWN_ZONE
    assert res.brand_confidence < T


def test_station_off_or_sure_phone_means_no_detour():
    zones = G.legacy_pad_layout()
    zone_of = partial(brand_zone_of, threshold=T)
    station = FakeStation(BACK)
    arm = ready_fake()
    res = pick_and_place(arm, _scored("/World/phones/p0", "iphone_6", SCREEN), zones[G.UNKNOWN_ZONE], 0.0,
                         SortSettings(station=False), zones=zones, zone_of=zone_of, station_view=station)
    assert res.ok and not res.station_used and res.detour_s == 0.0 and res.zone == G.UNKNOWN_ZONE
    arm = ready_fake()
    res = pick_and_place(arm, _scored("/World/phones/p0", "iphone_6", BACK), zones["apple"], 0.0,
                         SortSettings(station=True), zones=zones, zone_of=zone_of, station_view=station)
    assert res.ok and not res.station_used and res.zone == "apple"
    assert station.poses == []


def test_sort_pile_with_the_station_counts_detours_and_stacks_by_fused_brand():
    arm = ready_fake()
    zones = G.legacy_pad_layout()
    zone_of = partial(brand_zone_of, threshold=T)
    dets = [_scored("/World/phones/p0", "iphone_6", SCREEN, 0.0, 0.40),      # unsure -> station -> apple
            _scored("/World/phones/p1", "galaxy_s5", [0.01, 0.95, 0.02, 0.01, 0.01], 0.02, 0.45),   # sure, no detour
            _scored("/World/phones/p2", "pixel_3", SCREEN, 0.04, 0.50)]      # unsure -> station -> apple (the station's answer)
    per = ScriptedPerception(dets, zones, arm, zone_of)
    station = FakeStation(BACK)
    stacks = {}
    results = sort_pile(arm, per, zones, SortSettings(station=True, station_threshold=T), log=lambda m: None,
                        stacks=stacks, zone_of=zone_of, station_view=station)
    assert len(results) == 3 and all(r.ok for r in results), [r.note for r in results]
    assert [r.station_used for r in results] == [True, False, True]
    assert stacks == {"apple": 2, "samsung": 1}
    assert len(station.poses) == 2
    assert "station detours 2" in summarize(results)


def test_wants_station_any_view_rule_fires_on_one_unsure_view():
    det = _scored("/p", "m", [0.42, 0.2, 0.2, 0.1, 0.08])
    det.brand_probs.append([0.01, 0.01, 0.005, 0.005, 0.97]); det.brand_views.append("wrist")
    brand, conf, _ = _fuse(det.brand_probs, T, weights=[0.5, 0.5])
    det.brand, det.brand_confidence = brand, conf
    assert wants_station(det, T, "any_view")
    assert wants_station(det, T, "fused") == (conf < T)
    sure = _scored("/p", "m", BACK)
    sure.brand_probs.append(BACK); sure.brand_views.append("wrist")
    assert not wants_station(sure, T, "any_view")


def test_wrist_view_reroutes_the_pick_before_the_descend():
    arm = ready_fake()
    zones = G.legacy_pad_layout()
    zone_of = partial(brand_zone_of, threshold=T)
    det = _scored("/World/phones/p0", "galaxy_s5", SCREEN)

    def refine(d):                                   # the wrist sees the Samsung wordmark
        d.brand_probs.append([0.01, 0.97, 0.01, 0.005, 0.005]); d.brand_views.append("wrist")
        brand, conf, _ = _fuse(d.brand_probs, T)
        d.brand, d.brand_confidence = brand, conf
        return d

    res = pick_and_place(arm, det, zones[G.UNKNOWN_ZONE], 0.0, SortSettings(station=False), zones=zones,
                         zone_of=zone_of, refine=refine, station_view=FakeStation(BACK))
    assert res.ok and res.zone == "samsung" and res.brand == "samsung" and not res.station_used
    code, pos = arm.get_position()
    assert abs(pos[0] - zones["samsung"][0] * 1000) < 1e-3 and abs(pos[1] - zones["samsung"][1] * 1000) < 1e-3


# --- the wrist's say at the hover (PLAN-v2 area 3 step 3) -------------------------------
import copy  # noqa: E402
from cell.sorting import PhoneLedger  # noqa: E402


def _moves(arm):
    """The keyword arguments of every set_position call."""
    return [(c if isinstance(c, dict) else c[1]) for c in arm.calls if (c.get("name") if isinstance(c, dict) else c[0]) == "set_position"]


def _vacuum_on_calls(arm):
    return [c for c in arm.calls if (c.get("name") if isinstance(c, dict) else c[0]) == "set_vacuum_gripper"
            and (c.get("on") if isinstance(c, dict) else c[1].get("on"))]


def test_nothing_at_the_hover_reimages_once_then_skips():
    arm = ready_fake()
    det = Detection("cam1:box0", None, 0.5, 0.0, 0.008, 0.004, 0.0, None)
    looks = []

    def refine(d):
        looks.append(1)
        d.wrist_seen = False
        return d

    res = pick_and_place(arm, det, G.drop_zones()["alpha"], 0.0, SortSettings(), refine=refine)
    assert res.skipped and not res.ok and "no detection at the hover" in res.note
    assert len(looks) == 2                              # one look, one re-image
    assert not _vacuum_on_calls(arm)                    # no descend, no grip


def test_nothing_at_the_hover_then_seen_on_the_second_look_picks():
    arm = ready_fake()
    det = Detection("cam1:box0", None, 0.5, 0.0, 0.008, 0.004, 0.0, None)
    looks = []

    def refine(d):
        looks.append(1)
        d.wrist_seen = len(looks) > 1
        return d

    res = pick_and_place(arm, det, G.drop_zones()["alpha"], 0.0, SortSettings(), refine=refine)
    assert res.ok and not res.skipped and len(looks) == 2


def test_moved_phone_is_trusted_to_the_wrist_and_rehovered():
    arm = ready_fake()
    det = Detection("cam1:box0", None, 0.500, 0.000, 0.008, 0.004, 0.0, None)
    looks = []

    def refine(d):
        looks.append(1)
        if len(looks) == 1:                               # the wrist finds the phone 30 mm away
            d.wrist_shift_mm = 30.0
            d.x, d.y = 0.530, 0.000
        else:
            d.wrist_shift_mm = 1.0
        d.wrist_seen = True
        return d

    s = SortSettings()
    res = pick_and_place(arm, det, G.drop_zones()["alpha"], 0.0, s, refine=refine)
    assert res.ok and len(looks) == 2                     # a second look after the re-hover
    hovers = [m for m in _moves(arm) if abs(m["z"] - s.hover_mm) < 1e-6 and abs(m["x"] - 530.0) < 1e-6]
    assert hovers, "no re-hover over the wrist's centre"
    descends = [m for m in _moves(arm) if abs(m["z"] - (8.0 + s.approach_mm)) < 1e-6]
    assert descends and abs(descends[0]["x"] - 530.0) < 1e-6       # the descend goes to the wrist's centre


def test_small_wrist_shift_does_not_rehover():
    arm = ready_fake()
    det = Detection("cam1:box0", None, 0.500, 0.000, 0.008, 0.004, 0.0, None)
    looks = []

    def refine(d):
        looks.append(1)
        d.wrist_seen, d.wrist_shift_mm = True, 8.0
        return d

    res = pick_and_place(arm, det, G.drop_zones()["alpha"], 0.0, SortSettings(), refine=refine)
    assert res.ok and len(looks) == 1


def test_wrist_covered_skips_without_a_descend():
    arm = ready_fake()
    det = Detection("cam1:box0", None, 0.5, 0.0, 0.008, 0.004, 0.0, None)

    def refine(d):
        d.wrist_seen, d.covered = True, True
        return d

    res = pick_and_place(arm, det, G.drop_zones()["alpha"], 0.0, SortSettings(), refine=refine)
    assert res.skipped and "covered" in res.note and not _vacuum_on_calls(arm)


def test_old_style_refine_without_wrist_flags_still_picks():
    arm = ready_fake()
    det = Detection("/World/phones/p0", "alpha", 0.5, 0.0, 0.008, 0.004, 0.0, True)
    res = pick_and_place(arm, det, G.drop_zones()["alpha"], 0.0, SortSettings(), refine=lambda d: d)
    assert res.ok and not res.skipped


def test_sort_pile_holds_a_wrist_covered_phone_until_the_pile_changes():
    arm = ready_fake()
    zones = G.drop_zones()
    # p0 lies higher so it is tried first; ScriptedPerception marks phones placed in list order,
    # so p1 (released first) comes first in the list.
    p1 = Detection("/World/phones/p1", "alpha", 0.60, 0.00, 0.008, 0.004, 0.0, True)
    p0 = Detection("/World/phones/p0", "golf", 0.50, 0.00, 0.016, 0.012, 0.0, True)
    per = ScriptedPerception([p1, p0], zones, arm)
    tries = []

    def refine(d):
        d = copy.copy(d)                                  # a live perception hands out fresh records each frame
        tries.append(d.path)
        d.wrist_seen = True
        d.covered = d.path == "/World/phones/p0" and tries.count("/World/phones/p0") == 1   # covered on the first look only
        return d

    results = sort_pile(arm, per, zones, SortSettings(), log=lambda m: None, refine=refine)
    assert [(r.path, r.skipped, r.ok) for r in results] == [("/World/phones/p0", True, False), ("/World/phones/p1", False, True),
                                                            ("/World/phones/p0", False, True)]
    assert "2 of 2 picks succeeded" in summarize(results) and "1 skipped" in summarize(results)


def test_wrist_covered_skips_do_not_use_up_the_phone_s_tries():
    arm = ready_fake()
    zones = G.drop_zones()
    p2 = Detection("/World/phones/p2", "alpha", 0.70, 0.00, 0.008, 0.004, 0.0, True)
    p1 = Detection("/World/phones/p1", "alpha", 0.60, 0.00, 0.008, 0.004, 0.0, True)
    p0 = Detection("/World/phones/p0", "golf", 0.50, 0.00, 0.016, 0.012, 0.0, True)
    per = ScriptedPerception([p2, p1, p0], zones, arm)
    looks = []

    def refine(d):
        d = copy.copy(d)
        looks.append(d.path)
        d.wrist_seen = True
        d.covered = d.path == "/World/phones/p0" and looks.count("/World/phones/p0") <= 2   # covered on two looks, free on the third
        return d

    results = sort_pile(arm, per, zones, SortSettings(max_misses=2), log=lambda m: None, refine=refine)
    assert [r.path for r in results if r.ok] == ["/World/phones/p2", "/World/phones/p1", "/World/phones/p0"]
    assert sum(1 for r in results if r.skipped) == 2


def test_sort_pile_drops_a_phone_never_seen_at_the_hover_after_max_misses():
    arm = ready_fake()
    zones = G.drop_zones()
    p1 = Detection("/World/phones/p1", "alpha", 0.60, 0.00, 0.008, 0.004, 0.0, True)
    p0 = Detection("/World/phones/p0", "golf", 0.50, 0.00, 0.016, 0.012, 0.0, True)
    per = ScriptedPerception([p1, p0], zones, arm)

    def refine(d):
        d.wrist_seen = d.path != "/World/phones/p0"
        return d

    results = sort_pile(arm, per, zones, SortSettings(max_misses=2), log=lambda m: None, refine=refine)
    skips = [r for r in results if r.skipped]
    assert len(skips) == 2 and all(r.path == "/World/phones/p0" for r in skips)
    assert [r.path for r in results if r.ok] == ["/World/phones/p1"]
    assert "1 of 1 picks succeeded" in summarize(results)


def test_phone_ledger_by_position_follows_detections_numbered_per_frame():
    led = PhoneLedger(match_mm=25.0)
    a = Detection("cam1:box3", None, 0.500, 0.100, 0.008, 0.004, 0.0, None)
    led.miss(a)
    same_phone_next_frame = Detection("cam1:box1", None, 0.504, 0.097, 0.009, 0.005, 0.0, None)
    other_phone_on_top = Detection("cam1:box2", None, 0.505, 0.100, 0.016, 0.012, 0.0, None)
    far = Detection("cam1:box0", None, 0.560, 0.100, 0.008, 0.004, 0.0, None)
    assert led.misses(same_phone_next_frame) == 1
    assert led.misses(other_phone_on_top) == 0           # 8 mm higher: a different phone
    assert led.misses(far) == 0
    led.hold(same_phone_next_frame, n_ok=3)
    assert led.held(a, 3) and not led.held(a, 4)


def test_phone_ledger_by_path_is_the_default():
    led = PhoneLedger()
    a = Detection("/World/phones/p0", None, 0.5, 0.1, 0.008, 0.004, 0.0, None)
    b = Detection("/World/phones/p1", None, 0.5, 0.1, 0.008, 0.004, 0.0, None)   # same place, other path
    led.miss(a)
    assert led.misses(a) == 1 and led.misses(b) == 0


def test_identify_hook_maps_the_held_prim_to_a_detection():
    arm = ready_fake()
    zones = G.drop_zones()
    # The arm reports holding a stage path; the detection is numbered per frame.
    arm.gripped_object = lambda: "/World/phones/p0" if arm.vacuum_on else None   # the cup lets go when the vacuum goes off (issue #73 reads it back)
    det = Detection("cam1:box0", "alpha", 0.5, 0.0, 0.008, 0.004, 0.0, True)
    calls = []

    def identify(held, current, intended):
        calls.append(held)
        return intended if held == "/World/phones/p0" else None

    class One(Perception):
        def find_phones(self):                              # the phone is gone from the view once released
            released = any((c.get("name") if isinstance(c, dict) else c[0]) == "set_vacuum_gripper"
                           and not (c.get("on") if isinstance(c, dict) else c[1].get("on")) for c in arm.calls)
            return [] if released else [det]

        def classify(self, d):
            return d.model

    results = sort_pile(arm, One(), zones, SortSettings(max_picks=1), log=lambda m: None, identify=identify)
    assert calls == ["/World/phones/p0"] * len(calls) and calls
    assert results[0].ok and results[0].path == "cam1:box0"


def test_park_after_a_skip_moves_the_arm_clear_of_the_pile():
    arm = ready_fake()
    det = Detection("cam1:box0", None, 0.5, 0.0, 0.008, 0.004, 0.0, None)

    class One(Perception):
        def find_phones(self):
            return [det]

        def classify(self, d):
            return "alpha"

    def refine(d):
        d = copy.copy(d)
        d.wrist_seen, d.covered = True, True
        return d

    s = SortSettings(max_picks=1, park_mm=(-286.0, -165.0, 350.0))
    results = sort_pile(arm, One(), G.drop_zones(), s, log=lambda m: None, refine=refine)
    assert results and results[0].skipped
    code, pos = arm.get_position()
    assert code == 0 and abs(pos[0] + 286.0) < 1e-3 and abs(pos[1] + 165.0) < 1e-3 and abs(pos[2] - 350.0) < 1e-3


def test_loop_looks_again_before_giving_up_when_asked():
    arm = ready_fake()
    zones = G.drop_zones()
    det = Detection("cam1:box0", "alpha", 0.5, 0.0, 0.008, 0.004, 0.0, True)
    frames = []

    class Flaky(Perception):
        """Misses the phone on every other frame, as a detector can."""
        def find_phones(self):
            frames.append(1)
            released = any((c.get("name") if isinstance(c, dict) else c[0]) == "set_vacuum_gripper"
                           and not (c.get("on") if isinstance(c, dict) else c[1].get("on")) for c in arm.calls)
            return [] if released or len(frames) % 2 == 1 else [det]

        def classify(self, d):
            return d.model

    results = sort_pile(arm, Flaky(), zones, SortSettings(final_looks=2, max_picks=1), log=lambda m: None)
    assert len(results) == 1 and results[0].ok
    frames.clear()
    arm = ready_fake()
    results = sort_pile(arm, Flaky(), zones, SortSettings(final_looks=1, max_picks=1), log=lambda m: None)
    assert results == []


# ----- area 4: the set-down yaw choice -------------------------------------------------------
from cell.sorting import place_yaw_for, wrap_deg


class IKArm(FakeArm):
    """A fake arm with a scripted controller IK: yaw -> joints (the fake keeps its own joints)."""
    def __init__(self, solutions, joints):
        super().__init__()
        self.connect(); self.motion_enable(True); self.set_mode(0); self.set_state(0)
        self.solutions, self._angles = solutions, list(joints)

    def inverse_kinematics(self, x, y, z, roll, pitch, yaw):
        key = round(wrap_deg(yaw))
        return (0, list(self.solutions[key])) if key in self.solutions else (12, None)


def test_place_yaw_for_without_ik_turns_the_wrist_at_most_a_quarter():
    arm = ready_fake()
    arm.set_position(x=500, y=0, z=150, roll=180, pitch=0, yaw=170, wait=True)
    s = SortSettings()
    assert place_yaw_for(arm, 600, 0, -10, s) == 170.0          # -10 is half a turn away; 170 is where the tool is
    assert place_yaw_for(arm, 600, 0, 160, s) == 160.0       # 10 deg away; its twin -20 is 170 away
    assert place_yaw_for(arm, 600, 0, 20, s) == -160.0       # 20 is 150 from the tool, -160 is 30
    s.place_yaw_choice = False
    assert place_yaw_for(arm, 600, 0, -10, s) == -10.0


def test_place_yaw_for_prefers_the_candidate_clear_of_the_wrist_singularity():
    cur = [120, -45, -89, 0, -44, 30]
    # the pad's yaw puts joint 5 at 3 deg (the wrist lined up); half a turn round keeps it at -44
    arm = IKArm({36: [126, -45, -89, 0, 3, 36], -144: [126, -45, -89, 0, -44, 20]}, cur)
    assert place_yaw_for(arm, -400, 550, 36, SortSettings()) == -144.0


def test_place_yaw_for_prefers_the_shorter_transit_when_both_are_clear():
    cur = [120, -45, -89, 0, -44, 30]
    arm = IKArm({36: [126, -45, -89, 0, -44, 150], -144: [126, -45, -89, 0, -44, 20]}, cur)
    assert place_yaw_for(arm, -400, 550, 36, SortSettings()) == -144.0
    arm = IKArm({36: [126, -45, -89, 0, -44, 40], -144: [126, -45, -89, 0, -44, -140]}, cur)
    assert place_yaw_for(arm, -400, 550, 36, SortSettings()) == 36.0


def test_place_yaw_for_falls_back_when_the_ik_answers_nothing():
    arm = IKArm({}, [120, -45, -89, 0, -44, 30])
    arm.set_position(x=500, y=0, z=150, roll=180, pitch=0, yaw=0, wait=True)
    assert place_yaw_for(arm, -400, 550, 100, SortSettings()) == -80.0     # nearer the tool's yaw 0 than 100 is


def test_pick_and_place_sets_down_at_the_chosen_yaw():
    arm = ready_fake()
    det = Detection("/World/phones/p0", "bravo", 0.5, -0.2, 0.008, 0.004, -150.0, True)
    zone = G.drop_zones()["bravo"]                  # pad yaw 36.4; the pick leaves the tool at -150, so 36.4 - 180 is the nearer set-down
    res = pick_and_place(arm, det, zone, 0.0, SortSettings())
    assert res.ok, res.note
    yaws = [c[1]["yaw"] for c in arm.calls if c[0] == "set_position" and c[1].get("yaw") is not None]
    assert abs(yaws[-1] - wrap_deg(zone[2] + 180.0)) < 1e-6


# ----- area 4: the carried phone's tilt and the arrived-on-timeout rule ---------------------
from cell.sorting import held_sag_m


def test_held_sag_is_half_the_diagonal_times_sin_tilt():
    import math
    flat = Detection("p", "alpha", 0.5, 0.0, 0.008, 0.004, 0.0, True, tilt_deg=0.0)
    tilted = Detection("p", "alpha", 0.5, 0.0, 0.008, 0.004, 0.0, True, tilt_deg=12.0, length=0.15, width=0.075)
    assert held_sag_m(flat) == 0.0
    assert abs(held_sag_m(tilted) - 0.5 * math.hypot(0.15, 0.075) * math.sin(math.radians(12.0))) < 1e-9
    assert 0.016 < held_sag_m(tilted) < 0.018          # about 17 mm for a 150 x 75 phone at 12 deg


def test_set_down_height_allows_for_a_tilted_carried_phone():
    """The live measurement after the lift reports the held phone tilted 12 deg: the set-down TCP
    height rises by the low corner's sag, against a level phone at the same hang. The tilt the
    phone was picked at counts the same way when the live view cannot see one (pick_tilt)."""
    def run(tilt, pick_tilt=0.0):
        arm = ready_fake()
        det = Detection("/World/phones/p0", "bravo", 0.5, -0.2, 0.008, 0.004, 30.0, True, tilt_deg=pick_tilt)
        hang_centre = None

        def live(path):
            c, tcp = arm.get_position()
            # the phone's centre 4 mm + hang under the cup tip, as the truth perception would see it
            return Detection(path, "bravo", 0.5, -0.2, tcp[2] / 1000 - 0.003, tcp[2] / 1000 - 0.003 - 0.004, 30.0, True, tilt_deg=tilt)
        res = pick_and_place(arm, det, G.drop_zones()["bravo"], 0.0, SortSettings(), live=live, log=lambda m: None)
        assert res.ok, res.note
        zs = [c[1]["z"] for c in arm.calls if c[0] == "set_position"]
        return zs[-2]                                  # the set-down (the last call is the retreat)
    level, tilted = run(0.0), run(12.0)
    assert abs((tilted - level) - held_sag_m(Detection("p", "bravo", 0, 0, 0, 0, 0, True, tilt_deg=12.0)) * 1000) < 0.01
    assert tilted > level + 16.0
    assert abs(run(0.0, pick_tilt=12.0) - tilted) < 0.01      # the wrist sees no tilt on the held phone; the pick's tilt stands in


class TimeoutOnSetDownArm(FakeArm):
    """A fake whose set-down (the 5th set_position) answers a wait timeout with the TCP `short_mm`
    from its target, as the sim does when a phone meets the stack before the drives settle."""
    def __init__(self, short_mm):
        super().__init__()
        self.short_mm, self.n, self.moves = short_mm, 0, []

    def set_position(self, *a, **kw):
        self.n += 1
        code = super().set_position(*a, **kw)
        if self.n == 5:
            self.moves.append({"pos_err_mm": self.short_mm, "ang_err_deg": 0.0, "code": 100})
            return 100
        self.moves.append({"pos_err_mm": 0.5, "ang_err_deg": 0.0, "code": code})
        return code


def test_set_down_timeout_within_tolerance_counts_as_arrived():
    arm = TimeoutOnSetDownArm(2.0)
    arm.connect(); arm.motion_enable(True); arm.set_mode(0); arm.set_state(0); arm.object_under_cup = True
    det = Detection("/World/phones/p0", "echo", 0.5, 0.0, 0.008, 0.004, 0.0, True)
    res = pick_and_place(arm, det, G.drop_zones()["echo"], 0.0, SortSettings())
    assert res.ok, res.note
    assert 100 not in res.codes and arm.n == 6          # no half-turn retry: hover, descend, lift, hover, set-down, retreat


def test_set_down_timeout_far_from_target_still_retries_half_a_turn():
    arm = TimeoutOnSetDownArm(44.0)
    arm.connect(); arm.motion_enable(True); arm.set_mode(0); arm.set_state(0); arm.object_under_cup = True
    det = Detection("/World/phones/p0", "echo", 0.5, 0.0, 0.008, 0.004, 0.0, True)
    res = pick_and_place(arm, det, G.drop_zones()["echo"], 0.0, SortSettings())
    assert not res.ok and 100 in res.codes
    yaws = [c[1]["yaw"] for c in arm.calls if c[0] == "set_position" and c[1].get("yaw") is not None]
    assert abs(abs(wrap_deg(yaws[-1] - yaws[4])) - 180.0) < 1e-6    # the retry set-down is half a turn from the first
# --- the error-recovery policy switch (docs/arm-day.md section D, PLAN-v2 area 6) ----------
def _two_phones(arm, zones):
    dets = [Detection(f"/World/phones/p{i}", "alpha", 0.5 + 0.02 * i, -0.1 * i, 0.008, 0.004, 0.0, True) for i in range(2)]
    return ScriptedPerception(dets, zones, arm)


def _names(arm):
    return [c["name"] if isinstance(c, dict) else c[0] for c in arm.calls]


def test_auto_recover_on_clears_the_error_and_the_loop_carries_on():
    arm = ready_fake()
    zones = G.drop_zones()
    arm.inject_error(16)                               # a collision, as the controller would report it
    results = sort_pile(arm, _two_phones(arm, zones), zones, SortSettings(auto_recover=True), log=lambda m: None)
    assert "clean_error" in _names(arm)
    assert arm.get_err_warn_code() == (0, [0, 0])
    assert len(results) == 2 and not results[0].stopped and results[1].ok
    assert "STOPPED" not in summarize(results)


def test_auto_recover_off_stops_the_loop_and_leaves_the_error_standing():
    arm = ready_fake()
    zones = G.drop_zones()
    arm.inject_error(16)
    seen = []
    results = sort_pile(arm, _two_phones(arm, zones), zones, SortSettings(auto_recover=False), log=seen.append)
    assert len(results) == 1 and results[0].stopped and not results[0].ok
    assert results[0].error_code == 16 and "16" in results[0].note and "left standing" in results[0].note
    assert "clean_error" not in _names(arm)
    assert arm.get_err_warn_code() == (0, [16, 0])      # still there for a person
    assert not any(n == "set_vacuum_gripper" for n in _names(arm))   # the pick ended at the first move
    assert any("STOPPED" in m for m in seen) and any("left standing" in m for m in seen)
    assert "STOPPED on controller error 16" in summarize(results)


def test_auto_recover_off_mid_pick_stops_where_it_is():
    arm = ready_fake()
    zones = G.drop_zones()
    det = Detection("/World/phones/p0", "alpha", 0.5, 0.0, 0.008, 0.004, 0.0, True)
    n_moves = []

    class Trip(FakeArm):
        """A fake whose second move (the descend) raises a controller error: it hit something."""
        def set_position(self, *a, **kw):
            n_moves.append(1)
            if len(n_moves) == 2:
                self.inject_error(22)
            return super().set_position(*a, **kw)

    arm = Trip(); arm.connect(); arm.motion_enable(True); arm.set_mode(0); arm.set_state(0); arm.object_under_cup = True
    res = pick_and_place(arm, det, zones["alpha"], 0.0, SortSettings(auto_recover=False))
    assert res.stopped and res.error_code == 22 and "move" in res.note
    assert arm.get_err_warn_code() == (0, [22, 0]) and "clean_error" not in _names(arm)
    assert not arm.vacuum_on                            # the grip never happened


def test_real_arm_never_auto_recovers_even_when_asked():
    from cell.arm_real import RealArm
    arm = RealArm("192.0.2.10", dry_run=True)
    arm.connect(); arm.motion_enable(True); arm.set_mode(0); arm.set_state(0)
    arm.shadow.object_under_cup = True
    zones = G.drop_zones()
    arm.shadow.inject_error(16)
    results = sort_pile(arm, _two_phones(arm.shadow, zones), zones, SortSettings(auto_recover=True), log=lambda m: None)
    assert len(results) == 1 and results[0].stopped and results[0].error_code == 16
    assert "clean_error" not in _names(arm) and "clean_error" not in _names(arm.shadow)
    assert arm.get_err_warn_code() == (0, [16, 0])


def test_backend_flags_for_auto_recovery():
    from cell.sorting import auto_recover_allowed, will_auto_recover
    from cell.arm_real import RealArm
    from cell.arm_viam import ViamArm
    assert auto_recover_allowed(FakeArm()) is True
    assert auto_recover_allowed(RealArm("192.0.2.10", dry_run=True)) is False
    assert auto_recover_allowed(ViamArm()) is False                      # a real arm behind viam-server
    assert auto_recover_allowed(ViamArm(sim=True)) is True               # the Docker simulator behind it
    assert will_auto_recover(FakeArm(), SortSettings()) is True
    assert will_auto_recover(FakeArm(), SortSettings(auto_recover=False)) is False
    assert will_auto_recover(ViamArm(sim=True), SortSettings(auto_recover=False)) is False
    assert will_auto_recover(RealArm("192.0.2.10", dry_run=True), SortSettings(auto_recover=True)) is False


# ----- the blended approach and the fast lift (PLAN-v2 area 4 step 2) ----------------------------
def _set_positions(arm):
    return [kw for name, kw in arm.calls if name == "set_position"]


def _grip_index(arm):
    """Index in arm.calls of the first vacuum-on call."""
    return next(i for i, (name, kw) in enumerate(arm.calls) if name == "set_vacuum_gripper" and kw.get("on"))


def test_default_approach_is_one_slow_line_with_no_blended_segment():
    arm = ready_fake()
    det = Detection("/World/phones/p0", "bravo", 0.5, -0.2, 0.008, 0.004, 30.0, True)
    res = pick_and_place(arm, det, G.drop_zones()["bravo"], 0.0, SortSettings())
    assert res.ok, res.note
    sp = _set_positions(arm)
    assert all(kw.get("radius") is None and kw.get("wait") is not False for kw in sp)
    descend = sp[1]                                   # hover, descend, lift, ...
    assert descend["speed"] == SortSettings().slow[0] and abs(descend["z"] - (8.0 + SortSettings().approach_mm)) < 1e-6


def test_blended_approach_sends_a_fast_blended_line_then_the_slow_last_stretch():
    arm = ready_fake()
    det = Detection("/World/phones/p0", "bravo", 0.5, -0.2, 0.008, 0.004, 30.0, True)
    s = SortSettings(blended_approach=True)
    res = pick_and_place(arm, det, G.drop_zones()["bravo"], 0.0, s)
    assert res.ok, res.note
    sp = _set_positions(arm)
    blended = [kw for kw in sp if kw.get("radius") is not None and kw["radius"] >= 0]
    assert len(blended) == 1, blended
    b = blended[0]
    assert b["wait"] is False and b["radius"] == s.blend_radius_mm
    assert b["speed"] == s.fast[0] and b["mvacc"] == s.fast[1]
    assert abs(b["z"] - (8.0 + s.approach_mm + s.blend_slow_mm)) < 1e-6          # ends 20 mm above the grip height
    nxt = sp[sp.index(b) + 1]
    assert nxt.get("radius") is None and nxt["speed"] == s.slow[0] and abs(nxt["z"] - (8.0 + s.approach_mm)) < 1e-6
    assert abs(nxt["x"] - b["x"]) < 1e-9 and abs(nxt["y"] - b["y"]) < 1e-9 and nxt["yaw"] == b["yaw"]   # colinear
    code, pose = arm.get_position()                   # the pick went on as before: the arm ends at the pad hover
    assert code == 0 and abs(pose[2] - s.hover_mm) < 1e-6


class FlakyCup(FakeArm):
    """The first grip finds nothing (suction timeout), the second holds."""

    def __init__(self):
        super().__init__()
        self.grips = 0

    def set_vacuum_gripper(self, on, wait=False, timeout=3, **kw):
        if on:
            self.grips += 1
            if self.grips == 1:
                self._record("set_vacuum_gripper", on=on, wait=wait, timeout=timeout)
                return 41
        return super().set_vacuum_gripper(on, wait=wait, timeout=timeout, **kw)


def test_blended_approach_is_not_used_for_the_short_retry_lower():
    arm = FlakyCup()
    arm.connect(); arm.motion_enable(True); arm.set_mode(0); arm.set_state(0)
    arm.object_under_cup = True
    det = Detection("/World/phones/p0", "bravo", 0.5, -0.2, 0.008, 0.004, 30.0, True)
    s = SortSettings(blended_approach=True)
    res = pick_and_place(arm, det, G.drop_zones()["bravo"], 0.0, s)
    assert res.ok, res.note
    sp = _set_positions(arm)
    blended = [kw for kw in sp if kw.get("radius") is not None and kw["radius"] >= 0]
    assert len(blended) == 1                           # the 1.5 mm retry is a plain slow move
    retry = [kw for kw in sp if kw.get("z") is not None and abs(kw["z"] - (8.0 + s.approach_mm - s.retry_lower_mm)) < 1e-6]
    assert len(retry) == 1 and retry[0].get("radius") is None and retry[0]["speed"] == s.slow[0]


def test_lift_is_slow_by_default_and_fast_with_lift_fast():
    for lift_fast in (False, True):
        arm = ready_fake()
        det = Detection("/World/phones/p0", "bravo", 0.5, -0.2, 0.008, 0.004, 30.0, True)
        s = SortSettings(lift_fast=lift_fast)
        res = pick_and_place(arm, det, G.drop_zones()["bravo"], 0.0, s)
        assert res.ok, res.note
        i = _grip_index(arm)
        lift = next(kw for name, kw in arm.calls[i:] if name == "set_position")
        assert abs(lift["z"] - s.hover_mm) < 1e-6
        assert lift["speed"] == (s.fast[0] if lift_fast else s.slow[0])


def test_phase_times_are_logged_per_pick():
    arm = ready_fake()
    det = Detection("/World/phones/p0", "bravo", 0.5, -0.2, 0.008, 0.004, 30.0, True)
    lines = []
    res = pick_and_place(arm, det, G.drop_zones()["bravo"], 0.0, SortSettings(blended_approach=True), log=lines.append)
    assert res.ok, res.note
    phases = [m.split()[2:-2] for m in lines if m.startswith("RESULT   phase ")]
    names = [" ".join(p) for p in phases]
    assert names == ["transit pile", "descend blended", "lift", "transit pad", "setdown"]
    for m in lines:
        if m.startswith("RESULT   phase "):
            assert float(m.split()[-2]) >= 0.0


def test_swept_preset_stays_inside_the_sdk_caps_and_takes_overrides():
    from cell.arm import MAX_JOINT_ACC_DEG_S2, MAX_JOINT_SPEED_DEG_S, MAX_TCP_SPEED_MM_S
    s = SortSettings.swept()
    assert s.transit_deg_s == 150.0 and s.transit_deg_s2 == 1100.0 and s.slow == (150.0, 1500.0) and s.fast == (250.0, 2500.0)
    assert s.transit_deg_s <= MAX_JOINT_SPEED_DEG_S and s.transit_deg_s2 <= MAX_JOINT_ACC_DEG_S2
    assert s.fast[0] <= MAX_TCP_SPEED_MM_S and s.slow[0] <= MAX_TCP_SPEED_MM_S
    assert s.blended_approach is False and s.lift_fast is False          # measured apart, not folded in
    t = SortSettings.swept(blended_approach=True, max_picks=3)
    assert t.blended_approach is True and t.max_picks == 3 and t.transit_deg_s == 150.0
    arm = ready_fake()
    det = Detection("/World/phones/p0", "bravo", 0.5, -0.2, 0.008, 0.004, 30.0, True)
    assert pick_and_place(arm, det, G.drop_zones()["bravo"], 0.0, s).ok
# --- the wrist split setting (PLAN-v2 area 3 step 5 at the hover) --------------------------
def test_refine_hook_gets_the_wrist_split_setting_when_it_takes_the_keyword():
    arm = ready_fake()
    det = Detection("cam1:box0", None, 0.500, 0.000, 0.008, 0.004, 0.0, None)
    seen = []

    def refine(d, wrist_split=None):
        seen.append(wrist_split)
        d.wrist_seen = True
        return d

    assert pick_and_place(arm, det, G.drop_zones()["alpha"], 0.0, SortSettings(wrist_split=True), refine=refine).ok
    assert pick_and_place(ready_fake(), copy.deepcopy(det), G.drop_zones()["alpha"], 0.0, SortSettings(), refine=refine).ok
    assert seen == [True, False]                       # the setting, and its default off
    plain = []
    assert pick_and_place(ready_fake(), copy.deepcopy(det), G.drop_zones()["alpha"], 0.0, SortSettings(wrist_split=True),
                          refine=lambda d: plain.append(d) or d).ok          # an old-style hook is called as before
    assert len(plain) == 1


def test_wrist_split_recentre_is_followed_and_logged():
    # The overhead aimed between two phones (a merged box); the wrist split re-centres the pick
    # 37 mm away on the piece under the aim: the loop treats it as the moved case (re-hover, a
    # second look) and the descend goes to the kept piece's centre; the log says why.
    arm = ready_fake()
    det = Detection("cam1:box0", None, 0.500, 0.000, 0.008, 0.004, 0.0, None)
    looks, lines = [], []

    def refine(d, wrist_split=None):
        looks.append(wrist_split)
        d.wrist_seen = True
        if len(looks) == 1:
            d.wrist_split_applied, d.wrist_neighbour, d.wrist_shift_mm = True, (0.500, -0.040), 37.0
            d.x, d.y = 0.500, 0.037
        else:
            d.wrist_split_applied, d.wrist_shift_mm = False, 1.0
        return d

    s = SortSettings(wrist_split=True)
    res = pick_and_place(arm, det, G.drop_zones()["alpha"], 0.0, s, refine=refine, log=lines.append)
    assert res.ok and looks == [True, True]
    descends = [m for m in _moves(arm) if abs(m["z"] - (8.0 + s.approach_mm)) < 1e-6]
    assert descends and abs(descends[0]["y"] - 37.0) < 1e-6
    assert any("wrist split" in m and "neighbour" in m and "(0.500, -0.040)" in m for m in lines)
    assert any("split re-centred the pick 37 mm" in m for m in lines)
    assert not any("phone moved" in m for m in lines)


class OffsetPerception(ScriptedPerception):
    """A placed phone reads 60 mm off its zone centre, as a box clipped by the image edge does."""
    def find_phones(self):
        out = super().find_phones()
        for d in out:
            if d.path in self.placed:
                d.x += 0.060
        return out


def _one_phone_run(zone_xy, margin):
    arm = ready_fake()
    zones = {"bravo": (zone_xy[0], zone_xy[1], 0.0)}
    det = Detection("/World/phones/p0", "bravo", 0.0, 0.45, 0.008, 0.004, 30.0, True)
    per = OffsetPerception([det], zones, arm)
    s = SortSettings(max_picks=1, verify_view_margin_m=margin)
    return sort_pile(arm, per, zones, s, log=lambda m: None)


def test_placement_read_back_is_skipped_for_a_pad_outside_the_pile_cameras_view():
    """demo-record-heap20.log: phones sitting on the apple pad (y = -0.222, beyond cam1's edge at -0.18) were marked
    'landed 61 mm off' because cam1 saw a clipped box. A pad not wholly in view is no longer read back."""
    res = _one_phone_run((0.5, -0.6), 0.14)
    assert res[0].ok, res[0].note
    old = _one_phone_run((0.5, -0.6), None)                       # the old rule reads every pad back
    assert not old[0].ok and "landed 60 mm" in old[0].note


def test_placement_read_back_still_runs_for_a_pad_in_the_cameras_view():
    res = _one_phone_run((0.0, 0.55), 0.14)
    assert not res[0].ok and "landed 60 mm off" in res[0].note


def test_in_camera_view_geometry():
    d435 = G.D435_HFOV_DEG                                   # the D455 pair's footprint is tested in test_overhead_camera_model.py
    assert G.in_camera_view(0.0, 0.457, "cam1", hfov_deg=d435) and not G.in_camera_view(0.0, -0.3, "cam1", hfov_deg=d435)
    apple = G.legacy_pad_layout()["apple"]
    assert not G.in_camera_view(apple[0], apple[1], "cam1", 0.14, hfov_deg=d435)
    assert G.in_camera_view(0.0, 0.0, "cam1", hfov_deg=d435) and not G.in_camera_view(0.0, 0.0, "cam1", 0.25, hfov_deg=d435)


def test_hold_follows_the_overhead_position_not_the_wrist_shifted_one():
    """tight_stack, seed 100: the wrist moved the covered phone's centre 40 mm, the hold was recorded there, the next overhead
    frame offered the phone at its old position, the ledger saw a new phone and the loop spent all 30 tries on hovers."""
    import copy
    arm = ready_fake()
    zones = G.drop_zones()
    p1 = Detection("/World/phones/p1", "alpha", 0.60, 0.00, 0.008, 0.004, 0.0, True)
    p0 = Detection("/World/phones/p0", "golf", 0.50, 0.00, 0.016, 0.012, 0.0, True)
    class FreshFrames(ScriptedPerception):                # a live overhead builds new records every frame
        def find_phones(self):
            return [copy.copy(d) for d in super().find_phones()]

    per = FreshFrames([p1, p0], zones, arm)
    looks = []

    def refine(d):
        looks.append(d.path)
        d.wrist_seen = True
        if d.path == "/World/phones/p0":
            d.covered = True
            d.x += 0.04                                   # the wrist's centre, 40 mm from the overhead's
            d.wrist_shift_mm = 40.0
        return d

    results = sort_pile(arm, per, zones, SortSettings(match_mm=25.0, moved_mm=100.0), log=lambda m: None, refine=refine)
    assert looks.count("/World/phones/p0") <= 2, looks      # once, and once more after the pile changed
    assert [r.path for r in results if r.ok] == ["/World/phones/p1"]


def test_station_reroute_to_a_full_pad_goes_to_the_unknown_pad():
    """pads_full: the cap is checked on the zone before the pick (unknown), the station then re-routed to apple up to 16 phones."""
    arm = ready_fake()
    zones = G.legacy_pad_layout()
    zone_of = partial(brand_zone_of, threshold=T)
    det = _scored("/World/phones/p0", "iphone_6", SCREEN)
    stacks = {k: 0 for k in zones}
    stacks["apple"] = 12
    logs = []
    res = pick_and_place(arm, det, zones[zone_of(det)], 0.0, SortSettings(station=True, station_threshold=T, max_stack=12),
                         zones=zones, stacks=stacks, zone_of=zone_of, station_view=FakeStation(BACK), log=logs.append)
    assert res.ok and res.zone == G.UNKNOWN_ZONE
    assert any("every pad of apple is full" in m for m in logs)
    stacks["apple"] = 11
    res2 = pick_and_place(arm, _scored("/World/phones/p1", "iphone_6", SCREEN), zones[G.UNKNOWN_ZONE], 0.0,
                          SortSettings(station=True, station_threshold=T, max_stack=12),
                          zones=zones, stacks=stacks, zone_of=zone_of, station_view=FakeStation(BACK))
    assert res2.ok and res2.zone == "apple"


def test_a_full_brand_pad_sends_the_next_phones_to_the_unknown_pad_in_the_loop():
    """The one-pad layout (a test fixture): apple, then the unknown pad up to its own cap, then the run stops (issue #98)."""
    arm = ready_fake()
    zones = G.legacy_pad_layout()
    dets = [Detection(f"/World/phones/p{i}", "iphone_6", 0.05 * (i % 4), 0.4, 0.008, 0.004, 0.0, True, brand="apple", brand_confidence=0.99)
            for i in range(5)]
    per = ScriptedPerception(dets, zones, arm, zone_of=partial(brand_zone_of, threshold=T))
    # margin 10 m: no pad counts as in cam1's view, so no read-back (this test is about the pad cap; a D455 cam1 sees the legacy unknown pad and would read the scripted detections back)
    res = sort_pile(arm, per, zones, SortSettings(max_stack=2, verify_view_margin_m=10.0), log=lambda m: None, zone_of=partial(brand_zone_of, threshold=T))
    placed = [r.zone for r in res if r.ok]
    assert placed == ["apple", "apple", "unknown", "unknown"]      # the unknown pad has the same cap: the fifth stops the run
    assert res.stop_reason == "pads full for apple (code -915)" and res.pad_full == []


def _d(path, x, y, z, yaw=0.0):
    return Detection(path, "alpha", x, y, z, z - 0.004, yaw, True, length=0.15, width=0.075, thickness=0.008)


class ListPerception(Perception):
    def __init__(self, dets):
        self.dets = dets

    def find_phones(self):
        return self.dets


def test_pick_order_puts_a_phone_with_another_over_it_behind_free_looking_ones():
    """owner, high40 recording: a phone under others was chosen while free ones lay on top; rank by the touching neighbour."""
    top, under, lone = _d("top", 0.00, 0.40, 0.032), _d("under", 0.04, 0.40, 0.020), _d("lone", 0.40, 0.40, 0.008)
    assert [d.path for d in ListPerception([under, lone, top]).pick_order()] == ["top", "lone", "under"]      # by height alone: top, under, lone
    a, b = _d("a", 0.00, 0.40, 0.020), _d("b", 0.04, 0.40, 0.022)            # within the overhead's 4 mm: neither is known to be on top
    assert ListPerception([a, b, lone]).pick_order()[0].path == "lone"
    assert [d.path for d in ListPerception([_d("p", 0.0, 0.4, 0.030), _d("q", 0.30, 0.4, 0.010)]).pick_order()] == ["p", "q"]   # apart: by height


def test_covered_skip_prefers_the_neighbour_on_top_next():
    arm = ready_fake()
    zones = G.drop_zones()
    import copy
    p0 = _d("/World/phones/p0", 0.50, 0.00, 0.020)
    p1 = _d("/World/phones/p1", 0.55, 0.00, 0.026)    # on top of p0
    p2 = _d("/World/phones/p2", 0.50, 0.30, 0.030)    # lone, higher than both: offered first normally
    p2.model = p1.model = p0.model = "alpha"
    per = ScriptedPerception([p2, p1, p0], zones, arm)
    tried = []

    def refine(d):
        d = copy.copy(d)
        tried.append(d.path)
        d.wrist_seen = True
        d.covered = d.path == "/World/phones/p0" and tried.count("/World/phones/p0") == 1
        return d

    res = sort_pile(arm, per, zones, SortSettings(), log=lambda m: None, refine=refine)
    assert tried[0] in ("/World/phones/p2", "/World/phones/p1")


# ----- issue #21: surface alignment at the pick ------------------------------------------------
from cell import tilt_pick as TPK  # noqa: E402


def _names(arm):
    return [c[0] for c in arm.calls]


def _pose_moves(arm):
    return [(c[0], c[1]) for c in arm.calls if c[0] in ("set_position", "move_joint_space_to_pose_rpy_mm")]


def tilted_det(tilt, tdir=90.0, path="/World/phones/p0", x=0.5, y=-0.2, z_top=0.03):
    return Detection(path, "bravo", x, y, z_top, z_top - 0.004, 30.0, True, tilt_deg=tilt, tilt_dir_deg=tdir)


def ik_up_to(max_tilt_deg):
    def ik(x, y, z, r, p, yw):
        t = TPK.angle_between_deg(TPK.tool_axis(r, p, yw), [0, 0, -1])
        return (0, [0.0, 10.0, -30.0, 0.0, 40.0, 0.0]) if t <= max_tilt_deg + 1e-6 else (1, None)
    return ik


def test_small_tilt_gets_the_vertical_descend():
    arm = ready_fake()
    res = pick_and_place(arm, tilted_det(2.5), G.drop_zones()["bravo"], 0.0, SortSettings())
    assert res.ok and not res.tilted
    assert "move_joint_space_to_pose_rpy_mm" not in _names(arm)
    assert all(kw["roll"] == 180.0 and kw["pitch"] == 0.0 for _, kw in _pose_moves(arm))


def test_twenty_degree_face_is_approached_along_its_normal_and_carried_level():
    arm = ready_fake()
    arm.ik_fn = ik_up_to(40)
    logs = []
    res = pick_and_place(arm, tilted_det(20.0, 90.0), G.drop_zones()["bravo"], 0.0, SortSettings(), log=logs.append)
    assert res.ok and res.tilted and res.tool_tilt_deg == 20 and res.residual_deg == 0, res.note
    mv = _pose_moves(arm)
    i = next(k for k, (n, _) in enumerate(mv) if n == "move_joint_space_to_pose_rpy_mm")
    j_kw = mv[i][1]
    ax = TPK.tool_axis(j_kw["roll"], j_kw["pitch"], j_kw["yaw"])
    assert TPK.angle_between_deg(-ax, TPK.face_normal(20, 90)) < 0.5
    assert abs(j_kw["z"] - 150.0) < 1e-6
    # the joint move is recorded with its own line underneath (FakeArm), then: the line to the contact, the line back
    after = [kw for n, kw in mv[i + 1:] if n == "set_position"]
    contact, back = after[1], after[2]
    assert (contact["roll"], contact["pitch"], contact["yaw"]) == (j_kw["roll"], j_kw["pitch"], j_kw["yaw"])
    c = np.array([contact["x"], contact["y"], contact["z"]])
    assert abs(np.linalg.norm(c - np.array([500.0, -200.0, 30.0])) - SortSettings().approach_mm) < 1e-6
    assert abs(back["z"] - 150.0) < 1e-6 and (back["roll"], back["pitch"]) == (contact["roll"], contact["pitch"])
    # then the tool is levelled at the hover before any transit, and every later move is vertical
    rest = after[3:]
    assert rest and all(kw["roll"] == 180.0 and kw["pitch"] == 0.0 for kw in rest)
    assert abs(rest[0]["x"] - 500.0) < 1e-6 and abs(rest[0]["z"] - 150.0) < 1e-6
    assert any(l.startswith("RESULT   tilted pick: tilt 20.0 deg toward 90, tool 20.0 deg, residual 0.0") for l in logs)


def test_ik_refusing_over_ten_degrees_gives_a_ten_degree_tool_tilt():
    arm = ready_fake()
    arm.ik_fn = ik_up_to(10)
    res = pick_and_place(arm, tilted_det(15.0, 0.0), G.drop_zones()["bravo"], 0.0, SortSettings())
    assert res.ok and res.tilted and res.tool_tilt_deg == 10 and abs(res.residual_deg - 5) < 1e-9


def test_tilt_approach_off_and_unknown_direction_reproduce_the_vertical_loop():
    def run(det, s):
        arm = ready_fake()
        res = pick_and_place(arm, det, G.drop_zones()["bravo"], 0.0, s)
        assert res.ok
        return _pose_moves(arm)
    base = run(Detection("/World/phones/p0", "bravo", 0.5, -0.2, 0.03, 0.026, 30.0, True, tilt_deg=20.0), SortSettings())
    assert run(tilted_det(20.0, 90.0), SortSettings(tilt_approach=False)) == base       # the one-line switch
    assert run(tilted_det(20.0, None), SortSettings()) == base                          # direction unknown: vertical


def test_deferred_phone_is_skipped_without_a_miss_and_picked_after_the_others():
    arm = ready_fake()
    zones = G.drop_zones()
    steep = tilted_det(35.0, 0.0, path="/World/phones/steep", x=0.45, y=0.1, z_top=0.06)
    flat = Detection("/World/phones/flat", "alpha", 0.55, -0.1, 0.01, 0.006, 0.0, True)
    per = ScriptedPerception([flat, steep], zones, arm)          # releases mark phones placed in list order: flat goes first
    calls = []
    per.pick_order = lambda: [d for d in [steep, flat] if d.path not in per.placed]   # the steep one offered first
    s = SortSettings(tilt_last_item="leave", max_picks=4)
    results = sort_pile(arm, per, zones, s, log=calls.append, stacks={})
    first = results[0]
    assert first.skipped and first.deferred_tilt and "deferred until the pile changes" in first.note
    assert results[1].ok and results[1].path == "/World/phones/flat"


def _last_item_run(policy, tilt):
    arm = ready_fake()
    arm.ik_fn = ik_up_to(40)
    zones = G.drop_zones()
    steep = tilted_det(tilt, 0.0, path="/World/phones/steep", x=0.45, y=0.1, z_top=0.06)
    per = ScriptedPerception([steep], zones, arm)
    logs = []
    results = sort_pile(arm, per, zones, SortSettings(tilt_last_item=policy, max_picks=4, tilt_max_nudges=1), log=logs.append, stacks={})
    return arm, results, logs


def test_last_item_on_edge_is_nudged_once():
    arm, results, logs = _last_item_run("nudge", 85.0)
    assert results[0].deferred_tilt                         # first look: deferred
    nudges = [r for r in results if r.nudged]
    assert len(nudges) == 1                                 # then the last-item rule nudges it, once (tilt_max_nudges)
    assert any("last-item rule nudge" in l for l in logs)
    # the push: a vertical tool at 15 mm under the phone's top, moving across against the face's lean (toward -x here)
    pushes = [kw for n, kw in _pose_moves(arm) if n == "set_position" and kw["z"] < 100]
    assert any(kw["x"] < 450 - 50 and kw["roll"] == 180.0 for kw in pushes)
    # with the nudge budget used, the rule falls back to a try at the reachable tilt (the fake cup seals at any tilt)
    assert any(r.tilted and r.tool_tilt_deg == 20 for r in results if not r.skipped)


def test_last_item_within_reach_of_a_seal_is_tried_at_the_cap_not_nudged():
    # 29 deg: deferred (over 28.5) but the tool at 20 leaves 9 deg, under the cup's no-seal 10.4: try it
    arm, results, logs = _last_item_run("nudge", 29.0)
    assert results[0].deferred_tilt
    assert not any(r.nudged for r in results)
    tried = [r for r in results if not r.skipped]
    assert tried and tried[0].ok and tried[0].tilted and tried[0].tool_tilt_deg == 20


def test_nudge_only_for_the_last_item():
    """With another phone still on the table the steep one is only deferred, never nudged."""
    arm = ready_fake()
    zones = G.drop_zones()
    steep = tilted_det(85.0, 0.0, path="/World/phones/steep", x=0.45, y=0.1, z_top=0.06)
    other = Detection("/World/phones/other", "alpha", 0.55, -0.1, 0.01, 0.006, 0.0, True, covered=True)
    per = ScriptedPerception([steep, other], zones, arm)
    per.pick_order = lambda: [steep]
    results = sort_pile(arm, per, zones, SortSettings(max_picks=3), log=lambda m: None, stacks={})
    assert not any(r.nudged for r in results) and results[0].deferred_tilt


def test_residual_tilt_sets_the_carry_sag():
    """A face at 25 deg with the tool capped at 20 keeps 5 deg on the cup: the set-down rises by the 5 deg sag, not the 25."""
    def run(tilt, s=SortSettings()):
        arm = ready_fake()
        def live(path):                                      # the held phone as the wrist sees it: no tilt
            c, tcp = arm.get_position()
            return Detection(path, "bravo", 0.5, -0.2, tcp[2] / 1000 - 0.003, tcp[2] / 1000 - 0.007, 30.0, True)
        res = pick_and_place(arm, tilted_det(tilt, 90.0), G.drop_zones()["bravo"], 0.0, s, live=live, log=lambda m: None)
        assert res.ok, res.note
        zs = [c[1]["z"] for c in arm.calls if c[0] == "set_position"]
        return zs[-2]
    level = run(0.0)
    assert abs(run(20.0) - level) < 1e-6                     # fully aligned: carried level
    sag5 = held_sag_m(Detection("p", "bravo", 0, 0, 0, 0, 0, True, tilt_deg=5.0)) * 1000
    assert abs(run(25.0) - level - sag5) < 0.01


class UnreachableDescentArm(FakeArm):
    """A fake whose pick descent (the 2nd set_position) answers code 100 with a position error and no angle figure,
    as the sim's planner reports an unreachable pose without a residual (the cloud suite's `sixty` crash, 2026-12-20)."""
    def __init__(self):
        super().__init__()
        self.n, self.moves = 0, []

    def set_position(self, *a, **kw):
        self.n += 1
        code = super().set_position(*a, **kw)
        if self.n == 2:
            self.moves.append({"pos_err_mm": 30.0, "ang_err_deg": None, "code": 100})
            return 100
        self.moves.append({"pos_err_mm": 0.5, "ang_err_deg": 0.0, "code": code})
        return code


def test_unreachable_pick_pose_without_an_angle_figure_is_reported_not_a_crash():
    arm = UnreachableDescentArm()
    arm.connect(); arm.motion_enable(True); arm.set_mode(0); arm.set_state(0); arm.object_under_cup = True
    det = Detection("/World/phones/p0", "echo", 0.5, 0.0, 0.008, 0.004, 0.0, True)
    res = pick_and_place(arm, det, G.drop_zones()["echo"], 0.0, SortSettings())
    assert not res.ok and "could not reach the pick pose" in res.note and "? deg" in res.note, res.note
    assert not any(c[0] == "set_vacuum_gripper" and c[1].get("on") for c in arm.calls)


# ----- issue #98: every pad of a known brand full at pick time stops the run (owner, 2026-12-20 14:50 UTC) -------------
from cell import capacity as CAP                       # noqa: E402
from cell import run_audit as RA                       # noqa: E402
from cell import sorting as SO                         # noqa: E402

PADS3 = G.pad_layout()                                 # three pads per brand, the unknown pads, the reject area


def _vac(a):
    return [kw.get("on") for n, kw in a.calls if n == "set_vacuum_gripper"]


class _Pile:
    """The phones in a fixed pick order; a phone is gone from the view once the cup has let go of it (the n-th release is
    the n-th phone tried, SortSettings.attempt_hook records the tries)."""
    def __init__(self, a, dets):
        self.a, self.dets, self.tried = a, dets, []

    def hook(self, det):
        self.tried.append(det.path)

    def find_phones(self):
        gone = set(self.tried[:sum(1 for v in _vac(self.a) if v is False)])
        return [d for d in self.dets if d.path not in gone]

    def pick_order(self):
        return self.find_phones()

    def classify(self, d):
        return d.brand


def _phone(i, brand):
    return Detection(f"p{i}", "x", G.PILE_CENTRE[0] + 0.02 * i, G.PILE_CENTRE[1], 0.008, 0.004, 0.0, True,
                     brand=brand, brand_confidence=0.99)


def _full(brand, cap, stacks):
    for p in CAP.pads_of(brand, PADS3):
        stacks[p] = cap
    return stacks


def _run_overflow(brands, stacks, cap=2, **kw):
    """sort_pile over phones of `brands` (pick order as given) with `stacks` preset; returns (res, log lines, arm, calls at the stop)."""
    arm = ready_fake()
    lines, at_stop = [], {}

    def log(m):
        lines.append(m)
        if m.startswith("RESULT STOP: pads full"):
            at_stop["calls"] = len(arm.calls)
    dets = [_phone(i, b) for i, b in enumerate(brands)]
    pile = _Pile(arm, dets)
    s = SortSettings(max_stack=cap, max_picks=len(brands) + 2, expected_phones=len(brands), cleanup=False, attempt_hook=pile.hook, **kw)
    res = sort_pile(arm, pile, PADS3, s, stacks=stacks, zone_of=lambda d: d.brand, log=log, live=lambda p: None)
    return res, lines, arm, at_stop


def test_pads_full_stops_at_the_first_overflow_phone_and_other_brands_are_not_sorted_first():
    """samsung, apple, samsung, samsung with every apple pad at the cap: the first samsung is sorted, the run stops at the
    apple phone; the two samsungs after it are not picked (a capacity problem, not a scheduling one)."""
    stacks = _full("apple", 2, {p: 0 for p in PADS3})
    res, lines, arm, at_stop = _run_overflow(["samsung", "apple", "samsung", "samsung"], stacks)
    assert [r.path for r in res] == ["p0"] and res[0].ok and res[0].zone == "samsung-1"
    assert stacks["samsung-1"] == 1 and all(stacks[p] == 2 for p in CAP.pads_of("apple", PADS3))
    assert res.stop_reason == "pads full for apple (code -915)" and res.stop_code == SO.CODE_PADS_FULL == -915
    assert any(l == "RESULT stop reason: pads full for apple (code -915)" for l in lines)
    # nothing after the stop: no move, no vacuum call (nothing is held, the last pick ended with the cup open)
    assert at_stop and len(arm.calls) == at_stop["calls"]
    assert _vac(arm) == [True, False]                  # the one samsung pick's on and off, nothing for the apple phone
    pf = res.pads_full_stop
    assert pf["brand"] == "apple" and pf["path"] == "p1" and pf["where"] == "pile" and pf["left"] == 3
    assert pf["left_by_brand"] == {"samsung": 2, "apple": 1}
    assert res.pad_full == [] and res.reservations[-1]["path"] == "p0"     # no reservation for the apple phone
    items = [o for o in res.operator_items if "pads full for apple" in o]
    assert len(items) == 1 and len(res.operator_items) == 1
    assert "3 phone(s) left in the pile (2 samsung, 1 apple)" in items[0] and "empty or swap the apple pads" in items[0]
    a = res.accounting
    assert a["placed"] == 1 and a["operator"] == 1 and a["unaccounted"] == 2 and a["left_at_stop"] == 3
    assert "stop reason: pads full for apple (code -915)" in summarize(res)


def test_pads_full_stop_when_the_first_phone_already_overflows():
    stacks = _full("apple", 2, {p: 0 for p in PADS3})
    res, lines, arm, _ = _run_overflow(["apple", "samsung"], stacks)
    assert len(res) == 0 and res.stop_code == -915 and _vac(arm) == []
    assert not [c for c in arm.calls if c[0] in ("set_position", "set_servo_angle")]     # no motion at all


def test_a_brand_filling_up_during_the_run_stops_at_the_phone_after_its_last_slot():
    """apple has one slot left: the first apple is placed on apple-3, the second apple stops the run."""
    stacks = _full("apple", 2, {p: 0 for p in PADS3})
    stacks["apple-3"] = 1
    res, _, arm, _ = _run_overflow(["apple", "samsung", "apple", "samsung"], stacks)
    assert [r.zone for r in res if r.ok] == ["apple-3", "samsung-1"]
    assert res.stop_reason == "pads full for apple (code -915)" and res.pads_full_stop["path"] == "p2"
    assert res.pads_full_stop["left"] == 2 and _vac(arm) == [True, False, True, False]


def test_unknown_phones_with_the_unknown_pads_full_keep_the_old_rule():
    """The stop is for a known brand: a phone for the unknown bin with every unknown pad full is left (an operator item)
    and the run goes on."""
    stacks = _full("unknown", 2, {p: 0 for p in PADS3})
    res, lines, arm, _ = _run_overflow(["unknown", "samsung", "samsung"], stacks)
    assert not res.stop_reason and not res.pads_full_stop
    assert [r.zone for r in res if r.ok] == ["samsung-1", "samsung-1"]
    assert len(res.pad_full) == 1 and res.pad_full[0]["zone"] == "unknown"


def test_the_one_pad_layout_still_diverts_to_the_unknown_pad_then_stops():
    """The plain one-pad test layout keeps its pick-time diversion to the unknown pad (a test fixture); with the unknown pad
    full as well the run stops the same way."""
    arm = ready_fake()
    zones = G.legacy_pad_layout()
    pile = _Pile(arm, [_phone(i, "apple") for i in range(5)])
    res = sort_pile(arm, pile, zones, SortSettings(max_stack=2, max_picks=8, cleanup=False, attempt_hook=pile.hook),
                    zone_of=lambda d: d.brand, log=lambda m: None, live=lambda p: None)
    assert [r.zone for r in res if r.ok] == ["apple", "apple", "unknown", "unknown"]
    assert res.stop_reason == "pads full for apple (code -915)" and res.pads_full_stop["left"] == 1


def test_the_clean_up_stops_at_a_stray_of_a_full_brand():
    """The clean-up pass follows the pile's rule: a stray whose brand's pads are all full stops the pass, no pick."""
    from test_cleanup import world, run, on_pad
    w, per, zones = world(n_pile=3)
    w.drop_carries = {1}                               # the second phone falls in transit: the clean-up finds it
    res, logs = run(w, per, zones, expected_phones=3, max_stack=2)
    assert sorted(on_pad(w, zones)) == ["/World/phones/p0", "/World/phones/p2"]
    assert res.cleanup_ran and res.stop_reason == "pads full for alpha (code -915)" and res.stop_code == -915
    assert res.pads_full_stop["where"] == "clean-up" and res.pads_full_stop["left"] == 1
    assert any(l.startswith("RESULT STOP: clean-up: pads full for alpha") for l in logs)
    assert [o for o in res.operator_items if "pads full for alpha" in o] == res.operator_items and len(res.operator_items) == 1
    assert "not seen" not in res.operator_items
    assert res.accounting["placed"] == 2 and res.accounting["unaccounted"] == 0 and res.accounting["over"] == 0


def test_the_auditor_reports_the_pads_full_stop(tmp_path):
    """cell.run_audit reads the stop: from the SortResults (RunState, as cell/audit_sim.py fills it) and from a log's
    `RESULT stop reason:` line; a stop is reported, not a tripped check."""
    stacks = _full("apple", 2, {p: 0 for p in PADS3})
    res, lines, _, _ = _run_overflow(["samsung", "apple"], stacks)
    log = tmp_path / "scenario-pads_full@x-101.log"
    log.write_text("\n".join(lines) + "\n")
    st = RA.state_from_log(str(log))
    assert (st.stop_reason, st.stop_code) == ("pads full for apple (code -915)", -915)
    rep = RA.audit_run(st, RA.records_from_log(str(log)))
    assert not rep.tripped and rep.stop_reason == res.stop_reason and rep.stop_code == -915
    assert rep.column() == "ok; stopped: pads full for apple (code -915)"
    out = rep.result_lines()
    assert out[0].endswith("; stopped: pads full for apple (code -915)")
    assert out[1] == "RESULT audit:   stop: pads full for apple (code -915); the run ended early, not a check"
    j = rep.to_json()
    assert j["stop_reason"] == "pads full for apple (code -915)" and j["stop_code"] == -915 and j["clean"]
    # the sim recorder's path: RunState built from the SortResults, kept through save_records / load_records
    st2 = RA.RunState(run="x", stop_reason=res.stop_reason, stop_code=res.stop_code)
    p = RA.save_records(str(tmp_path / "r.json"), st2, [])
    st3, _ = RA.load_records(p)
    assert RA.audit_run(st3, []).stop_reason == res.stop_reason
    # an unstopped run: nothing added
    clean = RA.audit_run(RA.RunState(run="y"), [])
    assert clean.column() == "ok" and len(clean.result_lines()) == 1 + len(clean.checks)
    # a stop reason that does not name its code (an #71 controller stop) gets the code once
    other = RA.audit_run(RA.RunState(run="z", stop_reason="controller fault at the set-down", stop_code=-912), [])
    assert other.result_lines()[1] == "RESULT audit:   stop: controller fault at the set-down (code -912); the run ended early, not a check"


def _azimuth_ik(x, y, z, roll, pitch, yaw):
    """A stub IK whose joint 1 is the TCP's azimuth (degrees), the rest fixed."""
    return 0, [math.degrees(math.atan2(y, x)), -20.0, -50.0, 0.0, -30.0, 0.0]


@pytest.mark.parametrize("cut", [True, False])
def test_a_carry_whose_joint_1_would_cross_the_station_goes_over_it(cut):
    # issue #158 (FMEA S3): joint 1 wound to -276 at the pile; the carry to motorola-1 can only turn through the south
    arm = ready_fake()
    arm.ik_fn = _azimuth_ik
    arm._angles = [-276.0, -20.0, -50.0, 0.0, -30.0, 0.0]
    arm._start_angles, arm._target_angles = list(arm._angles), list(arm._angles)   # the fake has no kinematics: joints stay
    zones = G.pad_layout()
    det = Detection("/World/phones/p0", "motorola", G.PILE_CENTRE[0], G.PILE_CENTRE[1], 0.008, 0.004, 30.0, True)
    s = SortSettings() if cut else SortSettings(j1_cut_deg=None)
    lines = []
    res = pick_and_place(arm, det, zones["motorola-1"], 0.0, s, log=lines.append)
    assert res.ok, res.note
    over = [m for m in lines if "transit over the station" in m]
    zs = [kw.get("z") for name, kw in arm.calls if name == "set_position"]
    if cut:
        assert over and "crosses -90" in over[0] and any(z is not None and abs(z - 350.0) < 1e-6 for z in zs)
    else:
        assert not over and not any(z is not None and abs(z - 350.0) < 1e-6 for z in zs)


def test_a_station_detour_climbs_before_the_station_and_descends_only_over_the_pad():
    # issue #158 (FMEA S3, second path): leaving the station hover the joint path sloped down past the box's top edge
    arm = ready_fake()
    arm.ik_fn = _azimuth_ik
    zones = G.pad_layout()
    zone_of = partial(brand_zone_of, threshold=T)
    det = _scored("/World/phones/p0", "iphone_6", SCREEN, x=0.0, y=G.PILE_CENTRE[1])
    lines = []
    res = pick_and_place(arm, det, zones["unknown-1"], 0.0, SortSettings(station=True, station_threshold=T),
                         zones=zones, stacks={k: 0 for k in zones}, zone_of=zone_of, station_view=FakeStation(BACK),
                         log=lines.append)
    assert res.ok and res.station_used and res.zone.startswith("apple"), res.note
    # to the station and away from it (the fake's joints never move, so the second reads as a crossing as well)
    assert any("one end over the station box" in m for m in lines) and sum("transit over the station" in m for m in lines) == 2
    xyz = [(round(kw["x"]), round(kw["y"]), round(kw["z"])) for name, kw in arm.calls if name == "set_position"]
    hx, hy, hz = (round(v * 1000) for v in G.station_hover())
    i = xyz.index((hx, hy, hz))
    assert xyz[i - 1] == (0, round(G.PILE_CENTRE[1] * 1000), hz)                 # straight up over the pile first
    px, py = (round(v * 1000) for v in zones[res.zone][:2])
    assert xyz[i + 1] == (px, py, hz) and xyz[i + 2][:2] == (px, py) and xyz[i + 2][2] < hz   # across high, then down


@pytest.mark.parametrize("attempts_only", [False, True])
def test_a_skip_at_the_hover_spends_the_pick_budget_only_with_the_old_rule(attempts_only):
    # issue #158 (FMEA S5): max_picks 2, the first look at p0 covered; the old rule stops after the skip and p1's pick
    import copy as _copy
    arm = ready_fake()
    zones = G.drop_zones()
    p1 = Detection("/World/phones/p1", "alpha", 0.60, 0.00, 0.008, 0.004, 0.0, True)
    p0 = Detection("/World/phones/p0", "golf", 0.50, 0.00, 0.016, 0.012, 0.0, True)
    per = ScriptedPerception([p1, p0], zones, arm)
    tries = []

    def refine(d):
        d = _copy.copy(d)
        tries.append(d.path)
        d.wrist_seen = True
        d.covered = d.path == "/World/phones/p0" and tries.count("/World/phones/p0") == 1
        return d

    results = sort_pile(arm, per, zones, SortSettings(max_picks=2, budget_attempts_only=attempts_only), log=lambda m: None, refine=refine)
    oks = [r.path for r in results if r.ok]
    assert oks == (["/World/phones/p1", "/World/phones/p0"] if attempts_only else ["/World/phones/p1"])
