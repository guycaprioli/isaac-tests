"""cell.sorting on the fake arm and a scripted perception: the loop logic without a simulator."""
from functools import partial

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
    zones = G.brand_zones()
    for brand in ("apple", "samsung", "google", "motorola", "other", "nokia", None):
        assert brand_zone_of(_det("m", brand, 0.9)) in zones
        assert brand_zone_of(_det("m", brand, 0.1)) in zones


def test_sort_pile_by_brand_stacks_per_brand_and_fills_the_unknown_bin():
    arm = ready_fake()
    zones = G.brand_zones()
    zone_of = partial(brand_zone_of, lookup={"hotel": "motorola"}, threshold=0.8)
    dets = [Detection(f"/World/phones/p{i}", m, 0.5 + 0.02 * i, -0.1 * i, 0.008, 0.004, 10.0 * i, True,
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
