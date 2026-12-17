"""cell.sorting on the fake arm and a scripted perception: the loop logic without a simulator."""
from cell.arm_fake import FakeArm
from cell.perception import Detection, Perception
from cell.sorting import SortSettings, pick_and_place, sort_pile, summarize
from cell import geometry as G


class ScriptedPerception(Perception):
    """Hands out a fixed list; the n-th phone counts as placed in its zone once the
    arm has released the cup n times (the loop picks them in list order)."""
    def __init__(self, dets, zones, arm):
        self.dets, self.zones, self.arm = dets, zones, arm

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
                zx, zy, _ = self.zones[d.model]
                out.append(Detection(d.path, d.model, zx, zy, d.z_top, d.z_centre, d.yaw_deg, d.face_up))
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
