"""Drop recovery (PLAN.md decisions of 2026-12-18) on the fake arm: a phone lost during a
carry is noticed before the set-down, the pile carries on, and the clean-up pass finds it again
with the wrist camera and the overhead, subtracts the deliberate placements, re-sorts the strays
and hands what it cannot reach or see to the operator."""
import math

from cell import cleanup as CL
from cell import geometry as G
from cell.arm_fake import FakeArm
from cell.perception import Detection, Perception
from cell.sorting import SortSettings, sort_pile, summarize

THICK = 0.008


class WorldArm(FakeArm):
    """A fake arm that knows where its phones are: a grip takes the phone under the cup, a joint-space
    move carries it (and drops it when scheduled), a release puts it down (on the stack, at the pad)."""

    def __init__(self, zones):
        super().__init__()
        self.connect(); self.motion_enable(True); self.set_mode(0); self.set_state(0)
        self.zones = zones
        self.phones = {}                 # path -> {"model", "x", "y", "z_top", "held", "hidden"}
        self.drop_carries = set()        # indexes of the carries (joint moves holding a phone) that let go
        self.drop_xy = None              # force where a dropped phone comes to rest
        self.carries = 0
        self.held = None

    def add(self, path, model, x, y):
        self.phones[path] = {"model": model, "x": x, "y": y, "z_top": THICK, "held": False, "hidden": False}

    def _tcp(self):
        return self.get_position()[1]

    def set_vacuum_gripper(self, on, wait=False, timeout=3, delay_sec=None, sync=True, hardware_version=1):
        if on:
            x, y = self._tcp()[:2]
            near = [(math.hypot(p["x"] * 1000 - x, p["y"] * 1000 - y), k) for k, p in self.phones.items() if not p["held"]]
            near = [n for n in near if n[0] < 20.0]
            self.held = min(near)[1] if near else None
            if self.held:
                self.phones[self.held]["held"] = True
            self.object_under_cup = self.held is not None
        else:
            if self.held:
                p = self.phones[self.held]
                x, y = self._tcp()[:2]
                p["x"], p["y"], p["held"] = x / 1000, y / 1000, False
                under = sum(1 for k, q in self.phones.items() if k != self.held and not q["held"]
                            and math.hypot(q["x"] - p["x"], q["y"] - p["y"]) < 0.03)
                p["z_top"] = (under + 1) * THICK
            self.held = None
            self.object_under_cup = False
        return super().set_vacuum_gripper(on, wait=wait, timeout=timeout)

    @staticmethod
    def _default_drop(tx, ty):
        """Where a phone lost on the way to (tx, ty) comes to rest: on the line from the pile centre,
        0.15 m clear of the pile patch, so the loop does not just pick it up again as a pile phone."""
        cx, cy = G.PILE_CENTRE
        d = math.hypot(tx - cx, ty - cy) or 1.0
        r = G.PILE_SIZE + 0.15
        return cx + (tx - cx) * r / d, cy + (ty - cy) * r / d

    def move_joint_space_to_pose_mm(self, x, y, z, tool_down=True, yaw_deg=0.0, speed_deg_s=None, mvacc_deg_s2=None, wait=True, timeout=None):
        x0, y0 = self._tcp()[:2]
        holding = self.held is not None
        code = super().move_joint_space_to_pose_mm(x, y, z, tool_down=tool_down, yaw_deg=yaw_deg, wait=wait, timeout=timeout)
        if holding and code == 0:
            p = self.phones[self.held]
            if self.carries in self.drop_carries:
                p["x"], p["y"] = self.drop_xy or self._default_drop(x / 1000, y / 1000)
                under = sum(1 for k, q in self.phones.items() if k != self.held and not q["held"]
                            and math.hypot(q["x"] - p["x"], q["y"] - p["y"]) < 0.03)
                p["z_top"], p["held"] = (under + 1) * THICK, False
                self.held, self.object_under_cup = None, False
            self.carries += 1
        return code


class WorldPerception(Perception):
    def __init__(self, arm):
        self.arm = arm

    def _det(self, path, p, scan=None):
        return Detection(path, p["model"], p["x"], p["y"], p["z_top"], p["z_top"] / 2, 10.0, True)

    def _visible(self):
        # a camera above sees the top phone of a stack, not the ones under it
        out = []
        for k, p in self.arm.phones.items():
            if p["held"] or p["hidden"]:
                continue
            if any(q is not p and not q["held"] and math.hypot(q["x"] - p["x"], q["y"] - p["y"]) < 0.03 and q["z_top"] > p["z_top"]
                   for q in self.arm.phones.values()):
                continue
            out.append((k, p))
        return out

    def find_phones(self):                     # the overhead as the loop uses it: the pile only
        return [self._det(k, p) for k, p in self._visible() if math.hypot(p["x"] - G.PILE_CENTRE[0], p["y"] - G.PILE_CENTRE[1]) < G.PILE_SIZE]

    def overhead_all(self):
        return [self._det(k, p) for k, p in self._visible()]

    def scan_frame(self):                      # a wrist frame: what lies in the square under the arm
        x, y = (v / 1000 for v in self.arm._tcp()[:2])
        half = CL.tile_side() / 2
        return [self._det(k, p) for k, p in self._visible() if abs(p["x"] - x) <= half and abs(p["y"] - y) <= half]

    def classify(self, det):
        return det.model


def world(n_pile=2, **kw):
    zones = G.drop_zones()
    arm = WorldArm(zones)
    for i in range(n_pile):
        arm.add(f"/World/phones/p{i}", "alpha", G.PILE_CENTRE[0] + 0.04 * i, G.PILE_CENTRE[1] - 0.05 * i)   # on the pile, under cam1
    per = WorldPerception(arm)
    return arm, per, zones


def run(arm, per, zones, **settings):
    logs = []
    s = SortSettings(**settings)
    res = sort_pile(arm, per, zones, s, log=logs.append, scan_frame=per.scan_frame, overhead_all=per.overhead_all)
    return res, logs


def on_pad(arm, zones, model="alpha"):
    zx, zy, _ = zones[model]
    return [k for k, p in arm.phones.items() if math.hypot(p["x"] - zx, p["y"] - zy) < 0.05]


# --- the carry check ---------------------------------------------------------------
def test_a_drop_is_detected_after_the_carry_and_not_placed():
    arm, per, zones = world()
    arm.drop_carries = {0}
    res, logs = run(arm, per, zones, cleanup=False)
    first = res[0]
    assert first.dropped and not first.ok and first.note == "dropped in transit" and first.drop_segment == "pad transit"
    assert len(res.drops) == 1 and res.drops[0]["segment"] == "pad transit"
    assert any(m.startswith("RESULT   dropped in transit after pad transit: alpha, clean-up at the end") for m in logs)
    assert on_pad(arm, zones) == ["/World/phones/p1"]          # the other phone only: the dropped one was not set down
    assert "dropped 1" in summarize(res)
    assert not res.cleanup_ran                                  # cleanup off: nothing flown
    # the dropped phone's pad was never visited: the set-down descend of the first pick did not happen
    zx, zy, _ = zones["alpha"]
    descends = [c for c in arm.calls if c[0] == "set_position" and c[1].get("x") is not None and abs(c[1]["x"] - zx * 1000) < 1
                and c[1].get("z") is not None and c[1]["z"] < 100]
    assert len(descends) == 1                                  # only the second phone's


def test_pad_stack_counts_only_phones_set_down():
    arm, per, zones = world()
    arm.drop_carries = {0}
    stacks = {}
    logs = []
    res = sort_pile(arm, per, zones, SortSettings(cleanup=False), log=logs.append, stacks=stacks)
    assert stacks == {"alpha": 1}


# --- the clean-up pass -------------------------------------------------------------
def test_cleanup_finds_the_dropped_phone_and_sorts_it():
    arm, per, zones = world()
    arm.drop_carries = {0}
    res, logs = run(arm, per, zones)
    assert res.cleanup_ran and res.strays_found == 1 and res.strays_sorted == 1 and res.operator_items == []
    assert sorted(on_pad(arm, zones)) == ["/World/phones/p0", "/World/phones/p1"]
    assert res[-1].cleanup and res[-1].ok
    assert res.cleanup_log["frames"] >= 1 and res.cleanup_log["flown"] >= 1
    assert any("clean-up" in m and "re-picking" in m for m in logs)
    assert not any(m.startswith("RESULT operator") for m in logs)


def test_cleanup_does_not_run_without_drops_unless_asked():
    arm, per, zones = world()
    res, logs = run(arm, per, zones)
    assert not res.cleanup_ran and res.drops == []
    arm, per, zones = world()
    res, logs = run(arm, per, zones, cleanup_always=True)
    assert res.cleanup_ran and res.strays_found == 0 and res.operator_items == []   # both phones on the pad are placements


def test_placements_are_subtracted_not_picked_again():
    arm, per, zones = world(n_pile=3)
    arm.drop_carries = {1}
    res, logs = run(arm, per, zones)
    assert res.strays_found == 1                                # the two phones on the pad are not strays
    assert res.cleanup_log["merged"] == 2                    # the stack's top and the stray
    assert sum(1 for r in res if r.cleanup) == 1
    assert len(on_pad(arm, zones)) == 3


def test_a_phone_dropped_onto_the_stack_is_resorted():
    arm, per, zones = world()
    zx, zy, _ = zones["alpha"]
    arm.drop_carries = {1}                                      # the second carry lets go over the pad that holds the first phone
    arm.drop_xy = (zx + 0.005, zy)
    res, logs = run(arm, per, zones)
    assert res.drops and res.strays_found == 1 and res.strays_sorted == 1, logs
    assert len(on_pad(arm, zones)) == 2


def test_an_unreachable_stray_goes_to_the_operator():
    arm, per, zones = world()
    arm.drop_carries = {0}
    arm.drop_xy = (0.0, 0.95)                                   # 950 mm from the base: past the arm's reach
    res, logs = run(arm, per, zones)
    assert res.strays_found == 1 and res.strays_sorted == 0
    assert len(res.operator_items) == 1 and "out of reach" in res.operator_items[0]
    assert any(m.startswith("RESULT operator: 1 phone(s) to collect by hand: ") and "out of reach" in m for m in logs)
    assert "/World/phones/p0" not in on_pad(arm, zones)


def test_a_drop_never_seen_again_is_reported_not_seen():
    arm, per, zones = world()
    arm.drop_carries = {0}
    orig = arm.move_joint_space_to_pose_mm

    def hide(*a, **k):
        c = orig(*a, **k)
        if arm.carries >= 1 and "/World/phones/p0" in arm.phones and not arm.phones["/World/phones/p0"]["held"]:
            arm.phones["/World/phones/p0"]["hidden"] = True     # under a shelf: neither camera sees it
        return c
    arm.move_joint_space_to_pose_mm = hide
    res, logs = run(arm, per, zones, expected_phones=2)
    assert res.strays_found == 0 and res.operator_items == ["not seen"]
    assert any(m.startswith("RESULT operator: 1 phone(s) to collect by hand: not seen") for m in logs)


# --- the geometry --------------------------------------------------------------------
def test_scan_poses_tile_the_work_area():
    poses = CL.scan_poses(0.20)
    side = CL.tile_side()
    pts = CL.required_points()
    assert pts and CL.covered(poses, pts, side) == 1.0
    assert 6 <= len(poses) <= 30
    assert all(abs(z - (CL.SCAN_CAMERA_HEIGHT_M - 0.20) * 1000) < 1e-6 for _, _, z in poses)
    # the pile patch is skipped, the pads and the station surroundings are not
    assert not any(math.hypot(x - G.PILE_CENTRE[0], y - G.PILE_CENTRE[1]) < G.PILE_SIZE for x, y in pts)
    for name, (zx, zy, _) in G.drop_zones().items():
        assert any(abs(zx - x / 1000) <= side / 2 and abs(zy - y / 1000) <= side / 2 for x, y, _ in poses), name
    sx, sy = G.STATION
    assert CL.covered(poses, [(sx, sy)], side) == 1.0
    # a serpentine: consecutive poses never jump by more than a tile pitch plus a column step
    for a, b in zip(poses, poses[1:]):
        assert math.hypot(a[0] - b[0], a[1] - b[1]) / 1000 < 1.3


def test_merge_and_placement_rules():
    def d(x, y, z=0.008, scan="wrist", conf=1.0):
        det = Detection("p", "alpha", x, y, z, z / 2, 0.0, True, confidence=conf)
        det._scan = scan
        return det
    merged = CL.merge_detections([d(0.1, 0.1, scan="overhead"), d(0.13, 0.1), d(0.4, 0.4, scan="overhead")])
    assert len(merged) == 2 and merged[0]._scan == "wrist"      # 30 mm apart: one phone, the wrist's view kept
    assert len(CL.merge_detections([d(0.1, 0.1), d(0.2, 0.1)])) == 2
    sd = [{"x": 0.0, "y": 0.5, "zone": "alpha"}]
    top = lambda s: 2 * THICK                                    # two phones on the stack
    assert CL.is_placement(d(0.03, 0.5, z=2 * THICK), sd, 60, top)           # the stack's top
    assert not CL.is_placement(d(0.03, 0.5, z=3 * THICK), sd, 60, top)       # one more on it: a stray
    assert CL.is_placement(d(0.03, 0.5, z=3 * THICK, scan="overhead"), sd, 60, top)   # overhead height is not trusted
    assert not CL.is_placement(d(0.2, 0.5), sd, 60, top)                     # 200 mm away


def test_things_that_are_not_loose_phones_are_ignored():
    zones = G.drop_zones()
    zx, zy, _ = zones["alpha"]

    def d(x, y, z, scan):
        det = Detection("p", None, x, y, z, z / 2, 0.0, None)
        det._scan = scan
        return det
    assert CL.not_a_phone_why(d(0.03, 0.05, 0.01, "wrist"), zones) == "at the base"
    assert CL.not_a_phone_why(d(G.STATION[0], G.STATION[1], 0.05, "wrist"), zones) == "in the station"
    assert CL.not_a_phone_why(d(0.0, 0.4, 0.001, "wrist"), zones) == "too flat"
    assert CL.not_a_phone_why(d(zx, zy, 0.0, "overhead"), zones) == "overhead only, on a pad"
    assert CL.not_a_phone_why(d(zx, zy, 0.008, "wrist"), zones) == ""          # the wrist sees a phone on a pad
    assert CL.not_a_phone_why(d(0.0, 0.4, 0.008, "overhead"), zones) == ""


def _det(x, y, z_top=0.012, scan="wrist"):
    d = Detection("d", "alpha", x, y, z_top, z_top / 2, 0.0, True)
    d._scan = scan
    return d


def test_a_phone_on_a_pad_with_a_setdown_is_a_placement_wherever_on_the_pad_it_lies():
    """drops20 of 2026-12-19: a phone set down 58 mm off the pad centre was 'a stray' once the 60 mm circle missed it."""
    zones = G.legacy_pad_layout()
    ax, ay, yaw = zones["apple"]
    sd = [{"x": ax, "y": ay, "zone": "apple"}]
    top = lambda s: 0.008                                         # one phone on the pad
    near = _det(ax + 0.075, ay + 0.02)                            # 78 mm away, still on the pad rectangle
    assert CL.strays_of([near], sd, top, 60.0) == [near]          # the old rule: beyond the circle, a stray
    assert CL.strays_of([near], sd, top, 60.0, zones) == []
    other = zones["samsung"]
    elsewhere = _det(other[0], other[1])                          # on a pad that has no set-down
    assert CL.strays_of([elsewhere], sd, top, 60.0, zones) == [elsewhere]
    high = _det(ax + 0.075, ay + 0.02, z_top=0.030)               # fell onto the stack: higher than the loop's stack
    assert CL.strays_of([high], sd, top, 60.0, zones) == [high]


def test_accounting_reconciles_to_the_expected_phones():
    arm, per, zones = world(n_pile=3)
    arm.drop_carries = {1}
    res, logs = run(arm, per, zones, expected_phones=3)
    a = res.accounting
    assert a["N"] == 3 and a["placed"] == 3 and a["operator"] == 0 and a["unaccounted"] == 0 and a["over"] == 0
    assert any(l.startswith("RESULT accounting: N 3 = placed 3 + operator 0") and l.endswith("reconciles") for l in logs), logs[-6:]


def test_accounting_counts_a_phone_never_seen_as_operator_not_seen():
    arm, per, zones = world(n_pile=3)
    res, logs = run(arm, per, zones, expected_phones=4)            # one phone more than the world holds
    a = res.accounting
    assert a["placed"] == 3 and a["N"] == 4 and a["placed"] + a["operator"] + a["unaccounted"] == 4


def test_a_full_pad_stops_the_run_for_the_operator():
    """issue #98 (owner, 2026-12-20): the third phone finds its pad at the cap: the run stops, one operator item for both."""
    arm, per, zones = world(n_pile=4)
    res, logs = run(arm, per, zones, expected_phones=4, max_stack=2)
    assert len(on_pad(arm, zones)) == 2                              # the cap is two
    assert res.stop_reason == "pads full for alpha (code -915)" and any("STOP: pads full for alpha" in l for l in logs)
    assert any("warning: pad alpha holds 2" in l for l in logs)
    assert len(res.operator_items) == 1 and "2 phone(s) left in the pile" in res.operator_items[0]
    assert not res.cleanup_ran                                       # a stop: no clean-up, no new pick
    a = res.accounting
    assert a["placed"] == 2 and a["operator"] == 1 and a["unaccounted"] == 1 and a["left_at_stop"] == 2


def test_cleanup_runs_when_fewer_phones_were_placed_than_expected():
    """dumped_spill: phones that spilled off the pile patch are never offered, nothing was dropped, the pass did not run."""
    arm, per, zones = world()
    res, logs = run(arm, per, zones, expected_phones=3)       # two on the table, three expected
    assert res.cleanup_ran and res.operator_items == ["not seen"]
    arm, per, zones = world()
    res, logs = run(arm, per, zones, expected_phones=2)       # all there: no pass
    assert not res.cleanup_ran
    arm, per, zones = world()
    res, logs = run(arm, per, zones, expected_phones=3, cleanup_on_shortfall=False)
    assert not res.cleanup_ran
