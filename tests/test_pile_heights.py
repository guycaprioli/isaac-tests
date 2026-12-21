"""The loop's heights from the measured pile top on the fake arm (issues #114, #161; FMEA row G10): a 12 in pile raises the
hover, the carry and the swing back; a low pile leaves every move as it was; an unknown top refuses the first move; the
pre-scan's far-edge pose over a tall pile is brought down or skipped and reported."""
import math

import numpy as np

from cell import geometry as G
from cell import pile_top as PT
from cell import topness as TP
from cell.arm_fake import FakeArm
from cell.perception import Detection
from cell.sorting import SortSettings, sort_pile

from tests.test_sorting import ScriptedPerception, _moves, ready_fake


def pile(arm):
    """Two phones in the pile patch (the pile hover is over the patch), sorted to their model pads."""
    zones = G.drop_zones()
    cx, cy = G.PILE_CENTRE
    dets = [Detection(f"/World/phones/p{i}", m, cx + 0.03 * i, cy - 0.02 * i, 0.05, 0.046, 15.0 * i, True)
            for i, m in enumerate(("alpha", "golf"))]
    return zones, ScriptedPerception(dets, zones, arm)


def run(top, **kw):
    arm = ready_fake()
    zones, per = pile(arm)
    logs = []
    fn = None if top == "unwired" else (lambda: top)
    res = sort_pile(arm, per, zones, SortSettings(pile_top_fn=fn, **kw), log=logs.append)
    return arm, res, logs


def zs(arm):
    return [round(m["z"], 1) for m in _moves(arm)]


def over_pile(m):
    return math.hypot(m["x"] / 1000 - G.PILE_CENTRE[0], m["y"] / 1000 - G.PILE_CENTRE[1]) < PT.PILE_TOP_RADIUS_M


def test_a_low_pile_leaves_every_move_as_today():
    base, r0, _ = run("unwired")
    for z in (0.05, 0.10):
        arm, res, logs = run(PT.PileTop(z, True))
        assert zs(arm) == zs(base) and all(r.ok for r in res)
        assert all(not row["tall"] and row["hover_mm"] == 150.0 for row in res.pile_heights)
        assert any("fixed (top at or below the assumed 0.10 m)" in l for l in logs)
    assert max(zs(base)) == 150.0


def test_a_12_in_pile_raises_the_hover_the_carry_and_the_swing_back():
    arm, res, logs = run(PT.PileTop(0.305, True))
    assert all(r.ok for r in res), [r.note for r in res]
    moves = _moves(arm)
    assert max(m["z"] for m in moves) == 455.0
    # no move with its target over the pile patch runs under 455 mm unless it is the vertical pick line itself
    # (a descent or a lift at the pick's x, y: the pick is in the pile)
    picks = {(round(d.x * 1000), round(d.y * 1000)) for d in res[0:0]} or {(round(m["x"]), round(m["y"])) for m in moves if m["z"] < 100}
    for m in moves:
        if over_pile(m) and m["z"] < 455.0 - 1:
            assert (round(m["x"]), round(m["y"])) in picks, m
    # every pad visit is at the carry height first, then straight down: the swing back starts there too
    zones = G.drop_zones()
    pad_xy = {(round(z[0] * 1000), round(z[1] * 1000)) for z in zones.values()}
    pad_moves = [m for m in moves if (round(m["x"]), round(m["y"])) in pad_xy]
    assert pad_moves and pad_moves[0]["z"] == 455.0 and pad_moves[-1]["z"] == 455.0
    assert all(row["tall"] and row["hover_mm"] == 455.0 for row in res.pile_heights)
    assert any("455 mm (top + margin)" in l for l in logs)


def test_an_unknown_top_refuses_the_first_move_with_a_reason():
    arm, res, logs = run(PT.PileTop(None, False, reason="no overhead frame yet"))
    assert _moves(arm) == [] and len(res) == 0
    assert res.stop_code == PT.CODE_PILE_TOP_UNKNOWN and "pile top unknown (no overhead frame yet)" in res.stop_reason
    assert any(l.startswith("RESULT STOP: pile top unknown") for l in logs)


def test_a_pile_past_the_envelope_stops_before_any_move():
    arm, res, _ = run(PT.PileTop(0.40, True))
    assert _moves(arm) == [] and res.stop_code == PT.CODE_PILE_TOO_TALL and "envelope" in res.stop_reason


def test_a_transit_planned_under_the_floor_is_refused():
    """The endpoint check behind the raise: a transit whose start and end sit at the floor already is not raised; the
    refusal fires for a plan the raise cannot fix (here a floor set above the arm's start with the target over the pile)."""
    why = PT.transit_under_top((0.0, 300.0, 150.0), (0.0, 457.0, 150.0), 455.0, G.PILE_CENTRE)
    assert "under the 455 mm" in why


class ReachArm(FakeArm):
    """A fake arm whose IK refuses tool-down poses farther than 0.62 m from the base above TCP z_max_mm (issue #161: the far
    edge of the patch, 0.68 m out, is out of reach tool-down high up) and anything past 0.80 m."""

    def __init__(self, z_max_mm):
        super().__init__()
        self.connect(); self.motion_enable(True); self.set_mode(0); self.set_state(0)

        def ik(x, y, z, roll, pitch, yaw):
            r = math.hypot(x, y) / 1000
            if r > 0.80 or (r > 0.62 and z > z_max_mm):
                return -8, None
            return 0, [0.0] * 6
        self.ik_fn = ik


FRAME = {"distance_to_image_plane": np.full((8, 8), 0.5)}


class NoCloud:
    def pixels_to_world(self, u, v, d):
        return np.zeros((len(np.atleast_1d(u)), 3))


def test_the_far_edge_prescan_pose_over_a_12_in_pile_is_skipped_and_reported():
    """The camera is 0.35 m over the top on the flange, 0.20 m above the TCP: over a 12 in pile the pose is TCP 0.455 m,
    the pile hover itself, so there is nothing lower to fly: out of reach there, it is skipped and reported."""
    arm, logs = ReachArm(400.0), []
    scan = TP.WristPrescan(arm, lambda: FRAME, NoCloud(), G.PILE_CENTRE, 0.20, n_poses=3, top_fn=lambda: 0.305,
                           min_tcp_fn=lambda: 0.455, log=logs.append)
    scan.local(0.0, 0.68)                             # the far edge of the patch, 0.68 m from the base
    assert scan.poses_skipped_reach == 1 and scan.poses_ok == 0 and _moves(arm) == []
    assert any("out of reach tool-down, also at TCP z 455 mm; skipped (0.680 m from the base)" in l for l in logs)
    assert "1 skipped for reach" in scan.summary() and scan.reach_log[0]["action"] == "skipped"
    scan()                                            # the centre poses are in reach and flown at the pile hover
    assert scan.poses_ok == 3 and all(m["z"] == 455.0 for m in _moves(arm)[-3:])


def test_a_far_pose_above_the_hover_is_flown_lower():
    """A low pile: the pose (TCP 0.25 m) is above the 0.15 m hover; out of reach there and in reach at the hover it comes down."""
    arm, logs = ReachArm(200.0), []
    scan = TP.WristPrescan(arm, lambda: FRAME, NoCloud(), G.PILE_CENTRE, 0.20, n_poses=1, top_fn=lambda: 0.10, log=logs.append)
    scan.local(0.0, 0.68)
    assert scan.poses_lowered == 1 and scan.poses_ok == 1 and _moves(arm)[-1]["z"] == 150.0
    assert any("flown lower at TCP z 150 mm" in l for l in logs)


def test_the_prescan_keeps_its_old_floor_when_nothing_is_wired():
    poses = TP.prescan_poses(G.PILE_CENTRE, 0.20, 0.10, 3)
    assert all(abs(p[2] - 250.0) < 1e-6 for p in poses)
    scan = TP.WristPrescan(ready_fake(), lambda: {}, None, G.PILE_CENTRE, 0.20)
    assert scan._min_tcp() == 0.15


def test_the_prescan_cloud_cut_follows_only_a_tall_top():
    low = TP.WristPrescan(ready_fake(), lambda: {}, None, G.PILE_CENTRE, 0.20, top_fn=lambda: 0.10)
    tall = TP.WristPrescan(ready_fake(), lambda: {}, None, G.PILE_CENTRE, 0.20, top_fn=lambda: 0.305)
    assert low._z_max() == TP.PRESCAN_Z_MAX_M and abs(tall._z_max() - 0.355) < 1e-9
