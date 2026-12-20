"""The wrist pre-scan (cell.topness.prescan_poses, WristPrescan) and the fusion of its cloud into RankedPerception."""
import math
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from cell import topness as TP  # noqa: E402
from cell.perception import Detection  # noqa: E402

CENTRE = (0.0, 0.457)


def det(path, x, y, z):
    return Detection(path, "alpha", x, y, z, z - 0.004, 0.0, True, length=0.15, width=0.075, thickness=0.008)


def test_poses_three_two_one():
    p3 = TP.prescan_poses(CENTRE, tool_length_m=0.20, top_z_m=0.10)
    assert len(p3) == 3
    assert all(z == pytest.approx(250.0) for _, _, z in p3)            # camera 0.35 m over a 0.10 m top, 0.20 m tool
    assert [(round(x), round(y)) for x, y, _ in p3] == [(0, 387), (-70, 507), (70, 507)]
    p2 = TP.prescan_poses(CENTRE, 0.20, 0.10, n=2)
    assert [(round(x), round(y)) for x, y, _ in p2] == [(-70, 507), (70, 507)]
    assert TP.prescan_poses(CENTRE, 0.20, 0.10, n=1)[0][:2] == pytest.approx((0.0, 457.0))
    with pytest.raises(ValueError):
        TP.prescan_poses(CENTRE, 0.20, 0.10, n=4)


def test_poses_follow_the_top_and_never_go_below_the_hover():
    low = TP.prescan_poses(CENTRE, 0.20, top_z_m=0.0)
    assert low[0][2] == pytest.approx(150.0)                            # 0.35 - 0.20 = 0.15 m: the hover floor
    tall = TP.prescan_poses(CENTRE, 0.095, top_z_m=0.12)                 # the five-cup head is shorter
    assert tall[0][2] == pytest.approx((0.12 + 0.35 - 0.095) * 1000)


class DownCamera:
    """A straight-down pinhole camera over (cx, cy) at height h, 320 x 180 px, 87 deg."""

    def __init__(self, x, y, h, W=320, H=180):
        self.x, self.y, self.h, self.W, self.H = x, y, h, W, H
        self.f = (W / 2) / math.tan(math.radians(87.0) / 2)

    def pixels_to_world(self, u, v, d):
        u, v, d = (np.asarray(a, dtype=float) for a in (u, v, d))
        return np.stack([self.x + (u - (self.W - 1) / 2) * d / self.f, self.y - (v - (self.H - 1) / 2) * d / self.f, self.h - d], axis=-1)

    def render(self, height_fn):
        v, u = np.mgrid[0:self.H, 0:self.W]
        d = np.full((self.H, self.W), self.h, dtype=float)
        for _ in range(3):                                              # fixed point: the ray's ground point depends on the height
            w = self.pixels_to_world(u, v, d)
            d = self.h - height_fn(w[..., 0], w[..., 1])
        return d


def scene(x, y):
    """Phone a lies flat on the table at the centre (top 8 mm); phone b lies over a's right half (top 17 mm)."""
    cx, cy = CENTRE
    z = np.zeros_like(x)
    a = (np.abs(x - cx) <= 0.075) & (np.abs(y - cy) <= 0.0375)
    b = (x - cx >= 0.0) & (x - cx <= 0.15) & (np.abs(y - cy) <= 0.0375)
    z = np.where(a, 0.008, z)
    return np.where(b, 0.017, z)


class FakeArm:
    def __init__(self, fail_at=(), fail_code=-7):
        self.tcp, self.moves, self.fail_at, self.sim_time = None, [], set(fail_at), 0.0
        self.fail_code = fail_code       # -7 joint limit: a refusal (skipped); a fault code stops the scan (issue #71)

    def move_joint_space_to_pose_mm(self, x, y, z, **kw):
        self.moves.append((x, y, z, kw.get("speed_deg_s")))
        self.sim_time += 2.0
        if len(self.moves) in self.fail_at:
            return self.fail_code
        self.tcp = (x, y, z)
        return 0


class Rig:
    """capture() renders the scene from the camera where the arm put it (camera 0.20 m over the TCP)."""

    def __init__(self, arm):
        self.arm, self.cam = arm, None

    def capture(self):
        x, y, z = (v / 1000 for v in self.arm.tcp)
        self.cam = DownCamera(x, y, z + 0.20)
        return {"distance_to_image_plane": self.cam.render(scene)}


class Model:
    def __init__(self, rig):
        self.rig = rig

    def pixels_to_world(self, u, v, d):
        return self.rig.cam.pixels_to_world(u, v, d)


class Overhead:
    """The overhead's detections: it got b's position wrong (no overlap with a) and a's height too high."""

    def find_phones(self):
        return [det("a", CENTRE[0], CENTRE[1], 0.020), det("b", CENTRE[0] + 0.16, CENTRE[1], 0.017)]


def test_prescan_round_flies_the_poses_parks_and_keeps_the_cloud():
    arm = FakeArm()
    rig = Rig(arm)
    ps = TP.WristPrescan(arm, rig.capture, Model(rig), CENTRE, tool_length_m=0.20, speed_deg_s=60.0, park_mm=(0.0, -330.0, 350.0))
    ps()
    assert [m[:2] for m in arm.moves[:3]] == [(0.0, 387.0), (-70.0, 507.0), (70.0, 507.0)]
    assert arm.moves[3][:3] == (0.0, -330.0, 350.0) and all(m[3] == 60.0 for m in arm.moves)
    pts = ps.points()
    assert pts is not None and len(pts) > 300
    assert pts[:, 2].max() == pytest.approx(0.017, abs=1e-6)
    assert ps.rounds == 1 and ps.poses_ok == 3 and ps.per_round[0]["sim_s"] == pytest.approx(8.0)
    assert "1 rounds" in ps.summary()


def test_a_failed_pose_is_counted_and_the_rest_still_fuse():
    arm = FakeArm(fail_at={2})
    rig = Rig(arm)
    ps = TP.WristPrescan(arm, rig.capture, Model(rig), CENTRE, tool_length_m=0.20)
    ps()
    assert ps.poses_ok == 2 and ps.poses_failed == 1 and len(ps.points()) > 200


def test_the_prescan_cloud_reorders_the_overhead_ranking():
    inner = Overhead()
    alone = TP.RankedPerception(inner, lambda: None)
    assert [d.path for d in alone.pick_order()] == ["a", "b"]          # height alone: a (wrongly) first
    arm = FakeArm()
    rig = Rig(arm)
    ps = TP.WristPrescan(arm, rig.capture, Model(rig), CENTRE, tool_length_m=0.20)
    ranked = TP.RankedPerception(inner, ps.points)
    ps()
    assert [d.path for d in ranked.pick_order()] == ["b", "a"]         # the cloud sees b's face over half of a
    assert ranked.cloud_flags == 1
    assert ranked.last_top == pytest.approx(0.020)


def test_the_prescan_height_follows_the_overhead_top():
    arm = FakeArm()
    rig = Rig(arm)
    top = {"z": None}
    ps = TP.WristPrescan(arm, rig.capture, Model(rig), CENTRE, tool_length_m=0.20, top_fn=lambda: top["z"])
    ps()
    assert arm.moves[0][2] == pytest.approx(250.0)                      # nothing seen yet: the 0.10 m default
    top["z"] = 0.13
    ps()
    assert arm.moves[3][2] == pytest.approx(280.0)


def test_a_local_rescan_flies_one_pose_and_replaces_the_cloud_only_near_it():
    arm = FakeArm()
    rig = Rig(arm)
    lines = []
    ps = TP.WristPrescan(arm, rig.capture, Model(rig), CENTRE, tool_length_m=0.20, park_mm=(0.0, -330.0, 350.0), log=lines.append)
    ps(reason="initial")
    full = ps.points().copy()
    ps.local(CENTRE[0] + 0.05, CENTRE[1], radius_m=0.05, reason="target_changed")
    assert arm.moves[4][:2] == pytest.approx((50.0, 457.0)) and arm.moves[5][:3] == (0.0, -330.0, 350.0)   # one pose, then park
    pts = ps.points()
    far = np.hypot(full[:, 0] - CENTRE[0] - 0.05, full[:, 1] - CENTRE[1]) >= 0.05
    far_now = np.hypot(pts[:, 0] - CENTRE[0] - 0.05, pts[:, 1] - CENTRE[1]) >= 0.05
    assert far_now.sum() == far.sum()                                   # the cloud away from the local pose is the full scan's
    assert (~far_now).sum() > 50                                        # and near it the new pose's points
    assert ps.rounds == 2 and ps.local_rounds == 1 and ps.per_round[-1]["kind"] == "local"
    assert "local centred" in lines[-1] and "reason target_changed" in lines[-1]
    assert "2 rounds (1 local)" in ps.summary()
