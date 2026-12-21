"""cell.jaw_check: the jaw pick pre-check on synthetic clouds (issue #167, FMEA E10 to E12)."""
import math

import numpy as np
import pytest

from cell import jaw_check as J
from cell import tools as T

W, L, TH = 0.070, 0.145, 0.008          # a phone 70 x 145 x 8 mm lying flat at the origin, long axis along x


def phone(cx=0.0, cy=0.0, z0=0.0, yaw=0.0, w=W, l=L, th=TH, tilt_about_long_deg=0.0):
    ca, sa = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    t = math.radians(tilt_about_long_deg)
    ax = np.array([ca, sa, 0.0])
    ay = np.array([-sa * math.cos(t), ca * math.cos(t), math.sin(t)])
    az = np.cross(ax, ay)
    centre = np.array([cx, cy, z0 + th / 2])
    return J.box_surface_points(centre, np.vstack([ax, ay, az]), (l / 2, w / 2, th / 2))


def cloud(*parts):
    return np.vstack([J.table_points((0.0, 0.0))] + list(parts))


def check(pts, spec=T.FINGERS, **kw):
    return J.jaw_access(pts, (0.0, 0.0), 0.0, W, TH, TH, spec, **kw)


def test_lone_phone_on_the_table_is_free_on_both_edges():
    a = check(cloud(phone()))
    assert a.ok and a.kind == "ok" and a.body_block == 0
    assert all(s.seen and not s.blocked and s.n_block == 0 for s in a.sides)
    assert a.grip_z_m == pytest.approx(0.001)                           # the pad bottoms 1 mm over the table
    assert a.strip_mm == pytest.approx((30.0, 1.5, 15.0))               # 20 mm pad + 2 x 5; 3 + 10 + 2 mm out


def test_neighbour_touching_a_long_edge_blocks_that_side():
    a = check(cloud(phone(), phone(cy=W + 0.0005)))                     # side by side, 0.5 mm apart
    assert not a.ok and a.kind == "edge" and "edge +1 blocked" in a.reason
    plus = next(s for s in a.sides if s.side == 1)
    assert plus.blocked and plus.gap_mm == pytest.approx(2.0, abs=1.1) and plus.top_mm == pytest.approx(7.0, abs=0.6)
    assert not next(s for s in a.sides if s.side == -1).blocked


def test_neighbour_clear_of_the_pad_slot_is_free():
    a = check(cloud(phone(), phone(cy=-(W + 0.016))))                   # 16 mm off the edge: past the 15 mm slot
    assert a.ok


def test_neighbour_at_the_end_does_not_block_the_long_edges():
    a = check(cloud(phone(), phone(cx=L + 0.002)))                      # end to end, 2 mm apart
    assert a.ok


def test_phone_under_the_target_stays_below_the_grip():
    # stacked: the target lies on a wider phone; the lower phone's face sits 1 mm under the pad bottoms
    lower = phone(z0=0.0, w=0.076, l=0.155)
    target_z0 = TH
    a = J.jaw_access(cloud(lower, phone(z0=target_z0)), (0, 0), 0.0, W, target_z0 + TH, TH, T.FINGERS)
    assert a.ok, a.reason


def test_neighbour_leaning_on_a_long_edge_blocks():
    # leaning 30 deg toward the target, its raised edge 3 mm off the target's long edge and 27 to 35 mm up
    lean = phone(cy=W / 2 + 0.003 + 0.0303, z0=0.0175 - TH / 2 + 0.0035, tilt_about_long_deg=-30.0)
    a = check(cloud(phone(), lean))
    assert not a.ok and a.kind == "edge"


def test_tall_object_under_the_body_refuses_as_body():
    # a phone standing on its long edge across the target's end, inside the body's 45 mm but past the pad strips
    stand = J.box_surface_points(np.array([0.020, 0.0, 0.04]), np.eye(3)[[1, 2, 0]], (0.06, 0.04, 0.004))
    a = check(cloud(phone(), stand))
    assert not a.ok and a.kind == "body" and a.body_block > 0


def test_unseen_side_is_reported_and_refused_only_when_asked():
    pts = cloud(phone())
    shade = (pts[:, 1] > W / 2 + 0.001) & (pts[:, 1] < W / 2 + 0.020) & (np.abs(pts[:, 0]) < 0.02)
    hidden = pts[~shade]                                                # the near pad's shadow over the +1 strip
    a = check(hidden)
    assert a.ok and a.unseen_sides == 1 and not next(s for s in a.sides if s.side == 1).seen
    r = check(hidden, unseen="refuse")
    assert not r.ok and r.kind == "unseen" and "edge +1 not seen" in r.reason


def test_too_narrow_a_width_finds_the_phone_itself():
    a = J.jaw_access(cloud(phone()), (0, 0), 0.0, W - 0.008, TH, TH, T.FINGERS)   # width read 8 mm short
    assert not a.ok and a.kind == "edge"                                # the pads would land on the face


def test_yaw_turns_the_strips_with_the_phone():
    p = cloud(phone(yaw=37.0), phone(yaw=37.0, cx=-math.sin(math.radians(37)) * (W + 0.001), cy=math.cos(math.radians(37)) * (W + 0.001)))
    assert not J.jaw_access(p, (0, 0), 37.0, W, TH, TH, T.FINGERS).ok
    assert J.jaw_access(cloud(phone(yaw=37.0)), (0, 0), 37.0, W, TH, TH, T.FINGERS).ok


def test_bio_needs_a_wider_slot():
    a = check(cloud(phone(), phone(cy=-(W + 0.0135))), spec=T.BIO)    # 13.5 mm out: inside the BIO's 3 + 8 + 2 mm? no: 13 mm
    assert a.strip_mm[2] == pytest.approx(13.0) and a.ok
    b = check(cloud(phone(), phone(cy=-(W + 0.0135))), spec=T.FINGERS)   # the G2's 10 mm pads need 15 mm
    assert not b.ok


def test_cup_tool_is_refused():
    with pytest.raises(ValueError):
        J.jaw_access(np.zeros((1, 3)), (0, 0), 0.0, W, TH, TH, T.CUP30)


# ----- the BIO as built: an off-axis TCP, the body beyond one end of the phone (issue #167) ---------------
def stack_at(cx, cy, n, yaw=0.0):
    return np.vstack([phone(cx=cx, cy=cy, z0=k * TH, yaw=yaw) for k in range(n)])


def test_bio_l_body_lies_beyond_the_end_the_tool_yaw_points_away_from():
    # tool yaw 90 on a phone along x: the tool's y is +x, the body at -153 to -78 mm along it: beyond the phone's -x end
    tall = stack_at(-0.115, 0.0, 3)                                     # three phones (24 mm) beyond the -x end
    a = J.jaw_access(cloud(phone(), tall), (0, 0), 0.0, W, TH, TH, T.BIO_L, tool_yaw_deg=90.0)
    assert not a.ok and a.kind == "body", a.reason
    b = J.jaw_access(cloud(phone(), tall), (0, 0), 0.0, W, TH, TH, T.BIO_L, tool_yaw_deg=-90.0)   # the other end: free
    assert b.ok, b.reason


def test_bio_l_body_clears_a_neighbour_at_the_targets_level():
    flat = phone(cx=-(L + 0.003))                                       # end to end on the table: its top 8 mm, the body's underside 16 mm
    assert J.jaw_access(cloud(phone(), flat), (0, 0), 0.0, W, TH, TH, T.BIO_L, tool_yaw_deg=90.0).ok


def test_bio_l_finger_bar_passes_over_a_low_neighbour_but_not_a_tall_one_beside_the_edge():
    # touching the +y long edge only beyond the pads (x from -45 to -95 mm), on the bar's side of the grip
    low = J.box_surface_points(np.array([-0.070, W / 2 + 0.010, TH / 2]), np.eye(3), (0.025, 0.010, TH / 2))
    assert J.jaw_access(cloud(phone(), low), (0, 0), 0.0, W, TH, TH, T.BIO_L, tool_yaw_deg=90.0).ok
    tall = J.box_surface_points(np.array([-0.070, W / 2 + 0.010, 0.015]), np.eye(3), (0.025, 0.010, 0.015))
    a = J.jaw_access(cloud(phone(), tall), (0, 0), 0.0, W, TH, TH, T.BIO_L, tool_yaw_deg=90.0)
    assert not a.ok and a.kind == "edge"
    # the same block on the far side of the grip (where no bar runs) is outside the 45 mm pad window: free
    far = J.box_surface_points(np.array([0.070, W / 2 + 0.010, 0.015]), np.eye(3), (0.025, 0.010, 0.015))
    assert J.jaw_access(cloud(phone(), far), (0, 0), 0.0, W, TH, TH, T.BIO_L, tool_yaw_deg=90.0).ok


def test_bio_l_spec_geometry():
    """The verified STEP numbers (#168, results/area-3-tool-stack.md section 7) in the TCP frame."""
    assert T.BIO_L.tcp_xyz == (0.0, 0.1355, 0.0595) and T.BIO_L.kind == "jaws" and T.BIO_L.mount == "reversed"
    x0, x1, y0, y1, z0 = T.BIO_L.body_box
    assert x1 - x0 == pytest.approx(0.165) and T.BIO_L.tcp_xyz[1] + y0 == pytest.approx(-0.017)   # 17 mm behind the axis
    assert T.BIO_L.tcp_xyz[1] + y1 == pytest.approx(0.059) and T.BIO_L.tcp_xyz[2] - z0 == pytest.approx(0.0455)
    assert T.BIO_L.pad_size == (0.044, 0.019, 0.013)
    assert T.FINGERS.tcp_xyz == (0.0, 0.0, 0.172) and not T.FINGERS.body_box


def test_bio_l_on_the_stand_stack_moves_its_tcp_out_with_the_mount():
    """issue #168's ToolStack adds the F/T and the stand plate to every tool; an off-axis TCP moves out along the axis too."""
    st = T.get_stack("stand") if hasattr(T, "get_stack") else None
    if st is None or st.mount_m == 0.0:
        pytest.skip("no stand stack with a mount height in this tree")
    on = T.on_stack(T.BIO_L, st)
    assert on.tcp_xyz[0] == 0.0 and on.tcp_xyz[1] == pytest.approx(0.1355)
    assert on.tcp_xyz[2] == pytest.approx(0.0595 + st.mount_m) and on.tool_length == pytest.approx(0.0595 + st.mount_m)
    assert T.on_stack(T.BIO_L, T.get_stack("legacy")).tcp_xyz == T.BIO_L.tcp_xyz
