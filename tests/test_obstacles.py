"""cell/obstacles.py on synthetic clouds: a table of points at z = 0 with objects standing on
it; the pile, the pads, the arm base and the TCP excluded; the numpy labeller against scipy's.
Runs in the Isaac venv and in ~/env_viam (no scipy there: the numpy labeller is used)."""
import math
import os
import struct
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from cell import geometry as G  # noqa: E402
from cell import obstacles as O  # noqa: E402

RNG = np.random.default_rng(7)


def table(n=60000, noise=0.0005, extent=1.2):
    xy = RNG.uniform(-extent, extent, size=(n, 2))
    z = RNG.normal(0.0, noise, size=n)
    return np.column_stack([xy, z])


def block(cx, cy, sx, sy, h, spacing=0.004, z0=0.0, yaw_deg=0.0):
    """Points on the top face and the four sides of a box standing on the table, as an overhead
    camera sees them (the top densely, the sides thinly)."""
    xs = np.arange(-sx / 2, sx / 2 + 1e-9, spacing)
    ys = np.arange(-sy / 2, sy / 2 + 1e-9, spacing)
    X, Y = np.meshgrid(xs, ys)
    top = np.column_stack([X.ravel(), Y.ravel(), np.full(X.size, z0 + h)])
    zs = np.arange(0.0, h, spacing * 4)
    sides = []
    for sign in (-1, 1):
        for zz in zs:
            sides.append(np.column_stack([xs, np.full(len(xs), sign * sy / 2), np.full(len(xs), z0 + zz)]))
            sides.append(np.column_stack([np.full(len(ys), sign * sx / 2), ys, np.full(len(ys), z0 + zz)]))
    pts = np.vstack([top] + sides)
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    out = pts.copy()
    out[:, 0] = cx + pts[:, 0] * c - pts[:, 1] * s
    out[:, 1] = cy + pts[:, 0] * s + pts[:, 1] * c
    return out


def settings(**kw):
    base = dict(exclude_rects=O.static_exclusions(G.drop_zones()), exclude_circles=O.arm_exclusions())
    base.update(kw)
    return O.ObstacleSettings(**base)


def test_single_block_becomes_one_box_with_margin():
    pts = np.vstack([table(), block(0.45, -0.30, 0.20, 0.20, 0.18)])
    boxes = O.cluster_boxes(pts, settings())
    assert len(boxes) == 1
    b = boxes[0]
    assert abs(b.x - 0.45) < 0.005 and abs(b.y + 0.30) < 0.005
    assert 0.20 + 0.04 - 0.01 <= b.sx <= 0.20 + 0.04 + 0.002
    assert 0.20 + 0.04 - 0.01 <= b.sy <= 0.20 + 0.04 + 0.002
    assert abs(b.z_top - 0.18) < 0.002
    assert abs(b.sz - 0.20) < 0.003 and abs(b.z - 0.10) < 0.003      # table top to top plus the 20 mm margin
    assert b.contains_xy(0.45 + 0.11, -0.30) and not b.contains_xy(0.45 + 0.13, -0.30)


def test_empty_table_gives_no_box():
    assert O.cluster_boxes(table(), settings()) == []


def test_pile_and_pads_are_excluded():
    zones = G.drop_zones()
    zx, zy, zyaw = next(iter(zones.values()))
    pts = np.vstack([table(),
                     block(G.PILE_CENTRE[0] + 0.1, G.PILE_CENTRE[1] - 0.1, 0.15, 0.075, 0.03),   # phones in the pile
                     block(zx, zy, 0.15, 0.075, 0.04, yaw_deg=zyaw)])                           # a stack on a pad
    assert O.cluster_boxes(pts, settings()) == []
    # the same stack a pad-length away from its pad is an obstacle
    off = block(zx + 0.30 * math.cos(math.radians(zyaw + 90)), zy + 0.30 * math.sin(math.radians(zyaw + 90)), 0.15, 0.075, 0.04, yaw_deg=zyaw)
    boxes = O.cluster_boxes(np.vstack([table(), off]), settings())
    assert len(boxes) == 1 and abs(boxes[0].z_top - 0.04) < 0.002


def test_arm_base_and_tcp_are_excluded():
    pts = np.vstack([table(), block(0.0, 0.0, 0.25, 0.25, 0.30),           # the base and first link
                     block(0.60, -0.45, 0.16, 0.08, 0.16)])                # a phone under the cup at the hover
    assert O.cluster_boxes(pts, settings(), extra_circles=O.arm_exclusions((0.60, -0.45))) == []
    # without the TCP disc the held phone would be an obstacle
    assert len(O.cluster_boxes(pts, settings())) == 1


def test_two_objects_apart_and_touching():
    apart = np.vstack([table(), block(0.40, -0.40, 0.10, 0.10, 0.10), block(0.40, -0.70, 0.10, 0.10, 0.05)])
    boxes = O.cluster_boxes(apart, settings())
    assert len(boxes) == 2 and sorted(round(b.z_top, 2) for b in boxes) == [0.05, 0.10]
    touching = np.vstack([table(), block(0.40, -0.40, 0.10, 0.10, 0.10), block(0.40, -0.505, 0.10, 0.10, 0.05)])
    boxes = O.cluster_boxes(touching, settings())
    assert len(boxes) == 1 and abs(boxes[0].sy - (0.205 + 0.04)) < 0.012 and abs(boxes[0].z_top - 0.10) < 0.002


def test_scattered_noise_and_tall_points_are_ignored():
    noise = np.column_stack([RNG.uniform(-1.0, 1.0, 40), RNG.uniform(-1.0, 1.0, 40), RNG.uniform(0.01, 0.05, 40)])
    rail = block(0.0, -0.45, 2.0, 0.04, 0.02, z0=1.05)      # a frame rail, declared already
    assert O.cluster_boxes(np.vstack([table(), noise, rail]), settings()) == []


def test_below_the_floor_is_table():
    bump = block(0.50, -0.50, 0.20, 0.20, 0.004)             # a 4 mm texture ripple
    assert O.cluster_boxes(np.vstack([table(), bump]), settings()) == []
    assert len(O.cluster_boxes(np.vstack([table(), block(0.50, -0.50, 0.20, 0.20, 0.009)]), settings())) == 1


def test_max_boxes_and_order():
    blocks = [block(0.30 + 0.15 * i, -0.60, 0.05 + 0.01 * i, 0.05, 0.05) for i in range(5)]
    boxes = O.cluster_boxes(np.vstack([table()] + blocks), settings(max_boxes=3))
    assert len(boxes) == 3 and boxes[0].sx > boxes[1].sx > boxes[2].sx


@pytest.mark.parametrize("seed", range(4))
def test_numpy_labeller_matches_scipy(seed):
    pytest.importorskip("scipy")
    rng = np.random.default_rng(seed)
    occ = rng.random((40, 50)) < 0.35
    a, b = O.label_cells(occ, "numpy"), O.label_cells(occ, "scipy")
    assert a.max() == b.max()
    assert (a == 0).tolist() == (b == 0).tolist()
    # the same partition: every cell pair in the same component in one is in the other
    for lab in range(1, int(a.max()) + 1):
        vals = np.unique(b[a == lab])
        assert len(vals) == 1


def test_numpy_labeller_edge_cases():
    assert O.label_cells(np.zeros((3, 3), bool), "numpy").max() == 0
    full = O.label_cells(np.ones((3, 4), bool), "numpy")
    assert full.min() == 1 and full.max() == 1
    diag = np.eye(5, dtype=bool)
    assert O.label_cells(diag, "numpy").max() == 1          # 8-connected
    two = np.zeros((5, 5), bool); two[0, 0] = True; two[4, 4] = True
    assert O.label_cells(two, "numpy").max() == 2


def test_camera_to_world_overhead():
    cam_z = 1.64
    M = np.eye(4); M[3, :3] = (0.0, 0.457, cam_z)            # cam1: straight down, USD row-vector layout
    pts_cv = np.array([[0.0, 0.0, cam_z], [0.1, -0.2, cam_z - 0.18]])
    w = O.camera_to_world(pts_cv, M.reshape(-1).tolist())
    assert np.allclose(w[0], (0.0, 0.457, 0.0), atol=1e-9)
    assert np.allclose(w[1], (0.1, 0.457 + 0.2, 0.18), atol=1e-9)   # image y down is world -y


def test_parse_pcd_both_layouts():
    pts = np.array([[0.1, 0.2, 1.5], [-0.3, 0.0, 1.6]], dtype=np.float32)
    xyz = (b"VERSION .7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH 2\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS 2\nDATA binary\n"
           + pts.astype("<f4").tobytes())
    assert np.allclose(O.parse_pcd(xyz), pts)
    rec = np.empty(2, dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("rgb", "<u4")])
    rec["x"], rec["y"], rec["z"], rec["rgb"] = pts[:, 0], pts[:, 1], pts[:, 2], [0xFF0000, 0x00FF00]
    rgb = (b"VERSION .7\nFIELDS x y z rgb\nSIZE 4 4 4 4\nTYPE F F F U\nCOUNT 1 1 1 1\nWIDTH 2\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS 2\nDATA binary\n"
           + rec.tobytes())
    assert np.allclose(O.parse_pcd(rgb), pts)


def test_viam_geometries_in_mm():
    pytest.importorskip("viam.proto.common")
    b = O.ObstacleBox(x=0.45, y=-0.30, z=0.10, sx=0.24, sy=0.24, sz=0.20, n_points=10, z_top=0.18)
    g = O.viam_geometries([b])[0]
    assert g.label == "live0" and abs(g.center.x - 450) < 1e-6 and abs(g.center.z - 100) < 1e-6 and g.center.o_z == 1
    assert abs(g.box.dims_mm.x - 240) < 1e-6 and abs(g.box.dims_mm.z - 200) < 1e-6


def test_describe():
    assert O.describe([]) == "no live obstacles"
    assert "200x200" in O.describe([O.ObstacleBox(0.1, 0.2, 0.05, 0.2, 0.2, 0.1, 5, 0.08)])
