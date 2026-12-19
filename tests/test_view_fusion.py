"""cell.view_fusion: truth topness by ray casting, the height map, and the patch topness on a synthetic pair."""
import math

import numpy as np
import pytest

pytest.importorskip("scipy")
from cell import view_fusion as VF


def phone(x, y, z, yaw=0.0, size=(0.15, 0.075, 0.008)):
    c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    R = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    return {"path": f"/p{x:.2f}{y:.2f}{z:.3f}", "model": "m", "centre": np.array([x, y, z]), "R": R, "size": np.array(size)}


def test_ray_box_hits_and_misses():
    p = phone(0.0, 0.0, 0.05)
    o = np.array([[0.0, 0.0, 0.0], [0.2, 0.0, 0.0], [0.07, 0.03, 0.0]])
    t = VF.ray_box_t(o, np.array([0.0, 0.0, 1.0]), p["centre"], p["R"], p["size"], eps=0.0)
    assert t[0] == pytest.approx(0.046)
    assert np.isinf(t[1])
    assert t[2] == pytest.approx(0.046)


def test_truth_pair_and_edge_neighbour():
    low = phone(0.0, 0.0, 0.004)
    top = phone(0.06, 0.0, 0.012)          # 90 mm of 150 overlap: covers 60 percent of the lower face
    side = phone(0.0, 0.0755, 0.004)       # touching edge to edge at the same height: covers nothing
    tr = VF.truth_topness([low, top, side])
    assert not tr[0]["free"] and tr[0]["cover"] == pytest.approx(0.6, abs=0.06)
    assert tr[1]["free"] and tr[2]["free"]
    assert 1 in tr[0]["by"] and 2 not in tr[0]["by"]


def test_tilted_top_face_points_up():
    p = phone(0.0, 0.0, 0.05)
    p["R"] = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]], float)   # on its long edge
    pts, n, corners = VF.top_face(p)
    assert n[2] == pytest.approx(1.0)
    assert np.allclose(pts[:, 2], 0.05 + 0.0375)


def test_height_map_flat_plane_median():
    g = VF.Grid(centre=(0.0, 0.0), half=0.05, cell=0.005)
    rng = np.random.default_rng(0)
    n = 20000
    pts = np.c_[rng.uniform(-0.05, 0.05, n), rng.uniform(-0.05, 0.05, n), 0.02 + rng.normal(0, 0.003, n)]
    H, W = VF.height_map(pts, np.full(n, 0.003), g)
    assert np.isfinite(H).all()
    assert np.median(H) == pytest.approx(0.02, abs=0.0005)


def test_segment_and_topness_on_exact_pair():
    g = VF.Grid(centre=(0.0, 0.0), half=0.15, cell=0.005)
    low, top = phone(-0.03, 0.0, 0.004), phone(0.05, 0.01, 0.012, yaw=20)
    label, h = VF.truth_surface([low, top], g)
    S, E, known = VF.fill_smooth(h)
    lab, step, _ = VF.segment(S, E, known, g, 0.0002)
    patches = VF.match(VF.patch_features(lab, S, known, g, step), lab, label)
    by_truth = {p["truth"]: p for p in patches}
    assert set(by_truth) >= {0, 1}
    assert by_truth[1]["free"] and not by_truth[0]["free"]
    assert VF.rank(patches)[0]["truth"] == 1


def test_v2_overlap_spread_and_camera_cells_on_a_flat_table():
    from cell import view_fusion_v2 as V2
    g = VF.Grid(xlim=(-0.2, 0.2), ylim=(-0.2, 0.2))
    a = (np.array([0, 1, 2]), np.array([0.000, 0.001, 0.002]))
    b = (np.array([1, 2, 3]), np.array([0.004, 0.002, 0.009]))
    spread, ids, cnt = V2.overlap_spread([a, b], g.nx * g.ny)
    assert ids.tolist() == [1, 2] and np.allclose(spread, [0.003, 0.0])
    assert cnt[:4].tolist() == [1, 2, 2, 1]
    # a straight-down camera 1 m over a flat table at z = 0: every cell it sees reads 0
    M = np.eye(4); M[3, :3] = (0.0, 0.0, 1.0)
    depth = np.full((720, 1280), 1.0)
    cid, z = V2.camera_cells(depth, M, 87.0, g, 0.45)
    assert cid.size == g.nx * g.ny and np.allclose(z, 0.0, atol=1e-9)
