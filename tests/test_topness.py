"""cell.topness on synthetic clouds: footprints, the cloud's under-flag with and without noise, the look-at camera,
visibility."""
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from cell import topness as TP  # noqa: E402
from cell.perception import Detection, Perception  # noqa: E402


def det(path, x, y, z, yaw=0.0):
    return Detection(path, "alpha", x, y, z, z - 0.004, yaw, True, length=0.15, width=0.075, thickness=0.008)


def slab(x0, x1, y0, y1, z, n=2500, seed=0, sigma=0.0):
    r = np.random.default_rng(seed)
    p = np.column_stack([r.uniform(x0, x1, n), r.uniform(y0, y1, n), np.full(n, z)])
    p[:, 2] += r.normal(0, sigma, n) if sigma else 0
    return p


def test_cloud_sees_a_phone_lying_half_over_another():
    a = det("a", 0.0, 0.0, 0.008)
    lower = slab(-0.075, 0.075, -0.0375, 0.0375, 0.008)
    over = slab(0.0, 0.15, -0.0375, 0.0375, 0.017, seed=1)                     # b's face, 9 mm higher, over a's right half
    assert TP.cloud_under(a, lower) < 0.05
    assert TP.cloud_under(a, np.vstack([lower, over])) > 0.30


def test_noise_raises_the_bar_and_a_sparse_footprint_says_nothing():
    a = det("a", 0.0, 0.0, 0.008)
    noisy = np.vstack([slab(-0.075, 0.075, -0.0375, 0.0375, 0.008, sigma=0.006), slab(0.0, 0.15, -0.0375, 0.0375, 0.017, seed=1, sigma=0.006)])
    assert TP.cloud_under(a, noisy, sigma_m=0.012) is not None
    flat_noisy = slab(-0.075, 0.075, -0.0375, 0.0375, 0.008, sigma=0.006)
    assert TP.cloud_under(a, flat_noisy, sigma_m=0.006) < TP.CLOUD_FLAG          # a flat phone is not flagged by noise alone
    assert TP.cloud_under(a, slab(1, 2, 1, 2, 0.01)) is None


def test_ranked_perception_defers_the_phone_the_cloud_says_is_covered():
    class P(Perception):
        def __init__(self, dets):
            self.dets = dets

        def find_phones(self):
            return self.dets
    a, b = det("a", 0.0, 0.0, 0.020), det("b", 0.4, 0.0, 0.012)              # a reads higher, apart from b
    pts = np.vstack([slab(-0.075, 0.075, -0.0375, 0.0375, 0.008), slab(0.0, 0.15, -0.0375, 0.0375, 0.017, seed=1),
                     slab(0.325, 0.475, -0.0375, 0.0375, 0.012, seed=2)])
    rp = TP.RankedPerception(P([a, b]), lambda: pts)
    assert [d.path for d in rp.pick_order()] == ["b", "a"]
    assert [d.path for d in P([a, b]).pick_order()] == ["a", "b"]
    assert rp.cloud_flags == 1


def test_lookat_matrix_looks_at_the_target_and_reports_its_elevation():
    pos, target = (1.117, 1.117, 1.2), (0.0, 0.457, 0.01)
    m = TP.lookat_matrix(pos, target)
    fwd = -m[2, :3]
    want = np.array(target) - np.array(pos)
    assert np.allclose(fwd, want / np.linalg.norm(want), atol=1e-9)
    assert abs(np.dot(m[0, :3], m[1, :3])) < 1e-9 and m[1, 2] > 0                  # image up is up
    assert 35 < TP.elevation_deg(pos, target) < 50


def test_visible_fraction_counts_centres_whose_depth_matches():
    depth = np.full((20, 20), 1.0)
    depth[:, 10:] = 0.8                                                           # something nearer on the right
    w2p = lambda p: (p[0], p[1], 1.0)                                              # noqa: E731
    centres = np.array([[2.0, 5.0, 0], [15.0, 5.0, 0], [3.0, 3.0, 0], [40.0, 3.0, 0]])
    assert TP.visible_fraction(centres, w2p, depth) == 0.5


def test_a_tilted_free_phone_is_not_read_as_covered():
    a = det("a", 0.0, 0.0, 0.020)
    p = slab(-0.075, 0.075, -0.0375, 0.0375, 0.0, seed=3)
    p[:, 2] = 0.020 + 0.18 * p[:, 0]                                            # 10 deg tilt along its length: 27 mm end to end
    assert TP.cloud_under(a, p) < 0.05
    over = slab(0.0, 0.15, -0.0375, 0.0375, 0.0, seed=4)
    over[:, 2] = 0.020 + 0.18 * over[:, 0] + 0.009                             # and with a phone over its right half
    inner = p[p[:, 0] < 0.0]
    assert TP.cloud_under(a, np.vstack([inner, over])) > 0.30
