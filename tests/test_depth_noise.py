import numpy as np
from cell.depth_noise import realsense_like, sigma, PROFILES


def test_sigma_matches_the_realsense_figures():
    assert 0.009 < sigma(1.64, "D435") < 0.014          # about 11 mm overhead
    assert sigma(0.25, "D405") < 0.001                   # under a millimetre at the wrist


def test_noise_statistics_on_a_flat_table():
    rng = np.random.default_rng(0)
    z = np.full((200, 300), 1.64)
    n = realsense_like(z, "D435", rng)
    valid = n > 0
    assert 0.95 < valid.mean() <= 1.0                    # only random holes on a flat surface
    err = n[valid] - 1.64
    assert abs(err.mean()) < 0.003                       # unbiased
    assert 0.007 < err.std() < 0.02                      # within the profile's spread


def test_edges_get_holes_and_the_wrist_stays_sharp():
    rng = np.random.default_rng(1)
    z = np.full((100, 100), 0.25); z[:, 50:] = 0.242     # an 8 mm step (a phone edge)
    n = realsense_like(z, "D405", rng)
    assert (n[:, 50] == 0).mean() > 0.2                  # holes along the edge
    inside = n[:, 10:40]; inside = inside[inside > 0]
    assert abs(inside.mean() - 0.25) < 0.0005 and inside.std() < 0.001


def test_none_profile_is_exact():
    z = np.random.default_rng(2).uniform(0.2, 2.0, (20, 20))
    assert np.array_equal(realsense_like(z, "none"), z)


def test_oakdpro_profile_scales_the_d435_by_the_baseline():
    p, d = PROFILES["OAKDPRO"], PROFILES["D435"]
    assert abs(p["b"] - 0.0027) < 1e-4 and p["b"] == d["b"] * 50 / 75
    assert p["a"] == d["a"] and p["step"] == d["step"] and p["edge_mm"] == d["edge_mm"]
    assert p["edge_hole_p"] == d["edge_hole_p"] and p["random_hole_p"] == d["random_hole_p"]
    assert 0.007 < sigma(1.64, "OAKDPRO") < 0.0085 < sigma(1.64, "D435")
    n = realsense_like(np.full((50, 50), 1.64), "OAKDPRO", np.random.default_rng(3))
    assert 0.9 < (n > 0).mean() <= 1.0


def test_d455_profile_scales_the_d435_by_the_95_mm_baseline():
    p, d = PROFILES["D455"], PROFILES["D435"]
    assert abs(p["b"] / d["b"] - 50 / 95) < 1e-9
    assert p["a"] == d["a"] and p["step"] == d["step"] and p["edge_mm"] == d["edge_mm"]
    # 6.2 mm at 1.64 m: below the OAK-D Pro's 75 mm baseline and above a D435 at 1.2 m (6.3 mm) only just
    assert 0.0055 < sigma(1.64, "D455") < 0.0068 < sigma(1.64, "OAKDPRO")
    n = realsense_like(np.full((50, 50), 1.64), "D455", np.random.default_rng(5))
    ok = n[n > 0]
    assert 0.003 < ok.std() < 0.012
