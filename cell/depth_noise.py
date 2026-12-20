"""RealSense-like noise for the simulator's exact depth images.

A stereo depth camera's error grows with the square of range: the disparity it
measures has a roughly constant pixel error, and depth = f * baseline / disparity.
Intel's own figures put the D435 at about 2 percent of range at 2 m (1 percent is
a good day) and the D405 at under 2 percent at 0.5 m with sub-millimetre results at
its near end. The model here, applied to a depth image in metres:

    sigma(z) = a + b * z^2            per-pixel Gaussian, metres
    plus a smooth low-frequency field of half that amplitude (the ripple real
    stereo shows on flat surfaces), quantisation to the disparity step
    (z^2 * step, sub-pixel), holes along depth edges (occlusion, where the two
    imagers disagree) and a sprinkling of random invalid pixels.

Defaults: D435 a=0.5 mm, b=0.004 /m -> 11 mm at 1.64 m; D405 a=0.3 mm, b=0.002 /m
-> 0.4 mm at 0.25 m; OAKDPRO (OAK-D Pro, 75 mm baseline) b=0.0027 /m -> 7.7 mm at 1.64 m;
D455 (D455/D456 and the Gemini 335L, 95 mm baseline) b=0.0021 /m -> 6.2 mm at 1.64 m. Invalid pixels are 0, as the camera reports them. Pick the
profile per camera: the overhead cameras are D435s, the wrist a D405.
"""
from __future__ import annotations

import numpy as np

PROFILES = {
    "D435": {"a": 0.0005, "b": 0.004, "step": 1 / 256.0, "edge_mm": 20.0, "edge_hole_p": 0.5, "random_hole_p": 0.01},
    # OAK-D Pro: active stereo (dot projector) like the D435, 75 mm baseline against the D435's 50 mm, so the
    # range-squared term scales by 50/75 (b = 0.0027 /m); offset, disparity step and holes as the D435.
    # The OAK-D LR (passive, no projector) would be worse on dark glass and is not modelled.
    "OAKDPRO": {"a": 0.0005, "b": 0.004 * 50 / 75, "step": 1 / 256.0, "edge_mm": 20.0, "edge_hole_p": 0.5, "random_hole_p": 0.01},
    # D455 / D456 (and the Orbbec Gemini 335L, the same 95 mm baseline): active stereo as the D435 with the same depth
    # FOV and resolution, so only the range-squared term changes, by 50/95 (b = 0.0021 /m): 6.2 mm at 1.64 m against
    # the D435's 11 mm. A model from the baseline, not a measurement of a D455 (issue #150).
    "D455": {"a": 0.0005, "b": 0.004 * 50 / 95, "step": 1 / 256.0, "edge_mm": 20.0, "edge_hole_p": 0.5, "random_hole_p": 0.01},
    "D405": {"a": 0.0003, "b": 0.002, "step": 1 / 1024.0, "edge_mm": 8.0, "edge_hole_p": 0.5, "random_hole_p": 0.005},
    "none": None,
}


def sigma(z_m, profile="D435"):
    p = PROFILES[profile]
    return p["a"] + p["b"] * np.asarray(z_m, dtype=float) ** 2


def _smooth_field(shape, rng, cell=16):
    """A random field smooth over about `cell` pixels, unit standard deviation."""
    h, w = shape
    coarse = rng.standard_normal((h // cell + 2, w // cell + 2))
    ys = np.linspace(0, coarse.shape[0] - 1.001, h); xs = np.linspace(0, coarse.shape[1] - 1.001, w)
    y0 = ys.astype(int); x0 = xs.astype(int); fy = (ys - y0)[:, None]; fx = (xs - x0)[None, :]
    f = (coarse[y0][:, x0] * (1 - fy) * (1 - fx) + coarse[y0 + 1][:, x0] * fy * (1 - fx)
         + coarse[y0][:, x0 + 1] * (1 - fy) * fx + coarse[y0 + 1][:, x0 + 1] * fy * fx)
    return f / max(f.std(), 1e-9)


def realsense_like(depth_m, profile="D435", rng=None):
    """Noisy copy of an exact depth image (metres, 0 or non-finite = invalid)."""
    if PROFILES.get(profile) is None:
        return np.asarray(depth_m, dtype=float).copy()
    p = PROFILES[profile]
    rng = np.random.default_rng() if rng is None else rng
    z = np.asarray(depth_m, dtype=float).copy()
    valid = np.isfinite(z) & (z > 0)
    s = sigma(z, profile)
    noise = rng.standard_normal(z.shape) * s + _smooth_field(z.shape, rng) * 0.5 * s
    out = np.where(valid, z + noise, 0.0)
    # quantise to the disparity step (depth resolution grows with z^2)
    q = np.maximum(out, 1e-6) ** 2 * p["step"]
    out = np.where(valid, np.round(out / q) * q, 0.0)
    # holes along depth edges, and at random
    gy = np.abs(np.diff(z, axis=0, prepend=z[:1])); gx = np.abs(np.diff(z, axis=1, prepend=z[:, :1]))
    edge = valid & ((gy > p["edge_mm"] / 1000) | (gx > p["edge_mm"] / 1000))
    holes = (edge & (rng.uniform(size=z.shape) < p["edge_hole_p"])) | (rng.uniform(size=z.shape) < p["random_hole_p"])
    out[holes] = 0.0
    return out
