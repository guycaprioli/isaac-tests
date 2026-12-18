# Area 2: synthetic data and sim-to-real

## Depth noise in the writer (2026-12-18, main session)

- `cell/depth_noise.py`: RealSense-like noise for the sim's exact depth:
  sigma(z) = a + b z^2 per pixel plus a smooth low-frequency ripple of
  half that size, quantisation to the disparity step (z^2 x step),
  holes along depth edges (half the edge pixels) and random invalid
  pixels. Profiles D435 (a 0.5 mm, b 0.004 /m: 11 mm at 1.64 m) and D405
  (a 0.3 mm, b 0.002 /m: 0.4 mm at 0.25 m), after Intel's published
  figures (about 2 percent of range at 2 m for the D435, sub-millimetre
  near range for the D405). Four tests in tests/test_depth_noise.py.
- `dataset-v1.py` writes noisy depth by default (D435 for cam1, D405 for
  the hand camera) and keeps the exact depth under depth_exact/, with the
  profile named per image; DEPTH_NOISE=0 restores exact depth. Measured
  on the written files (dataset-noise-smoke): overhead error sd 13.0 mm,
  mean +0.2 mm, 1.0 percent holes; hand camera sd 0.6 mm, 0.7 percent
  holes.
- Consequence to carry into Area 3's evaluation: the overhead camera's
  0.3 mm face height and 1 degree tilt were artefacts of exact depth. At
  13 mm per pixel the plane fit over a phone's 3600 pixels still gives a
  usable centre and a coarse height; height and tilt for the pick must
  come from the wrist, which the loop already does.
