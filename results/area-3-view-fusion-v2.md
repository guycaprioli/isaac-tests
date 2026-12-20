# Area 3, view fusion part 2: a lower overhead camera, four overhead cameras, the D435's native depth FOV, OAK-D Pro

Branch: `area-3-view-fusion-v2`, cut from `fix/wrist-cam-tilt` at f910e00 (2026-12-19). Extends
`results/area-3-view-fusion.md` (v1): same scenes, same method, same metrics, new cameras.
Code: `view-fusion-v2.py` (capture), `cell/view_fusion_v2.py` (sets, coverage, quad overlap, summary, figure; the
topness itself is `cell/view_fusion.py` unchanged), `cell/geometry.py` (`D435_DEPTH_HFOV_DEG`, `D435_DEPTH_VFOV_DEG`,
`OAKDPRO_DEPTH_HFOV_DEG`, `OAKDPRO_DEPTH_VFOV_DEG`, `footprint(..., vfov_deg=)`), `cell/depth_noise.py` (profile
`OAKDPRO`). Tests: `tests/test_geometry.py`, `tests/test_depth_noise.py`, `tests/test_view_fusion.py` (one new test each).
Logs: `logs/view-fusion-v2-capture.log` (Isaac), `logs/view-fusion-v2-seed11.log` .. `-seed16.log` (per scene, every number),
`logs/view-fusion-v2-seeds.log` (the six-scene tables below). Per-scene scores `results/view-fusion-v2/seedN.json`.
Figure `figures/view-fusion-v2.png`. Raw renders `runs/view-fusion-v2/seedN.npz` (untracked, 32 to 36 MB each).

Run:

    scripts/with-gpu-lock.sh --wait-max 10800 view-fusion-v2 timeout 3000 env HEADLESS=1 python view-fusion-v2.py > view-fusion-v2-capture.log 2>&1
    ANALYSE=runs/view-fusion-v2/seed11.npz python view-fusion-v2.py > view-fusion-v2-seed11.log   # no GPU, 100 s a scene (six run in parallel)
    SUMMARY=1 python view-fusion-v2.py > view-fusion-v2-seeds.log

(`with-gpu-lock.sh` takes `--wait-max` before the owner name.) The lock wait was 16 min (queued 13:57, held from
14:13:47); the hold was 3.7 min from Isaac start to the last save, all six scenes in one Isaac session, 0.6 to 0.7 min
a scene. Render products are made per group of at most 12 and destroyed after the group's frames; GPU memory peaked at
6181 MB with 12 render products alive (`logs/view-fusion-v2-capture.log`, `group B` lines), so the 24 cameras never had
to be dropped.

## The scenes, and that they are v1's

`PILE=high`, 40 catalogue phones, seeds 11 to 16, 6 s of settling with the uf850 parked due west, as v1. Each scene is
built on a fresh stage in one session, in v1's order (physics scene, arm, play, cell, cameras, park, pile, settle).
Mound tops 104, 95, 107, 113, 139, 113 mm; 11, 18, 8, 7, 9, 9 phones free of 40 (as v1).

v1's `runs/view-fusion-v1/seedN.npz` are gone (they were untracked in a removed worktree), so the exact pose
comparison could not be run. What the capture checked instead (`RESULT seed N: scene vs v1` lines): against v1's
logged truth for every phone (model, free or covered, cover %, top height to 1 mm, tilt to 1 deg), all six scenes:
0 model mismatches, 0 free/covered flips, 0 % cover difference, 0 deg tilt difference, top-height difference at most
0.50 mm (the 1 mm rounding of v1's log); cam1's depth range equals v1's logged range to the millimetre, parked and at
the hover, in every scene. The stronger check is set (a): cam1 has v1's name, so it gets v1's noise draws, and its
scores reproduce v1's `results/view-fusion/seedN.json` exactly (max metric difference 0.0000 in all six scenes parked
and in five at the hover). The one difference is seed 16 at the hover: free-face coverage 0.006 lower, no topness
metric changed. In that scene the arm's descent to the hover touches the mound (pile moved 8.3 mm here, 8.0 mm in v1),
so the hover pile differs by a fraction of a millimetre. The v2 npz files now hold the exact poses for later checks.

## Cameras

All 1280 x 720 renders. The Isaac camera prim takes an HFOV and a 16:9 sensor, so the VFOV follows: 87 deg renders
87 x 56.2 deg, not the D435 datasheet's 87 x 58 (`G.D435_DEPTH_VFOV_DEG` = 58 is there for footprint maths); 77 deg
renders 77 x 48.2 deg, not the OAK's 52.7. 69.4 deg (`G.D435_HFOV_DEG`, unchanged) is the D435 colour FOV and the FOV of
depth aligned to colour, which is what the RGB detector uses; 87 deg is the native depth stream a depth-only fusion
can use. The v1 obliques were 69.4 deg; here they are 87 deg.

OAK model (owner's choice, 2026-12-19): OAK-D Pro / OAK 4 D Pro depth, OV9282 stereo pair, 75 mm baseline, dot
projector, depth FOV 77 x 52.7 deg from the Luxonis spec as listed at
https://www.cnx-software.com/2025/12/15/luxonis-oak4-standalone-ai-vision-camera-features-qualcomm-qcs8550-soc-with-up-to-52-tops-performance/ .
Noise profile `OAKDPRO`: the D435 model with the range-squared term scaled by the baseline, b = 0.004 x 50/75 =
0.0027 /m (a = 0.5 mm, disparity step and hole parameters as the D435): 6.8 mm at 1.54 m against the D435's 10.0 mm.
This is a model, not a measurement of an OAK. The OAK-D LR (passive, no projector) would be worse on dark glass and
is not modelled.

| camera | position (m) | FOV (deg, as rendered) | profile | table footprint | pixel at the table | sigma at the mound top |
|---|---|---|---|---|---|---|
| cam1 (v1's) | (0, 0.457, 1.64) down | 69.4 x 42.6 | D435 | 2.27 x 1.28 m | 1.77 mm | 10.0 mm |
| d87_164 | (0, 0.457, 1.64) down | 87 x 56.2 | D435 | 3.11 x 1.75 m | 2.43 mm | 10.0 mm |
| d69_120 / d87_120 | (0, 0.457, 1.2) down | 69.4 / 87 | D435 | 1.66 x 0.93 / 2.28 x 1.28 m | 1.30 / 1.78 mm | 5.3 mm |
| d69_100 / d87_100 | (0, 0.457, 1.0) down | 69.4 / 87 | D435 | 1.38 x 0.78 / 1.90 x 1.07 m | 1.08 / 1.48 mm | 3.7 mm |
| obl_ne, obl_nw | (+-1.057, 1.082, 1.2), at the pile | 87 x 56.2 | D435 | | | elevation 44 deg, range 1.70 m |
| obl_n | (0, 1.068, 1.4), at the pile | 87 x 56.2 | D435 | | | elevation 66 deg, range 1.50 m |
| q164_ne/nw/se/sw | (+-0.55, +-0.457, 1.64) down | 87 x 56.2 | D435 | 3.11 x 1.75 m each | 2.43 mm | range to the pile 1.70 m (north two), 1.93 m (south two) |
| q120_ne/nw/se/sw | (+-0.55, +-0.457, 1.2) down | 87 x 56.2 | D435 | 2.28 x 1.28 m each | 1.78 mm | range to the pile 1.29 m (north two), 1.58 m (south two) |
| oak_down | (0, 0.457, 1.64) down | 77 x 48.2 | OAKDPRO | 2.61 x 1.47 m | 2.04 mm | 6.8 mm |
| oak_ne, oak_nw, oak_n | the oblique positions | 77 x 48.2 | OAKDPRO | | | as the D435 obliques |
| wrist_0..2 | v1's pre-scan poses, 0.35 m over the mound top | 87 x 56.2 | D405 | | | under 1 mm |

## Method

v1's, unchanged (`results/area-3-view-fusion.md`, "Method"): noise per pixel at each pixel's depth, back-projection,
fusion over the pick strip, 5 mm robust height map, planarity and step tests scaled to each set's own scatter, free or
covered per patch, ranked free first then highest; 10 noise draws per set per scene, arm parked and at the hover;
each metric is the mean over the six scenes of each scene's 10-draw mean, +- the scene-to-scene sd [range].
New in v2:
- Coverage of the whole table (x -1.2 to 1.2, y -0.9 to 0.9 m) and of the pick strip (x -0.6 to 0.6, y 0.2 to 0.9 m):
  the share of 5 mm cells with at least one kept point (z between -0.01 m and the set's ceiling, which is 0.45 m parked
  and the tool tip less 3 cm at the hover), noise draw 0, so noise holes count as missing. Arm links count as covered
  where a camera sees them.
- Quad overlap disagreement: per camera, the median height of its own points in each 5 mm cell; in every cell two or
  more of the quad's cameras see, the spread is the largest minus the smallest camera's value. Reported over all
  overlap cells, over cells where the truth surface is the table and where it is a phone, and again on 20 mm blocks
  (mean of a camera's 5 mm cell values), with exact depth (geometry and registration only) and with noise.

Caveat for every FOV comparison: the noise model draws each pixel independently. A wider FOV at the same range
spreads the same 1280 x 720 pixels over more table (4.2 pixels per 5 mm cell at 87 deg and 1.64 m against 7.9 at 69.4
deg), so the model gives the wider FOV more noise per cell. In a real D435 the 69.4 deg aligned depth is resampled
from the 87 deg stream and its neighbouring pixels are not independent, so the real difference between 87 and 69.4
deg at one height is smaller than the table shows, and may be none. Compare heights within one FOV.

## Numbers

Arm parked (`logs/view-fusion-v2-seeds.log`):

| set | first pick free | P@5 | P@10 | covered in top 10 | judged free but covered | recall | height error median / p90 (mm) |
|---|---|---|---|---|---|---|---|
| (a) down 69 at 1.64 (v1's (a)) | 0.60 +- 0.28 [0.20, 1.00] | 0.58 +- 0.22 [0.37, 0.93] | 0.57 +- 0.21 | 2.1 +- 0.9 | 0.57 +- 0.58 | 0.17 +- 0.09 | 3.8 / 10.1 |
| (a87) down 87 at 1.64 | 0.65 +- 0.28 [0.20, 1.00] | 0.62 +- 0.27 [0.12, 0.93] | 0.62 +- 0.27 | 1.0 +- 0.7 | 0.43 +- 0.47 | 0.11 +- 0.07 | 4.0 / 10.8 |
| (h120) down 87 at 1.2 | 0.93 +- 0.05 [0.90, 1.00] | 0.85 +- 0.14 [0.54, 1.00] | 0.68 +- 0.19 | 3.1 +- 1.9 | 0.43 +- 0.27 | 0.51 +- 0.17 | 2.4 / 7.6 |
| (h100) down 87 at 1.0 | 0.97 +- 0.05 [0.90, 1.00] | 0.93 +- 0.09 [0.74, 1.00] | 0.70 +- 0.17 | 3.0 +- 1.7 | 0.27 +- 0.22 | 0.63 +- 0.14 | 1.8 / 6.8 |
| (h120-69) down 69 at 1.2 (extra) | 0.98 +- 0.04 [0.90, 1.00] | 0.89 +- 0.10 [0.68, 1.00] | 0.69 +- 0.15 | 3.1 +- 1.5 | 0.23 +- 0.25 | 0.48 +- 0.13 | 2.2 / 7.3 |
| (h100-69) down 69 at 1.0 (extra) | 0.95 +- 0.08 [0.80, 1.00] | 0.81 +- 0.15 [0.60, 1.00] | 0.68 +- 0.16 | 3.2 +- 1.7 | 0.10 +- 0.12 | 0.37 +- 0.10 | 1.7 / 6.9 |
| (h120+obl) down 87 at 1.2 + 3 obliques | 0.98 +- 0.04 [0.90, 1.00] | 0.89 +- 0.13 [0.62, 1.00] | 0.67 +- 0.19 | 3.2 +- 1.9 | 0.38 +- 0.25 | 0.55 +- 0.14 | 2.2 / 7.5 |
| (c) down 87 at 1.64 + 3 obliques | 0.83 +- 0.16 [0.50, 1.00] | 0.61 +- 0.17 [0.38, 0.84] | 0.59 +- 0.19 | 2.6 +- 1.1 | 0.42 +- 0.42 | 0.19 +- 0.07 | 2.5 / 8.3 |
| (q164) quad at 1.64 | 0.65 +- 0.26 [0.20, 1.00] | 0.59 +- 0.24 [0.22, 1.00] | 0.59 +- 0.24 | 1.3 +- 0.7 | 0.25 +- 0.29 | 0.07 +- 0.05 | 3.1 / 9.3 |
| (q120) quad at 1.2 | 0.95 +- 0.11 [0.70, 1.00] | 0.85 +- 0.15 [0.56, 1.00] | 0.65 +- 0.17 | 3.4 +- 1.7 | 0.32 +- 0.27 | 0.45 +- 0.10 | 1.9 / 7.5 |
| (oak) OAK down at 1.64 | 0.77 +- 0.19 [0.50, 1.00] | 0.64 +- 0.17 [0.42, 0.84] | 0.62 +- 0.21 | 2.3 +- 1.3 | 0.52 +- 0.42 | 0.21 +- 0.12 | 3.0 / 8.6 |
| (oak+obl) OAK down + 3 OAK obliques | 0.98 +- 0.04 [0.90, 1.00] | 0.87 +- 0.13 [0.60, 1.00] | 0.65 +- 0.20 | 3.4 +- 2.0 | 0.48 +- 0.33 | 0.52 +- 0.14 | 1.8 / 7.4 |
| (e) down 69 at 1.64 + wrist pre-scan | 1.00 +- 0.00 [1.00, 1.00] | 0.95 +- 0.07 [0.80, 1.00] | 0.73 +- 0.16 | 2.7 +- 1.6 | 0.23 +- 0.37 | 0.73 +- 0.16 | 0.4 / 6.5 |

Arm over the pile at the hover:

| set | first pick free | P@5 | P@10 | covered in top 10 | judged free but covered | recall | height error median / p90 (mm) |
|---|---|---|---|---|---|---|---|
| (a) down 69 at 1.64 | 0.85 +- 0.13 [0.70, 1.00] | 0.68 +- 0.18 [0.41, 0.92] | 0.66 +- 0.20 | 2.1 +- 1.3 | 0.40 +- 0.38 | 0.24 +- 0.10 | 3.8 / 10.7 |
| (a87) down 87 at 1.64 | 0.72 +- 0.13 [0.50, 0.90] | 0.60 +- 0.13 [0.41, 0.82] | 0.60 +- 0.13 | 1.7 +- 0.7 | 0.62 +- 0.56 | 0.18 +- 0.08 | 4.3 / 12.1 |
| (h120) down 87 at 1.2 | 0.78 +- 0.19 [0.50, 1.00] | 0.71 +- 0.18 [0.36, 0.94] | 0.62 +- 0.17 | 3.0 +- 1.3 | 0.57 +- 0.40 | 0.33 +- 0.13 | 2.5 / 8.0 |
| (h100) down 87 at 1.0 | 0.92 +- 0.12 [0.70, 1.00] | 0.76 +- 0.19 [0.40, 1.00] | 0.57 +- 0.19 | 3.8 +- 1.9 | 0.20 +- 0.22 | 0.41 +- 0.16 | 1.8 / 7.5 |
| (h120-69) down 69 at 1.2 | 0.92 +- 0.07 [0.80, 1.00] | 0.71 +- 0.19 [0.40, 0.96] | 0.60 +- 0.15 | 3.4 +- 1.3 | 0.27 +- 0.24 | 0.30 +- 0.12 | 2.3 / 7.7 |
| (h100-69) down 69 at 1.0 | 0.90 +- 0.14 [0.60, 1.00] | 0.74 +- 0.22 [0.30, 0.98] | 0.63 +- 0.14 | 2.8 +- 1.3 | 0.10 +- 0.12 | 0.28 +- 0.12 | 1.7 / 7.3 |
| (h120+obl) down 87 at 1.2 + 3 obliques | 0.83 +- 0.21 [0.40, 1.00] | 0.79 +- 0.18 [0.44, 1.00] | 0.64 +- 0.20 | 3.4 +- 2.0 | 0.65 +- 0.37 | 0.43 +- 0.14 | 2.3 / 8.7 |
| (c) down 87 at 1.64 + 3 obliques | 0.78 +- 0.22 [0.40, 1.00] | 0.66 +- 0.17 [0.44, 0.92] | 0.62 +- 0.20 | 2.5 +- 1.3 | 0.37 +- 0.26 | 0.21 +- 0.07 | 2.6 / 9.1 |
| (q164) quad at 1.64 | 0.57 +- 0.24 [0.20, 0.90] | 0.62 +- 0.17 [0.33, 0.89] | 0.62 +- 0.16 | 1.3 +- 0.7 | 0.37 +- 0.43 | 0.06 +- 0.06 | 3.1 / 9.5 |
| (q120) quad at 1.2 | 0.92 +- 0.15 [0.60, 1.00] | 0.84 +- 0.12 [0.68, 1.00] | 0.64 +- 0.17 | 3.5 +- 1.7 | 0.50 +- 0.49 | 0.45 +- 0.12 | 2.0 / 7.6 |
| (oak) OAK down at 1.64 | 0.73 +- 0.19 [0.50, 1.00] | 0.65 +- 0.19 [0.42, 0.98] | 0.64 +- 0.18 | 2.4 +- 1.1 | 0.68 +- 0.77 | 0.28 +- 0.17 | 3.0 / 8.7 |
| (oak+obl) OAK down + 3 OAK obliques | 0.98 +- 0.04 [0.90, 1.00] | 0.83 +- 0.22 [0.36, 1.00] | 0.63 +- 0.21 | 3.6 +- 2.1 | 0.37 +- 0.24 | 0.47 +- 0.17 | 2.0 / 8.0 |
| (e) down 69 at 1.64 + wrist pre-scan | 0.93 +- 0.15 [0.60, 1.00] | 0.92 +- 0.09 [0.80, 1.00] | 0.73 +- 0.16 | 2.7 +- 1.6 | 0.38 +- 0.43 | 0.73 +- 0.16 | 0.6 / 6.7 |

Raw cell scatter, parked, mean of the scenes (draw 0; the planarity threshold is 3.5 times it): (a) 4.2 mm, (a87) 5.6,
(h120) 2.5, (h100) 1.6, (h120-69) 1.9, (h100-69) 1.4, (h120+obl) 2.0, (c) 2.6, (q164) 3.9, (q120) 1.9, (oak) 3.7,
(oak+obl) 1.7, (e) 0.5. Candidates per ranking: 5.2, 3.1, 11.1, 13.8, 12.1, 12.8, 12.5, 6.6, 3.5, 12.5, 6.2, 12.8, 14.3.

Coverage (free faces: share of the free phones' top-face samples some camera of the set sees, exact depth; table and
strip: share of 5 mm cells with a fused height, draw 0, noise holes count as missing). Scene sd is 0.001 or less for
table and strip coverage, 0.002 to 0.09 for free faces (given where it is above 0.01).

| set | free faces parked | free faces hover | table parked | table hover | pick strip parked | pick strip hover |
|---|---|---|---|---|---|---|
| (a) down 69 at 1.64 | 0.992 | 0.753 +- 0.086 | 0.555 | 0.538 | 0.998 | 0.934 |
| (a87) down 87 at 1.64 | 0.988 | 0.751 +- 0.085 | 0.669 | 0.670 | 0.980 | 0.917 |
| (h120) down 87 at 1.2 | 0.992 | 0.682 +- 0.077 | 0.564 | 0.538 | 0.999 | 0.915 |
| (h100) down 87 at 1.0 | 0.993 | 0.622 +- 0.088 | 0.429 | 0.395 | 0.998 | 0.893 |
| (h120-69) down 69 at 1.2 | 0.990 | 0.680 +- 0.072 | 0.352 | 0.327 | 0.999 | 0.916 |
| (h100-69) down 69 at 1.0 | 0.961 +- 0.047 | 0.596 +- 0.086 | 0.254 | 0.226 | 0.927 | 0.823 |
| (h120+obl) | 0.998 | 0.995 | 0.958 | 0.961 | 1.000 | 0.998 |
| (c) | 0.997 | 0.996 | 0.960 | 0.963 | 1.000 | 0.998 |
| (q164) quad at 1.64 | 0.995 | 0.994 | 0.997 | 0.996 | 0.999 | 0.999 |
| (q120) quad at 1.2 | 0.996 | 0.996 | 0.999 | 0.998 | 1.000 | 0.999 |
| (oak) OAK down at 1.64 | 0.991 | 0.754 +- 0.086 | 0.623 | 0.612 | 0.998 | 0.933 |
| (oak+obl) | 0.998 | 0.996 | 0.935 | 0.933 | 1.000 | 0.999 |
| (e) down + wrist pre-scan | 0.995 | 0.981 +- 0.029 | 0.555 | 0.553 | 0.999 | 0.999 |

(a87)'s strip coverage (0.980) is below (a)'s (0.998) not for want of footprint but because its 2.4 mm pixels leave
some 5 mm cells with no point once the noise holes are cut; (h100-69)'s footprint (1.38 x 0.78 m) ends at y = 0.847,
short of the strip's 0.9 m edge.

Quad overlap disagreement, mean over the six scenes (per scene in the seed logs, `quad (q164) overlap` lines):

| quad | share of the table seen by 2+ cameras | exact depth: spread median / p90, table cells | exact, phone cells | noisy: all cells | noisy: table cells | noisy: phone cells | noisy, 20 mm blocks |
|---|---|---|---|---|---|---|---|
| q164 parked | 0.912 (0.885 with noise holes) | 0.0 / 0.0 mm | 0.1 / 5.2 mm | 9.0 / 19.5 mm | 9.0 / 19.2 mm | 10.7 / 25.6 mm | 4.6 / 10.3 mm |
| q164 hover | 0.897 | 0.0 / 0.0 | 0.1 / 5.2 | 9.2 / 19.4 | 9.1 / 19.1 | 12.0 / 27.5 | 4.7 / 10.1 |
| q120 parked | 0.585 (0.592) | 0.0 / 0.0 | 0.1 / 3.4 | 4.1 / 9.7 | 4.1 / 9.6 | 4.1 / 11.6 | 2.7 / 6.6 |
| q120 hover | 0.548 | 0.0 / 0.0 | 0.1 / 3.4 | 4.1 / 9.6 | 4.1 / 9.5 | 4.3 / 11.8 | 2.7 / 6.4 |

With exact depth the four cameras agree to 0.0 mm on the table and to 0.1 mm median (3.4 to 5.2 mm p90: phone edges,
where one camera sees a side wall the other does not) on phones: the merge itself adds no artefact. With noise the
spread is the cameras' own noise: 9 mm median at 1.64 m (about the two-camera range of the 4.9 mm per-cell sigma plus
the correlated ripple) and 4 mm at 1.2 m, halving on 20 mm blocks. The sim's camera poses are exact; a real quad adds
its extrinsic calibration error on top (not modelled), which a table-plane fit per camera would show and correct.

![view-fusion-v2](../figures/view-fusion-v2.png)

## What each option adds, and what it does not

- Lowering the overhead camera is the option that helps topness most for one camera. Down only, 87 deg: 1.64 m gives
  first pick free 0.65 and P@5 0.62 parked; 1.2 m gives 0.93 and 0.85; 1.0 m gives 0.97 and 0.93, with recall 0.11 ->
  0.51 -> 0.63 and judged free but covered 0.43 -> 0.43 -> 0.27. The per-pixel noise at the mound top falls from 10.0 to
  5.3 to 3.7 mm (range squared), the cell scatter from 5.6 to 2.5 to 1.6 mm, so the planarity threshold falls below a
  phone's 7 to 10 mm thickness and the steps between phones are found. One camera at 1.0 m (P@5 0.93 +- 0.09) comes
  within one scene-sd of the wrist pre-scan (0.95 +- 0.07); recall is still lower (0.63 against 0.73).
- What lowering costs: coverage of the table (one 87 deg camera covers 0.67 of it at 1.64 m, 0.56 at 1.2 m, 0.43 at
  1.0 m; the pick strip stays covered, 0.998 to 0.999) and coverage with the arm over the pile (free faces 0.75 ->
  0.68 -> 0.62: the closer camera sees the arm larger). At the hover the 1.2 m camera's first pick (0.78) is no better
  than 1.64 m's (0.72 at 87 deg, 0.85 at 69.4); 1.0 m holds 0.92. At 69.4 deg, 1.0 m no longer covers the strip (0.927).
- The 87 deg native depth FOV buys footprint, not detail: at 1.64 m it raises table coverage from 0.555 to 0.669 and
  changes the topness metrics by less than one scene-sd (P@5 0.58 -> 0.62 parked, 0.68 -> 0.60 at the hover). In this
  model it lowers per-cell detail (see the caveat in Method); 69.4 deg at 1.2 m scored a little better than 87 deg at
  1.2 m (judged free but covered 0.23 against 0.43 parked), which may be that artefact. The obliques at 87 deg in (c)
  score lower than v1's at 69.4 (first pick 0.83 against 0.92, P@5 0.61 against 0.77) for the same reason.
- Obliques on top of a lowered camera add little: (h120+obl) against (h120) parked: first pick 0.93 -> 0.98, P@5
  0.85 -> 0.89, within one sd. Their gain is coverage with the arm over the pile (free faces 0.68 -> 0.995) and of the
  table (0.56 -> 0.96).
- The quad covers the work area: 0.997 to 0.999 of the whole table with a fused height, parked and at the hover, and
  0.994 to 0.996 of the free faces with the arm over the pile. It merges cleanly (0.0 mm exact-depth spread on the
  table). At 1.64 m it does not add detail: every quad camera is off-axis to the pile (range 1.70 m for the north two,
  1.93 m for the south two), the cell scatter is 3.9 mm, and its topness is no better than one camera (P@5 0.59,
  recall 0.07, first pick 0.65 parked, 0.57 at the hover). At 1.2 m (q120) it gets the detail of the lowered camera
  (first pick 0.95, P@5 0.85 parked; 0.92 and 0.84 at the hover) and keeps whole-table coverage, which no single
  lowered camera does.
- OAK-D Pro (modelled, b scaled by the 75 mm baseline): one OAK down at 1.64 m is between the D435 at 1.64 m and the
  D435 at 1.2 m (first pick 0.77, P@5 0.64, cell scatter 3.7 mm against 5.6 for the 87 deg D435 at the same spot). Four
  OAKs (down plus the three obliques) reach first pick 0.98 +- 0.04 parked and 0.98 +- 0.04 at the hover, P@5 0.87 and
  0.83: the best first pick with the arm over the pile of any overhead set, but within one scene-sd of
  (h120+obl) and (q120) on P@5. The OAK's gain is the baseline: the same height, 1/1.5 the range-squared noise.
- None of the overhead sets gets "judged free but covered" to zero (0.10 to 0.68 per ranking in the mean). The wrist
  pre-scan stays the best on recall (0.73) and P@5 (0.95 parked), and at 0.4 mm height error it is the only set that
  measures the steps rather than finding most of them.

## Recommendation, as measured

- If the overhead camera over the pile can come down, put it at 1.0 to 1.2 m: on these six mounds down only goes from
  P@5 0.62 +- 0.27 (87 deg at 1.64 m) to 0.85 +- 0.14 at 1.2 m and 0.93 +- 0.09 at 1.0 m, first pick free from 0.65 to
  0.93 and 0.97, with the pick strip still covered (0.998 to 0.999). 1.0 m needs the 87 deg depth stream to cover the
  strip (69.4 deg covers 0.927 of it).
- To keep the whole table watched and the pile watched while the arm is over it, a quad of 87 deg D435s at 1.2 m
  ((+-0.55, +-0.457)) does both: 0.999 of the table, 0.996 of the free faces at the hover, first pick 0.95 / 0.92 and P@5
  0.85 / 0.84 parked / hover, and the four merge with no measurable artefact (0.0 mm exact spread; 4.1 mm median, 9.7 mm
  p90 with noise, which is the noise). A quad at 1.64 m covers the table equally but adds no detail (P@5 0.59).
- Obliques are not needed for detail once the camera is low; they are an alternative to the quad for coverage at the
  hover (h120+obl: free faces 0.995, table 0.958).
- OAK-D Pros, if held: one in place of cam1 at 1.64 m is worth about the step from 1.64 to 1.2 m on cell scatter but
  not on topness (P@5 0.64 against 0.85); four (down plus obliques) are as good as the 1.2 m D435 sets on P@5 (0.87)
  and the best at the hover on the first pick (0.98). This rests on the baseline-scaled model; measure one OAK on the
  real dark-glass phones before buying into it.
- Keep the wrist pre-scan whatever is chosen: no overhead set matched its recall (0.73) or its 0.4 mm height error,
  and every overhead set still judges some covered phones free.

## D455 profile: the same renders under a 95 mm baseline (2026-12-20, issue #150)

Why: the owner asked for the overhead camera to be chosen on merit, not on inventory, and no 95 mm-baseline camera
(RealSense D455/D456, Orbbec Gemini 335L) had been run; the quad decision above rests on D435 optics only, and
docs/camera-options-2026-12-19.md had the D455 mispriced (list $419, corrected in b82c05d).

Method: the D455 has the D435's depth FOV (87 x 58 deg) and resolution (1280x720), so the six stored exact-depth
scenes (`runs/view-fusion-v2/seed11..16.npz`, the same scenes as every table above) stand; only the noise profile
changes. `cell/depth_noise.py` gains `D455`: the D435 profile with the range-squared term scaled by the baseline,
b = 0.004 x 50/95 = 0.0021 /m, so 6.2 mm at 1.64 m against the D435's 11 mm (the OAKDPRO profile is built the same
way with 50/75). `PROFILE_MAP=D435=D455 RESULTS_TAG=d455 ANALYSE=... python view-fusion-v2.py` re-runs the analysis
with every D435-profiled camera read as a D455 (the wrist D405 and the OAK cameras unchanged), 10 noise draws per set
per scene as before, 90 s per scene on the CPU, no GPU. Logs `logs/view-fusion-v2-d455-seed11.log` .. `-seed16.log`,
summary `logs/view-fusion-v2-d455-seeds.log`, per-scene json `results/view-fusion-v2-d455/seedN.json`, figure
`figures/view-fusion-v2-d455.png`. A model from the baseline, not a measurement of a D455.

Mean over the six scenes of each scene's 10-draw mean, D435 profile (the tables above) -> D455 profile:

| set | P@5 parked | P@5 hover | first pick parked | first pick hover | recall parked | height err median parked (mm) |
|---|---|---|---|---|---|---|
| (a) down 69 at 1.64 | 0.58 -> 0.82 | 0.68 -> 0.72 | 0.60 -> 0.95 | 0.85 -> 0.82 | 0.17 -> 0.41 | 3.8 -> 2.5 |
| (a87) down 87 at 1.64 | 0.62 -> 0.66 | 0.60 -> 0.66 | 0.65 -> 0.73 | 0.72 -> 0.75 | 0.11 -> 0.22 | 4.0 -> 2.7 |
| (h120) down 87 at 1.2 | 0.85 -> 0.92 | 0.71 -> 0.81 | 0.93 -> 0.97 | 0.78 -> 0.87 | 0.51 -> 0.67 | 2.4 -> 1.6 |
| (q164) quad at 1.64 | 0.59 -> 0.73 | 0.62 -> 0.66 | 0.65 -> 0.92 | 0.57 -> 0.90 | 0.07 -> 0.32 | 3.1 -> 2.0 |
| (q120) quad at 1.2 | 0.85 -> 0.97 | 0.84 -> 0.93 | 0.95 -> 0.90 | 0.92 -> 0.95 | 0.45 -> 0.64 | 1.9 -> 1.3 |
| (e) down 69 at 1.64 + wrist pre-scan | 0.95 -> 0.96 | 0.92 -> 0.94 | 1.00 -> 0.95 | 0.93 -> 0.93 | 0.73 -> 0.72 | 0.4 -> 0.4 |

Scene-to-scene sd on P@5 is 0.09 to 0.19 for the single-camera sets and 0.04 to 0.15 for the quads (summary log), so a
difference under about 0.1 is inside the spread. Quad merge spread with noise, parked, median / p90: q164 9.0 / 19.5 ->
6.1 / 12.8 mm; q120 4.1 / 9.7 -> 2.6 / 6.3 mm. Free-face coverage, table and strip coverage do not change (geometry).

Reading:
- One 95 mm camera over the pile at 1.64 m, 69.4 deg (the aligned-depth view the detector uses), ranks the parked
  pile like a D435 lowered to 1.2 m: P@5 0.82 +- 0.13 against 0.85 +- 0.14, first pick 0.95 against 0.93, recall 0.41
  against 0.51. The baseline buys, for the parked case, what lowering bought, with the ceiling left free.
- At the hover a single overhead camera is limited by the arm, whatever its baseline: free-face coverage 0.75 and P@5
  0.72 (D455 at 1.64) against 0.71 (D435 at 1.2); the D435 quad at 1.2 m holds 0.84 because its corner cameras see past
  the arm. That gap is geometry, and in the (e) set the wrist pre-scan closes it (0.94 at the hover) with any overhead.
- The D455 quad at 1.2 m is the best overhead set in this model, 0.97 parked / 0.93 hover, within a scene-sd of the
  wrist pre-scan, but it keeps the 1.17 m ceiling. The D455 quad at 1.64 m (ceiling free, full table coverage) reaches
  only 0.73 / 0.66: the corner cameras sit 1.7 to 1.9 m from the pile and stay too noisy even with the merge spread
  cut from 9.0 to 6.1 mm.
- At 87 deg the single-camera gain is small (0.62 -> 0.66). This is the independent-pixel caveat in Method (the wider
  FOV spreads the same pixels over more table, and the model gives it more noise per cell); treat (a) as the realistic
  single-camera number and (a87) as its pessimistic bound.
- The D455 and the Gemini 335L share the 95 mm baseline, so the model cannot separate them, and it says nothing about
  dark glass, where the two projectors and exposure controls differ.

What it leaves to measure: the bench day with the D435s at 1.2 and 1.64 m checks the range-squared term; one 95 mm
unit alongside them checks the baseline term before a pair is bought. The camera choice is the owner's; no layout
was changed here.

## Limits

Six scenes of one pile kind, the method's constants as in v1 (set on seed 11 and a synthetic stack, held fixed).
Noise model independent per pixel (see Method): FOV comparisons at one height are biased toward the narrower FOV; the
OAK profile is the D435 model scaled by the baseline, not a measured OAK. Exact camera poses: no extrinsic calibration
error in the quad or the obliques. Rendered VFOVs are 56.2 deg (87 deg prims) and 48.2 deg (77 deg prims), not the
datasheets' 58 and 52.7: the real footprints are about 4 and 9 percent taller in y than measured here, which can
only raise the table coverage of the single cameras. Lower cameras were not checked against the arm's working
envelope (a camera at 1.0 m is 0.8 m over the hover; the arm's raised poses during transits were not checked against
it).

## Hand-over

Done: `view-fusion-v2.py` captured the six v1 scenes (seeds 11 to 16) in one Isaac session under one 3.7 min GPU hold
with 24 cameras (cam1 at 1.64, 1.2 and 1.0 m at 69.4 and 87 deg; the three obliques at 87 deg; quads at 1.64 and 1.2 m;
OAK-D Pro down and obliques; the wrist pre-scan), the scenes match v1 (per-phone truth identical to v1's log, set (a)
reproduces v1's scores exactly in all six scenes parked) and `cell/view_fusion_v2.py` scored 13 sets with v1's metrics
plus table, strip and free-face coverage and the quad's overlap spread. The numbers: lowering one 87 deg D435 from
1.64 to 1.2 / 1.0 m lifts P@5 0.62 -> 0.85 -> 0.93 and first pick free 0.65 -> 0.93 -> 0.97 parked; a quad at 1.2 m
covers 0.999 of the table, merges with 0.0 mm exact-depth spread (4.1 mm noisy median), and gives P@5 0.85 / 0.84
parked / hover; a quad at 1.64 m covers the table but adds no detail (P@5 0.59); four OAK-D Pros (modelled) give first
pick 0.98 parked and at the hover. 87 deg against 69.4 deg buys footprint, not detail (and the independent-pixel noise
model favours the narrower FOV). The wrist pre-scan stays best (P@5 0.95, recall 0.73). Added: `D435_DEPTH_HFOV_DEG` =
87, `D435_DEPTH_VFOV_DEG` = 58, `OAKDPRO_DEPTH_HFOV_DEG` = 77 and `_VFOV_DEG` = 52.7, `footprint(vfov_deg=)`, noise
profile `OAKDPRO`, three tests. Not done: a noise model with correlated pixels (needed to settle 87 against 69.4 deg),
a measured OAK-D Pro profile, quad calibration error, the low cameras against the arm's transit envelope, and the
lowered camera or quad in the loop (`RankedPerception` takes any cloud). Next step: decide the camera height with the
owner (1.2 m quad or one camera at 1.0 to 1.2 m), check the arm's transit poses clear a camera at that height, then
run the heap_prescan and high40 scenarios with that overhead.
