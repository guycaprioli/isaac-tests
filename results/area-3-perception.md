# Area 3, steps 1 and 2: perception from detector boxes plus depth, covered without truth

Branch `area-3-perception` (worktree cut from `fix/wrist-cam-tilt` on 2026-12-18).
Code: `cell/perception_detector.py` (DetectorPerception, BoxSource, UltralyticsBoxes,
JsonBoxes, RigFrames, the evaluation helpers), `cell/perception_vision.py`
(CameraModel.from_intrinsics, face_geometry factored out of the mask path, unchanged
numbers), `cell/perception.py` (pick_order's all-covered fallback, USD import optional).
Scripts: `detect-boxes-v1.py` (gputest venv: detector boxes to JSON), `detector-v2.py`
(gputest venv, GPU lock: the one-class detector retrained), `perception-detector-v1.py`
(either venv: the geometry on saved frames against truth). Tests:
`tests/test_perception_detector.py` (23) and one in `tests/test_perception_vision.py`;
suite 271 green in the Isaac venv. Logs next to the scripts: `detect-boxes-v1.log`,
`detector-v2.log`, `perception-detector-v1.log` (dataset-val20, phone-detector-v2 boxes,
defaults), `-cf02` (cover fraction 2 percent), `-val` (dataset-val), `-det1` and
`-val-det1` (the eight-class detector-v1 boxes), `-boxmask` (box interior only, noisy depth).

## What was built

- A box becomes a mask by depth: inside the box, the pixels standing more than 4 mm above
  the box's border height (the lower quartile of the 1-px border ring in world height, so a
  ring that crosses a neighbour still reads the table). Sequential RANSAC (3 mm) splits them
  into contiguous planar sets: the phone, a neighbour's corner, a phone lying across it.
- Which set is the box's phone: the one whose extent reaches the most sides of the box
  (margin 8 percent; the detector drew the box round that phone's outline, a phone lying
  across it reaches the two sides it crosses), then the highest, then the biggest. Boxes are
  resolved top phone first and each claims its face pixels, so the part of a top phone that
  crosses a lower phone's box is left to the top phone's own box; a box whose best set is
  claimed falls back to a set still reaching three sides (the lower phone) or is dropped as a
  duplicate. The face then goes through the mask path's own geometry (plane fit, footprint
  centre, long-axis yaw, extents, face height at the centre, tilt).
- Covered, without truth: inside the face's convex hull (its whole outline, hidden part
  included, dilated 3 px), valid pixels higher than the face plane by more than 3 mm over
  more than 3 percent of the box; or a visible face under 0.75 of the smallest catalogue
  phone (partly hidden). pick_order: when every phone looks covered, the covered ones highest
  first instead of an empty list.
- Noisy depth (the per-pixel noise, from adjacent-pixel differences, above 2 mm): no pixel
  can be told from the table by height, so the mask comes from colour (unlike the border
  ring's median colour; the box interior shrunk 10 percent when the phone is table-coloured),
  the plane is a trimmed least-squares average over the face, and the covered test runs on a
  15 x 15 window mean with the step raised to 0.6 of the noise.
- The detector: `runs/classify-v1/phone-detector/weights/best.pt` had been overwritten by a
  one-epoch run (its results.csv holds one epoch, mAP50 0.16; 1529 boxes for 537 phones on
  dataset-val20), so `detector-v2.py` retrained the one-class nano YOLO on the same data
  (`runs/classify-v1/yolo/data.yaml`, 600 catalogue images, 30 epochs, 6.8 min under the GPU
  lock) into `runs/phone-detector-v2`: mAP50 0.924, mAP50-95 0.798, precision 0.894, recall
  0.849 on dataset-val20 (its own validation set). 531 boxes for 537 phones; 38 ms per image.

## Numbers (dataset-val20: 40 catalogue layouts, 80 images; exact depth unless said)

Truth instances cut by the image edge are not scored (4 on cam1, 116 on the hand camera, whose
centre lies off the image). "Clearly covered" means at least 5 cm2 of a higher phone's
footprint on the phone; a "sliver" is less, which the truth rule still counts as covered.

| camera, depth | matched / truth | uncovered: centre mm mean (max) | yaw deg | top height mm abs (signed) | covered right | clearly covered | layouts at >= 8 of 10 |
|---|---|---|---|---|---|---|---|
| cam1, exact | 223 / 274 | 3.1 (31.9) | 1.2 (21.7) | 0.8 (+0.7) | 197/223 = 0.88 | 94/101 | 32/40 |
| cam1, exact, cover fraction 2 % | 223 / 274 | 3.1 | 1.2 | 0.8 | 199/223 = 0.89 | 95/101 | 33/40 |
| cam1, D435 noise (colour mask) | 198 / 274 | 6.7 (41.1) | 11.4 (90.0) | 2.8 (-1.4) | 129/198 = 0.65 | 33/75 | 11/40 |
| cam1, D435 noise (box interior) | 208 / 274 | 2.3 (15.6) | 22.7 (no yaw) | 3.3 (-2.3) | 132/208 = 0.63 | 25/85 | 14/40 |
| hand, exact | 105 / 143 | 6.3 (65.7) | 5.5 (80.6) | 2.8 (-0.7) | 79/105 = 0.75 | 40/53 | 17/32 |
| hand, D405 noise | 107 / 143 | 6.7 (65.8) | 5.8 (87.6) | 3.0 (-0.9) | 83/107 = 0.78 | 44/55 | 18/32 |

- Step 1 target (cam1, uncovered, exact depth: centre within 3 mm, yaw within 3 deg): yaw
  met (1.2 deg mean), centre 3.1 mm mean against the 3 mm asked, top height 0.8 mm, tilt
  0.2 deg. Against the true masks the same geometry gave 1 mm and 0.2 deg (results/perception.md):
  the difference is the box. Ten of 110 uncovered phones are more than 3 mm off; nine
  detections have a face larger than any phone (two coplanar touching phones in one planar
  set, the case for the point-cloud fallback, step 5), and those carry the worst centres
  (max 31.9 mm) and yaws (max 21.7 deg). Four detector boxes merged two free phones.
- Step 2 target (covered right on at least 8 of 10): 0.88 overall, 0.93 on clearly covered
  phones, 32 of 40 layouts at 8 of 10 or better; the misses are slivers (6 of 12 right), phones
  where the detector missed the phone on top so its part was taken for the box's phone, and
  the coplanar merges above. The all-covered fallback never fired on these frames (the top
  phone always came out free).
- The eight-class detector-v1 boxes (trained on the stand-ins) on the same frames: centre
  6.6 mm, yaw 7.7 deg, covered 0.81, 83 missed: the box quality is most of the result.
- D435 noise on the overhead (11 mm per pixel at 1.64 m, `cell/depth_noise.py`): the per-pixel
  depth split is gone (every box went to the colour mask). What the overhead still gives at
  that noise: the centre to 2.3 mm from the box itself (6.7 mm from the colour mask, which
  merges touching phones of like colour, 44 oversize faces), yaw 11 deg from colour and none
  from the box, the face height to about 3 mm (the plane averaged over the face; the
  low-frequency ripple in the noise model is what remains), tilt 6 deg (useless), and a covered
  verdict at 0.65 (33 of 75 clearly covered seen) that is not worth acting on. So at
  real-camera noise the overhead locates (centre, a rough yaw) and ranks by height; the
  millimetre height, the tilt and the covered check must come from the wrist camera at the
  hover, where the D405 noise (0.4 mm at 0.25 m) leaves the depth split intact: the hand
  camera's numbers are the same with and without noise (6.3 vs 6.7 mm, 0.75 vs 0.78 covered).
- The hand camera (the dataset's free hover at 0.18 to 0.40 m, tilted up to 12 deg): centre
  6.3 mm mean on 43 whole uncovered phones (max 65.7 on a wrong-owner case), yaw 5.5 deg, top
  height 2.8 mm, covered 0.75; 565 ms per frame (RANSAC on 50 000-point boxes; subsampling the
  box before the plane fits would bring it down). Most of its 120 "false boxes" sit on the
  phones cut by the image edge, which are not scored.
- dataset-val (the eight stand-ins, never seen by the one-class detector): cam1 exact centre
  5.2 mm, yaw 4.5 deg, top 1.2 mm, covered 0.78 (clearly covered 76 of 87), 19 oversize faces,
  21 of 40 layouts at 8 of 10: the stand-in piles sit denser (patch 0.36 m) and merge more.
- Run time on cam1: 64 ms per frame exact, 12 ms noisy (colour), on the CPU in either venv.

## Hand-over

Done: `DetectorPerception` fills the same Detection records as the mask path from a box
source and a depth image, in either venv (boxes from `UltralyticsBoxes` in process or
`JsonBoxes` from `detect-boxes-v1.py`; `RigFrames` wraps a CameraRig capture for the Isaac
loop, untested in Isaac here since no Isaac run was made), with the covered verdict and the
all-covered fallback, 23 tests on synthetic depth, and the retrained one-class detector in
`runs/phone-detector-v2` (use it, not `runs/classify-v1/phone-detector`, until classify-v1 is
rerun at 30 epochs). On cam1 with exact depth: centre 3.1 mm, yaw 1.2 deg, top 0.8 mm,
covered 0.88 (0.93 on clearly covered). Not done: the step 1 centre target is met only
on average (3.1 against 3 mm) and the misses are coplanar touching phones in one planar set,
which is step 5's point-cloud clustering or step 4's segmentation head; the covered verdict on
slivers (a corner barely resting on the phone) is a coin toss and may not matter for a pick;
the hand camera's wrong-owner cases (centre max 66 mm) need the same claiming logic to see the
top phone's own box, which the free hover in the dataset often cuts off. The next step is
step 3, `sort-v5.py`: `DetectorPerception(JsonBoxes or UltralyticsBoxes, frames=RigFrames(...))`
in place of SegmentationPerception in sort-v4, the WristDepthRefiner unchanged, and the three
failure handlers; with D435 noise on the overhead the loop should take only centre and a
height rank from it and everything else from the wrist. A note for the sim writer: the
hand-camera frames in dataset-val20/val are a random hover, not the loop's 250 mm hover over
a chosen phone, so the hand numbers above are a lower bound for the wrist refiner's case.
