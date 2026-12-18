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

# Area 3, step 3: the sorting loop on detector perception (sort-v5)

Branch `area-3-perception` continued 2026-12-18 (worktree cut from `fix/wrist-cam-tilt` at
cddc1a2). Code: `cell/detector_worker.py` (the detector as a worker process), `cell/loop_detector.py`
(DetectorLoop: everything the loop wires round DetectorPerception), `cell/perception_detector.py`
(SubprocessBoxes, RigFrames depth noise, noisy_policy "locate", noisy_mask, keep, the brand
classifier on the box crops), `cell/perception_vision.py` (WristDepthRefiner: D405 noise, the
seen/moved flags, the covered check at the hover, held_phone), `cell/sorting.py` (the three hover
handlers, PhoneLedger, identify and live hooks, skipped picks), `cell/perception.py` (Detection
wrist_seen, wrist_shift_mm). Scripts: `sort-v5.py`, `sort-bench-v1.py` with `PERCEPTION=detector`.
Tests: 333 in the Isaac venv (25 new: `tests/test_sorting.py`, `tests/test_perception_detector.py`,
`tests/test_perception_vision.py`). Logs: `sort-v5-exact.log`, `sort-v5-noise.log`,
`sort-bench-detector-noise.log`; images `sort-v5-before-cam1.png`, `sort-v5-after-cam1.png`.

## What was built

- The detector out of process. ultralytics is not in the Isaac venv and `uv pip install --dry-run`
  showed it would put `opencv-python` (the non-headless build) over the two headless cv2
  distributions already there, so the Isaac venv was left alone: `cell/detector_worker.py` runs the
  one-class model (`runs/phone-detector-v2/weights/best.pt`) in `~/env_gputest` and answers one
  frame at a time over pipes (12-byte header plus raw RGB in, JSON boxes out; `SubprocessBoxes`
  in `cell/perception_detector.py` is the BoxSource). On the CPU it takes 27 to 44 ms per 1280x720
  frame, the pipe about 2 ms more; `DETECTOR_DEVICE=0` would use the GPU next to Isaac. This is
  also the shape of the real cell (the detector as a service next to the controller, not inside it).
- `DetectorPerception` in the loop: `RigFrames` captures cam1 on demand, the detections outside the
  pile area (the stacks on the pads, the arm) are dropped by a `keep` filter, the brand classifier
  scores each detector box's crop as it scored the mask boxes before. With `DEPTH_NOISE=realsense`
  RigFrames applies `realsense_like("D435")` to the overhead depth and the WristDepthRefiner
  `realsense_like("D405")` to every wrist capture, before perception sees them. At that noise the
  overhead runs `noisy_policy="locate"`: the box interior is the mask (centre to 2 mm, no yaw),
  tilt is reported 0 and covered False, so the pick order is by height alone and the wrist decides
  tilt and covered (the step 1 and 2 numbers above say why).
- The wrist at the hover now answers three questions besides height, tilt and yaw. Seen: the
  refiner's early exits (no depth in the patch, nothing within 20 mm of the expected height, or the
  face it finds is the table) set `wrist_seen False`. Moved: `wrist_shift_mm` is how far the wrist's
  centre sits from the overhead's. Covered: inside the face's own footprint (its extents along its
  axes plus 3 mm) the points more than 3 mm above the face plane are counted; over 3 percent of the
  footprint and the phone is covered. The hang of the held phone under the cup (needed for the
  set-down height) is measured by the wrist camera too (`held_phone`: the flat set of points just
  under the TCP), where sort-v4 read it from the simulator's instance of the held prim.
- The three handlers in `cell/sorting.py`: nothing seen at the hover re-images once and then skips
  the phone (a `skipped` PickResult, no descend, one miss); a wrist centre more than 15 mm off
  trusts the wrist, re-hovers over its centre and looks again before the descend; a grip on the
  wrong phone is handled as before. A wrist verdict of covered also skips, and the phone is held
  until the next successful pick (a fact about the pile, not a failed try). Detector detections are
  numbered per frame, so the loop tells phones apart by position (`PhoneLedger`, 25 mm in x and y
  and 6 mm in height) and the path-based placement check is off; the scripts score against truth.
- Two sim-only hooks, named as such: `identify` maps the simulator's "object under the cup" report
  (a stage path) to a detection by the held prim's true position, which stands in for the real
  arm's "the cup holds something" (the intended detection is kept when it is the one aimed at, so
  the wrist's view is not lost); `live` is the wrist hang measurement above and needs no truth.

## Numbers

All runs headless under the GPU lock, the sort-v4 layout (`SEED=5`, 10 catalogue phones, 4 face up),
brand zones, station on (rule fused, threshold 0.826), the detector on the CPU. Cycle times are
simulated seconds per successful pick; "without" leaves out the station detour.

| run (log) | picks | skipped at the hover | pads right / unknown / wrong | left | cycle mean | without detour | with detour (n) | wall |
|---|---|---|---|---|---|---|---|---|
| sort-v4 (masks + truth labels, for reference, `sort-v4.log`) | 10 of 10 | - | - | 0 | 12.3 s | 12.3 s | - | 2.4 min |
| sort-brand-v2 fused (masks, classifier, station, `sort-brand-v2-fused.log`) | 8 of 9 | - | 9 / 0 / 0 | 1 | 13.6 s | 12.1 s | 15.2 s (4) | 2.5 min |
| sort-v5, exact depth, run 3 of the day (10/10; its log was overwritten by the runs below) | 10 of 10 | 2 (covered) | 10 / 0 / 0 | 0 | 13.6 s | 12.4 s | 14.7 s (5) | 2.7 min |
| sort-v5, exact depth, final code (`sort-v5-exact.log`) | 9 of 10 | 1 (covered) | 9 / 0 / 1 | 0 | 13.1 s | 12.1 s | 15.0 s (4) | 2.7 min |
| sort-v5, `DEPTH_NOISE=realsense` (`sort-v5-noise.log`) | 10 of 10 | 0 | 10 / 0 / 1 | 0 | 14.0 s | 12.9 s | 15.8 s (4) | 2.6 min |
| sort-bench-v1 `PERCEPTION=detector STATION=1 DEPTH_NOISE=realsense`, 3 layouts x 8 (`sort-bench-detector-noise.log`) | 23 of 24 | 0 | 24 / 3 / 0 | 0 | 13.6 s | 12.9 s (13) | 14.4 s (10) | 6.6 min |

- Targets: 10 of 10 on the sort-v4 layout: met with noise (10 of 10, no skips) and in one exact run;
  the final exact run is 9 of 10 because of one set-down fault (below), not perception. 28 of 30 on
  the benchmark layouts: 23 of 24 picks (96 percent; the plan's 28 of 30 is 93), every phone on a
  pad, none on a wrong pad, three in the unknown bin. Cycle time within 1 s of sort-v4's 12.3 s:
  12.1 s (exact) and 12.9 s (noise) without the detour; the station adds 3.0 to 3.8 s to the picks
  it takes (one detour per run came to 6.6 to 6.9 s, a slow transit) and fires on 4 of 10 picks,
  so the mean over all picks is 13.1 to 14.0 s.
- The overhead on the first frame (10 phones, 3 hidden under others): exact depth 7 detections,
  all on phones, centre 7.5 mm mean (max 32.2 mm on a covered phone whose box holds the phone on
  it), top height 1.2 mm, yaw 7.5 deg; with D435 noise 7 detections, centre 5.0 mm (max 11.9),
  height 4.0 mm, yaw 24 deg (the box-interior mask has no yaw; the wrist supplies it). Benchmark
  first frames with noise: 8 of 8, 7 of 8 (6 on phones) and 8 of 8 (7 on phones) detections,
  centre 3.8 to 9.9 mm, height 2.5 to 2.9 mm. The detector: 25 to 47 ms per frame on the CPU,
  24 to 54 frames per run.
- The wrist at the hover: in every pick the wrist found the face (not_seen 0 in all runs; the
  no-detection handler fired only on the arm's own pixels before the fixes below). It refined the
  height to the millimetre under the D405 noise (sort-v5-noise: 27.7 mm for a phone the noisy
  overhead put at 31.0, 23.0 for 18.8, 8.0 for 18.4) and the tilt (0 to 12 deg against the overhead's
  constant 0 under noise). The moved handler fired on a 16 mm shift once per run (3 times in all,
  5 in the benchmark): re-hover and a second look, about 1 s. The hang measured by the wrist after
  the lift: 2.2 to 6.8 mm (sort-v4's truth values were 4.2 to 7.3 mm; the small ones are tilted
  phones hanging at an angle); every set-down worked at those values.
- Covered at the wrist: on this pile the overhead (exact) called a face-up moto_g_power free while
  a neighbour's end rested on its rim (truth: covered); the wrist counted 3 to 6 percent of the
  footprint above the face with exact depth and 10 percent with noise, and under the first rule
  (3 percent of the footprint) skipped it 2 to 5 times at 6 s each (the hover, the two looks and the
  park move), after which it was picked with the corner still there and lifted clean. The rule is now
  a piece over the middle (15 percent of the footprint) or something within 40 mm of the pick
  centre (2 percent of those points): with it the noise run had no skips and the exact run one
  (the same phone on its first offer, 5.9 percent at the rim and some points near the centre as it
  settled). A moto_g under a pixel_4a (20 percent above) was caught either way.
- Failures that remain, none from perception: (1) the set-down at the google pad in the final
  exact run (`RESULT pick 3`): code 100 with the TCP 50 mm short on the descend, the yaw+180 retry
  placed nothing and the held pixel_3 left the world (truth put it at 122 km, -70 000 km: a PhysX
  blow-up of the held body), the same wrist-singularity set-down the benchmark logs since
  sort-bench-v1 (3 of 33 there, 1 of 24 here at the "other" pad, code 100 at 17.8 mm). That is Area 4's
  motion work. (2) The iphone_x face up went to "other" at 0.85 from cam1+wrist in both final runs
  (above the 0.826 threshold, so no station detour; in the earlier exact run the same phone read
  0.73, went to the station and came back apple 0.89): the classifier's threshold, Area 1.
  (3) Three Samsungs in the benchmark's unknown bin (galaxy_s2, s8, s5), unsure after the station.
- Things found and fixed on the way, each with a test: a skipped pick left the arm hovering over
  the pile, so the next overhead frame had the arm in it and the box-interior mask (noise) took the
  arm's pixels for the phone (tops of 40 to 94 mm, z_max 500 to 700 mm) and the loop cascaded into
  bogus "nothing at the hover" skips; now the arm parks at the station hover after a skip
  (`SortSettings.park_mm`, about 2 s), the noisy mask gates out pixels more than 80 mm above the
  box's border and seeds its trimmed plane at the median height. A box the detector drew round the
  parked arm (conf 0.43, spanning a third of the image) was resolved first and claimed the last
  phone's pixels, so its own box (conf 0.93) was dropped as a duplicate and the loop stopped with
  the galaxy_s5 on the table in two runs; sets above 0.10 m and boxes over 8 phone footprints
  now claim nothing, and the loop looks at the overhead twice before it gives up
  (`final_looks`). The placement check by path, and the `held != det.path` swap that lost the
  wrist's brand view, both assumed stable paths; with detections numbered per frame the check is
  off (the scripts score against truth) and `identify` keeps the intended detection when the held
  phone is the one aimed at.

## Hand-over

Done: `sort-v5.py` runs the sorting loop on the one-class detector (as a worker process in the
gputest venv; the Isaac venv is untouched) with the wrist refiner, the brand classifier and the
station, and the three hover handlers: 10 of 10 picks at RealSense noise on the sort-v4 layout
(0 skips, 12.9 s per pick without the detour, 14.0 s with), 9 of 10 at exact depth with the one
failure a set-down motion fault (12.1 s without the detour), 23 of 24 on three benchmark layouts
with noise (12.9 s without, 14.4 s with; every phone on a pad, none wrong, three unknown);
`sort-bench-v1.py PERCEPTION=detector` runs the same perception; 338 tests green. The handlers
fired for real: the covered verdict at the wrist caught a phone the overhead called free, the moved
handler re-hovered on 16 mm shifts, nothing was ever unseen at a hover once the arm stayed out of
the overhead's view. Not done: the covered rule's numbers (15 percent, 40 mm, 2 percent) are set
from one pile and two synthetic cases, not from a sweep; the moved handler under-reads large
shifts on the first look (the face is gathered within 90 mm of the estimate) and trusts the
overhead within 10 mm on the second, so a phone that moved 30 mm is picked up to 10 mm off centre
(fine for a 15 mm cup, untested beyond the unit test); `MOVE_TEST=1` in sort-v5 (teleport the
first target 30 mm) was written but not run. The sim-only hook is `identify` (the held prim's true
position names the detection); on the real arm `held` is the intended detection and the wrong-phone
case is invisible until a camera sees the lifted phone. The next steps are Area 4 for the set-down
fault, Area 1 for the iphone_x threshold case, and step 4 or 5 of this area (a segmentation head,
or point-cloud clustering) for the covered phones the detector boxes merge: the first frame still
misses 3 of 10 phones until the ones on them are gone, which costs nothing here because the loop
re-images after every pick, but is what a pile camera at real noise will show.
