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
suite 271 green in the Isaac venv. Logs next to the scripts: `logs/detect-boxes-v1.log`,
`logs/detector-v2.log`, `logs/perception-detector-v1.log` (dataset-val20, phone-detector-v2 boxes,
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
`tests/test_perception_vision.py`). Logs: `logs/sort-v5-exact.log`, `logs/sort-v5-noise.log`,
`logs/sort-bench-detector-noise.log`; images `figures/sort-v5-before-cam1.png`, `figures/sort-v5-after-cam1.png`.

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
| sort-v4 (masks + truth labels, for reference, `logs/sort-v4.log`) | 10 of 10 | - | - | 0 | 12.3 s | 12.3 s | - | 2.4 min |
| sort-brand-v2 fused (masks, classifier, station, `logs/sort-brand-v2-fused.log`) | 8 of 9 | - | 9 / 0 / 0 | 1 | 13.6 s | 12.1 s | 15.2 s (4) | 2.5 min |
| sort-v5, exact depth, run 3 of the day (10/10; its log was overwritten by the runs below) | 10 of 10 | 2 (covered) | 10 / 0 / 0 | 0 | 13.6 s | 12.4 s | 14.7 s (5) | 2.7 min |
| sort-v5, exact depth, final code (`logs/sort-v5-exact.log`) | 9 of 10 | 1 (covered) | 9 / 0 / 1 | 0 | 13.1 s | 12.1 s | 15.0 s (4) | 2.7 min |
| sort-v5, `DEPTH_NOISE=realsense` (`logs/sort-v5-noise.log`) | 10 of 10 | 0 | 10 / 0 / 1 | 0 | 14.0 s | 12.9 s | 15.8 s (4) | 2.6 min |
| sort-bench-v1 `PERCEPTION=detector STATION=1 DEPTH_NOISE=realsense`, 3 layouts x 8 (`logs/sort-bench-detector-noise.log`) | 23 of 24 | 0 | 24 / 3 / 0 | 0 | 13.6 s | 12.9 s (13) | 14.4 s (10) | 6.6 min |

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

# Area 3, step 5: point-cloud clustering for touching phones (perception_cloud)

Worktree branch `worktree-agent-a374c1a1805c38708` cut from `fix/wrist-cam-tilt` at 0be2803 on
2026-12-18. Code: `cell/perception_cloud.py` (the split: HeightGrid, split_region / split_points,
plane_split, best_cut, cloud_detections, face_is_oversize; plain numpy, cv2 minAreaRect and
scipy connected components, no Open3D), `cell/perception_detector.py` (DetectorPerception
`cloud_fallback`, the piece claiming rule, `touching_truth_pairs` and `SIZE_MM` for the
evaluation scripts). Scripts: `perception-cloud-v1.py` (the split against the truth on the
touching cases and on whole frames; either venv, no GPU lock), `perception-detector-v1.py`
(`CLOUD=1|0`, per-detection rows, the touching phones reported on their own). Tests:
`tests/test_perception_cloud.py` (15: one phone alone, two touching coplanar rectangles side by
side at two yaws and end to end, an L of two colours, a small and a large phone, a stacked pair,
a tilted phone leaning on a flat one, a region, the oversize trigger, the fallback inside
DetectorPerception with and without a second box, D435 noise); suite 373 green in the Isaac venv.
Logs: `logs/perception-cloud-v1.log` (dataset-val20), `logs/perception-cloud-v1-val.log` (dataset-val),
`logs/perception-detector-v1-cloud1.log` / `-cloud0.log` and `-val-cloud1.log` / `-val-cloud0.log`
(the detector path with the fallback on and off, cam1, exact and D435 depth).

## What was built

- The cloud: the frame region's depth through the camera model (CameraModel.pixels_to_world, as
  perception_vision does) into world points, heights above the table plane (z = 0 here; the
  table_z argument elsewhere). A height grid in the table plane at 5 mm cells: a cell's height is
  the median of its pixels, so a cell on a phone's edge reads the phone or the table and never a
  blend (the mean did, and fragmented every edge into one-cell components).
- (a) Connected components over the cells more than 4 mm above the table (lift), joined only when
  (b) the heights agree within 3 mm (a phone lying on another is a step) and, inside those
  components, the normals agree within 8 deg (a tilted phone against a flat one; the normals are
  the 3 x 3-smoothed gradient computed inside each height component so a step does not bleed in).
  Pieces of one phone that this cuts apart (a camera bump, the 1 mm quantisation of the saved
  depth on a tilted face) are merged back when their union is phone-sized, at least 0.85
  rectangular and coplanar (the smaller piece's cells within 2.5 mm of the bigger piece's plane).
  The normal test matters: 11 of 13 pairs right with it, 8 without, on the first pass.
- (c) The rectangle test on each candidate: oversize when the footprint exceeds 1.3 times the
  largest catalogue phone (Moto G Power, 121 cm2), or is longer than 1.12 x 160.9 mm or wider than
  1.12 x 76.1 mm; poor when its area over its minimum-area bounding rectangle is under 0.80. Such
  a candidate is split, first as two planes (RANSAC on the cell heights, 1.5 mm; the case of a phone
  resting on another at the same height, where the heights blend and the normals turn gradually;
  the two planes must differ by 2 deg or a 3 mm step so a camera bump is not a plane), else along
  the best separating line: orientations every 5 deg plus the rectangle's own axes, offsets every
  cell, scored by how rectangular the two sides become, whether the sides are phone-sized (and,
  among those, balanced: two like phones side by side with no seam cue are cut in the middle), and
  the height and colour seams across the line (the mean height difference over a phone thickness
  and the mean RGB distance over 60 between the cell pairs the line separates). A cut that leaves
  two strips, or a strip that does not reach the region's edge, is refused; a sliver side (under
  half the smallest phone) is allowed only off an oversize candidate; a cut on a poor (not
  oversize) candidate must raise the rectangularity by 0.06. The line is then refined at pixel
  level (1 mm steps within a cell). Each side is tested again, two levels deep.
- Pixels: every point above the table in a candidate's cells or in a mostly-table cell next to one
  goes to the candidate whose trimmed least-squares face plane predicts its height within 3 mm
  (ties within 1 mm keep the cell or cut-line assignment); the plane is trimmed because a plain
  least-squares plane on a face with side-face pixels at its edges dropped half the face. This is
  what brought the centre error on the touching phones from 3.8 to 3.0 mm.
- Each candidate's pixel mask goes through face_geometry as the mask and box paths do, so centre,
  yaw, extents, height and tilt come out the same way (candidate_detection).
- The fallback in DetectorPerception (`cloud_fallback=True`, the default): a box whose face is
  oversize (face_is_oversize on the face's extents) on clean depth has its face pixels split by
  split_points. The biggest piece is the box's phone, with its face now without the others'
  pixels; another piece at least half the smallest phone becomes a detection of its own
  (`box{i}.1`, ...) only when it is phone-sized and no other detector box covers more than half of
  it (the detector drew one box round two phones); a piece another box covers is that box's phone
  and is left to it unclaimed, so the lower box is not dropped as a duplicate. Without this rule
  the first version emitted the neighbours' pieces as detections (false boxes 19 to 49 on
  dataset-val20) and stole their pixels (matched 223 to 217).
- On noisy depth (D435 at 1.6 m) the box's mask is a colour mask and the fallback stays off: with
  the mask trusted and only the rectangle test to cut by, it made things worse (matched 198 to 180,
  false boxes 18 to 69 on dataset-val20; see the numbers below for the cloud on its own at noise).

## Numbers

"Touching cases": pairs of truth phones in a cam1 frame that are uncovered, whole (visible mask at
least 0.6 of the footprint, so a phone mostly under another is not scored), at the same height
(within 3 mm) and whose masks come within 3 px (5 mm) of each other. dataset-val20 has 10 such
pairs in 40 frames, dataset-val 13. Most are tilted phones lying on the same lower phones in a
pile (tilts 7 to 27 deg, tops 16 to 48 mm), few are two flat phones on the table. The region given
to the split is the union of the two truth boxes plus 4 px (what one merged detector box would
span). "Right" means exactly one candidate on each of the two phones (a candidate is on a phone
when more than 30 percent of its pixels lie in that phone's truth mask; slivers under half the
smallest phone are not candidates, as in DetectorPerception). The truth mask's own centroid is
the floor: what any visible-face method sees for a phone whose face is partly hidden or tilted.

| set, depth | pairs right | centre mm mean (max), within 3 mm | truth mask centroid mm | yaw deg | top mm | ms per pair region |
|---|---|---|---|---|---|---|
| dataset-val20, exact | 10 / 10 | 3.0 (11.5), 14 / 20 | 4.5 (13.5) | 2.4 (11.7) | 0.9 | 20 |
| dataset-val, exact | 13 / 13 | 3.9 (26.1), 18 / 26 | 4.4 (25.2) | 1.9 (10.2) | 0.7 | 52 |
| dataset-val20, D435 noise | 3 / 10 (6 under-split) | 20.3 (76.6), 1 / 6 | 5.1 | 10.3 | 7.4 | 313 |
| dataset-val, D435 noise | 4 / 13 (9 under-split) | 37.9 (76.8), 0 / 8 | 3.9 | 33.5 | 6.6 | 377 |

- Targets: the cluster count matches the truth on at least 9 of 10 touching cases: 23 of 23 on
  exact depth. Centre within 3 mm on exact depth: 3.0 mm mean on dataset-val20 (14 of 20 phones
  within 3 mm) and 3.9 mm on dataset-val, in both sets better than the truth mask's own centroid
  (4.5 and 4.4 mm); the misses over 3 mm are phones whose visible face is not the whole phone (an
  lg_g4 at 11.5 mm whose truth-mask centroid is 13.5 mm off, a phone in dataset-val at 26.1 against
  25.2), which no visible-face method can place better without completing the rectangle.
- Run time: 20 to 52 ms per pair region on the CPU (the line search is the cost: 38 orientations
  times the offsets, a minAreaRect per side each); a whole 1280 x 720 frame through
  cloud_detections takes 241 ms (dataset-val20, max 421) and 280 ms (dataset-val, max 481) on exact
  depth. Inside DetectorPerception the fallback adds 9 to 16 ms per frame (72 against 63 ms on
  dataset-val20, 76 against 59 on dataset-val).
- The whole frame through the cloud alone (no detector): dataset-val20 exact 231 of 274 truth
  matched by box, 43 missed, 112 extra, centre 2.4 mm mean on uncovered phones; dataset-val 210 of
  266, 56 missed, 162 extra, 3.9 mm. The extras are the pieces of covered phones in the piles (each
  visible fragment is a candidate); this is not the intended use, the fallback per box is.
- D435 noise (11 mm per pixel at 1.64 m): the cloud alone cannot tell the table from a phone per
  cell (a cell's median of 8 pixels still carries 4 to 5 mm of noise plus the 5 mm low-frequency
  ripple of the noise model against an 8 mm phone): 3 of 10 and 4 of 13 pairs right, centres
  20 to 50 mm, 2.1 to 2.3 s per whole frame with some 12 000 extras. So the overhead at
  real-camera noise stays what step 1 found: a locator; the fallback is off on noisy boxes.
- The detector path on the same frames (perception-detector-v1, cam1, exact depth, fallback on
  against off): dataset-val20 oversize faces 9 to 5, uncovered centre 3.1 to 3.0 mm, yaw 1.2 to
  1.1 deg (max 21.7 to 13.8), tilt max 5.3 to 0.6 deg, covered right 0.88 to 0.89, matched and
  false boxes unchanged (223, 19), one split; dataset-val oversize 19 to 9, matched 199 to 202,
  false 19 to 20, yaw 4.5 to 3.5 deg (max 88.7 to 37.7), covered 0.78 to 0.79, the touching phones'
  centre 6.6 to 5.4 mm (15 of 25 within 3 mm against 14 of 24). The touching pairs defined above
  each had a box of their own from the detector on these frames (the one-class detector rarely
  merges two whole phones: 4 merged boxes in 265 on dataset-val20, none on dataset-val), so what
  the fallback fixes in the loop is the face of a box that includes a coplanar piece of a
  neighbour, which is where the step 1 oversize faces and the worst yaws came from. At D435 noise
  the fallback is off and the numbers are those of step 1.

## Hand-over

Done: `cell/perception_cloud.py` splits an overhead frame region into phone candidates by a height
grid, height and normal continuity, a fragment merge, a RANSAC plane split and a separating-line
cut scored by rectangularity, phone size and the height and colour seams, then assigns pixels by
face plane; on the touching cases of both image sets with exact depth the count is right on 23 of
23 pairs and the centre is 3.0 and 3.9 mm mean (better than the truth mask's own centroid), 20 to
52 ms per region. It is the fallback in DetectorPerception for oversize faces on clean depth, with
the piece claiming rule; 373 tests. Not done, and known: (1) at D435 noise the cloud cannot
separate the table per cell and the fallback is off, so touching phones at real-camera noise are
still one face until the wrist camera at the hover (D405, 0.4 mm) looks, where the same split
would work on the wrist depth (not wired: WristDepthRefiner takes one phone's patch); (2) two
like-coloured coplanar phones with no seam cue are cut in the middle of the phone-sized range,
which is right for equal phones and up to 8 mm off for a 59 mm phone next to a 76 mm one; a real
camera at the hover sees the gap line; (3) the catalogue limits (PHONE_MAX_* in
perception_cloud, read from cell.catalogue when USD imports, else the figures written in) gate
the oversize trigger: a phone outside the catalogue (dataset-val's foxtrot at 164.5 x 79.5 passes
the 12 percent allowance, a tablet would not) would be cut; (4) the whole-frame cloud_detections
is for evaluation, not the loop. The next step for this area is step 4 (the segmentation head) or,
for the pile at real noise, the wrist-side split; sort-v5 can run as before (the fallback is on by
default in DetectorPerception and costs about 10 ms per overhead frame, untested in Isaac here
since no Isaac run was made in this step).

# Area 3, step 5 at the wrist: the touching-phone split on the wrist depth at the hover

Worktree branch `worktree-agent-a9caa91c8c6938c9b` cut from `fix/wrist-cam-tilt` at 1645ddc on
2026-12-18. Code: `cell/perception_vision.py` (WristDepthRefiner `split`: `_split_faces`,
`_seam_check`, the helpers `_face_frame` and `_same_phone_across_a_blind_gap`),
`cell/perception_cloud.py` (`prior_xy` through split_region, split_points and best_cut; the
pixel-level seam refinement holds the cell cut unless the score improves), `cell/perception.py`
(Detection `wrist_split_applied`, `wrist_neighbour`, `wrist_seam_straddle`, `wrist_pick_shift_mm`),
`cell/sorting.py` (`SortSettings.wrist_split`, `call_refine`, the log lines), `cell/loop_detector.py`
(the setting through to the refiner, the events and stats), `sort-v5.py` (`WRIST_SPLIT=1|0`).
Scripts: `wrist-split-v1.py` (the split against the truth on the hand-camera frames of
dataset-val20; either venv with scipy, no GPU lock), `pile-scan-v1.py` (which sort-v5 seeds pile
touching coplanar phones, from the truth; GPU lock). Tests: 6 in `tests/test_perception_vision.py`
(two touching phones under the cup aimed at each and at the seam, one phone alone unchanged, the
strip the tool hides merged back but not two phones with a gap, the per-look switch, the seam check
and its move), 2 in `tests/test_sorting.py` (the setting reaches a hook that takes it, old hooks
unchanged; a re-centred pick is followed and logged); suite 449 green in the Isaac venv. Logs:
`logs/wrist-split-v1.log` (D405 noise on the dithered saved depth, and exact), `logs/wrist-split-v1-nodither.log`
(the saved depth's 1 mm steps left in), `logs/pile-scan-v1.log` (seeds 0 to 19), and the sort-v5 logs
named below.

## What was built

- Why at the wrist: the plain refiner's face is every point on the face plane within 90 mm of the
  aim, so a coplanar touching neighbour pulls the extents midpoint (the centre) and the long axis
  (the yaw) even when the overhead aimed right. On the touching pairs of the hand frames the plain
  face sits 14.8 mm mean (max 34) from the aim, 3 of 16 within 3 mm; the loop adopts a wrist centre
  over 10 mm off and re-hovers over 15 mm, which is what the step 3 "moved" events (16 to 20 mm)
  were. The overhead at D435 noise cannot part the two (step 5: 3 of 10) and may box them as one;
  the wrist's D405 depth at the hover (0.4 to 0.6 mm per pixel) can.
- The split (`WristDepthRefiner(split=True)`, or `refine(det, split=True)` per look): after the plain
  plane fit, the region 170 mm round the aim (every second pixel, about 330 x 330 samples at the
  hover) less the tool and anything 30 mm above the expected face goes through
  `perception_cloud.split_points` with the default settings and the aim as a prior. Each candidate
  gets its share of points within 5 mm of the patch plane and its gap to the aim. The kept piece
  is phone-sized (at least a quarter of the smallest phone), within 20 mm of the expected height,
  and the aim falls on it within 5 mm (failing that: within 30 mm with half its points on the
  plane; the patch plane alone is not trusted to pick it, since on two tilted phones meeting at
  a ridge its top band can be the neighbour's). Strips of the kept phone that the tool hides a band
  of are merged back: in line with it along one of its axes, the union within a phone's footprint,
  a gap of 8 to 80 mm between them that is blind (the depth along the segment between their
  nearest points shows the tool or nothing, never the table). Neighbours in reach are the other
  pieces with at least 10 points on the kept piece's plane within 90 mm of the aim, i.e. what the
  plain face would have swallowed; the split is applied when there is one, or when the plain face
  is bigger than any phone. Applied: centre, yaw, height, tilt and the covered footprint come from
  the kept piece alone, the pick is re-centred on it (`wrist_shift_mm` is then the distance from
  the overhead's estimate, so a seam aim of a merged box re-hovers through the moved handler), the
  nearest neighbour's visible centre is reported. Not applied (one phone under the cup): the plain
  path, unchanged to the number.
- The seam check: a coplanar neighbour's points within the cup's radius (15 mm) of the pick point
  mean the cup would straddle the seam; the pick then moves up to 15 mm into the kept piece along
  its long axis, away from the seam, when that raises the clearance (across the piece when the seam
  runs along the axis), never so far that the cup leaves the piece. With the pick at the kept
  piece's extents midpoint this fires only on a piece narrower than 30 mm across the seam (nothing
  then fits), so it is a report, not a fix: 0 of 32 looks on the dataset, 0 in the sort runs.
- The aim as a prior in the cut (`CloudSettings.prior_weight` 0.3, `prior_flat` 5 mm,
  `prior_reach` 30 mm): a cut whose phone-sized side holding the prior is centred on it along the
  cut's normal scores up to 0.3, flat within 5 mm (the aim's own error) and nothing beyond 30 mm;
  a prior at a seam, or on a side that is not phone-sized, earns nothing. Without it two like
  phones with no seam cue are cut in the middle of the visible union, which is wrong by half the
  clipped length when the neighbour runs out of the frame (end to end at the hover the frame is
  474 x 267 mm; a synthetic end-to-end pair came out 14.5 mm off, 1.4 mm with the prior). The
  pixel-level refinement of the seam (1 mm steps within a cell) now starts at the cell cut and moves
  only on a half-percent better score, so a seam with no shape cue stays at the cell cut instead of
  wandering within the cell. The overhead path is untouched by both (no prior there; the cloud
  and detector tests pass unchanged).
- The loop: `SortSettings.wrist_split` (False by default; `DetectorLoop.settings_kwargs` sets it
  True, `WRIST_SPLIT=0` in sort-v5 turns it off), `call_refine` passes it to a refine hook that
  takes the keyword and calls other hooks as before; the log says when the split re-centred a pick
  (and where the neighbour is), and the moved handler's line says "the split re-centred the pick"
  instead of "phone moved" when that is why it re-hovers; DetectorLoop counts `wrist_split` and
  `seam_straddle` events and logs each split look (applied or why not).

## Numbers (dataset-val20 hand frames, D405 noise; `wrist-split-v1.py`)

The hand frames are a free hover (0.18 to 0.40 m, tilted up to 12.7 deg, no tool in view), not the
loop's hover, so the test set is built with care. Touching cases as step 5 defined them (uncovered,
within 3 mm in height, truth masks within 5 mm, here in millimetres since the pixel scale varies
with the hover height): 11 pairs in the 40 frames. A trial aims the refiner at one phone of a pair
as the overhead would (its truth centre with 3 mm of error in xy and 2 mm in height, seeded), the
aimed phone whole (visible mask at least 0.6 of its footprint) with its centre 40 px inside the
image and the neighbour at least 0.3 visible: 16 trials over 9 pairs (tilts 4 to 19 deg, tops 17 to
39 mm; most are tilted phones lying on the same lower phones, as the step 5 cases were). A second
trial per pair aims at the midpoint between the two centres (the merged-box case). The saved depth
is exact but stored to the millimetre, a staircase on a tilted face that the live float depth never
shows, so it is dithered by a uniform half-millimetre before the D405 noise (the undithered run is
reported too). "Count right": exactly one phone-sized piece (at least half the smallest phone, as
step 5 counted) on each phone by mask overlap over 30 percent; "right": that, and the kept piece on
the aimed phone. The kept piece's centre is scored against the truth centre and against the
visible face's own extents midpoint, the floor for a phone whose face is partly hidden.

| run | aimed trials right | pairs right on every trial | kept on the aimed phone | kept centre vs truth, mean (max), within 3 mm | vs the visible midpoint, within 3 mm | yaw deg | seam aims right | ms per look |
|---|---|---|---|---|---|---|---|---|
| D405 noise, dithered (`logs/wrist-split-v1.log`) | 15 / 16 | 8 / 9 | 16 / 16 | 4.1 (16.7), 9 / 16 | 2.5 (15.6), 13 / 16 | 5.2 | 15 / 16 | 126 (max 499) |
| exact, dithered | 14 / 16 | 7 / 9 | 15 / 16 | 7.9 (78.5), 10 / 16 | 6.3, 13 / 16 | 5.3 | 14 / 16 | 96 |
| D405 noise, 1 mm steps left in (`-nodither.log`) | 14 / 16 | 7 / 9 | 15 / 16 | 8.0 (78.4), 10 / 16 | 6.4, 13 / 16 | 5.2 | 14 / 16 | 115 |
| the plain refiner on the same aims (step 3 code) | - | - | - | 14.8 (27.2), 3 / 16 | - | - | - | - |

- Targets: the cluster count right on at least 9 of 10 pairs: 15 of 16 aimed trials and 8 of 9
  pairs at D405 noise (the miss is a droid_razr 0.40 visible whose piece is under the phone-size
  count, not a merge: under-split 1, over-split 0); centre within 3 mm on the kept piece: 13 of 16
  against the visible face's own midpoint (2.5 mm mean), 9 of 16 against the truth centre (4.1 mm
  mean), where the visible midpoint itself is 2.9 mm mean and 10.4 max off the truth on these partly
  hidden faces (a galaxy_s8 0.77 visible: kept piece 0.5 mm from its visible midpoint, 9.7 from the
  truth). The plain refiner on the same aims: 3 of 16 within 3 mm, 14.8 mm mean, pulled 14.8 mm
  mean (max 34) from the aim by the neighbour.
- The merged-box aim (the midpoint between the two phones): 15 of 16 right, the kept piece 1.5 mm
  mean from its phone's visible midpoint (14 of 16 within 3 mm); the plain refiner's centre on those
  aims is 1.9 to 79 mm from the nearer phone (it fits the plane under the seam and keeps the aim).
- The split applied on 10 of the 16 aimed looks (a coplanar neighbour in reach or an oversize face);
  the other 6 were tilted pairs whose neighbour is not on the kept piece's plane, where the plain
  path is already right (pulled 1.2 to 8.1 mm) and the kept piece's centre was still taken for the
  record. 1 mm steps left in the depth: one more miss (the iphone_4 of frame 00010, whose staircase
  face has no piece at the aim; the kept piece is then the pixel's, 78 mm off), so the dithering is
  what the live depth gives, not a favour.
- Time: 126 ms per look at the hover with noise (max 499 on a frame of 21 candidates), 96 exact,
  on the CPU, about 0.1 s on top of the plain refiner's look.
- Synthetic wrist frames (`tests/test_perception_vision.py`, the 640 x 360 camera at 0.35 m): two
  150 x 75 phones side by side aimed at one, with the tool in view and D405 noise: kept centre
  within 3 mm (5 with the noise's edge holes), the neighbour's centre within 5 mm, the plain face
  pulled over 15 mm; aimed at the seam of an end-to-end pair: the pick lands on one whole phone
  (shift over 70 mm, so the loop re-hovers); the smallest next to the largest catalogue phone,
  a 10-degree tilted neighbour, a stalk strip across a phone: within 2 to 4 mm; one phone alone:
  the plain answer to the number.

## Numbers (sort-v5 at RealSense noise, headless under the GPU lock)

Seeds for a pile with touching coplanar phones came from `pile-scan-v1.py` (`logs/pile-scan-v1.log`:
sort-v5's own pile for seeds 0 to 19, settled 4 s, pairs of uncovered phones within 3 mm in height
whose footprints come within 6 mm): seed 9 has three pairs among seven uncovered phones, two of
them identical moto_g5_plus lying flat on the table 2 mm apart (the no-cue case), seed 16 two pairs
(an iphone_4 and a moto_g flat at 9 and 12 mm among them), seed 17 three tilted pairs, seed 5 (the
sort-v4 layout) none. All runs: 10 catalogue phones, `DEPTH_NOISE=realsense`, station on, the
detector on the CPU; "without" leaves out the station detour.

| run (log) | picks | skipped at the hover (covered) | wrist events: split applied / moved / wrong phone | pads right / unknown / wrong | cycle mean, without detour | wall |
|---|---|---|---|---|---|---|
| seed 9, split on (`logs/sort-v5-noise-seed9.log`) | 10 of 10 | 3 (17.7 s) | 8 of 13 looks / 0 / 0 | 10 / 0 / 0 | 13.0 s, 12.1 s | 2.8 min |
| seed 9, `WRIST_SPLIT=0` (`logs/sort-v5-noise-seed9-nosplit.log`) | 10 of 10 | 5 (30.0 s) | 0 / 6 / 2 | 9 / 1 / 0 | 13.8 s, 13.0 s | 3.2 min |
| seed 5, the sort-v4 layout, split on (`logs/sort-v5-noise-split.log`) | 10 of 10 | 0 | 3 of 10 / 0 / 0 | 9 / 0 / 1 (the iphone_x to "other", the step 3 classifier case) | 13.4 s, 12.4 s | 2.5 min |
| seed 5, step 3 code for reference (`logs/sort-v5-noise.log`) | 10 of 10 | 0 | - / 1 / 0 | 10 / 0 / 1 | 14.0 s, 12.9 s | 2.6 min |
| seed 16, split on (`logs/sort-v5-noise-seed16.log`) | 10 of 10 | 2 (15.0 s) | 4 of 13 / 2 / 0 | 8 / 2 / 0 | 13.7 s, 11.6 s | 2.9 min |

- The touching layout (seed 9): with the split every pick landed on its own phone (0 moved events,
  0 wrong-phone grips, every phone on the right pad). The two identical moto_g5_plus on the table
  were parted at the hover (try 11: 2 candidates, both on the face plane, kept piece 149 x 75 mm,
  the neighbour reported at (0.364, -0.028), the pick re-centred 4 mm from the overhead's) and
  picked one after the other. Without the split the same pile cost 6 "moved" re-hovers of 22 to
  34 mm (the plain face pulled towards a coplanar neighbour, the phone had not moved), two grips on
  the wrong phone (pick 7 aimed at box4 came up with box5), 5 skips instead of 3 and one phone in the
  unknown bin: 13.8 s per pick against 13.0 s, 3.2 min against 2.8 min wall.
- Nothing regressed on the sort-v4 layout (seed 5): 10 of 10, 0 skips, as step 3 had at noise; the
  split applied on 3 of 10 looks (a coplanar neighbour in reach on two, an oversize plain face once),
  each time re-centring by 3 to 7 mm, the two "moved" re-hovers step 3 saw on this pile are gone
  (0 moved events), 12.4 s per pick without the detour against 12.9 s. The one wrong pad is the
  iphone_x face up read "other" at 0.85, the Area 1 threshold case of step 3, unchanged.
- Seed 16: 10 of 10 with 2 covered skips; the one seam-straddle report of all runs: on the first
  pick the overhead's box aimed 38 mm off the kept piece (a thin 50 cm2 piece with clearance 0 to
  its neighbour; no move fits), the loop re-hovered over the kept piece as the moved handler does
  and the second look kept a whole 88 cm2 piece with 48 mm of clearance, picked clean.
- Cost: 49 to 63 ms per split look on the CPU (30 to 145 ms), one look per hover; 24 to 34 overhead
  frames per run as before.

## Hand-over

Done: the touching-phone split now runs at the hover on the wrist depth, where the D405's half
millimetre separates coplanar phones that the overhead at D435 noise cannot (step 5: 3 of 10):
`WristDepthRefiner(split=True)` parts the face under the cup from a coplanar touching neighbour,
keeps the piece under the aimed point (strips the tool hides merged back across the blind gap),
re-centres the pick on it and reports the neighbour and whether the cup would straddle the seam;
wired behind `SortSettings.wrist_split`, on by default with the detector perception
(`DetectorLoop`), `WRIST_SPLIT=0` in sort-v5 to turn it off; 449 tests. On the hand frames of
dataset-val20 at D405 noise: 15 of 16 aimed trials and 8 of 9 pairs right (the miss a neighbour
under the phone-size count, not a merge), the kept piece 2.5 mm mean from the visible face's own
midpoint (13 of 16 within 3 mm; 4.1 mm from the truth centre, where the visible midpoint itself is
2.9 mm off), 15 of 16 merged-box aims right, 126 ms per look, against the plain refiner's 14.8 mm
(3 of 16 within 3 mm). In the loop at RealSense noise: 10 of 10 on the touching layout seed 9 with
0 moved re-hovers and 0 wrong-phone grips (without the split: 6 and 2, 5 skips, one phone unknown),
10 of 10 on the sort-v4 layout with 0 skips and the step 3 "moved" events gone, 10 of 10 on seed 16.
Not done, and known: (1) two like phones with no seam cue (same colour, no height step) are parted
by the aim prior and the 5 mm cells, so the seam can sit up to 2.5 mm off and the far edge erodes
under the noise's edge holes (a synthetic pair came out 4 mm off; the cup is 15 mm); (2) the seam
check only ever fires on a kept piece narrower than the cup across the seam, where no move helps,
so the 15 mm move along the long axis is written and tested but has not fired on a real frame;
(3) the kept piece of a partly hidden face is centred on its visible part (the floor every
visible-face method shares; up to 10 mm from the truth on these frames), which is where the cup
should land anyway; (4) tilted pairs meeting at a shallow angle are parted by the plane split with
a band of ambiguity of a few centimetres (one kept piece 8 mm off); (5) the hand frames are a free
hover at 0.2 to 0.4 m, so the dataset numbers are a lower bound for the loop's fixed hover, where
the sort runs show re-centres of 1 to 13 mm; (6) the worktree needs `runs` linked from the main
checkout (gitignored) to run sort-v5. The next step for this area is step 4 (the segmentation head)
or, for the loop, Area 4's set-down fault and Area 1's threshold case; the wrist split costs about
60 ms per hover and needs nothing from the overhead but its aim.
