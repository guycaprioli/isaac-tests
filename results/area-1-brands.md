# Area 1: brand recognition with an unknown bin

## Step 1: the 20-model catalogue (catalogue-v1.py, 2026-12-18)

- `cell/catalogue.py`: 20 historic models, four per brand in `BRANDS =
  ("apple", "samsung", "google", "motorola", "other")`, 2010 to 2020, with
  the public spec-sheet dimensions and masses (source named per entry):
  iPhone 4, 6, X, 11; Galaxy S II, S5, S8, S20; Nexus 5, Pixel, Pixel 3,
  Pixel 4a; Droid RAZR, Moto G (2013), Moto G5 Plus, Moto G Power (2020);
  Lumia 920, HTC One M8, LG G4, OnePlus 7T. Lengths 115.2 to 160.9 mm,
  widths 58.6 to 76.1 mm, thickness 6.9 to 11.6 mm, 116 to 199 g. The block
  comment at the top says the owner may edit the list; `brand` is the sort
  key and `UNKNOWN = "unknown"` is the bin label, not a brand.
- `cell/phones.py`: `PhoneModel` gains `brand` (default "other"), `year`,
  `label`, `back_colours` (the seed picks one), `end_bezel_mm` and
  `top_panel`; `CameraBump` gains `flash` and `lens_scale`. All default, so
  the eight stand-ins render pixel-identical to the committed PNGs (checked
  for all 24). `get_model(name)` looks in `MODELS` then `CATALOGUE`;
  `models_by_brand()` and `all_models()` added.
- Texture generator: brand glyphs `apple` (bitten apple with leaf),
  `samsung` (wordmark bar across the width with letter gaps), `google`
  (ring G open to the right), `motorola` (batwing M cut from a disc), drawn
  in the phone's upright frame (top end at +x); a `diagonal` lens layout
  for square modules; a flash dot beside single lenses; two-tone top panel
  for the first Pixels; home-button era fronts (`home-round`, `home-pill`,
  `keys`) with wide end bezels and an earpiece slot. Camera layouts used:
  single (round or in a square module), dual vertical (`2 row`), triple
  module (`3 row`), triple across in a round module (`3 column`), square
  module with two lenses on the diagonal. Brand "other" carries only generic
  marks on purpose, so no single logo stands for it.
- Assets: 20 models x seeds 0, 1, 2 = 60 phones, 240 files, 0.82 MB,
  built in 3.5 s with plain USD and PIL under `assets/phones/<name>_s<seed>/`
  (committed, as the first 24 were). Contact sheet catalogue-v1-sheet.png.
- Tests: `tests/test_catalogue.py`, 7 tests (20 models, 4 per brand, size
  ranges 100 to 180 x 50 to 90 x 6 to 14 mm, names unique and USD-safe,
  brand marks and layouts, lookups, all 20 assets build for one seed into a
  temp dir, seeds pick different back colours). Suite: 213 passing.
- Not done, for step 2 onward: the brand zones (`cell/geometry.py`,
  `cell/sorting.py`, another session), a `random_pile(..., models=
  CATALOGUE)` run under RTX, and the detector and classifier retrain.
- Approximate by design: bump positions, colours and bezel widths are read
  off product photographs; the Nexus 5 shows a plain bar where the real
  back has a "nexus" wordmark; curved edges, rounded corners and the S8's
  edge screen are not modelled.

## Steps 2 and 3, first pass (2026-12-18, main session)

- Brand zones and brand sorting merged (`cell/geometry.py` `brand_zones()`,
  `cell/sorting.py` `zone_of` / `brand_zone_of`, `Detection.brand`,
  `sort-brand-v1.py`, `sort-bench-v1.py ZONES=brand`); 244 tests pass.
- sort-brand-v1 on a 10-phone pile of the 20-model catalogue (ground-truth
  brand, threshold 0.8): 8 of 9 picks, 0 phones on the wrong pad, one
  set-down 42 mm off its zone centre (the known wrist-branch set-down
  issue, retried half a turn round in the loop), one phone left in the
  pile; 12.1 s per cycle. The catalogue assets render and pick like the
  old stand-ins.
- Image sets from the catalogue: dataset-train20 (300 layouts, 600 images,
  4113 instances, 11.5 min) and dataset-val20 (40 layouts, 80 images, 537
  instances).
- classify-v1, first pass: the one-class phone detector (nano YOLO, 30
  epochs, 6.7 min) reaches mAP50 0.91 and recall 0.81, better than the
  eight-class detector's 0.80, as expected once identity is not its job.
  The brand classifier (resnet18 on 160 px crops with 15 percent padding,
  1668 training crops, 12 epochs) reaches raw accuracy 0.74 on the 228
  held-out crops; temperature 1.02 (already calibrated); the threshold for
  under 2 percent wrong on the calibration half came out at 0.81, and on
  the test half confident answers cover 60 percent with 0.94 accuracy
  (target 0.98), unknown rates 22 to 48 percent per brand. Most val crops
  are the overhead camera's 86 x 42 px phones, where a logo is a few
  pixels; the wrist crops are ten times larger. Next pass: report per
  camera, more layouts and texture seeds, and a larger crop size, then
  decide whether the overhead classifier is worth keeping or the wrist
  crop alone carries the brand decision as the plan's risk note expects.
- sort-bench-v1 with `ZONES=brand PHONE_SET=catalogue`, 3 layouts x 8
  phones from the 20-model catalogue, ground-truth brand: 24 of 24 picks,
  12.0 s per cycle (9.8 to 14.9), 301 phones/hour, every pile emptied,
  4.8 min wall (sort-bench-brand.log). Step 2's "within one failure of
  today's" is met: the catalogue phones pick and place like the old
  stand-ins.
- classify-v1 pass 2 (same images, 224 px crops, 20 epochs, 1.8 min):
  raw accuracy 0.81 (0.74 before); confident on 56 percent at 0.953
  accuracy (threshold 0.84, temperature 1.18). Per camera the overhead
  crops score 0.86 and the hand-camera crops 0.75: the close view is
  worse, not better, because the hand camera's random hovers cut phones at
  the frame edge and because a face-up phone shows only its screen from
  any angle. Pass 3 drops border-cut crops and reports face up against
  face down, which is the number that says what the under-view station
  would add.
- classify-v1 pass 3 (border-cut crops dropped: 1256 train, 161 val; 224 px,
  20 epochs): raw accuracy 0.81; threshold 0.83 gives confident answers on
  64 percent of the test half at 1.000 accuracy (step 3's 0.98 met, on 81
  test crops). The split that matters: phones lying face down (back
  visible) are read at 0.97 overhead and 1.00 from the hand camera with a
  12 percent unknown rate; phones lying face up (screen visible) at 0.60
  and 0.39 with a 74 percent unknown rate. The brand lives on the back.
  That is the quantitative case for the under-view station: it turns a
  face-up phone's unknown into a back view, so the unknown rate should
  fall from about 34 percent overall toward the face-down figure of 12
  percent, at one detour per face-up phone. Per camera the two views are
  now level (0.81 overhead, 0.83 hand) once border-cut crops are gone.
- Note: classify-v1 passes 2 and 3 were run with EPOCHS_DET=1 and
  overwrote `runs/classify-v1/phone-detector/weights/best.pt` with a
  one-epoch model (mAP50 0.16). The Area 3 agent retrained the one-class
  detector into `runs/phone-detector-v2` (30 epochs, mAP50 0.924, recall
  0.849); that is the detector to use, and classify-v1 now keeps those
  weights by default (EPOCHS_DET=0) and writes any retrain to its own
  folder.


## Steps 4 and 6: the classifier in the loop, view fusion and the under-view station (2026-12-18, branch area-1-fusion-station)

What was built (all under `cell/`, tests in `tests/`):
- `cell/brand.py`: `BrandClassifier` wraps classify-v1's resnet18 (weights
  `runs/classify-v1/brand-resnet18.pt`, temperature 1.00 and threshold 0.826
  from `brand-calibration.json`, the same crop: bounding box plus 15 percent
  of the longer side, resized to 224 px). Torch 2.11 cu130 imports in the
  Isaac venv, so it runs in the simulator's process on the GPU; no server.
  On 58 validation crops the wrapper gives raw accuracy 0.71, confident
  accuracy 1.00 on 30, in line with classify-v1 (sanity check, CPU).
  `fuse(views, threshold, weights)` is a product of experts over calibrated
  probability vectors, renormalised, exponents per view. `VIEW_WEIGHTS`:
  overhead 0.5, wrist 0.5, station 1.0, because the overhead and wrist
  cameras see the same face and are not independent witnesses (see pass 1).
- `cell/perception_vision.py`: `SegmentationPerception(brand_classifier=...)`
  scores every detection from its overhead mask box; `WristBrandRefiner`
  adds the wrist crop at the hover (the footprint projected through the
  camera model; one capture shared with the depth refiner); `StationView`
  adds the underside from the station camera, cropped by the hover geometry
  (TCP pose, the phone's size and yaw). `Detection` carries `brand_probs`
  and `brand_views`; `brand` and `brand_confidence` are always the fused
  answer. Depth stays the renderer's exact depth in the live rig
  (`cell/depth_noise.py` is used by the dataset writer only); noted in the
  module docstring, not fixed here.
- `cell/geometry.py`: `STATION = (-0.286, -0.165)` (0.33 m from the base,
  azimuth 210 deg, between the motorola and other pads), `STATION_SIZE =
  (0.25, 0.20, 0.20)`, `STATION_CAMERA_Z = 0.02`, `STATION_HOVER_M = 0.15`
  (TCP at 0.35 m), `station_hover()`, `station_view_width()` (420 x 332 mm
  at the phone, limited by the opening in width and the D405 field in
  height). `cell/build.py` `station()`: four matte dark walls and a floor,
  the camera on the floor rolled 180 deg, two 50 x 120 mm area lights beside
  the lens below its plane, a D405 body; `CameraRig` entry "station".
- `cell/sorting.py`: `SortSettings(station, station_threshold, station_rule,
  station_pause_s, station_hover)`; `wants_station`; after the lift, a
  joint-space transit to the station hover, a 0.3 s pause, the
  `station_view(det, pose)` callback, re-routing by the fused brand;
  `PickResult.detour_s`, `station_used`, `brand`, `brand_confidence`,
  `brand_views`; the pick is also re-routed after the wrist view (step 4's
  "route by the fused answer"). The sorting tests caught one real bug on
  the fake arm: the pad coordinates were unpacked before the detour, so a
  re-routed phone would have been carried to the pre-detour pad.
- Tests: 244 -> 281 (`tests/test_brand.py` 12: crop geometry, fusion;
  `tests/test_geometry.py` +10: station inside reach, clear of the pile with
  a phone length to spare, clear of every pad by 30 mm, on one table, out of
  the carry sweep, view covers 200 x 200 mm; `tests/test_perception_vision.py`
  +3: projected footprint boxes under cam1 and from the station camera, the
  fused record; `tests/test_sorting.py` +7: wants_station rules, detour
  re-routes, unsure stays unknown, station off, sort_pile counts detours,
  wrist re-route).

station-v1.py (the station alone, station-v1.log): catalogue phones held
kinematically at the hover, yaw 25 deg, light 4000, crop by hover geometry.
Back to the station (the phone lay face up in the pile): iphone_x apple 0.97,
galaxy_s8 samsung 0.91, pixel_3 google 0.50 (unknown), moto_g5_plus motorola
0.93, oneplus_7t other 0.96: 4 of 5 confident, all right. Screen to the
station: 1 of 5 confident (moto_g5_plus 0.83), the rest 0.40 to 0.80. Phone
box about 340 x 266 px at 1280 x 720; crop mean 200 of 255 (bright but not
clipped; the view above the box is the dome sky and the frame pipes, where
the training crops had the maple table). The controller's IK solves the
station hover tool-down at yaw 0, 45, 90 and 135 (joints [79, 17, -41, 0,
-58, yaw-dependent]). Preview needed the timeline playing (render products
deliver no frames otherwise). Images station-v1-<model>-{back,screen}.png.

sort-brand-v2.py, 10-phone catalogue pile, seed 5 (the sort-brand-v1 pile: 4
face up; brands motorola 3, google 3, apple 2, samsung 1, other 1), threshold
0.826, classifier in the loop, ground truth only for scoring:
- Pass 1 (sort-brand-v2-pass1.log), station at azimuth 80 deg, 0.33 m, plain
  product fusion, detour on fused confidence: the first carry (a phone picked
  at 0.37 m from the base) crossed the box at the 0.15 m hover, below the
  0.20 m rim, and the phone was knocked 1.1 m off (two failed picks of the
  same phone); the detour never fired because the wrist screen view of the
  face-up iphone_x read "other" at 0.97 (overhead 0.42), a confident wrong
  answer from the uninformative face, and the fused 0.97 was taken as sure.
  The phone still went to unknown, but only because the pre-pick routing was
  not updated after the wrist view. Three changes followed, all committed
  with tests: the station moved to azimuth 210 deg (the one sector no carry
  crosses at small radius; a carry ends there at 0.6 m or more), the
  same-face weights (overhead and wrist 0.5 each), and the pick re-routed
  after the wrist fusion. Unknown 1, wrong 0, 8 of 10 picks.
- Station on, rule any_view (sort-brand-v2.log): a detour fires when the
  fused confidence or any single view is below the threshold. 9 picks, 7
  detours (3 on face-up phones, 4 face-down), mean detour 4.0 s (the segment
  from the lift to the end of the station frame: 2.5 to 3.5 s of joint-1
  transit at 60 deg/s, 0.3 s pause, 0.13 s capture; one 6.8 s outlier),
  0 phones in the unknown bin, 0 on the wrong pad, 7 of 9 picks OK (the two
  failures are the known set-down issues: pixel_4a code 100 at the unknown
  pad retried half a turn round and left 110+ mm off, moto_g_power 42 mm
  off at the motorola pad, both also in sort-brand-v1 and in the run below).
  Cycle 13.7 s mean (detoured picks 14.4 s, others 12.1 s; the whole-run
  mean is 1.7 s above the no-station run). The station turned the face-up
  iphone_x from "other 0.78" into apple 0.86 and the face-up moto_g_power
  from 0.82 into 0.99; on the face-down pixel_4a it fired on an overhead
  0.77 and the station's screen view ("apple" 0.50, a full vote) pulled a
  right google 0.86 down to 0.50, so that phone went to unknown: the
  symmetric cost of the any_view rule.
- Station off (sort-brand-v2-nostation.log, STATION=0; the box stands,
  only the detour is off): 9 picks, 8 OK, 4 phones in the unknown bin
  (iphone_x face up 0.77, moto_g_power face up 0.82, two pixel_3 face down
  0.72 and 0.74), 0 on the wrong pad, cycle 12.0 s mean (299 phones/hour).
  Of the 9 scored phones, the wrist view re-routed 5 from unknown to their
  brand (the overhead alone sat at 0.62 to 0.79 on them).
- Station on, rule fused (sort-brand-v2-fused.log; now the default): a
  detour fires only when the fused confidence after the wrist view is below
  the threshold. 9 picks, 4 detours (2 face up: iphone_x and moto_g_power;
  2 face down: the two pixel_3, whose backs read 0.71 and 0.74 from both
  cameras and whose screens the station read as google too), mean detour
  4.3 s (3.2 to 3.5 s, one 6.9 s outlier where joint 1 took the long way),
  0 phones in the unknown bin, 0 on the wrong pad, 8 of 9 picks OK (the
  moto_g_power 42 mm set-down again), every scored phone on the pad of its
  brand. Cycle 13.6 s mean (detoured picks 15.2 s, others 12.1 s; whole-run
  mean 1.6 s above the no-station run, 265 against 299 phones/hour).

The numbers side by side, same pile, same classifier, threshold 0.826:

| run | detours | unknown | wrong pad | picks OK | cycle s | detoured pick s |
|---|---|---|---|---|---|---|
| station off | 0 | 4 of 9 (2 up, 2 down) | 0 | 8 of 9 | 12.0 | - |
| station, any_view | 7 | 0 (one spoiled to unknown by a screen view, then lost at set-down) | 0 | 7 of 9 | 13.7 | 14.4 |
| station, fused | 4 | 0 | 0 | 8 of 9 | 13.6 | 15.2 |

Against the targets: the unknown rate with the station is 0 of 9 against 4
of 9 without (the plan expected about 34 percent falling toward 12); zero
phones on a wrong pad in every run; the detour costs 2.3 to 3.1 s on a
detoured pick's cycle and 1.6 s per sorted phone over the run (target about
2 s). The detour segment itself is 3.2 to 4.3 s, three quarters of it the
joint-1 transit at the 60 deg/s transit speed; the 850 is rated for 180
deg/s, so the real cost should be nearer 1.5 s. One pile of ten is a small
sample; the per-brand unknown rates the plan asks for need the benchmark
(sort-bench-v1 with the classifier and station, several layouts).

Note on weights: nothing in this work reads the one-class phone detector
(`runs/classify-v1/phone-detector/weights/best.pt`, which was overwritten by
a one-epoch run during the day; the good detector is
`runs/phone-detector-v2/weights/best.pt`). The overhead crops come from the
simulator's instance masks, the wrist and station crops from the projected
hover geometry; only `brand-resnet18.pt` and `brand-calibration.json` are
loaded, and those are the pass-3 files. The real cell will need the detector
for the overhead and station boxes (`StationView` takes a box from any
source); that is where phone-detector-v2 plugs in.

Hand-over. Done: the brand classifier runs inside the sorting loop with the
overhead and wrist views fused and the pad chosen from the fused answer; the
under-view station exists in the sim (geometry, box, up-looking camera and
light, the detour behind `SortSettings(station=True)`, the frame cropped by
hover geometry and fused as a third view); sort-brand-v2 ran with and
without it on the 10-phone catalogue pile: 0 unknown and 0 wrong with the
station (fused rule, 4 detours, 13.6 s cycle) against 4 unknown and 0 wrong
without (12.0 s); 281 tests green. Not done: several piles (sort-bench with
the classifier for per-brand unknown rates, step 4's "20-model pile"
report in full); the station crop still carries the arm's forearm and the
dome sky where the training crops had the table, and screen views can be
confidently wrong ("other" 0.97 on an iPhone X screen in pass 1): classify-v2
(area 1 step 5) should train on crops that include station frames and
screen-only crops with their true brand label at low weight, or learn a
"face" output so a screen view can abstain; the transit speed for the
detour legs could be the 850's own; the two set-down failures (the unknown
pad near the wrist singularity, the motorola pad's 42 mm) are the open
Phase 2 set-down issue, not the classifier's. Where the next step starts:
`sort-brand-v2.py` with `STATION_RULE=fused` is the loop to benchmark;
`cell/brand.py` VIEW_WEIGHTS and `cell/sorting.py` `wants_station` are the
two knobs; the station is at `cell/geometry.py` `STATION` with the reasoning
for its place in the comment above it (the first placement at azimuth 80 deg
was knocked by the carries; any new place must stay out of the carry sweep,
tested in `tests/test_geometry.py`).

## classify-v2: a brand classifier that knows a screen from a back (2026-12-18, branch worktree-agent-a45bafbefbda21425)

The problem from pass 3 and sort-brand-v2: the screen face carries no brand,
yet classify-v1 had to name one for every crop, so screens were read at 0.4
to 0.6 (74 percent unknown) and sometimes confidently wrong (the face-up
iphone_x's screen: "other" at 0.85 and 0.97), which the same-face view
weights only partly contained.

What was built:
- `classify-v2.py` (~/env_gputest): the same resnet18 recipe as pass 3 (224
  px crops, 15 percent padding, 20 epochs, AdamW, flips and colour jitter)
  with a sixth class "screen". Labels come from the writer's truth:
  `screen_visible` (new in every annotation), else face_up for the overhead
  and hand cameras and not face_up for the station camera. Training crops:
  dataset-train20 (overhead and hand, uncovered and uncut as before) plus the
  station views of dataset-station20b and c (results/area-2-data.md step 5),
  split by layout (every fifth layout held out): 2856 train crops (cam1 413
  back / 452 screen, hand 188 / 203, station 800 / 800), 561 validation
  crops (cam1 70 / 45, hand 28 / 18, station 200 / 200). Crops are cut once
  up front (18 s) instead of caching frames per worker. Training 2.5 min on
  the GPU. Temperature scaling on half the validation crops, the threshold
  from the same half, where a confident brand on a screen crop counts as a
  wrong answer; `EVAL_ONLY=1` redoes calibration and the report on the CPU
  from the saved weights, with a threshold sweep. Weights and calibration in
  runs/classify-v2 (brand-resnet18.pt, brand-calibration.json with the six
  classes, report.json); runs/classify-v1 and runs/phone-detector-v2 untouched.
- `cell/brand.py`: "screen" is not a brand. `brand_mass(p)` spreads a view's
  screen mass evenly over the brands, `fuse()` applies it per view before the
  product of experts and leaves 0 at the screen entry, so a screen view pulls
  the fused answer toward uniform instead of toward a wrong brand, a lone
  screen view fuses to about 0.2 (unknown), and the answer is always a brand
  or None. `decide()` and `classify()` use the same mapping;
  `BrandClassifier.from_dir(path)` loads either version (the class list and
  the head size come from the calibration file); `screen_probability()` for
  the log. `sort-brand-v2.py CLASSIFIER=runs/classify-v2` picks the folder
  and tags its logs and images with it. Tests: tests/test_brand.py +7
  (brand_mass, a lone screen view is unknown, a screen view does not pull a
  sure back view down, the fused answer is never screen, decide and from_dir
  without the network); suite 358 -> 365.

Calibration (classify-v2-train.log, classify-v2-eval.log): temperature 0.53
(the six-class net is under-confident and gets sharpened). The first rule,
the smallest threshold with under 2 percent wrong, landed on the search
floor (0.500) because the calibrated answers are nearly binary; the rule now
is the strictest threshold that keeps under 2 percent wrong and loses no more
than 1 percent of the back crops' coverage against the most permissive valid
value. The sweep on the 280 calibration crops: back coverage 100.0 percent
at every threshold from 0.50 to 0.95; wrong among confident 0.6 percent (one
overhead screen crop) up to 0.85 and 0.0 percent from 0.875; so the threshold
is 0.950.

Held-out test half (281 crops: 141 back, 140 screen), same crops for both
classifiers:

| view / face | n | v2 raw acc | v2 confident | v2 conf. acc | v2 screen as brand | v1 confident | v1 conf. acc | v1 screen as brand |
|---|---|---|---|---|---|---|---|---|
| all | 281 | 0.996 | 50% | 1.000 (0 wrong) | 0.0% | 60% | 0.729 (46 wrong) | 32.1% |
| back, all views | 141 | 1.000 | 100% | 1.000 | - | 89% | 0.992 (1 wrong) | - |
| screen, all views | 140 | 0.993 | 0% | - | 0.0% (0 of 140) | 32% | 0.000 | 32.1% (45 of 140) |
| cam1 back | 29 | 1.000 | 100% | 1.000 | - | 93% | 1.000 | - |
| cam1 screen | 22 | 0.955 | 0% | - | 0.0% | 32% | 0.000 | 31.8% |
| hand back | 15 | 1.000 | 100% | 1.000 | - | 87% | 1.000 | - |
| hand screen | 7 | 1.000 | 0% | - | 0.0% | 43% | 0.000 | 42.9% |
| station back | 97 | 1.000 | 100% | 1.000 | - | 88% | 0.988 (1 wrong) | - |
| station screen | 111 | 1.000 | 0% | - | 0.0% | 32% | 0.000 | 31.5% |

Raw accuracy is the six-class argmax against the six-class label (for v1 a
screen crop can never be right, which is the point). Per brand on back crops,
v2: apple 32, samsung 22, google 32, motorola 30, other 25 crops, all 100
percent confident at 1.000 (v1: google 72 percent confident at 0.957, other
80 percent, samsung 91 percent). Against the target of under 1 percent
confident-but-wrong brand answers on screen crops: 0 of 140 (at the threshold
0.500 of the first rule it was 1 of 140, 0.7 percent, an overhead crop). The
v1 baseline's 32 percent on the same crops is the number the loop was living
with; the view weights hid most of it because the station's back view
outvoted the screen views, and sort-brand-v2 pass 1 showed the case where it
did not.

Caveats: the validation crops come from the same renderer, assets and
lighting draw as the training crops (different layouts and seeds, same 20
models), so 1.000 is a sim-only number; the held-out set has 22 overhead and
7 hand screen crops, so the per-view screen rates are coarse. The station
crops' backs are large (300 to 380 px) and evenly lit, which is the easy
case; the overhead backs are the 86 x 42 px ones of pass 3 and still read
at 100 percent here because the model set is closed. Real photos (area 1 step
5, area 2 step 4) are the test that counts.

sort-brand-v2 with classify-v2 (sort-brand-v2-classify-v2.log; station on,
rule fused, catalogue pile SEED=5, the pile of the v1 runs: 4 face up;
threshold 0.950, temperature 0.53, the same view weights), against the v1
classifier's fused run on the same pile:

| run | detours | unknown | wrong pad | picks OK | cycle s | detoured pick s | detour s |
|---|---|---|---|---|---|---|---|
| v1 classifier, station fused (threshold 0.826) | 4 (2 up, 2 down) | 0 | 0 | 8 of 9 | 13.6 | 15.2 | 4.3 |
| v2 classifier, station fused (threshold 0.950) | 3 (3 up, 0 down) | 0 | 0 | 8 of 9 | 12.2 | 14.5 | 3.4 |

- Unknown 0 of 9, wrong pad 0 of 9, as with v1; 9 phones placed, every one
  on its brand's pad; one pick failure is the known moto_g_power 42 mm
  set-down at the motorola pad (the same phone, the same fault as in every
  earlier run); galaxy_s5 was skipped twice at the hover as covered and
  stayed in the pile (perception, not the classifier; the v1 runs also
  placed 9).
- The detours are now exactly the face-up phones that were picked (3: two
  moto_g_power and the iphone_x; the fourth face-up phone, moto_g, lay
  covered and was not picked). Each read 0.20 from the overhead crop and 0.20
  after the wrist crop, the uniform of a screen view (screen mass about 1.0
  spread over five brands), so the detour fired by construction, and the
  station's back view gave 1.00 on each. The two face-down pixel_3 that v1
  sent on a detour (backs at 0.71 and 0.74) read google 0.92 to 0.96
  overhead and 0.99 to 1.00 after the wrist view, so they went straight to
  their pad; every face-down phone read its brand at 0.92 to 0.97 from the
  overhead crop alone and 0.99 to 1.00 fused with the wrist.
- Cycle 12.2 s mean over 8 good picks (10.0 to 15.2): 14.5 s with a detour,
  11.5 s without; 294 phones/hour, against 13.6 s and 265/hour with v1 and
  12.0 s with the station off. Detour segment 3.3 to 3.5 s (mean 3.4). The
  classifier scored 420 crops in the run (every overhead detection on every
  look, the wrist and station crops), inside the simulator's process on the
  GPU.
- Caveat: one pile of ten, the same pile as before; the confidence values
  are near-binary (0.20 or 0.92 and up) because the sharpened six-class net
  sees only its own 20 models, so the threshold's exact value did not matter
  on this pile. Station images sort-brand-v2-classify-v2-station-{0,1,2}.png
  show the three detours (the forearm beside the phone, which the writer's
  stand-in does not model, did not disturb the back reading).

Hand-over (classify-v2). Done: the writer renders station views
(area 2 step 5) and labels every crop with the face it shows; classify-v2
trains the brand classifier with a sixth class "screen" on overhead, hand and
station crops (2856 train, 561 validation), calibrated to temperature 0.53
and threshold 0.950; on the held-out half confident answers on backs cover
100 percent at 1.000 accuracy on every view and brand, and 0 of 140 screen
crops get a confident brand (v1 on the same crops: 45 of 140); `fuse` maps
the screen class to unknown and `BrandClassifier.from_dir` loads either
version; sort-brand-v2 with the v2 classifier: 0 unknown, 0 wrong, 3 detours
(the face-up phones only, down from 4), 12.2 s cycle (from 13.6); 365 tests
green. Not done: the benchmark over several piles with the v2 classifier
(per-brand unknown rates, sort-bench-v1 with the classifier); the sorting
log still cannot say "screen" (the overhead line prints the argmax brand at
0.20, cell/sorting.py could print `screen_probability` instead); the real
cell's station box needs a detector box, not the hover geometry
(`StationView` takes any box); real photos remain the test (area 1 step 5
proper, area 2 step 4). Where the next step starts: `classify-v2.py` with
`EVAL_ONLY=1` for any threshold change (CPU, no lock), `CLASSIFIER=
runs/classify-v2` on sort-brand-v2 and sort-bench-v1 for the loop, and
`STATION_VIEWS=1` on the writer for more station crops (new seeds, the
ghost check on).

## Multi-pile benchmark with classify-v2: sort-bench-v1, 5 layouts x 10 catalogue phones (2026-12-18, branch worktree-agent-ac44e3523c8101628)

The hand-over item above: the full pipeline over several piles. `sort-bench-v1.py`
with `PERCEPTION=detector STATION=1 DEPTH_NOISE=realsense CLASSIFIER=runs/classify-v2
LAYOUTS=5 N_PHONES=10 SEED0=300` (detector perception from phone-detector-v2 on the
noisy overhead, the wrist refiner at the hover with the D405 noise, classify-v2 in the
loop on the overhead, wrist and station crops, threshold 0.950, the station detour on
the fused rule, brand zones; ground truth only for scoring), seeds 300 to 304, and the
same five piles with `STATION=0` (the box stands, only the detour is off). 50 phones:
apple 4, samsung 10, google 11, motorola 14, other 11; 20 lay face up, 30 face down.
Logs sort-bench-classify-v2-station.log and sort-bench-classify-v2-nostation.log; the
per-pick records (truth brand and face from the prim the cup held, views used, fused
confidence, detour and its seconds, pad chosen, right, wrong or unknown, fault class)
in sort-bench-v1-classify-v2-{station,nostation}-noise-seed300-picks.json. 14.1 and
12.7 min wall.

Changes to the bench for this (`sort-bench-v1.py`): `CLASSIFIER=dir` (the threshold
and classes from its calibration file), `SEED0`, `STATION_RULE`, a `PickRecorder`
round the loop's identify and refine hooks so each record carries the truth of the
phone the cup held, the "RESULT record" line per pick and the end-of-run lines
(picks, pads chosen and pads by truth, per-brand unknown and wrong-pad rates, detour
rate face up against face down, mean detour seconds, cycle with and without a detour,
failures with set-down faults counted apart from the rest). Smoke run 1 x 4 phones in
sort-bench-smoke.log.

| run | detours | unknown | wrong pad | picks OK | skipped at hover | cycle s | detoured pick s | plain pick s | detour s | set-down faults | other faults | phones/h |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| station on, fused rule | 21 of 50 | 2 of 50 (4%) | 0 | 48 of 50 | 3 | 13.7 | 14.7 (20) | 13.1 (28) | 3.6 (3.0 to 6.6) | 2 | 0 | 262 |
| station off | 0 | 24 of 50 (48%) | 0 | 50 of 52 | 1 | 12.3 | - | 12.3 (50) | - | 0 | 2 | 293 |

Per brand (truth), unknown and wrong-pad rates over the picks that gripped a phone:

| brand | picks (face up) | station on: unknown | wrong | detours | station off: unknown | wrong |
|---|---|---|---|---|---|---|
| apple | 4 (1) | 1 (25%) | 0 | 1 | 1 (25%) | 0 |
| samsung | 10 (5) | 0 | 0 | 5 | 7 (70%) | 0 |
| google | 11 (4) | 1 (9%) | 0 | 5 | 6 (55%) | 0 |
| motorola | 14 (6) | 0 | 0 | 6 | 6 (43%) | 0 |
| other | 11 (4) | 0 | 0 | 4 | 4 (36%) | 0 |
| all | 50 (20) | 2 (4%) | 0 | 21 | 24 (48%) | 0 |

By face in the pile:

| face | picks | station on: detours | unknown | station off: unknown |
|---|---|---|---|---|
| up (screen to the cameras) | 20 | 20 (100%) | 1 | 20 (100%) |
| down (back to the cameras) | 30 | 1 (3%) | 1 | 4 (13%) |

What the records say:
- Wrong pad: 0 of 50 in both runs; every phone that reached a brand pad was on its
  own brand's pad (the pads by truth agree: 49 and 50 phones within a pad radius, 0
  wrong). The confident-but-wrong case classify-v1 had on screens did not occur.
- Station off: every face-up phone (20 of 20) went to the unknown bin, by construction
  of classify-v2: the screen is a class, the screen views fuse to 0.20 and the fused
  rule has nowhere else to send them. That is the unknown rate the station exists to
  remove, and it did: with the station 20 of 20 face-up phones detoured and 19 came
  back at 1.00 on their brand's pad. Face down, 4 of 30 were unknown without the
  station: nexus_5 twice (its back read google 0.90 and 0.93, under 0.950; the plain
  bar that stands in for the wordmark, see step 1), galaxy_s2 at 0.70 and galaxy_s8
  at 0.54, both after a re-hover (views cam1+wrist+wrist).
- Station on, the two unknowns: (1) layout 0, nexus_5 face down: the back read google
  under the threshold from the overhead and wrist (the same phone reads 0.90 to 0.93
  in the other run), the detour fired, and the station saw the phone's screen, which
  adds nothing (its mass is spread over the brands), fused 0.86, unknown. A face-down
  phone's detour can only ever show the station its screen, so this is the one case the
  station cannot help: a weak back reading. It happened on 1 of 30 face-down phones,
  and on the one model whose back mark is a placeholder. (2) layout 4, iphone_x face
  up: screen from the overhead and twice from the wrist (it moved and was re-hovered),
  then the station's back view at 0.88, under 0.950; detour 6.6 s (joint 1 took the
  long way, as in the earlier outlier), so the phone may still have been swinging at
  the frame. The record names it "screen 0.88" because the first label rule counted
  views; the rule now keeps the brand name when it has an even chance (below).
- Detours: 21 of 50 picks, 20 on face-up phones and 1 on a face-down one; 3.6 s mean,
  3.0 to 4.0 s except the one 6.6 s outlier. The cost: 14.7 s for a detoured pick
  against 13.1 s without (1.6 s), 13.7 s mean over the run against 12.3 s with the
  station off (1.4 s per sorted phone, 262 against 293 phones per hour). The pile
  mix sets the detour rate: 40 percent of the phones lay face up here.
- Failures. Station on: 2 of 50, both set-down faults after a right brand answer
  (layout 0 pixel google 1.00; layout 3 moto_g5_plus motorola 1.00; a code 100 on the
  set-down descend, 6 to 8 mm short; the Area 4 set-down issue, not the classifier's),
  plus 3 picks skipped at the hover as covered (not counted as picks). Station off: 2
  of 52, both in layout 1, "cup closed on the table": a detector box with no phone
  under it (the noisy overhead; the wrist refiner did not flag it), and 1 skip. The
  station run of the same pile had 2 covered skips there instead: the noise draws
  differ per run, so the piles are the same but the frames are not.
- Views per pick with the station: cam1+wrist 25, cam1+wrist+station 17,
  cam1+wrist+wrist 4 (re-hovers), cam1+station 2 (the wrist box was cut by the frame
  edge at the hover, so the overhead alone sent the phone on a detour),
  cam1+wrist+wrist+station 2. Classifier confidences on the 48 scored brand answers
  with the station: 46 at 0.95 to 1.00, the two unknowns at 0.86 and 0.88.

Against the earlier 3 x 8 run with classify-v1 (sort-bench-detector-noise.log,
threshold 0.826, same perception and noise): 23 of 24 picks, 3 unknown of 24 (12
percent), 0 wrong, 10 detours of 24 (42 percent, on both faces), cycle 13.6 s (14.4
detoured, 12.9 plain). With classify-v2 the detours are the face-up phones and almost
nothing else (21 of 50, 42 percent again, but 20 of them face up), the unknown rate is
4 percent, and the plain pick is unchanged at 13.1 s.

Log fix from the hand-over: `cell/brand.py` `label()` and `screen_mass()`. An unsure
reading whose views mostly saw the screen face (mean screen mass at least 0.5) and in
which no brand has an even chance (fused maximum below 0.5) is named "screen" on the
detection and so in every line that prints it (the overhead lines, "wrist brand",
"station", PickResult.brand), instead of the 0.20 argmax brand. A reading with a
brand at an even chance or better keeps its brand name even beside screen views (the
iphone_x case above would read "apple 0.88"). Routing is untouched: a non-brand name
only ever comes with a below-threshold confidence, which `brand_zone_of` sends to the
unknown bin. Tests: tests/test_brand.py and tests/test_perception_vision.py (+2);
suite 380 -> 382. The benchmark records were written with the first version of the
rule (view count only), which is why two of them say "screen" with a 0.86 or 0.88
confidence.

Note: `runs/` is gitignored and absent in a fresh worktree; the bench and the
classifier load weights relative to the repository root, so a worktree needs
`ln -s /home/guy/code/isaac-tests/runs runs` (ignored) before a run.

Hand-over (multi-pile benchmark). Done: sort-bench-v1 runs the whole pipeline with the
classifier in the loop and a per-pick record against truth; 5 piles x 10 catalogue
phones (seeds 300 to 304) with classify-v2, noise and the station: 48 of 50 picks, 0
phones on a wrong pad, 2 of 50 unknown (4 percent; one weak back reading on the
nexus_5, one station back view at 0.88), 21 detours (every face-up phone, one
face-down) at 3.6 s, cycle 13.7 s (14.7 detoured, 13.1 plain) against 12.3 s and 24
of 50 unknown (every face-up phone) with the station off; both failures with the
station were set-down faults (Area 4); the log now says "screen" for a screen reading;
382 tests green. Not done: the detour transit still runs at 60 deg/s (the 850's 180
deg/s would cut the 3.6 s to about 1.5), the station crop still carries the forearm
and the dome sky, the nexus_5 back is a placeholder mark (fix the asset, or accept
that model as the unknown-bin case), the no-station run's "cup closed on the table"
picks are a detector false positive the wrist refiner should catch (Area 3), and real
photos remain the test that counts. Where the next step starts: `sort-bench-v1.py`
with the switches above is the benchmark to rerun after any classifier, station or
set-down change (about 3 min per 10-phone layout; `SEED0` for new piles); the records
JSON is what to diff; `cell/brand.py` `label()` is the log rule, `VIEW_WEIGHTS` and
`wants_station` the two decision knobs, unchanged here.
