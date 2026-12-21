# Area 3: the overhead pair as D455s in the cell model (issue #152)

Owner decision 2026-12-20 (PLAN.md "Overhead layout", issue #150): the two overhead cameras are RealSense D455s. They were first
drawn at 1.64 m; **owner decision 2026-12-21 (issue #162): the D455 pair sits at 1.2 m**, with the 1.12 m z ceiling unchanged.
Every number below states its height: rows marked **1.64 m** were run before that decision (the pair was at 1.64 m, the
constant `OVERHEAD_CAMERA_Z`, which is still reproducible with `OVERHEAD_CAMERA_Z=1.64`), rows marked **1.2 m** after it.
This piece makes the sim's field of view, depth noise and lens height for
cam1 and cam2 follow the model: `OVERHEAD_CAMERA_MODEL` (`D435` or `D455`, environment variable of the same name, default now
`D455`) selects `D455_HFOV_DEG = 87.0` or `D435_HFOV_DEG = 69.4`, the `cell/depth_noise.py` profile of the same name and the lens
height (`OVERHEAD_CAMERA_HEIGHTS`: D455 1.2 m, D435 1.64 m, so `OVERHEAD_CAMERA_MODEL=D435` still reproduces the previous cell;
`OVERHEAD_CAMERA_Z` overrides the height for either). The wrist D405 and the station camera are untouched.

**The D455 numbers are a model until a unit is measured** (docs/camera-day.md step 5b): the field of view is the datasheet's
87 x 58 deg depth stream (colour 90 x 65), the noise is the 95 mm-baseline scaling of the D435 profile (`b` = 0.0021 /m, 6.2 mm at
1.64 m against 11 mm; at 1.2 m the same profile gives 3.5 mm), PR #151.

## Footprint (script: `cell.geometry.footprint`, tabletop plane)

The Isaac prim takes an HFOV and a 16:9 sensor, so 87 deg renders 87 x 56.2 deg (the datasheet's 58 is not reproducible on a 16:9
sensor with square pixels, as for the D435's native depth).

| | D435, 69.4 deg, **1.64 m** | D455, 87 deg, **1.64 m** (superseded) | D455, 87 deg, **1.2 m** (decided 2026-12-21) |
|---|---|---|---|
| footprint, x along the seam x y | 2.271 x 1.278 m | 3.113 x 1.751 m | 2.278 x 1.281 m |
| cam1 (y = +0.457) sees y | -0.182 .. +1.096 | -0.418 .. +1.332 | -0.183 .. +1.098 |
| cam2 (y = -0.457) sees y | -1.096 .. +0.182 | -1.332 .. +0.418 | -1.098 .. +0.183 |
| overlap of the pair across the seam | 0.364 m | 0.837 m | 0.367 m |
| fx at 1280 px | 924 px | 674 px | 674 px |
| px per mm at the table (fx / height) | 0.563 | 0.411 | 0.562 |
| a 150 mm phone's length | 85 px | 62 px | 84 px |
| brand pads (of 19 zones) with their centre in cam1's view, margin 0 / 0.14 m | 5 / 1 | 11 / 7 | 5 / 1 (computed with `in_camera_view`; the smoke log says 5 of 19) |
| same for cam2 | 19 / 18 | 19 / 19 | 19 / 18 (computed) |
| modelled depth sigma at the table (a 0.5 mm + b z^2) | 11 mm | 6.2 mm | 3.5 mm |

At 1.2 m a D455 sees the same 2.28 x 1.28 m of table as a D435 did at 1.64 m, at the same 0.56 px/mm: the same ground, the same
phone size in pixels (84 against 85), a wider angle (87 against 69.4 deg), so the view of a phone at the edge is more oblique and
the arm hides more of the area around it from a camera that low. The 1.64 m D455 column (one camera spans the table in x, 3.11 m
against 2.44 m, but only 1.75 m of the 2.44 m in y) no longer applies: with the pair at 1.2 m neither camera covers the whole table
alone, and the pair together covers it with the 0.37 m overlap, as the D435 pair did. The pad counts of the 1.2 m column were computed with the default model (`in_camera_view`
over `pad_layout()`); the 1.64 m columns are as run then.

## Changed sites (found with `grep -rnE "D435_HFOV|HFOV_DEG|-0.18|OVERHEAD_CAMERAS"`)

Frame v4 (owner 2026-12-21, `docs/frame-build-v4-2026-12-21.md`: the whole frame comes down with the cameras), in `cell/geometry.py`:
`COLUMN_HEIGHT = inches(48.75)` (was 66 in), so `TOP_RING_Z` 1.238 m, `CAMERA_PIPE_Z` 1.280 m, `LOWER_RING_Z` 0.629 m and `LIGHT_BAR_Z`
0.671 m follow (the doc rounds the lower ring to 0.627 m); `CAMERA_MIN_UNDERSIDE_Z = inches(46)` = 1.168 m, the 1.12 m ceiling plus
50 mm (comment says so; v3's 59 in was the arm's reach). `cell/build.py`: the camera body is the D455's 124 x 26 x 29 mm
(x, y, z) under the D455 model (D435 90 x 25 x 25 mm otherwise), and the clamp is skipped when the body is not under the pipe (a D435 at
its old 1.64 m is above the v4 pipes: that option reproduces the old optics, not the old frame). The cover and eave heights derive
from `CAMERA_PIPE_Z` (+ `PIPE_R` + 0.06 m for the flat cover, + 0.08 m for the canopy light): 1.361 m and 1.381 m, 0.13 m or more above
the D455 bodies (top at 1.229 m), so they still clear the cameras; the doc's "cover about 1.30 m" is the pipe tops (1.301 m), the
60 and 80 mm in `build.py` sit above that, left for `light-v3.py` on v4 (issue #162). `clearance-v1.py` and `light-v3.py` were not
re-run here. The smoke rows below were run with the frame at v3 heights: the sim's arm never reaches either ring (0.84 m reach
against the rails at 1.1 m), so no pick depends on them, but they were not repeated on the v4 frame. Tests that pinned heights were
fixed (`tests/test_geometry.py`: the underside rule, new `test_frame_v4_heights`); none pinned 1.719 m, and `test_depth_noise.py`
keeps its sigma values at 1.64 m (they test the model, not the cell).

Library:
- `cell/geometry.py`: `D455_HFOV_DEG`, `D455_COLOUR_HFOV_DEG`, `D455_DEPTH_VFOV_DEG`, `OVERHEAD_CAMERA_FOVS`,
  `OVERHEAD_CAMERA_MODEL`, `overhead_hfov_deg()`, `overhead_depth_profile()`, `OVERHEAD_HFOV_DEG`; `in_camera_view` default
  FOV (read at call time); `summary()`. For issue #162: `OVERHEAD_CAMERA_HEIGHTS = {D435: 1.64, D455: 1.2}`, `OVERHEAD_CAMERA_Z`
  (the model's height, environment override `OVERHEAD_CAMERA_Z`; it positions `OVERHEAD_CAMERAS`, so every script that places
  cam1 and cam2 follows) and `overhead_height_m(model)`. `CAMERA_MIN_UNDERSIDE_Z` (1.50 m, the pre-ceiling frame rule) is no
  longer applied to the D455 pair; its underside is the arm's 1.17 m (below).
- `cell/arm.py`: comment on `QUAD_UNDERSIDE_Z_M` / `DEFAULT_CEILING_Z_M` only: the 1.17 m underside now derives from the D455
  housings at 1.2 m, not the quad; the values (1.17 m, 1.12 m ceiling) are unchanged, tests/test_arm_ceiling.py as before.
- `cell/scenarios.py`: `CAM1_Y_RANGE` now `cam1_y_range(model)`; `off_camera` layout takes its spots from `off_camera_spots(model)`
  (the first pair that lies 0.02 m or more outside cam1's footprint: the old (+-0.21, -0.21) for the 2.28 x 1.28 m footprints, a
  D435 at 1.64 m and a D455 at 1.2 m; (+-0.14, -0.52), 0.10 m past the edge, clear of the pads by 0.09 m and of the station,
  inside reach, for a D455 left at 1.64 m); `scale_noise_profiles` (noise_x2 / noise_x4) scales the overhead model's profile, not always D435.
- `cell/perception_vision.py` `SegmentationPerception` and `cell/perception_detector.py` `RigFrames`: default `hfov_deg`.
- `cell/loop_detector.py`: overhead depth-noise profile and its report line.
- Not changed on purpose: `cell/build.py` (it creates no overhead camera; `camera()` takes the FOV), `cell/labelling.py` (fallback
  intrinsics for recorded D435 captures), `cell/sorting.py` thresholds quoted from the D435 noise (cell/prescan_plan.py has their
  basis; they are tuned for 11 mm at 1.64 m and the D455 is better, so they are conservative), `calib-*.py`, `view-fusion-v1/v2.py`,
  the oblique cameras and `pad-height-v1.py` (stated D435 comparisons), `attic/`.

Scripts that build the overhead prim now use `G.OVERHEAD_HFOV_DEG`: `scenario-v1.py` (also prints a `RESULT overhead camera model`
line and records the model in the row), `sim-arm-v1`, `mirror-v1/v2`, `sort-brand-v1/v2`, `memleak-probe-v1/v2`, `sort-bench-v1`,
`sort-v4`, `sort-v5`, `station-v1`, `tool-v2`, `vision-v1`, `light-v3`, `phones-v2`, `cell-v3`, `viam-cam-pub-v1/v2`, `layout-v1`,
`dataset-v1`, `demo-record-v1`. `dataset-v1` renders its cam1 training images at the model's FOV: its output changes with the default.

The cloud lane forwards the switch: `cloud/lane-common/run-queue.sh` now passes `OVERHEAD_CAMERA_MODEL` through to each run (so the
A6000 can run a D455 set, e.g. `OVERHEAD_CAMERA_MODEL=D455` with high40 or heap_covered); unset, a run takes the default, D455.

Tests: `tests/test_overhead_camera_model.py` (16 tests: constants, heights and footprints for both models, the D455 underside
against the arm ceiling's 1.17 m / 1.12 m, `in_camera_view`, `cam1_y_range`, off_camera spots for both models and for a D455 left
at 1.64 m, noise scaling, default arguments, environment selection of model and height, refusal of an unknown model, default is
D455 at 1.2 m). Fixtures made model-aware: `tests/test_scenarios.py` (the cam1 range per model and height, noise scaling),
`tests/test_sorting.py` (explicit D435 FOV in the geometry test; the full-pad test gets `verify_view_margin_m=10` because a D455
cam1 sees the legacy unknown pad and the scripted perception would answer the read-back with the original positions),
`tests/test_geometry.py` (the footprint and px/mm tests and the reject-under-cam2 test use the overhead FOV; the underside test
is the 1.50 m rule for the D435 at 1.64 m and the arm's 1.17 m for the D455 at 1.2 m), `tests/test_calibration.py` (a
`k_overhead` fixture, the overhead intrinsics of the model, for the overhead pose planning, solve and table-camera tests; with
the D435's intrinsics at 1.2 m the board left the view: 8 poses against the 12 asked, 18 corners against 30). The suite passes
under both models: `~/env_mujoco/bin/python -m pytest -q tests` and with `OVERHEAD_CAMERA_MODEL=D435`: 1063 passed, 25 skipped each.

Behaviour that follows from the wider view, not a bug: a D455 cam1 **at 1.64 m** saw 7 of the 19 pads with the sorting loop's
0.14 m margin (1 for a D435), so the after-placement read-back (`verify_view_margin_m`) ran for those 7. At 1.2 m the footprint
is the D435's and it is 1 pad again.

## Smoke runs (headless, under `scripts/with-gpu-lock.sh`, `scenario-v1.py`, `SCENARIO=backs_up N_PHONES=6`)

Summary, one row per run (height of the pair in the first column; `backs_up`, 6 phones, `HEADLESS=1`):

| height | model | seed | picks ok | skipped | dropped | where the 6 phones ended | log |
|---|---|---|---|---|---|---|---|
| 1.64 m | D435 | 100 | 6 of 6 | 0 | 0 | pad 6 | `logs/issue-152-smoke-D435.log` |
| 1.64 m | D435 | 101 | 6 of 6 | 0 | 0 | pad 6 | `logs/issue-152-smoke-D435-101.log` |
| 1.64 m | D455 | 100 | 6 of 10 | 1 (+4 descent-gate abandons) | 0 | pad 6 | `logs/issue-152-smoke-D455.log` |
| 1.64 m | D455 | 101 | 6 of 8 | 2 | 2 | pad 6 | `logs/issue-152-smoke-D455-101.log` |
| **1.2 m** | D455 | 100 | **6 of 6** | 0 | 0 | pad 6 | `logs/issue-152-smoke-D455-z1.2-100.log` |
| **1.2 m** | D455 | 101 | 6 of 8 | 4 | 2 | pad 6 | `logs/issue-152-smoke-D455-z1.2-101.log` |

The 1.64 m rows below are the first version of this piece, kept as run (pair at 1.64 m); the 1.2 m rows follow them.

`backs_up` sends every phone to its brand pad: the overhead sees the pile and (D455) 11 of the 19 pads, the loop runs end to end
with the YOLO detector on the overhead at the model's noise, the wrist refiner and the station. Command for the 1.64 m rows (per model and seed; the pair was at 1.64 m then):

    scripts/with-gpu-lock.sh --wait-max 7200 issue-152 env HEADLESS=1 OVERHEAD_CAMERA_MODEL=D455 SCENARIO=backs_up N_PHONES=6 TAG=@D455 [SEED=101] ~/env_isaacsim/bin/python scenario-v1.py

Logs: `logs/issue-152-smoke-{D455,D435}.log` (seed 100) and `-101.log`; frames `results/scenarios/backs_up@D4*-<seed>-{before,after}-cam1.png`.

Seed 100, pair at **1.64 m** (the issue's two runs):

    D455  RESULT overhead camera model: D455 (87 deg, depth profile D455) at 1.64 m: cam1 footprint x -1.556..+1.556, y -0.418..+1.333 m (3.11 x 1.75); pads in view: 11 of 19
    D455  RESULT first frame: 5 detections for 6 phones, 5 within 50 mm of a phone; centre 7.8 mm mean (max 17.3), top height 2.6 mm, yaw 23.9 deg; 8 of 10 boxes on noisy depth; detector 41 ms
    D455  RESULT summary: 6 of 10 picks succeeded; mean cycle 12.4 s (min 11.0, max 14.6), 291 phones/hour; station detours 1, mean 3.5 s; 1 skipped at the hover (5.1 s); 152 s simulated
    D455  RESULT where phones ended: 6 phones: pad 6, in the pile patch 0, loose in cam1's view 0, loose outside cam1's view 0, off the table 0, still in the cup 0
    D455  RESULT scenario: backs_up seed 100: picks_ok 6/10, skipped 1, unknown 1, rejected 0, wrong_pad 0, drops 0, strays 0, operator_items 1, cycle_s 12.4, wall_min 3.0, failures: other 4; skipped (not seen) 1; clean-up found 3 strays, re-sorted 2
    D435  RESULT overhead camera model: D435 (69.4 deg, depth profile D435) at 1.64 m: cam1 footprint x -1.136..+1.136, y -0.182..+1.096 m (2.27 x 1.28); pads in view: 5 of 19
    D435  RESULT first frame: 5 detections for 6 phones, 5 within 50 mm of a phone; centre 3.7 mm mean (max 12.2), top height 3.1 mm, yaw 27.2 deg; 7 of 7 boxes on noisy depth; detector 41 ms
    D435  RESULT summary: 6 of 6 picks succeeded; mean cycle 12.0 s (min 10.7, max 14.5), 300 phones/hour; station detours 1, mean 3.4 s; 74 s simulated
    D435  RESULT where phones ended: 6 phones: pad 6, in the pile patch 0, loose in cam1's view 0, loose outside cam1's view 0, off the table 0, still in the cup 0
    D435  RESULT scenario: backs_up seed 100: picks_ok 6/6, skipped 0, unknown 1, rejected 0, wrong_pad 0, drops 0, strays 0, operator_items 1, cycle_s 12.0, wall_min 1.6, failures: none

Seed 101, pair at **1.64 m** (added because seed 100 alone could not tell the model from the draw):

    D455  RESULT first frame: 5 detections for 6 phones, 5 within 50 mm of a phone; centre 5.1 mm mean (max 11.0), top height 3.7 mm, yaw 17.3 deg; 8 of 9 boxes on noisy depth; detector 778 ms
    D455  RESULT summary: 6 of 8 picks succeeded; mean cycle 12.1 s (min 10.0, max 15.6), 297 phones/hour; station detours 1, mean 3.5 s; 2 skipped at the hover (9.8 s); dropped 2; tilted picks 2 (1 OK); 109 s simulated
    D455  RESULT where phones ended: 6 phones: pad 6, in the pile patch 0, loose in cam1's view 0, ...
    D455  RESULT scenario: backs_up seed 101: picks_ok 6/8, skipped 2, unknown 1, rejected 0, wrong_pad 0, drops 0, strays 0, operator_items 2, cycle_s 12.1, wall_min 2.4, failures: other 2; skipped (covered) 1; lone phone in reject 1; ...
    D435  RESULT first frame: 5 detections for 6 phones, 5 within 50 mm of a phone; centre 5.0 mm mean (max 12.7), top height 4.5 mm, yaw 17.5 deg; 6 of 6 boxes on noisy depth; detector 38 ms
    D435  RESULT summary: 6 of 6 picks succeeded; mean cycle 11.6 s (min 10.0, max 13.1), 311 phones/hour; tilted picks 1 (1 OK); 72 s simulated
    D435  RESULT scenario: backs_up seed 101: picks_ok 6/6, skipped 0, unknown 0, rejected 0, wrong_pad 0, drops 0, strays 0, operator_items 0, cycle_s 11.6, wall_min 1.5, failures: none

Seeds 100 and 101, D455 pair at **1.2 m** (issue #162; commit 8155c07, run on 2026-12-21 under `scripts/with-gpu-lock.sh`, one lock
hold for both, `TAG=@D455z1.2`; frames `results/scenarios/backs_up@D455z1.2-<seed>-{before,after}-cam1.png`):

    scripts/with-gpu-lock.sh --wait-max 7200 issue-152-z12 bash -c 'for S in 100 101; do env HEADLESS=1 OVERHEAD_CAMERA_MODEL=D455 SCENARIO=backs_up N_PHONES=6 SEED=$S TAG=@D455z1.2 WALL_BUDGET_S=1380 ~/env_isaacsim/bin/python scenario-v1.py > logs/issue-152-smoke-D455-z1.2-$S.log 2>&1; done'

    1.2 m  RESULT overhead camera model: D455 (87 deg, depth profile D455) at 1.20 m: cam1 footprint x -1.139..+1.139, y -0.183..+1.098 m (2.28 x 1.28); pads in view: 5 of 19
    1.2 m  seed 100 RESULT first frame: 5 detections for 6 phones, 5 within 50 mm of a phone; centre 3.4 mm mean (max 10.8), top height 2.8 mm, yaw 27.6 deg; 7 of 7 boxes on noisy depth; detector 35 ms
    1.2 m  seed 100 RESULT summary: 6 of 6 picks succeeded; mean cycle 11.9 s (min 10.7, max 14.5), 303 phones/hour; station detours 1, mean 3.4 s; 73 s simulated
    1.2 m  seed 100 RESULT where phones ended: 6 phones: pad 6, in the pile patch 0 (0 under another phone), loose in cam1's view 0, loose outside cam1's view 0, off the table 0, still in the cup 0
    1.2 m  seed 100 RESULT scenario: backs_up seed 100: picks_ok 6/6, skipped 0, unknown 1, rejected 0, wrong_pad 0, drops 0, strays 0, operator_items 1, cycle_s 11.9, wall_min 1.6, failures: none
    1.2 m  seed 101 RESULT first frame: 5 detections for 6 phones, 5 within 50 mm of a phone; centre 4.6 mm mean (max 12.7), top height 2.8 mm, yaw 17.4 deg; 7 of 7 boxes on noisy depth; detector 39 ms
    1.2 m  seed 101 RESULT summary: 6 of 8 picks succeeded; mean cycle 11.7 s (min 10.0, max 13.0), 308 phones/hour; 4 skipped at the hover (22.4 s); dropped 2; tilted picks 2 (0 OK); 146 s simulated
    1.2 m  seed 101 RESULT where phones ended: 6 phones: pad 6, in the pile patch 0 (0 under another phone), loose in cam1's view 0, loose outside cam1's view 0, off the table 0, still in the cup 0
    1.2 m  seed 101 RESULT scenario: backs_up seed 101: picks_ok 6/8, skipped 4, unknown 0, rejected 0, wrong_pad 0, drops 0, strays 0, operator_items 2, cycle_s 11.7, wall_min 3.1, failures: other 2; skipped (covered) 1; skipped (not seen) 1; lone phone in reject 2; loop reports 1 operator item(s); clean-up found 7 strays, re-sorted 2

Reading of the 1.2 m rows: seed 100 matches the D435 at 1.64 m row for row (6 of 6, no abandons; centre error 3.4 mm against 3.7 mm,
mean cycle 11.9 s against 12.0 s) where the D455 at 1.64 m had 6 of 10 and four descent-gate abandons. Seed 101 is better than
the D455 at 1.64 m in the first frame (7 of 7 boxes on depth, 4.6 mm centre error) but not clean: 6 of 8 picks, two tilted picks
(6.1 and 6.9 deg) both dropped in transit and re-found by the clean-up, one covered skip at the hover, and one skip at the re-hover
(the second look sees a phone 18 mm from the target against a 15 mm bound), one phone ended up with an operator note; all 6 phones
end on a pad, and the accounting line reads placed 6, unaccounted 0. The D435 at 1.64 m had 6 of 6 on this seed with one tilted
pick that held. Two seeds are not a rate and seed 101's dropped tilted picks may be the draw (a stiff-seal tilt case) rather than the
camera; this was not examined. What the two rows support: the footprint, the pixel size of a phone (84 against 85 px) and the
detector's framing are the old cell's again at 1.2 m, and the seed 100 failures at 1.64 m (a 62 px phone, a wider scene) are gone.
What they do not: a loop that is as good as the D435's, or a depth-noise benefit (3.5 mm modelled) shown in a pick count.

Reading of the 1.64 m rows: with both models the overhead sees the pile, the loop runs to the end and all 6 phones end on a pad (accounting
reconciles on seed 100; the seed 101 D455 accounting line reads "OVER by 2: more items than phones, some counted twice", an
accounting discrepancy not looked into here, while `where phones ended` shows pad 6, loose 0, in the cup 0). But the D455 runs are worse than the D435
runs on both seeds: 6 of 10 and 6 of 8 picks succeeded against 6 of 6, four "descent gate closed" abandons on seed 100 (the TCP
did not read within 5 mm of the commanded hover; the D435 runs have none), two covered-skips, two drops in transit and a 241 x 198 mm object (seen by the wrist) sent to the reject area on seed 101
as "not one phone". Two seeds is not a rate, and the cause of the
hover-gate failures is not established here; a suspect, not a finding, is the detector (`runs/phone-detector-v2`), trained on a 69 deg
view where a phone is 85 px, now looking at 62 px phones and a wider scene, followed by the centre error (7.8 / 5.1 mm mean
against 3.7 / 5.0 mm). The modelled depth noise is lower with the D455, so noise alone would not explain it.

`off_camera` was not run on the GPU (it needs its own scenario run); its layout is covered by unit tests for both models.

## Hand-over

Done: the overhead pair's field of view, depth profile and lens height follow `OVERHEAD_CAMERA_MODEL` (D455 at 1.2 m by default,
decided 2026-12-21, issue #162; D435 at 1.64 m with `OVERHEAD_CAMERA_MODEL=D435`; `OVERHEAD_CAMERA_Z` overrides the height) in the
library, `scenario-v1.py` and the scripts that build an overhead prim; `CAM1_Y_RANGE` and the `off_camera` spots are computed from
the model and its height (cam1's southern edge is y = -0.183 m at 1.2 m, as the D435's was at 1.64 m, and -0.418 m for a D455 left at
1.64 m); 16 new unit tests and fixed fixtures, the suite green under both models (1063 passed, 25 skipped each); six smoke runs (two seeds: D435
and D455 at 1.64 m, D455 at 1.2 m), logs and RESULT lines above; the arm ceiling comment says the 1.17 m underside comes from the
D455 housings at 1.2 m (values unchanged); the frame constants are v4 (columns 48-3/4 in, `CAMERA_MIN_UNDERSIDE_Z` 46 in; smoke rows not repeated on them). Numbers: at 1.2 m the D455 `backs_up` seed 100 is 6 of 6 (it was 6 of 10 at 1.64 m) and
seed 101 is 6 of 8 (6 of 8 at 1.64 m, D435 6 of 6). Not done: the seed 101 skips and the two dropped tilted picks at 1.2 m are not
examined (`VERBOSE=1` on that run is the start); the detector (`runs/phone-detector-v2`, trained at the 69.4 deg D435 framing) has not
been retrained at the 87 deg framing (`dataset-v1.py` renders at the model's FOV); `off_camera` has not been run on the GPU
(unit tests only); cam2 is not instantiated by `scenario-v1.py`, and the scripts that build both cameras (`cell-v3`, `phones-v2`,
`light-v3`, `sim-arm-v1`) were changed but not run; the prescan thresholds in `cell/sorting.py` and the lane's seeds 101-103
(high40, heap_covered) at 1.2 m have not been re-derived or run here. `PLAN.md` still says 1.64 m (issue #162 owns that edit).
Not checked: whether the arm and its tool clear the camera housings at 1.2 m in motion (the ceiling at 1.12 m is the guard; the
sim draws no camera body). The next step starts with a `VERBOSE=1` look at the seed 101 picks and the lane's runs. Remember that the
D455 profile and its 87 deg field of view are a model until the bench day measures a unit (docs/camera-day.md step 5b).
