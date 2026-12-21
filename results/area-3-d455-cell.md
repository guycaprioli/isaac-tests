# Area 3: the overhead pair as D455s in the cell model (issue #152)

Owner decision 2026-12-20 (PLAN.md "Overhead layout", issue #150): the two overhead cameras are RealSense D455s at 1.64 m.
`cell/geometry.py` already placed a pair there, so no prim moved. This piece makes the sim's field of view and depth noise for
cam1 and cam2 follow the model: `OVERHEAD_CAMERA_MODEL` (`D435` or `D455`, environment variable of the same name, default now
`D455`) selects `D455_HFOV_DEG = 87.0` or `D435_HFOV_DEG = 69.4` and the `cell/depth_noise.py` profile of the same name. The wrist
D405 and the station camera are untouched.

**The D455 numbers are a model until a unit is measured** (docs/camera-day.md step 5b): the field of view is the datasheet's
87 x 58 deg depth stream (colour 90 x 65), the noise is the 95 mm-baseline scaling of the D435 profile (`b` = 0.0021 /m, 6.2 mm at
1.64 m against 11 mm), PR #151.

## Footprint at 1.64 m (script: `cell.geometry.footprint`, tabletop plane)

The Isaac prim takes an HFOV and a 16:9 sensor, so 87 deg renders 87 x 56.2 deg (the datasheet's 58 is not reproducible on a 16:9
sensor with square pixels, as for the D435's native depth).

| | D435, 69.4 deg | D455, 87 deg |
|---|---|---|
| footprint, x along the seam x y | 2.271 x 1.278 m | 3.113 x 1.751 m |
| cam1 (y = +0.457) sees y | -0.182 .. +1.096 | -0.418 .. +1.332 |
| cam2 (y = -0.457) sees y | -1.096 .. +0.182 | -1.332 .. +0.418 |
| overlap of the pair across the seam | 0.364 m | 0.837 m |
| fx at 1280 px | 924 px | 674 px |
| a 150 mm phone's length at 1.64 m | 85 px | 62 px |
| brand pads (of 19 zones) with their centre in cam1's view, margin 0 / 0.14 m | 5 / 1 | 11 / 7 |
| same for cam2 | 19 / 18 | 19 / 19 |

One D455 spans the table in x (3.11 m against the 2.44 m table) but not in y: 1.75 m of the 2.44 m span (72 percent), so the
issue's "each camera alone covers the whole table" holds along the seam only. The pair together covers all of it, with the
overlap above.

## Changed sites (found with `grep -rnE "D435_HFOV|HFOV_DEG|-0.18|OVERHEAD_CAMERAS"`)

Library:
- `cell/geometry.py`: `D455_HFOV_DEG`, `D455_COLOUR_HFOV_DEG`, `D455_DEPTH_VFOV_DEG`, `OVERHEAD_CAMERA_FOVS`,
  `OVERHEAD_CAMERA_MODEL`, `overhead_hfov_deg()`, `overhead_depth_profile()`, `OVERHEAD_HFOV_DEG`; `in_camera_view` default
  FOV (read at call time); `summary()`.
- `cell/scenarios.py`: `CAM1_Y_RANGE` now `cam1_y_range(model)`; `off_camera` layout takes its spots from `off_camera_spots(model)`
  (D435: the old (+-0.21, -0.21); D455: (+-0.14, -0.52), 0.10 m past the new edge, clear of the pads by 0.09 m and of the
  station, inside reach); `scale_noise_profiles` (noise_x2 / noise_x4) scales the overhead model's profile, not always D435.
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

Tests: `tests/test_overhead_camera_model.py` (12 + 1 tests: constants, footprints for both models, `in_camera_view`,
`cam1_y_range`, off_camera spots for both models, noise scaling, default arguments, environment selection, refusal of an unknown
model, default is D455). `tests/test_scenarios.py` and `tests/test_sorting.py` fixtures made model-aware: the cam1 range, the
noise-scaling test, the in_camera_view geometry test (explicit D435 FOV), and the full-pad test, which gets
`verify_view_margin_m=10` because a D455 cam1 sees the legacy unknown pad and the scripted perception would answer the read-back
with the original positions. The suite passes under both models: `~/env_mujoco/bin/python -m pytest -q tests` and with
`OVERHEAD_CAMERA_MODEL=D435`, 1056 passed, 25 skipped each (rebased on fix/wrist-cam-tilt at the time of the PR).

Behaviour that follows from the wider view, not a bug: a D455 cam1 sees 7 of the 19 pads with the sorting loop's 0.14 m margin
(1 for a D435), so the after-placement read-back (`verify_view_margin_m`) now runs for those 7.

## Smoke runs (headless, under `scripts/with-gpu-lock.sh`, `scenario-v1.py`, `SCENARIO=backs_up N_PHONES=6`)

`backs_up` sends every phone to its brand pad: the overhead sees the pile and (D455) 11 of the 19 pads, the loop runs end to end
with the YOLO detector on the overhead at the model's noise, the wrist refiner and the station. Command, per model and seed:

    scripts/with-gpu-lock.sh --wait-max 7200 issue-152 env HEADLESS=1 OVERHEAD_CAMERA_MODEL=D455 SCENARIO=backs_up N_PHONES=6 TAG=@D455 [SEED=101] ~/env_isaacsim/bin/python scenario-v1.py

Logs: `logs/issue-152-smoke-{D455,D435}.log` (seed 100) and `-101.log`; frames `results/scenarios/backs_up@D4*-<seed>-{before,after}-cam1.png`.

Seed 100 (the issue's two runs):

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

Seed 101 (added because seed 100 alone could not tell the model from the draw):

    D455  RESULT first frame: 5 detections for 6 phones, 5 within 50 mm of a phone; centre 5.1 mm mean (max 11.0), top height 3.7 mm, yaw 17.3 deg; 8 of 9 boxes on noisy depth; detector 778 ms
    D455  RESULT summary: 6 of 8 picks succeeded; mean cycle 12.1 s (min 10.0, max 15.6), 297 phones/hour; station detours 1, mean 3.5 s; 2 skipped at the hover (9.8 s); dropped 2; tilted picks 2 (1 OK); 109 s simulated
    D455  RESULT where phones ended: 6 phones: pad 6, in the pile patch 0, loose in cam1's view 0, ...
    D455  RESULT scenario: backs_up seed 101: picks_ok 6/8, skipped 2, unknown 1, rejected 0, wrong_pad 0, drops 0, strays 0, operator_items 2, cycle_s 12.1, wall_min 2.4, failures: other 2; skipped (covered) 1; lone phone in reject 1; ...
    D435  RESULT first frame: 5 detections for 6 phones, 5 within 50 mm of a phone; centre 5.0 mm mean (max 12.7), top height 4.5 mm, yaw 17.5 deg; 6 of 6 boxes on noisy depth; detector 38 ms
    D435  RESULT summary: 6 of 6 picks succeeded; mean cycle 11.6 s (min 10.0, max 13.1), 311 phones/hour; tilted picks 1 (1 OK); 72 s simulated
    D435  RESULT scenario: backs_up seed 101: picks_ok 6/6, skipped 0, unknown 0, rejected 0, wrong_pad 0, drops 0, strays 0, operator_items 0, cycle_s 11.6, wall_min 1.5, failures: none

Reading: with both models the overhead sees the pile, the loop runs to the end and all 6 phones end on a pad (accounting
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

Done: the overhead pair's field of view and depth profile follow `OVERHEAD_CAMERA_MODEL` in the library, `scenario-v1.py` and
the scripts that build an overhead prim; `CAM1_Y_RANGE` and the `off_camera` spots are computed from the model (cam1's southern
edge moves from y = -0.182 to -0.418 m, the off_camera phones from (+-0.21, -0.21) to (+-0.14, -0.52)); 13 new unit tests and
fixed fixtures, the suite green under both models; four smoke runs (two seeds, both models), logs and RESULT lines above. The
default is D455 as of the last commit of this PR (D435 reproduces the previous cell with `OVERHEAD_CAMERA_MODEL=D435`). Not done:
the sort loop is worse at 87 deg than at 69.4 deg on the two seeds run (above): the detector wants images at the new framing
(`dataset-v1.py` now renders them at the model's FOV; retrain `runs/phone-detector-v2` on them), then rerun `backs_up` seeds 100
and 101 and `off_camera`; the hover-gate failures need a look at the log of the failing picks with `VERBOSE=1`. Not checked: cam2
is not instantiated by `scenario-v1.py`; the other scripts that build both cameras (`cell-v3`, `phones-v2`, `light-v3`,
`sim-arm-v1`) were changed but not run. The next step starts with the detector retrain, run under the GPU lock. Remember that the
D455 profile and its 87 deg field of view are a model until the bench day measures a unit (docs/camera-day.md step 5b).
