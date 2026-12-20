# UFACTORY ufactory_vision vs our pick method (v1, 2026-12-20)

Issue #144. Source: `github.com/xArm-Developer/ufactory_vision` (BSD-3), commit `1048eb1` (2026-12-04), cloned
read-only to `~/src/ufactory_vision`. Nothing was run or imported. Their paths below are relative to
`ggcnn_grasping_demo/`; the robot loop is 345 lines (`grasp/robot_grasp.py`), the Lite 6 vacuum loop is a 336-line
copy of it (`grasp/robot_grasp_lite6.py`), and GG-CNN post-processing is in `grasp/ggcnn_torch.py`. Ours is cited
from this branch (`fix/wrist-cam-tilt` at `76bbb29`), the FMEA from branch `fmea-review`
(`docs/fmea-review-2026-12-20.md`).

## How their pick works (from the code)

- **Grasp point.** GG-CNN runs on one centre-cropped depth frame. Zero depth becomes NaN, the NaN mask is dilated 3x3
  and inpainted (`ggcnn_torch.py:44-62`), the quality map is zeroed over holes and Gaussian-smoothed (sigma 5;
  angle and width sigma 2) (`:135`, `:147-149`). Above `OPEN_LOOP_HEIGHT` (340 mm, D435) it takes the global maximum,
  below it the local peak nearest the last one (min distance 10 px, threshold 0.1, 3 peaks; a jump over 30 px resets
  to the global maximum; otherwise 0.25/0.75 smoothing) (`:160-178`). **Depth is one raw pixel** at that peak
  (`:187`), back-projected with the colour intrinsics because depth is aligned to colour (`:190-192`,
  `example/realsense_d435/run_rs_d435_grasp.py:71-76`). A 41x41 "depth between the grippers" patch is computed and
  never used (`:117-121`); the predicted width is never used either (the jaw closes to 0, `robot_grasp.py:253`).
- **Frames and offsets.** Base to grasp = base-to-flange (pose read *after* the frame, while the arm moves,
  `run_rs_d435_grasp.py:107,117`) times a fixed camera-to-flange 6-vector (D435: 67.1, -31.1, 21.6 mm, rpy
  -0.004, -0.008, 1.590 rad, `run_rs_d435_grasp.py:28`, the same numbers in the Lite 6 example) times a zero
  colour-to-depth offset (`robot_grasp.py:281`). On the gripper path the first alignment step uses a copy with the
  camera's roll and pitch zeroed (`robot_grasp.py:98-100,282,302-303`). Flange to tool is a z add only:
  `GRIPPER_Z_MM` 150 (xArm gripper), 55 (Lite 6 vacuum, D435), 50 (D555) (`robot_grasp.py:314`; `run_rs_d435_grasp.py:47`, `run_rs_d435_grasp_lite6.py:47`, `run_rs_d555_grasp_lite6.py:47`).
  The README tells users not to set a TCP offset, so all poses are flange poses.
- **Motion.** Servoing in mode 7 (Cartesian online planning, `robot_grasp.py:152`): two XY moves at flange
  z >= 380 mm (100 then 200 mm/s, acc 1000, `:336-344`). When XY is within 5 mm (Lite 6: 2 mm, and a 0.5 mm test
  that repeats y where yaw was probably meant, `robot_grasp_lite6.py:206`), it sends the full grasp pose at
  50 mm/s, acc 1000 (`:215`). It stops on z (`set_state(4)`) when the flange reaches the target + 1 mm or
  `GRIPPER_Z_MM` (`:218-226`), grips, sleeps 0.5 s, lifts at 200 mm/s, carries, lowers at 100 mm/s and releases
  (`:229-239`). Tool always vertical (roll 180, pitch 0); yaw from the angle map, or 0 with `LOCK_RPY` (OAK Lite 6
  example). `MOVE_SPEED`, `MOVE_ACC` and `DETECT_STEPS` in the OAK examples are passed in and never read.
- **Vacuum (Lite 6).** Same GG-CNN peak: a parallel-jaw quality map trained on Cornell, not a suction score.
  Differences: 5-detection memory instead of 3 (`robot_grasp_lite6.py:109`), the tighter XY gate above, a
  stop/restart at alignment (`:207-211`), and the target frozen once aligned (`:276`). `set_vacuum_gripper(on=True)`
  without wait (`robot_grasp.py:251`). **No grip check**: `get_vacuum_gripper` is never called, and a failed pick
  is carried to the release point anyway.
- **Loop and errors.** `motion_enable`, `clean_error`, mode 0, state 0 at start (`robot_grasp.py:135-138`). The run
  ends on any controller error code (`:158-168`); nothing clears errors during the run. A watchdog every 10 ms:
  5 s with no valid target, or the live pose outside `GRASPING_RANGE`, stops the motion and returns to the detect
  pose at 200 mm/s (`:185-207`). A missed detection (NaN depth, no peak) sends nothing (`ggcnn_torch.py:168,194`).
  No retry count, no skip list, no abort other than an error or the `q` key.
- **Safety.** A target box `GRASPING_RANGE` x 180-600, y -300..300 mm (Lite 6: x 180-350, y -200..200) and a floor
  `GRASPING_MIN_Z` 175 mm flange (Lite 6: 70): a target more than 10 mm below the floor is ignored, a target less
  than 10 mm below is clamped to it (`robot_grasp.py:317-326`). There are no `set_collision_sensitivity`,
  `set_tcp_load`, `set_tcp_offset` or reduced-mode calls anywhere in the code; the README asks the user to set them
  by hand (sensitivity 3 or higher, payload set, no offset).

## Their settings vs ours

| Item | ufactory_vision (file:line) | Ours (file:line) |
|---|---|---|
| Pose above target before descent | flange z >= 380 mm while aligning (`robot_grasp.py:336`); detect pose z 400 (gripper) / 380 (Lite 6) (`run_rs_d435_grasp.py:37`, `_lite6.py:37`) | `hover_mm` 150 (`cell/sorting.py:84`), absolute (#114); wrist D405 0.25 m standoff (`PLAN.md:129`) |
| Descent target | the flange goes to the single-pixel grasp z + `GRIPPER_Z_MM`; no standoff (`robot_grasp.py:314`) | cup tip 2 mm above the face (`approach_mm`, `sorting.py:85`); a retry goes 1.5 mm lower (`:88`) |
| Arrival check | stop when z <= target + 1 mm (`robot_grasp.py:218`) | 5 mm landing guard (`:86`); 5 mm hover gate before any descent (`:87`) |
| Final descent speed | 50 mm/s, acc 1000 mm/s^2 (`robot_grasp.py:215`) | slow 80 mm/s, 1000 mm/s^2 (`sorting.py:90`); swept 150, 1500 (`:350`); guarded 25 mm/s from 20 mm up, off by default (`:264-268`) |
| Transit speed | 100 to 200 mm/s, acc 1000 (`robot_grasp.py:197,232-239,339,344`) | 250 mm/s, 2500 mm/s^2 lines; 60 deg/s, 600 deg/s^2 joints (`sorting.py:89,108-109`) |
| Collision sensitivity | not set in code; README: 3 or higher | not set in code (#133); arm day: vendor default or one step more (`docs/arm-day.md:153`) |
| Payload | not set in code; README: set it | not set in code (#103, #133); `set_tcp_load` with the measured mass on arm day (`docs/arm-day.md:197`) |
| TCP offset | none; flange coordinates + `GRIPPER_Z_MM` | `set_tcp_offset([0, 0, z_tcp])` on arm day (`docs/arm-day.md:196`); read-back not checked (#103) |
| Workspace / z floor | x/y box plus 175 mm flange floor with a 10 mm ignore band (`robot_grasp.py:317-326`) | `TCP_LIMITS_850_MM` z -400..1300 mm (`cell/arm.py:111`); no floor (#118); optional ceiling (`sorting.py:299`) |
| Camera resolution | D435 640x480 at 30 fps, D555 640x360, OAK 640x400 (`rs_camera.py:7-11`; `run_rs_d435_grasp.py:15-16`, `run_rs_d555_grasp_lite6.py:15-16`, `run_oak_poe_grasp.py:14-15`) | D435 1280x720 at 30 fps, D405 640x480 (`docs/camera-day.md:109-112`) |
| Alignment | depth aligned to colour (`rs_camera.py:13`) | `align_color_depth` true (`docs/camera-day.md:110`) |
| Depth processing | NaN holes, 3x3 dilate, inpaint, Gaussian on the maps; the grasp depth is one raw pixel (`ggcnn_torch.py:44-62,147,187`); OAK: 7x7 median, LR check (`camera/depthai_camera.py:72-75`); RealSense post-filters not set | overhead: 5 mm cells, median per cell, RANSAC plane split (`cell/perception_cloud.py:10-11,80,99`); wrist: 85th-percentile seed, plane fit, face points within 3 mm (`cell/perception_vision.py:446-459`); RealSense post-filters not set |
| Frames per decision | 1 frame per inference; the target is the detection closest to the last one among the last 3 (Lite 6: 5) (`robot_grasp.py:43-75,112`) | 1 wrist frame, a second look only after a re-hover (`moved_mm` 15, `reimage` 1, `sorting.py:125-126`) |
| Exposure, lighting | not set | not set; fixed exposure proposed (#111) |
| Grip check | none | HOLDING/EMPTY/UNKNOWN from the vacuum bit, 2 re-reads (`sorting.py:554-565,166`) |
| Error policy | clear at start, end on any error (`robot_grasp.py:136,158`) | stop and leave the error standing on real backends (`sorting.py:185-193`) |
| Retries | none counted; a 5 s watchdog returns to the detect pose | `max_misses` 2 (`sorting.py:107`), `reimage` 1 (`:125`) |

## Items to adopt or check

1. **Several detections must agree before the descent.** They pick the detection nearest the previous one across 3
   (Lite 6: 5) inferences and reset on a jump over 30 px (`robot_grasp.py:43-75`, `ggcnn_torch.py:166-178`). Our
   wrist refine trusts one frame. Take N wrist frames at the hover and require centre and height to agree within a
   bound before the descent, else re-image. Lands in `cell/sorting.py` (the refine call at the hover) and a new FMEA
   row (D10) first. #145.
2. **The final descent speed while the guard is off.** Their last stretch runs at 50 mm/s; our unguarded slow speed is
   80 mm/s (150 when swept), and the force guard stays off until the F/T sensor is zeroed (owner, 2026-12-20). Lands
   in `SortSettings.slow` / `blend_slow_mm` and `docs/arm-day.md` section D. Owner decision, #146.
3. **Choose and record the depth post-processing.** Their OAK path sets a 7x7 median and LR check; neither side sets
   RealSense spatial, temporal or hole-filling filters, and `docs/camera-day.md` does not say which are on. Our
   noise fit and the 3 percent hole limit (`camera-day.md:176-182`) depend on it. Lands in `docs/camera-day.md`
   step 5. #147 (needs-bench).
4. **Pair each frame with a pose read after the frame, at rest.** They read the flange pose after grabbing the frame
   while the arm moves in mode 7 (`run_rs_d435_grasp.py:107,117`), so latency becomes a position error. We capture at
   rest (`scan_settle_s` 0.3, `sorting.py:205`), but nothing checks frame age on the real path. Lands in #110 (no
   new issue).
5. **A floor with an ignore band.** Their pattern is: a target more than 10 mm below the floor is dropped, one less
   than 10 mm below is clamped (`robot_grasp.py:317-320`). That is a usable shape for #118's per-region floor:
   refuse rather than clamp when the estimate is far below. Lands in #118.
6. **UFACTORY's own floor for collision sensitivity: 3.** The README says 3 or higher; arm-day says vendor default
   or one step more. Write 3 as the lower bound in `docs/arm-day.md:153` and in the #107 read-back. Lands in
   #107 / #133.
7. **Depth range gate.** They drop results under `MIN_RESULT_Z_MM` 200 to 250 mm, the camera's minimum range
   (`robot_grasp.py:110,276`). We have no minimum-range gate on wrist depth; D8 in the FMEA (#114) covers the
   hover height, not the gate. Lands in #109 (valid-pixel fraction), as one more validity test.

## Would their RealSense path run on a D455? (issue #150)

On the wrist, yes, after changing configuration only. Mounted overhead as in #150, no. Nothing in the camera code is
tied to the D435 model:
- **No model or serial check.** `camera/rs_camera.py:8-12` enables 640x480 z16 depth and bgr8 colour at 30 fps
  and starts the pipeline. There is no `enable_device`, device query or product-line filter, so it opens any D400
  camera that offers those streams; the D455 lists both. The D555 example differs from the D435 one only in
  `CAM_HEIGHT` 360 and its own calibration vector (`run_rs_d555_grasp.py:17,29`; the detect pose is z 420).
- **Intrinsics come from the device.** They are read when the camera opens (`rs_camera.py:24-30`,
  `run_rs_d435_grasp.py:70-76`) and used through `depth_cam_k` (`ggcnn_torch.py:106-109`). The comment that calls
  them "magic numbers" (`ggcnn_torch.py:189`) is out of date.
- **No `set_option` anywhere.** Visual preset, emitter or projector power, exposure and depth units are all left
  at the firmware defaults.
- **The depth scale is fixed in code.** It is 0.001 (`rs_camera.py:39`) rather than read with
  `get_depth_scale()`. That is right for the D400 default unit of 1 mm, which the D455 shares, and wrong if the unit
  is ever changed.

What a D455 on the wrist needs, all of it configuration in the example script:
1. **`EULER_EEF_TO_COLOR_OPT`** (`run_rs_d435_grasp.py:28`): a hand-eye calibration of the new mount. The D555 has
   its own (77.6, 10.6, 37.5 mm; `run_rs_d555_grasp.py:29`).
2. **`MIN_RESULT_Z_MM`**: this is the D435 assumption. Detections closer than it are dropped, under the comment
   "Min effective range of the realsense" (`robot_grasp.py:276`). It defaults to 200 mm (`robot_grasp.py:110`); the
   xArm D435 example sets 250 (`run_rs_d435_grasp.py:96`) and the Lite 6 D435 example keeps the default.
   - D455 minimum range: 0.6 m in `docs/camera-options-2026-12-19.md:9`, against about 0.28 m for the D435, both at
     1280x720. Minimum range scales with focal length in pixels, so at their 640x480 the D455 needs roughly 0.3 m.
     That is an estimate, not a measurement.
   - So set 300 mm or more and check it on the bench.
   - Trade-off: the camera stops updating the target about 50 mm higher than with the 250 mm gate, so more of the
     descent runs on the last target.
3. **Resolution**: 640x480 is a D455 mode, so `CAM_WIDTH` and `CAM_HEIGHT` can stay as they are.

Two changes are code, not configuration, and both apply to our pair:
- With two cameras on one host, `pipeline.start` opens whichever is enumerated first. Selecting by serial needs
  `config.enable_device(serial)` in `rs_camera.py`, which takes no serial argument today.
- Their transform multiplies the live flange pose by a camera-to-flange vector (`robot_grasp.py:281`). A camera
  fixed overhead at 1.64 m needs a fixed base-to-camera matrix in place of that product.

We use their code as a reference and do not run it, so none of this blocks #150.

## Not applicable (do not adopt)

- GG-CNN parallel-jaw grasp maps for a suction cup: a Cornell antipodal score does not rank flat-face seal points
  (ours: face plane, #21 surface alignment, #116 flat area).
- Single-pixel grasp depth; zeroing the camera's roll and pitch for the coarse step (`robot_grasp.py:98-100`).
- `clean_error` at start-up without a person (`robot_grasp.py:136`); our real backends never auto-clear.
- No TCP offset: we set one and check it (#103).
- Mode 7 servoing through the descent; a tool that is always vertical; one fixed release point with no stacks, counts,
  capacity, pads, reject area, station, clean-up or grip check. These are what ours adds; none is in their code.

## Hand-over

Done: code read (grasp, camera, examples; 2,114 lines), table and seven items, three new issues filed (#145, #146, #147); D455 check added for #150 (wrist: configuration only; overhead pair: serial selection and a fixed camera transform are code). Not done:
nothing here was run; their success rates are unpublished, so no pick-rate comparison is possible. Items 4 to 7
land in existing issues. The next step is the D10 FMEA row for #145.
