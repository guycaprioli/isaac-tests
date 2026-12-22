# Area 6: real camera frames from pyrealsense2 (issue #135, with #110, #111, #147, #136)

Branch `issue-135-realsense-frames`, cut from `fix/wrist-cam-tilt` at e277e97, 2026-12-22. Owner decisions behind it
(PLAN.md, 2026-12-22): the real loop takes its frames from pyrealsense2 with the xArm SDK and our own recorder (review
Q4); Viam is retired; the cell profile is the real runner's only configuration (Q9, #184); D455 mode 1280 x 720 depth
aligned to colour at 30 fps, colour cropped from 1280 x 800 (Phase 2 Q6); a station D405, colour only (Phase 2 Q20).

FMEA first: section V of docs/fmea-review-2026-12-20.md (rows V1 to V14) was committed before the code (752badc); its
Handling, Test and Measured columns were filled when the code landed.

## 1. What was built

| File | What it is |
|---|---|
| `cell/frames_real.py` | `RealFrames`: the loop's `frames` contract beside the sim's `RigFrames` (`(rgb, depth_m, CameraModel, camera_name)`), plus `last_meta` per frame (keys `META_KEYS`, format `frames-real-v1`). `RealSenseBackend` / `RealSenseStream` (pyrealsense2, imported only when made), `FakeBackend` and `fake_frame_source` for tests (the recorder's and the cell page's tests can use them too), `load_profile` (the profile's camera section), `load_calibration` (#136), `open_cameras` / `CameraSet` (rig-level checks, `motion_started` and `motion_ended` to every camera), `FrameRefused` (stop code plus FMEA row). |
| `cell/perception.py`, `cell/perception_detector.py` | `Detection` gains `capture_time_ns`, `camera_serial`, `frame_number`, `calibration_id` and `stamp(meta)`; `DetectorPerception.find_phones` stamps every detection from the frame source's `last_meta`. The sim path has no `last_meta`, so its detections stay unstamped (None). No other perception change. |
| `profiles/cell-profile-cameras-v1.json` | The bench-day camera section: cam1, cam2 (D455, colour 1280 x 800 and depth 1280 x 720, aligned to colour and cropped to 1280 x 720, 30 fps, USB 3 minimum, `settle_ms` 70; the modes say "confirm on bench day"), wrist (D405 261122272404, 640 x 480), station (D405, colour only, intrinsics-only calibration). D455 and station serials are placeholders (they refuse with `camera_missing` until the delivered serials go in). Exposure, gain, filters and light limits null until the bench measures them. |
| `profiles/cell-profile-cameras-standin-v1.json` | The cameras on agent1 today: the two D435 stand-ins (244222072115, 243322071016) and the D405, for `frames-real-v1.py`. |
| `frames-real-v1.py` | The live check (camera lock, `~/env_viam`) and `OFFLINE=1`, the per-frame overhead on the fake backend. |
| `tests/test_frames_real.py` | 54 CPU tests on the fake backend (CI). |
| `tests/test_frames_real_rs.py` | 4 tests of the RealSense processing path (filters, alignment, frame numbers, time domain) on librealsense software-device frames; skip without pyrealsense2 (CI), run in `~/env_viam`. |
| `requirements-realsense-v1.txt` | pyrealsense2 2.59.2.11152, numpy 2.5.5 (what `~/env_viam` has, read 2026-12-22). |

What a frame source does, by FMEA row (stop codes in `FrameRefused.CODES`):

| Row | Behaviour | Code |
|---|---|---|
| V1 | A profile camera not connected: refuse to start | `camera_missing` |
| V2 | A connected RealSense the profile does not name (unless `unexpected_devices: ignore`), a device of another model, a stream from another serial: refuse. Cameras are opened by serial only, never by device order | `camera_unexpected`, `camera_model`, `camera_serial` |
| V3 | A link below the profile's `min_usb` | `usb_link` |
| V4 | Frame times not in RealSense's global time domain (the camera clock mapped onto the host's), at open and per frame | `time_domain` |
| V5 | A frame captured before `motion_ended(t_ns)` + `settle_ms` (host wall clock, `time.time_ns()`): drain, re-capture up to `stale_retries` (3), then raise. `capture_time_ns` is the older of the colour and depth frame times. `settle_ms` defaults to, and may not be under, one frame period plus the longest manual exposure (two frame periods with auto exposure: 66.7 ms at 30 fps); the profile loader refuses less | `frame_stale` |
| V6 | A frame number not above the last, or colour and depth equal to the last frame's (a sparse sample first, then the full compare): re-capture `frozen_retries` (1), then stop | `frame_frozen` |
| V7, V12 | Manual exposure and gain per sensor from the profile, set, read back against the option's step; auto-exposure still on, or a value that reads back different, refuses. The D405's colour and depth share one sensor: different values for the two refuse. The colour sensor counts exposure in 100 us steps on a separate RGB sensor, in us on the stereo module (to confirm on the device, section 3) | `camera_settings` |
| V8 | Per frame: saturated fraction (brightest channel at 250 or more, every second pixel), mean, and a grey patch's mean when the profile names one; refuse past `max_saturated_fraction` or the patch tolerance (both unset by default: record only), re-capture `light_retries` (1), then stop | `frame_light` |
| V9 | `calib/table-frame-<serial>.json`: missing, serial mismatch, rms over 0.5 px or none, image size not the stream's output size, K more than 1 px off the device's live intrinsics (crop applied), a file of the wrong kind for the role (`T_base_cam` for fixed cameras, `T_flange_cam` for the wrist): refuse. The calibration id (file name and sha256 prefix) goes with every frame | `calibration_*` |
| V10 | Decimation, spatial, temporal, hole filling per camera from the profile, in Intel's order with the disparity transform around spatial and temporal; recorded per frame; off by default | (bad option: `camera_settings`) |
| V11 | The wrist model's pose is set from the flange pose read right after a frame that passed V5; the flange pose is recorded with the frame | |
| V13 | `timeout_ms` (2000) on every grab | `frame_timeout` |
| V14 | Distortion's largest displacement at the image corners and edge midpoints recorded as `intrinsics.distortion_px`; not corrected | |
| V15 | No frame before the first `motion_ended` since `open()`, and none between `motion_started()` and the next `motion_ended`; raised at once (a wiring fault). Probe scripts construct with `require_motion_end=False`; every frame records `checks.motion_gate` | `motion_unknown` |
| V16 | A depth camera whose stream reports no positive depth scale refuses at open (there is no 0.001 fallback any more; the D405's scale is 0.0001) | `depth_scale` |
| V17 | Colour and depth each at the profile's own mode (`depth_width`, `depth_height`, default the colour mode); a mode the device cannot start, or an active stream whose size or rate reads back different, refuses; asked and read-back modes recorded in `mode` | `camera_mode` |

Whether a raised `FrameRefused` ends a run is the loop's, and today it does not always: `cell/sorting.py`'s `sort_pile`
catches `Exception` around frames at five sites (lines 2153, 2329, 2651, 2679 and 2713 at 020d61d: the drop locator,
the covered-phone neighbour search, the clean-up overhead frame, the two clean-up wrist scans), so a camera refusal
there reads as "found nothing" and the batch can close `normal`. This PR does not change the loop (PR #196 is rewriting
that file); the real-cell runner (#189) must make every camera refusal a stop with a numeric stop code (review F8, F19).

## 1b. Review fixes (code review 2026-12-22, verdict "merge after fixes")

Each finding was checked against the code first, and each one holds.
- F1, the D455 mode: `CameraSpec` gets `depth_width`/`depth_height`; the bench profile streams colour 1280 x 800 and
  depth 1280 x 720, aligns depth to colour, then crops both to 1280 x 720. The active modes are read back after the start
  and a difference refuses (`camera_mode`, V17); the start failure is `camera_mode` now (was `camera_settings`). The D455
  mode list is from the datasheet: the profile notes say "confirm on bench day" (`rs-enumerate-devices`).
- F5, the FMEA letter: section S is now V (V1 to V14), in the FMEA file, `FrameRefused.CODES`, docstrings, tests, the
  live script and this file. `logs/frames-real-v1.log` predates the rename and still prints S1.
- F8, the swallowed refusals: V5, V6, V8 and V13 (and the section preamble) say what the loop does today and that #189
  must make a camera refusal a stop; no loop change here.
- F9, the stale gate: V15 refuses every frame until a motion end is reported, and during a reported motion; `settle_ms`
  has a floor (V5); the profiles say 70 ms.
- Also from the review's stand-in list: `depth_scale` no longer falls back to 0.001 (V16).

No loop behaviour changed (`cell/sorting.py` untouched), so there are no before and after cause counts for this PR.

## 2. Tests

| Suite | Venv | Result |
|---|---|---|
| `tests/test_frames_real.py` | `~/env_mujoco` (as CI) | 54 passed (46 before the review fixes) |
| `tests/test_frames_real.py` + `tests/test_frames_real_rs.py` | `~/env_viam` (pyrealsense2, no OpenCV) | 56 passed, 2 skipped (the detector-stamp test needs OpenCV; the software-device file skips nothing there) |
| `tests/test_frames_real_rs.py` | `~/env_mujoco` | 1 skipped (no pyrealsense2) |
| Whole CPU suite `pytest tests` | `~/env_mujoco` | 1202 passed, 26 skipped after the review fixes (1194 before; 79 s; the 26th is `tests/test_frames_real_rs.py` without pyrealsense2) |

The refusal tests, one per code: a missing camera (also through `open_cameras`, with the already opened ones closed
again), an unexpected one (refused, and accepted with `ignore`), another model, another serial on the stream, USB 2.1,
hardware-clock frames, each calibration refusal, the stale frame (recovered on the next fresh frame; with `settle_ms`;
past the retries), the frozen frame (same number then recovery; a frozen sequence; an identical image under a new
number), saturation (recorded at 0.25 without a limit, refused with 0.05), grey patch drift, auto-exposure left on, an
exposure read back at 8000 us against 10000, a timeout; after the review: colour and depth modes asked and read back
separately, a read-back mode that differs, no depth scale, no frame before the first motion end or during a motion,
the probe flag recorded, the settle floor (default, refusal, manual exposure, the bench profile). Contract tests: the frame shapes and dtypes, depth in metres
(1200 units x 0.001 = 1.2 m), `last_meta`'s key tuple equal to `META_KEYS` and JSON-serialisable, crop (centre rows,
principal point shifted by the crop offset), colour only (no depth), cameras found by serial with the device list in
reverse order, the wrist model following the flange, and a synthetic phone through `DetectorPerception` on a calibrated
frame: found at the base origin within 10 mm, 8 mm up within 1.5 mm, stamped with the frame's capture time, serial,
frame number and calibration id. `cell.frames_real` imports neither pyrealsense2 nor OpenCV (checked in a subprocess).

Software-device tests (`tests/test_frames_real_rs.py`): librealsense's `software_device` with a depth and a colour sensor
and a `syncer`, frames pushed in global time; the real `RealSenseStream.process` (filters, `rs.align`, frame copy,
metadata reads) gives aligned 640 x 480 colour and depth, colour time equal to the pushed time to 0.01 ms, frame numbers
increasing, `hardware_clock` reported as such (RealFrames refuses it), and the full filter chain runs on framesets. A
software device cannot be opened through `rs.pipeline` (it does not join a context: `query_devices` with every product
line mask listed none), so the pipeline and the device options are untested until the cameras are reachable.

Found by the software device, fixed before any camera run: a filter's `supports()` takes a `camera_info`, not an option,
so the filter chain would have crashed on the first camera with filters on; the check now uses `get_supported_options()`.

## 3. The live run: blocked by device access

`scripts/with-camera-lock.sh frames-real-v1 ~/env_viam/bin/python frames-real-v1.py` (log `logs/frames-real-v1.log`)
ran under the camera lock and released it. librealsense listed no devices, so the run stopped at the rig check with
`camera_missing (S1): not connected: cam1 (244222072115), cam2 (243322071016), wrist (261122272404); connected: none`
(the log predates the section's rename from S to V: S1 there is V1 now),
and the calibration probe the same: the refusal path works on a real empty device list, nothing else was measured.

The cameras are there: `lsusb` shows two D435 (8086:0b07, bus 4 devices 5 and 6) and the D405 (8086:0b5b, bus 6), and
`lsusb -t` puts all three at 5000M; the two D435 share one hub on bus 4 (one controller), the D405 has bus 6 to itself.
Why librealsense cannot open them: no RealSense udev rules are installed (`/etc/udev/rules.d/` has only the eGPU rules),
the USB device nodes are root 0664, the user is not in `video`, and the logind ACL that let the earlier tests open the
cameras (results/area-6-hardware.md: `user:guy:rw-` on `/dev/video*`) now belongs to the greeter: `getfacl /dev/video0`
gives `user:lightdm:rw-` and `loginctl` shows the seat0 greeter session active. Either of two owner actions unblocks it:
the one sudo command of docs/camera-day.md section 4 (`sudo ~/viam/modules/realsense/install_udev_rules.sh`, then replug;
the cell needs it anyway, since the runner will not be the seated user), or a desktop login on seat0. Then the same
command gives, per connected serial: the delivered rate, receipt latency, module overhead, the stale gate on live
frames, the read-back of manual exposure (which settles the colour exposure units), a filter chain on cam1, all three
streaming at once, and `logs/frames-real-v1-<name>-meta.json`.

## 4. Numbers

Per-frame overhead of the module (checks, crop, depth to float64 metres, light check, metadata), on the fake backend at
the bench-day modes, 200 frames each, `OFFLINE=1 FRAMES=200 python frames-real-v1.py` (log
`logs/frames-real-v1-offline.log`). Re-run after the review fixes with a load average of 15 from other sessions; the
first run (quiet machine, before the fixes) gave 5.16 / 1.49 / 1.41 ms medians. The fixes add two flag tests per frame,
so the difference is the load:

| Camera | Mode | Median | p95 | Max |
|---|---|---|---|---|
| cam1 (D455) | 1280 x 800 cropped to 1280 x 720, colour + depth | 5.91 ms | 6.79 ms | 12.09 ms |
| wrist (D405) | 640 x 480 colour + depth | 1.60 ms | 1.86 ms | 3.10 ms |
| station (D405) | 640 x 480 colour only | 1.49 ms | 1.73 ms | 2.02 ms |

At 30 fps a frame period is 33.3 ms, so the overhead is 15 to 18 percent of it at the D455 mode; the perception converts depth
to float64 itself, so most of it is not new work for the loop. `last_meta` is about 1.8 kB as JSON per frame.

Depth filters on synthetic frames (software device, an 80 x 80 px patch 10 mm proud of a 1200 mm table): no filter,
temporal (alpha 0.4), hole filling, and decimation (magnitude 2, aligned back) each read the patch at 1190 mm; the
spatial filter (magnitude 2, default alpha and delta) read it at 1198 mm, a 10 mm step as 2 mm. The software device has
no stereo baseline, so this is a flag for #147's bench measurement (a phone is 7 to 9 mm thick), not a measurement.

Not measured (needs the cameras): receipt latency, delivered rates with one and with three cameras, how many queued
frames the stale gate refuses after a motion, D405 intrinsics, distortion and depth scale (#136 asks for them),
the colour exposure units, the D405 shared-sensor path (V12).

## 5. Example `last_meta`

From the fake backend (not a camera): cam1 of the bench-day profile (colour 1280 x 800, depth 1280 x 720, cropped to
1280 x 720) with manual exposure, a calibration file, two warm-up frames, and `motion_ended` 50 ms after the first
warm-up frame: with `settle_ms` 70 frames 3 and 4 are stale (`stale_retries` 2) and frame 5 is the first one used.
Regenerated after the review fixes (2026-12-22).

```json
{
 "format": "frames-real-v1",
 "camera": "cam1",
 "role": "overhead",
 "serial": "000000000001",
 "model": "Intel RealSense D455",
 "capture_time_ns": 1798625098133333332,
 "colour_time_ns": 1798625098133333332,
 "depth_time_ns": 1798625098133333332,
 "time_domain": "global_time",
 "host_time_ns": 1798625098153333332,
 "latency_ms": 20.0,
 "frame_number": 5,
 "depth_frame_number": 5,
 "colour": {
  "exposure_us": 10000.0,
  "gain": 64.0,
  "set": {
   "auto_exposure": false,
   "exposure_unit_us": 100.0,
   "exposure_read": 100.0,
   "gain_read": 64.0
  }
 },
 "depth": {
  "exposure_us": 8500.0,
  "gain": 16.0,
  "set": {
   "auto_exposure": false,
   "exposure_unit_us": 1.0,
   "exposure_read": 8500.0,
   "gain_read": 16.0
  }
 },
 "filters": {
  "decimation": null,
  "spatial": null,
  "temporal": null,
  "hole_filling": null
 },
 "intrinsics": {
  "fx": 674.4192801798159,
  "fy": 674.4192801798159,
  "cx": 639.5,
  "cy": 359.5,
  "width": 1280,
  "height": 720,
  "dist": [
   0.0,
   0.0,
   0.0,
   0.0,
   0.0
  ],
  "distortion_px": 0.0,
  "calibration_id": "table-frame-000000000001.json@8126410e3179",
  "kind": "fixed",
  "rms_px": 0.21,
  "device": {
   "width": 1280,
   "height": 800,
   "fx": 674.4192801798159,
   "fy": 674.4192801798159,
   "ppx": 639.5,
   "ppy": 399.5,
   "model": "brown_conrady",
   "coeffs": [
    0.0,
    0.0,
    0.0,
    0.0,
    0.0
   ]
  }
 },
 "calibration_id": "table-frame-000000000001.json@8126410e3179",
 "depth_scale": 0.001,
 "firmware": "5.16.0.1",
 "usb": {
  "type": "3.2",
  "port": "/dev/video0"
 },
 "mode": {
  "width": 1280,
  "height": 800,
  "fps": 30,
  "crop": [
   1280,
   720
  ],
  "align": "color",
  "depth": true,
  "sdk": "fake",
  "depth_width": 1280,
  "depth_height": 720,
  "streams": {
   "colour": [
    1280,
    800,
    30
   ],
   "depth": [
    1280,
    720,
    30
   ]
  }
 },
 "light": {
  "saturated_fraction": 0.0,
  "mean": 109.99861197916667,
  "saturation_level": 250,
  "max_saturated_fraction": null,
  "grey_patch_mean": null
 },
 "checks": {
  "stale_retries": 2,
  "frozen_retries": 0,
  "light_retries": 0,
  "not_before_ns": 1798625098050000000,
  "settle_ms": 70.0,
  "motion_gate": true
 },
 "flange_pose": null
}
```

## 6. How the loop uses it

```python
from cell import frames_real as F
cams = F.open_cameras("profiles/cell-profile-cameras-v1.json", flange_pose=lambda: F.flange_from_xarm_pose(arm.get_position()))
perception = DetectorPerception(boxes, frames=cams["cam1"], ...)      # detections carry capture time, serial, calibration id
refiner = WristDepthRefiner(None, None, None, model=cams["wrist"].model, source=cams["wrist"].capture, ...)
...
cams.motion_started()        # before every motion that can change the scene: no frame until it ends (V15)
cams.motion_ended()          # after it, before the next look; no frame at all before the first one
```
`flange_pose` returns T_base_flange in metres (`flange_from_xarm_pose` converts an xArm SDK pose). A `FrameRefused` from a
call must end the run with its code; today `sort_pile` swallows it at five sites (section 1), so the runner must make it
a stop. The recorder (#140) saves `frames.last_meta` with every saved frame. Nothing in `cell/sorting.py` calls
`motion_started` or `motion_ended` yet, so with the gate on (the default) every frame refuses with `motion_unknown`: the
real runner (#189) is where the camera set, the arm and the recorder meet, and its arm wrapper must report every waited
move and guarded descent.

## Hand-over

Done: `cell/frames_real.py` implements the frames contract on pyrealsense2 with every refusal of FMEA section V (V1 to
V13 and V15 to V17 handled, V14 recorded; section renamed from S on 2026-12-22), the camera section of the cell profile (bench-day and stand-in files), the calibration
loader of #136 (fixed cameras from `T_base_cam`, the wrist from `T_flange_cam` and the flange pose, the station from the
device intrinsics), the Detection stamp, 54 CPU tests on a fake backend and 4 software-device tests of the librealsense
processing path; module overhead 5.16 ms per frame at the D455 mode and 1.49 ms at 640 x 480 on a quiet machine. The
review fixes of 2026-12-22 are in (section 1b): separate colour and depth modes read back (V17), the motion gate and
settle floor (V15, V5), no depth-scale fallback (V16). Not done: the live capture
per serial, because the cameras cannot be opened by this user today (no udev rules, the seat ACL belongs to the greeter;
section 3); so the pipeline start, device options, receipt latency, rates and D405 parameters are unmeasured. Also open:
a camera refusal is not a stop in the loop yet: `sort_pile` swallows it at five `except Exception` sites (V5, V6, V8,
V13; #189 must re-raise it with a numeric stop code, review F8 and F19); the loop calls `motion_started`/`motion_ended`
nowhere yet, so the frames refuse until #189 wires them; the D455 modes are from the datasheet (confirm on bench day); per-box saturation (#111); the
filter choice per camera (#147, bench); undistortion for the D405 (V14, once its coefficients are read); the wrist's
`T_flange_cam` (arm day); the D455 and station serials in the profile; `capture_time_ns` is on the wall clock, which NTP
can step (M9; the receipt latency recorded per frame shows a step). Next step: once the udev rules are in (or the owner
is logged in at the seat), run `scripts/with-camera-lock.sh frames-real-v1 ~/env_viam/bin/python frames-real-v1.py`,
paste its RESULT lines into section 3 and the three `last_meta` files into section 5, and fill V1 to V4, V7, V12 and V17's
Measured columns.
