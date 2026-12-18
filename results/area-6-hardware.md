# Area 6 preparation: the scripts for camera day and arm day, built and tested before the hardware

Branch `worktree-agent-a703aba49f2c9e831` (cut from `fix/wrist-cam-tilt`), 2026-12-18. The four
pieces docs/camera-day.md and docs/arm-day.md name as "to write before the day", each verified
against what exists: the simulator (Isaac Sim), the Docker controller, viam-server, and the first
real D435 that was plugged into this machine while this was being written. Sections in the
order they were done; the numbers are from the logs named in each.

## 1. The error-recovery policy switch (arm-day section D)

- `cell/arm.py`: `Arm.auto_recover_allowed` (class attribute, True) says whether a program may
  clear a controller error on its own. `RealArm` sets it False (also in dry run, so the dry run
  exercises the real policy); `ViamArm(sim=False)` and `MirrorArm(sim=False)` are False unless
  built with `sim=True` (the mirror scripts mirror-v1, mirror-v2 and mirror-latency-v1 now pass
  it, since they run on the Docker simulator).
- `cell/sorting.py`: `SortSettings.auto_recover` (default True) ANDed with the backend flag
  (`will_auto_recover(arm, s)`). With it on, `mv()` calls `arm.recover()` on a controller code
  outside `CODES_SOFT` and carries on, as before. With it off, `mv()` reads
  `get_err_warn_code()` and raises `ControllerError`; `pick_and_place` catches it and returns a
  `PickResult` with `stopped` True, `error_code` the controller's code and a note saying the
  error is left standing; `sort_pile` logs `RESULT pick N: ... STOPPED` and
  `RESULT stop: controller error N left standing after k placed; a person clears it ...` and
  returns; `summarize` appends `STOPPED on controller error N (left standing)`. The arm is
  left where it was, the vacuum untouched, `clean_error` never called.
- Tests (tests/test_sorting.py, 5 new, suite 385): the fake arm with `inject_error(16)` before
  the first pick, policy on: `clean_error` called, error cleared, the second phone placed;
  policy off: one result, stopped, error code 16, the error still reported, no suction call;
  an error injected on the descend (second move) stops with code 22 and no grip; `RealArm`
  dry run with `auto_recover=True` still stops (forced False) with `clean_error` on neither
  the wrapper nor its shadow; the flag table for FakeArm, RealArm, ViamArm() and
  ViamArm(sim=True).
- Not done: a controller error provoked through the loop against the Docker simulator (needs
  Isaac for a perception; mirror-v1 without `sim=True` and its straight line across the base,
  error 23, is the test). mirror-v1/v2 also call `recover()` explicitly at start-up and after
  that deliberate error: those lines go before the real arm (docs/arm-day.md D).

## 2. `viam/cell-local-cameras-real.json` and the first real D435 (camera-day section 4)

The config: `cell-local-real.json` minus `arm850`, `cup`, the `ufactory` module and the two
YOLO vision services (they would take the GPU for nothing on camera day; a vision config for
the real cameras is a later copy). `cam1` and `cam2` at 1280x720, `wrist` at 640x480, `sensors`
color and depth, `align_color_depth` true; `cam1` carries the serial of the camera below.

A D435 was plugged into the machine during this work (lsusb 8086:0b07 on bus 3, port 3-1.3,
enumerated at 480 Mb/s: a USB 2 link; `/dev/video4` to `video9`; no RealSense udev rules
installed, no sudo). So the load test became a live test, under the controller lock, on port
8081 with one camera (`viam/realsense-live-test-8081.json` is the 640x480 config; the 1280x720
variant differs only in the size), viam-server started by hand with `setsid` and stopped
afterwards (the 8080 server on `cell-local-vision.json` left alone). Logs
`realsense-live-640-8081.log`, `realsense-live-1280-8081.log`, run transcript
`realsense-live-run.log`; frames and intrinsics under `results/area-6-hardware/`.

- Without udev rules the module opened the device: `number of devices found: 1`,
  `grabbing device: 244222072115`, `Found camera model: D435`, `device started`. The reason is
  the ACL logind gives the seated user on `/dev/video*` (`getfacl /dev/video4`: `user:guy:rw-`);
  the USB device node itself is root 0664. A viam-server run as a service or another user will
  not have that, so the rules still go in on the day.
- Device: serial 244222072115, firmware 5.13.0.55 (module: recommended 5.17.0.10, "consider
  updating"), `USB Type Descriptor: 2.1` with the module's warning that depth may be
  unavailable or unreliable at USB 2 speeds, "Camera is locked" (advanced-mode presets read
  only; normal operation unaffected). Realsense C++ SDK 2.57.7.
- 640x480 config: `status.py` ready in 1.0 s. Streams chosen by the module: colour 640x480 at
  30 fps, depth 1280x720 at 6 fps (then aligned to the colour frame). `get_properties` in 2 ms:
  fx 607.13, fy 607.33, pp (309.98, 243.05), `inverse_brown_conrady` with zero coefficients
  (so `camera_matrix_from_realsense` accepts it), 55.6 degrees across (a 4:3 crop of the
  sensor). `get_images` ten times: 5 to 246 ms, median 6 ms; colour JPEG 25 KB, 640x480 RGB,
  mean 96.8, std 86.1, 6.6 percent of pixels at 255 (the camera lay on a desk looking across a
  lit room, no cover: `cam1-color.png`); depth `image/vnd.viam.dep` 614 KB, 640x480 uint16 mm,
  11.3 percent holes, 157 to 16305 mm, median 2365 mm, percentiles 5/25/50/75/95 at
  158/1657/2365/3921/4186 mm (`cam1-depth.png`). `get_point_cloud` failed:
  `no recent depth frame: check USB connection ... time diff: 1322 ms` (depth at 6 fps on
  USB 2, as the module warned).
- 1280x720 config: builds and reports ready; `get_properties` fx 910.69, fy 911.00, pp
  (624.97, 364.58), 70.2 degrees across (design 924 px and 69.4 degrees: 1.5 percent under);
  `get_images` fails with `no frameset available` (colour 1280x720 is not served over the USB 2
  link in the module's profile choice, `using width: 1280 height: 720 fps: 6` is the depth).
  So the design mode needs the USB 3 link the day's cabling provides; 640x480 is the
  fallback when a camera lands on a USB 2 port or cable.
- The intrinsics file `results/area-6-hardware/cam1-intrinsics.json` is the 640x480 set; the
  1280x720 numbers above are in `realsense-live-run.log`. Both have zero distortion
  coefficients, as the plan assumed.
- `viam-realsense-v1.py` (new, `~/env_viam`): the probe that produced these lines; it is the
  first-frames step of camera day (docs updated) and writes `calib/<serial>-intrinsics.json`
  with `SAVE_DIR` and `SERIAL_<cam>`.

The camera was left free (server stopped, lock released) at 17:22:22; the whole live test
held the controller lock for 15 s.

Second live test, 18:03, after the owner moved both D435s to the boom stand on USB 3 cables
(`realsense-live-two-8081.log`, probe lines in `realsense-live-two-8081.log.probe`, frames and
intrinsics under `results/area-6-hardware/usb3/`; controller and camera locks held for 3 s,
server stopped): `cell-local-cameras-real.json`'s `cam1` and `cam2` stanzas with their serials
(244222072115 and 243322071016, both firmware 5.13.0.55, both `USB Type Descriptor: 3.2`) at the
design 1280x720. Both ready in 1.0 s, the module choosing 1280x720 at 30 fps. cam1:
`get_properties` fx 910.69, fy 911.00, pp (624.97, 364.58); `get_images` ten times 14 to 566 ms,
median 16 ms (colour JPEG 140 KB, depth 1.84 MB); colour mean 114.8, std 56.8, 0.55 percent at
255; depth 2.1 percent holes, 394 to 2934 mm, median 1222 mm; point cloud 14.7 MB in 82 ms.
cam2: fx 910.01, fy 910.01, pp (651.14, 368.10), 70.24 degrees across; `get_images` 12 to
49 ms, median 13 ms; colour mean 115.8, 0.39 percent at 255; depth 5.5 percent holes, 584 to
1660 mm, median 1390 mm; point cloud in 67 ms. So the design mode works on USB 3 for two
cameras at once, and the 640x480 fallback is for USB 2 only. The module's device listing also
showed a D405 (serial 261122272404, firmware 5.15.1.55) on a USB 2.1 port: that is the wrist
camera's stanza (`wrist`, 640x480) once it is on a USB 3 port; its serial is not in the config
yet. The two cameras' principal points differ by 26 px in x (625 against 651): real lenses,
which is why the calibration reads the intrinsics per serial rather than the design K.

Correction to "server stopped" above: the test's cleanup killed the wrong pid (the `pgrep -of`
match was the launching subshell, not the AppImage), so that viam-server and its realsense
module kept both D435s open from 18:03:35 until 18:08:04, when the coordinator noticed and it
was stopped by process group (SIGTERM did not end it within 15 s; SIGKILL did). The cameras
were free again at 18:08:04 (pyrealsense2 then listed all three devices). Lesson for
`viam/run.sh`-less starts: take the pgid of the `viam-server.AppImage` process itself
(`ps -o pgid= -p <pid>`) and kill that group, as `stop.sh` does with the pid file.

## 3. `real-v1.py` against the Docker controller (arm-day section C)

`python real-v1.py` is the dry run (RealArm over its FakeArm shadow, SDK not imported);
`LIVE=1` adds the live pass; `NO_MOVE=1` keeps it to reads; `SIMULATOR=1` adds the simulator's
SDK flags. Ctrl-C calls `emergency_stop()`. Run three ways, each under the controller lock
for the moving passes: `real-v1-dry.log` (dry run), `real-v1-defaults.log` (`LIVE=1`, SDK
defaults), `real-v1.log` (`LIVE=1 SIMULATOR=1`, the move). Every live read is printed next to
the simulator's answer from arm-docker-v1 (results/control-stack.md) with `match` or `DIFFERS`.

- Dry run: connects at once, state 2, no error, joints zero, the shadow's pose [201.5, 0,
  140.5, 180, 0, 0] (the SDK's own default, not the 850's), the three client-side refusals
  -6, -7, -8 identical to the simulator's (they are `cell.arm`'s range checks and never reach
  a controller), vacuum -1; 7 calls logged, none sent. The SDK-only reads (version, FK, IK,
  offsets) are skipped with a note.
- Live, SDK defaults (`XArmAPI('127.0.0.1')`, nothing else): the simulator connects and
  answers every read: version `6,12, ,XX0000,v2.4.0` (match), type 12, 6 axes, serial blank;
  state 2; error 0, warn 0; joint poll 0.08 to 0.15 ms; `get_servo_angle(is_real=True)` all
  zeros (the simulator has no servo feedback). The first `set_servo_angle` then raises
  `ValueError: invalid literal for int() with base 10: ''` inside the SDK's
  `_is_out_of_joint_range` (it parses the serial number): so the simulator needs
  `check_joint_limit=False` for moves only, as results/control-stack.md said, and the real
  arm with a real serial should not. The script catches it, calls `emergency_stop()` (state 4
  afterwards, error 0) and ends.
- The TCP offset lesson. The controller's FK of all joints zero answered
  [150, 0, 38, 180, 0, 0] against the recorded [150, 0, 238, 180, 0, 0], and its IK of the
  plan's check pose answered joints [11.31, -23.66, -55.75, 0, -32.09, -18.69] against the
  recorded [11.31, -46.76, -57.36, 0, -10.6, -18.69]. Both are one thing: the simulator
  today carries a TCP offset of [0, 0, 200, 0, 0, 0] mm (plus a TCP load of 0.5 kg at
  z 50 mm and collision sensitivity 3), set since 2026-12-17 by the Viam ufactory module's
  `cup` frame or another session, and FK, IK and `get_position` all report the TCP. Taking the
  offset back off gives the flange at zero [150.0, -0.0, 238.0, -180, 0, 0] (match) and asking
  the IK for the TCP that puts the flange at [500, 100, 150, 180, 0, 30], i.e. [500, 100, -50,
  180, 0, 30], gives exactly the recorded joints (match, within 0.01 degree). The script now
  does that conversion. Second lesson: the SDK's `tcp_offset`, `tcp_load` and
  `collision_sensitivity` properties come from the controller's report stream, which starts
  about a second after `connect()`; read at once they are the SDK's zero defaults (seen:
  `[0, 0, 0, ...]` at t = 0, `[0, 0, 200, ...]` at 1.5 s). The script waits 1.5 s.
- Live reads with `SIMULATOR=1`: reduced mode off, boundary +-9999 mm, max TCP 1000 mm/s,
  max joint 180 deg/s, joint ranges [-360, 360, -117.97, 120, -225, 11, -360, 360, -97, 180,
  -360, 360] (narrower than `JOINT_LIMITS_850_DEG` on joints 2, 3 and 5: the controller's
  reduced-mode table, not its hard limits), safety boundary off, collision rebound on; motor
  enable states all 1; vacuum -1.
- The move: joint 1 from 0.017 to 5.017 degrees at 10 deg/s, 50 deg/s^2, `wait=True`; the
  arm was at (500, 0, 250) where the other session had left it. Code 0 both ways; the wait
  returned after 0.75 s (nominal 0.5 s plus ramps) with the joint 0.000 degrees off and the
  TCP moved 43.5 mm sideways and back to 0.2 mm; the settle poll found nothing left to
  settle (0.05 s). One run earlier (`real-v1-defaults.log`'s sibling pass, same command) the
  simulator's wait returned after 0.50 s with the joint 3.18 degrees short and the back move
  then took 0.40 s: `wait=True` is not a guarantee on the simulator, which is why the script
  now polls the joint until it stops and reports the extra time. Watch for the same on the
  arm.
- Not covered here, by design: the Cartesian move and the timing against the simulator's
  1.9 s (the doc's next line, by hand), the reduced-mode writes of section D.
