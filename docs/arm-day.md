# Arm day: the UFACTORY 850 arrives

PLAN-v2 Area 6 stage 2 (steps 5 to 10) and Area 7 step 4, written
2026-12-18 while the arm is months away. Assumes docs/camera-day.md is done:
the cameras stream, the base position is marked on the table, the
table-frame calibration exists under `calib/`. Everything the sim measured
is quoted as the number to compare against; the real figure goes into
`results/area-6-arm.md` next to it. Tick each line as it is done.

The arm, for reference: 6 axes, 850 mm reach to the wrist centre, 5 kg
payload, 0.02 mm repeatability, joint limits +-360, +-132, -242 to 3.5,
+-360, +-124, +-360 degrees (`JOINT_LIMITS_850_DEG` in `cell/arm.py`; the
Isaac asset matched the vendor's figures, cell-v3), 180 deg/s per joint. The
Docker simulator ran as `xarm6-type12-controller`, type 12 = 850, firmware
v2.4.0 (results/control-stack.md).

## A. Before power: unboxing and mounting

- [ ] Inventory: arm, control box, the arm cable, power lead, the e-stop
      (on the control box), the Ethernet lead, the tool flange hardware;
      the three end effectors bought (xArm Vacuum Gripper, xArm Gripper G2,
      BIO Gripper G2) with the vacuum kit's DP-6, DP-15, DP-30 cups and M5
      plugs. Photograph the serial plates.
- [ ] Base position: the centre mark from camera day on the seam, within
      50 mm (`ARM_CENTRE_TOLERANCE`; the lower-ring clearance margin is
      98 mm centred, 48 mm at 50 mm off, clearance-v1). Base x axis along the
      seam (+x); the pile side is +y, under cam1 at y = +0.457 m, and the
      drop side -y, under cam2 at y = -0.457 m.
- [ ] Mounting: the table top is 44 mm maple over the seam; the base must
      not flex. Through-bolt a steel plate under both table tops across the
      seam, or bolt to one top only if the seam gap is under 2 mm and the
      tops are level (camera-day step 1). Check with a level on the base
      flange after torquing; record the base height above the tabletop (the
      sim's base sits at z = 0; a 10 mm plate becomes a z offset in the
      base frame or in `cell/geometry.py` `ARM_BASE`).
- [ ] Clearance walk: with the arm still folded, confirm nothing of the
      frame is inside 1.12 m of the base at table height (the columns are at
      1.559 m), and that the camera undersides are at 1.627 m or higher (the
      tool tip reaches 1.414 m straight up with a 0.20 m tool).
- [ ] Control box on the floor or a shelf clear of the arm's sweep, the arm
      cable routed so no move can pinch it; the camera cables from camera
      day stay on the columns.

## B. Power, network, Studio

- [ ] E-stop chain: the control box e-stop wired and tested before the first
      enable (press it; the box's state LED must change). Who stands at it:
      one named person, hand on the button, for every run in sections D to
      H until the acceptance tests pass; that person does nothing else. The
      software stop is `emergency_stop()` in `cell/arm.py` (state 4 after it,
      arm stays where it was) and Ctrl-C in every script; the person at the
      button does not rely on either.
- [ ] Network: the controller's IP is on its label (UFACTORY ships on
      192.168.1.x). Put it on the machine's second NIC on that subnet with a
      static address; do not bridge it to the house network. `ping` it, then
      open UFACTORY Studio at `http://<ip>:18333` (the simulator served the
      same port). The SDK uses ports 502 and 30000 to 30003.
- [ ] Firmware: read it in Studio and record it. The simulator was v2.4.0;
      the Viam ufactory module needs 2.1.0 or later for its telemetry
      (PLAN-v2 Area 6). Do not upgrade on the first day unless UFACTORY's
      notes say the shipped version has a known fault; write the version in
      `results/area-6-arm.md` and in `viam/VERSIONS.md`.
- [ ] First power-on through Studio only: enable motion, confirm the error
      panel is clear, jog each joint 5 degrees at 10 percent speed and back,
      watch the e-stop person. Read the joint angles at the shipped pose.

## C. First contact through the SDK (Area 6 step 6, `real-v1.py`)

- [ ] Dry run first: `RealArm(ip, dry_run=True)` logs every call against an
      in-memory `FakeArm` and imports no SDK (`cell/arm_real.py`). Run
      `tests/test_arm.py` (86 cases on both backends) in `~/env_isaacsim`.
- [ ] `real-v1.py` exists (tested against the Docker simulator,
      results/area-6-hardware.md): `ARM_IP=<ip> python real-v1.py` is the dry
      run alone; `LIVE=1` adds the live pass over `XArmAPI(ip)` with the SDK
      defaults; `NO_MOVE=1` keeps the live pass to reads. Against the
      simulator the defaults connect and read, but the first
      `set_servo_angle` raises `ValueError` inside the SDK's joint-limit
      check (blank serial number), so `SIMULATOR=1` adds
      `baud_checkset=False, check_joint_limit=False` there; the real arm
      must not need it, and if it does, note it. The reads: `get_version`,
      `get_state`, `get_err_warn_code`, `get_servo_angle` (and
      `is_real=True`, servo feedback the simulator leaves at zero; on the arm
      it should match), `get_position`, the controller's FK of all joints
      zero and the IK back, the IK of the plan's check pose, TCP offset and
      load, collision sensitivity, reduced-mode settings, the three
      client-side refusal codes, the vacuum state; each printed against the
      simulator's answer.
- [ ] Zero pose check: the script reads it from the controller's FK with no
      motion (and Studio can confirm by jogging to zero). FK and
      `get_position()` report the *TCP*: the script takes the controller's
      TCP offset back off to get the flange. The simulator's flange at zero
      is [150.0, 0.0, 238.0, 180, 0, 0] mm and degrees, the Isaac model's
      link6 exactly (results/control-stack.md); tool down is reported as
      roll -180. On 2026-12-18 the simulator carried a 200 mm TCP offset
      (set by the Viam module's `cup` frame or an earlier session), so its FK
      said [150, 0, 38]: read `tcp_offset` first. Note also that the SDK's
      `tcp_offset`, `tcp_load` and `collision_sensitivity` properties are
      filled from the report stream about a second after connecting; read at
      once they are zeros. If the real flange differs, `cell/arm_sim.py`'s
      frame correction and the calibration conventions
      (`matrix_from_xarm_pose`) are what to revisit.
- [ ] IK round trip: the flange pose [500, 100, 150, 180, 0, 30] gave joints
      [11.3, -46.8, -57.4, 0, -10.6, -18.7] on the simulator (the script asks
      for the TCP that puts the flange there, so the answer holds with any
      TCP offset); the arm's answer should match within 0.1 degree (same
      firmware kinematics).
- [ ] First motion: the script's live pass ends with `motion_enable(True)`,
      `set_mode(0)`, `set_state(0)` and joint 1 by +5 degrees at 10 deg/s
      with wait, then back. Then, by hand,
      `move_to_pose_mm(500, 100, 150, yaw_deg=0, speed=50)`. Time it against
      the simulator (250 mm/s from zero to that pose took 1.9 s).
      The guard (`do_move`, issue #70, results/area-5-first-motion-guard.md)
      checks every SDK status before it uses the value. These block motion;
      the script sends **no** motion request when any fails and stops at the
      first one:
      1. starting pose from the read pass: six finite joint angles;
      2. `get_state` returns code 0 and `get_err_warn_code` returns code 0
         (a non-zero code means the SDK handed back cached values);
      3. error 0 **and** warn 0;
      4. state 2 (idle). A controller that reports 4 (stopped) after power-on
         is refused: enable it in Studio (or `motion_enable`/`set_state(0)` by
         hand) and rerun;
      5. `get_servo_angle` returns code 0 and six finite angles (stale,
         short, NaN or inf readings are refused);
      6. the arm within 1 degree of where the read pass found it;
      7. `motion_enable(True)`, `set_mode(0)`, `set_state(0)` each return 0,
         in that order (the later ones are not sent after a failure);
      8. after the bring-up, items 2 to 6 again.
      The operator sees `RESULT [live] move refused by the script:
      prerequisite '<name>': <reason>; no motion sent`, then the command
      trace (every call with its result). Fix the cause and rerun.
      After the outward move the return is sent only when joint 1 has
      converged (two fresh reads within 0.05 deg of the target and within
      0.001 deg of each other, joints 2 to 6 within 0.5 deg of the start)
      within 5 s of `wait=True` returning, and fresh reads then show state 2
      with error 0 and warn 0. A non-zero move code, an invalid read, a
      missed deadline or a new error or warning means **no automatic
      return**: `RESULT [live] no automatic return: joint 1 out: <reason>;
      the arm is left where it is (1 motion request(s) sent), the operator
      recovers`, then the trace. The script sends nothing more (no stop, no
      `clean_error`); the operator reads the error in Studio, clears it and
      moves the arm back by hand or jog. Ctrl-C still calls
      `emergency_stop()`. The dry run drives the same logic against a
      scripted mock controller (nominal and eight faults) and stops before
      the live pass if any case misbehaves. Not yet run on a real
      controller or the Docker simulator.
- [ ] Codes: TCP outside the envelope -6, joint limit -7, speed too high -8
      on the simulator; provoke each once at speed 10 and record the arm's
      codes (`CODE_*` constants in `cell/arm.py`).

## D. Safety in the controller (Area 6 step 7), before any loop runs

- [ ] Collision sensitivity: `set_collision_sensitivity(n)` to the vendor's
      default or one step more sensitive for the first week; record n.
- [ ] Reduced mode for the first days: `set_reduced_max_tcp_speed(200)`,
      `set_reduced_max_joint_speed(60)`, `set_reduced_tcp_boundary([x_max,
      x_min, y_max, y_min, z_max, z_min])` with the tables and frame as the
      cell knows them: x and y within +-1050 mm (owner, 2026-12-21, frame v4,
      docs/frame-build-v4-2026-12-21.md: the lower ring rails' inner surface is
      1097 mm from the centre at 0.627 m up and a tool-horizontal stretch
      reaches 1079 mm there, so this boundary is what keeps the tip off the
      rails; the table edges are at +-1219 mm), z from -50 mm (below the
      tabletop, so a wrong TCP offset still stops) to 1150 mm (the software
      ceiling is 1120 mm and the camera undersides 1188 mm on frame v4). Then
      `set_reduced_mode(True)` (the boundary takes effect only on re-enabling
      the mode). The #107 read-back refuses to run if the controller reports a
      wider box.
- [ ] Test the boundary: a deliberate slow move (speed 30) toward (1100, 0,
      100) must stop with an error; clear it with `clean_error()`.
- [ ] The error-recovery policy switch is in (results/area-6-hardware.md):
      `SortSettings.auto_recover` (default True) is ANDed with the backend's
      `Arm.auto_recover_allowed`, which is True on `FakeArm` and `SimArm`
      and False on `RealArm` (dry run included), on `ViamArm` unless built
      with `sim=True`, and on `MirrorArm` unless `sim=True` (the mirror
      scripts pass it for the Docker simulator). With the effective policy
      off, a controller code outside `CODES_SOFT` (100 wait timeout, 41
      suction timeout) raises inside `mv()`, `pick_and_place` returns a
      `PickResult` with `stopped` True and the controller's `error_code`,
      `sort_pile` logs `STOP ... left standing` and returns, and `summarize`
      says `STOPPED on controller error N`; nothing calls `clean_error`.
      Tested on `FakeArm.inject_error(16)` and on `RealArm(dry_run=True)`
      with the setting forced on (tests/test_sorting.py). Still to do before
      the arm: provoke a controller error through the loop against the
      Docker simulator (mirror-v1 without `sim=True` and its straight line
      across the base, error 23) and see the loop stop. `mirror-v1.py` and
      `mirror-v2.py` also call `recover()` themselves at start-up and after
      that deliberate error; remove those lines for the real arm. No
      `recover()` call anywhere in the loop may run unattended on hardware.
- [ ] A software stop in every script that moves the arm: Ctrl-C handler
      calling `emergency_stop()` then exiting.

## E. The tool (Area 8's recommendation, results/area-8-tools.md step 5)

- [ ] Fit the xArm Vacuum Gripper with one DP-30 cup in the centre port and
      the four M5 plugs in the outer ports (the five-cup fit lost its corner
      cups by overhang on 21 of 24 sim picks; the DP-15 cups lost phones in
      the lift, 8 of 12 stacked or tilted picks). Body 122.5 x 91.6 x 75 mm,
      610 g, -55 kPa rated.
- [ ] Measure the TCP: the sim estimated the cup tip 95 mm under the flange
      (75 mm body plus 20 mm cup); measure the real distance with the cup
      uncompressed and compressed. `set_tcp_offset([0, 0, z_tcp, 0, 0, 0])`
      and `set_tcp_load(mass_kg, cx, cy, cz)` with the gripper's measured
      mass; the Docker simulator kept a 200 mm TCP offset across sessions,
      so check `get_tcp_offset()` after a power cycle. Put the same number
      in `cell/tools.py` (`vacuum5` spec), `SimArm(tool=)` and the `cup`
      frame in `viam/cell-local-real.json` (today z 200 with a 200 mm
      capsule).
- [ ] Vacuum feedback: `set_vacuum_gripper(True, wait=True)` then
      `get_vacuum_gripper()`; the simulator always answered -1 because it has
      no device. On the arm: 1 when a phone is held, 0 when not; the loop's
      "holding" test is this bit. Time from command to the held bit on a flat
      phone (the sim assumed under the 3 s timeout, code 41 past it).
- [ ] The cup's lip: hold a phone 50 mm off centre and read the tilt; that
      is the lip bending stiffness (the MuJoCo table says 1 N.m/rad gives
      4 degrees and 10 mm of sag on a 228 g phone at 33 mm off centre) and
      goes into `SimArm` as the hang model. The loop's set-down uses the
      hang the wrist camera measures after the lift (2 to 7 mm in the sim).
- [ ] Leak test on the lots: a camera bump, a curved back, a cracked screen,
      a case. Note which the DP-30 holds. If cases defeat it, the xArm
      Gripper G2 (`fingers`, 84 mm stroke, phones under 78 mm wide only,
      24 of 25 in the sim at 0.7 s more per cycle) is the fallback the loop
      already runs behind the same calls; the BIO Gripper G2 with reversed
      fingers (`bio`, 20 N, 24 of 24, 1.1 s more) for cracked screens.
- [ ] The D405 on its bracket: 60 mm off the tool axis along the flange's
      x (`WRIST_CAMERA_OFFSET`), looking along the tool, the stalk or body
      in view as in the sim; cable along the arm with slack at every joint,
      checked through a full joint-6 turn. 640 x 480 in the config.

## F. Hand-eye calibration (Area 6 step 8; results/calibration.md)

- [ ] Overhead cameras, board on the flange: mount the printed board
      (calib-v1-board.png, 10 x 7 of 40 mm) on a flat plate on the flange,
      printed face outward, centred on the flange axis, about 10 mm standoff
      (`nominal_board_on_flange`; the solve returns the true mounting as Y).
      Run calib-v3's procedure with the real controller: plan poses through
      `get_inverse_kinematics` (random flange-up poses under the camera,
      board normal within 40 degrees of up, every joint 2 degrees inside its
      limit, 8 cm or 15 degrees apart; 16 of 202 candidates in the sim),
      `set_servo_angle` at 60 deg/s to each, settle 0.3 s, read
      `get_position()`, capture the camera (through viam-server or
      pyrealsense), `detect_board` with the real K from `calib/`. Never use
      calib-v1's design-planned poses: 12 of 15 were unreachable (joint 2 past
      132 degrees).
- [ ] Solve with `solve_overhead_camera` then `refine_hand_eye("overhead",
      ...)`. The sim: 16 of 16 detected (13 to 46 corners, board 0.96 to
      1.23 m from the camera), closed form 0.6 mm and 0.017 degrees, refined
      0.40 mm and 0.034 degrees at 0.10 px rms. Expect on the arm: rms 0.3
      to 0.5 px, errors a few times the sim's; accept under 2 mm and 0.2
      degrees against the plan's target. cam2 is the same run under the
      other pipe.
- [ ] Agreement with camera day: the hand-eye camera pose and the
      table-frame pose from `calib/table-frame-<serial>.json` within 2 mm
      and 0.2 degrees. If they differ by more, the base is not at the mark
      (or not level): the hand-eye solve is in the arm's base frame, the
      table solve in the table frame, and the difference is the base offset
      to put in `ARM_BASE` or to fix mechanically.
- [ ] Wrist camera, board on the table: lay the board flat at (0.45, 0.15),
      run calib-v4's procedure (tool-down TCP poses 0.25 to 0.5 m up, up to
      25 degrees of tilt, any yaw, planned through the controller's IK; 16
      of 19 reachable in the sim), the flange pose is the TCP pose moved
      back along the tool by the TCP offset. `solve_wrist_camera` then
      `refine_hand_eye("wrist", ...)`. The sim: 0.27 mm and 0.033 degrees at
      0.11 px rms, offset (60.4, 0.3, 0.0) mm against the mounted 60 mm.
      Accept under 2 mm and 0.2 degrees; the solved offset tells whether the
      bracket is the 60 mm the sim assumed.
- [ ] Save `calib/hand-eye-<serial>.json` and `calib/wrist-<serial>.json`;
      `CameraModel.from_intrinsics` in `cell/perception_vision.py` takes them.

## G. Mirror mode against the real arm (Area 6 step 9)

**Dropped 2026-12-22 (owner): Viam is retired and viam-server never runs on the cell PC (PLAN.md row "Viam retired"). Kept below for the record only; do not run it.**

- [ ] `mirror-v1.py` with the real IP at slow speeds (speed 100, mvacc 1000;
      the script's 250 mm/s is for the simulator), the e-stop person at the
      button. Its check poses: straight lines to (500, 100, 150) yaw 0,
      (300, 400, 80) yaw 60, (-400, -550, 150) yaw 144, then the last two in
      joint space. The straight line across the base raised controller error
      23 on the simulator and is shown once on purpose: with the policy
      switch off it must stop the script, not be cleared automatically; run
      it first with that move removed.
- [ ] Acceptance: joints within 0.5 degrees and the TCP within 3 mm between
      the controller's report and the Isaac model at rest over the check
      poses (the simulator gave 2 mm and 0.13 degrees; the asset's kinematics
      differ from the controller's by 2 to 3 mm at the TCP, which the sim
      covered with a Jacobian finish that does not exist on hardware).
- [ ] Record the SDK poll time (0.04 ms against localhost; expect under 2 ms
      over Ethernet) and the delay from `set_servo_angle` returning to the
      first motion (31 ms on the simulator).
- [ ] Viam: `viam/run.sh cell-local-real` with the arm's IP in the `arm850`
      stanza's `host` (today 127.0.0.1). The simulator patch flag
      `VIAM_XARM_TOLERATE_ENABLE_TIMEOUT` is not set in that config, so a
      silent servo-enable register is an error, as it should be. Re-test the
      module's error recovery against the real controller; measure whether
      the 60 deg/s servo-mode transit cap (C60 on the simulator at about 1000 to 1200 mm/s) still
      binds (Area 4 step 3).

## H. The under-view station box (Area 7 step 4)

- [ ] Build: 250 x 200 x 200 mm outer, 6 mm walls, open top, matte black
      inside; camera at the bottom with its lens 20 mm above the tabletop
      looking up (a D405 or a global-shutter RGB camera; depth is not used);
      a strip or ring light inside aimed up and shielded from the lens,
      switched with the bars. Cable out through the wall at the base.
- [ ] Place: centre at (0.0, -0.33) m, 0.33 m from the base at azimuth
      270 degrees, between the google and motorola pads (`STATION`). This is
      the one sector the carries never sweep at small radius; the first sim
      placement at azimuth 80 degrees was knocked by a carry at the 0.15 m
      hover (results/area-1-brands.md). Mark its outline on the table.
- [ ] Check: the TCP hover is at (0.0, -0.33, 0.350) (0.15 m above the
      rim); the controller solved it tool-down at yaw 0, 45, 90 and 135 in
      the sim (joints about [79, 17, -41, 0, -58, yaw]). Confirm with
      `get_inverse_kinematics` and one slow move. The view must cover 200 x
      200 mm at the phone (the sim's D405 saw 420 x 332 mm, limited by the
      opening). One frame of a held phone: the box about 340 x 266 px at
      1280 x 720 in the sim; the logo readable; `StationView` in
      `cell/perception_vision.py` crops by the hover geometry.

## I. Acceptance tests, in order

1. Reach, no picks: `reach-v2.py`'s grid through the real controller's IK
   (50 mm grid, tool down 12 mm above the table, yaw 0 or 90, 2 degree
   joint margin): the sim gave 0.15 to 0.80 m radius pickable with the
   0.20 m tool (861 points); with the 95 mm TCP expect the 0.10 m tool's
   figure, 0.05 to 0.80 m. The pile patch (0.36 m at (0, 0.457)), all six
   pads at 0.65 m and the station hover must be inside. Then slow moves
   (speed 100) to the four pile corners, each pad centre and the station
   hover, and back to a park pose above the station.
2. First picks: one uncovered phone at `SortSettings` slow settings
   (approach 80 mm/s, transit 250 mm/s, joint 60 deg/s), then a flat pile.
   Acceptance: 20 of 20 on uncovered phones placed within 10 mm of the pad
   centre (the sim: 1 to 3 mm, the overhead saw 2 to 11 mm) before any
   speed is raised. The wrist's three handlers (nothing seen, moved more
   than 15 mm, covered) should fire as they did in sort-v5; log each.
3. A presorted lot: dump one brand's lot (20 to 24 phones; 24 is the capacity of three pads of eight, owner 2026-12-20; overflow is a separate challenge), run `sort-v5.py`
   with the real backends and the station. Acceptance: every phone on its
   brand's pad or in the unknown bin, none on a wrong pad; picks at or
   above 90 percent (the sim's benchmark: 23 of 24 at RealSense noise); the
   unknown fraction recorded per lot (the sim: 0 of 9 with the station, 3 of
   24 on the benchmark; the plan accepts fewer than 2 percent wrong among
   confident answers). Cycle time 12 to 14 s at the slow settings (the
   simulator's controller gave 12.1 to 12.9 s without the detour, 14.0 with).
4. The mixed lot: the held-out lot from camera day, never trained on. Sort
   it; the count per pad against the written list is the number. Pass: zero
   on a wrong pad, unknown under the owner's limit (PLAN-v2 open question 2),
   nothing left in the pile, no phone dropped off the table.
5. Then the Area 4 speed sweep on the real arm (sort-bench-fast gave 23 of 24
   at 6.9 s with doubled speeds in the sim; the real arm's acceleration
   limits with the 610 g tool follow from `set_tcp_load`).

## J. Development workarounds to retire (PLAN-v2 Area 6), tick each

- [ ] Perfect depth: the overhead now gives centre and a height rank only;
      height, tilt and covered come from the D405 at the hover
      (`noisy_policy="locate"` in `cell/perception_detector.py`); confirm the
      live rig applies no synthetic noise (the writer's `realsense_like` is
      for sim frames).
- [ ] Ideal cameras: real intrinsics (`camera_matrix_from_realsense`) and the
      hand-eye solves of section F replace the stage truth; exposure fixed.
- [ ] Ground truth in the loop: instance masks, semantic labels, face-up and
      covered flags, the hang after the lift and the "wrong phone" check all
      read the stage in the sim. The detector, brand classifier and wrist
      depth replace the first four; `identify` (the held prim's position) is
      sim-only and `held` becomes the intended detection; the hang is the
      wrist's `held_phone` measurement.
- [ ] Suction as a surface-gripper joint: the held bit from
      `get_vacuum_gripper` is the real signal; seal on bumps, cases and
      cracked glass measured on the lots (section E).
- [ ] The Viam module's simulator patch is off (`cell-local-real.json` has no
      `VIAM_XARM_TOLERATE_ENABLE_TIMEOUT`); recovery re-tested on hardware.
- [ ] The Docker controller's quirks: the TCP offset is set and read back
      after a power cycle; the servo-mode speed limit and the joint-6 wrap
      (the planner refused 360 degrees) measured again on the real controller.
- [ ] SimArm's closed-loop Jacobian finish: gone on hardware; accuracy comes
      from the calibration and the controller's 0.02 mm repeatability.
- [ ] Drive tuning of the Isaac asset: irrelevant on hardware; the sim-only
      cycle times (6.9 s doubled) are unvalidated until section I step 5.
- [ ] Automatic error recovery: the policy switch of section D is in and
      off for the real backends; the e-stop chain tested.
- [ ] Phones as rigid boxes on a flat table under ideal light: the lots show
      cables, cases, cracked glass, the seam and real glare; record what the
      detector and the cup do with each.
- [ ] Local Viam with no auth on localhost: add API keys before the cell's
      PC is on any network beyond the controller's own subnet.

## Who and what the owner must provide

The arm, control box and power; the second NIC and a static address on the
controller's subnet; the base plate and bolts; the person at the e-stop for
every run in sections C to I; the answers to PLAN-v2's open questions 2
(unknown-bin size) and 3 (D435 frame rate) before the acceptance tests.
