# Arm day: the UFACTORY 850 arrives

PLAN-v2 Area 6 stage 2 (steps 5 to 10) and Area 7 step 4, written
2026-12-18 while the arm is months away. Assumes docs/camera-day.md is done:
the cameras stream, the base position is marked on the table, the
table-frame calibration exists under `calib/`. Everything the sim measured
is quoted as the number to compare against; the real figure goes into
`results/area-6-arm.md` next to it. Tick each line as it is done.

Refreshed 2026-12-22 (issue #190) for the tool stack of results/area-3-tool-stack.md
(#168), frame v4, 18 pads, Viam retired and the owner's decisions of 2026-12-22
(PLAN.md decision rows of that date). Where a value is not known yet it says
"to measure on arm day"; nothing in this file is a guess. Gates before the first
real pick, each stated again where it applies: the F/T sensor zeroed and the
force guards on (section D), the software z floors (D), the real wrist view with
the vacuum gripper measured (E), and a real run that writes its records (I.2);
the real-cell runner they all go through is issue #189 and is not written yet.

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
      plugs; the F/T sensor and the UFACTORY camera stand that sit between the
      flange and the gripper (section E; both in the stack of
      results/area-3-tool-stack.md). Photograph the serial plates.
- [ ] Base position: the centre mark from camera day on the seam, within
      50 mm (`ARM_CENTRE_TOLERANCE`). With the vacuum gripper on the stack, a
      tool-horizontal stretch ends 26 mm short of the lower ring rail with the
      arm centred and 24 mm past it at 50 mm off (results/area-3-tool-stack.md
      section 3, 1.096 m rail); the loop never commands that pose and the
      +-1050 mm boundary of section D is what stops it, so centre the base
      carefully. Base x axis along the
      seam (+x); the pile side is +y, under cam1 at y = +0.457 m, and the
      drop side -y, under cam2 at y = -0.457 m.
- [ ] Mounting: the table top is 44 mm maple over the seam; the base must
      not flex. Through-bolt a steel plate under both table tops across the
      seam, or bolt to one top only if the seam gap is under 2 mm and the
      tops are level (camera-day step 1). Check with a level on the base
      flange after torquing; record the base height above the tabletop (the
      sim's base sits at z = 0; a 10 mm plate becomes a z offset in the
      base frame or in `cell/geometry.py` `ARM_BASE`).
- [ ] Clearance walk (frame v4, cell-decisions 31): with the arm still
      folded, confirm the columns are 48-3/4 in (1.238 m) tall, the camera
      pipe undersides 1.259 m and the D455 housing undersides at least 1.168 m
      above the tabletop (design 1.187 m); the camera-day measurement
      (docs/camera-day.md) is the number to use. The software ceiling is
      1.12 m (`DEFAULT_CEILING_Z_M`), so the housings are 67 mm above it at
      the design height and are within reach of a tool-up pose, which the
      ceiling refuses with code -920 (docs/frame-build-v4-2026-12-21.md).
- [ ] Control box on the floor or a shelf clear of the arm's sweep, the arm
      cable routed so no move can pinch it; the camera cables from camera
      day stay on the columns.

## B. Power, network, Studio

- [ ] E-stop chain: the control box e-stop wired and tested before the first
      enable (press it; the box's state LED must change). Who stands at it:
      the owner, hand on the button, for every run in sections C to I until
      the acceptance tests pass (PLAN.md, E-stop on arm day, 2026-12-22); the
      owner does nothing else, and a second person, not named yet, runs the
      steps at the PC. Nobody is at the table while the cell runs: the
      operator pauses the cell before reaching in (PLAN.md, People at the
      table, 2026-12-22). The only safety input wired is the control box
      e-stop; the loop reads error -9 or state 4 as an e-stop stop (PLAN.md,
      Safety inputs wired). The
      software stop is `emergency_stop()` in `cell/arm.py` (state 4 after it,
      arm stays where it was) and Ctrl-C in every script; the person at the
      button does not rely on either.
- [ ] Network: the controller's IP is on its label (UFACTORY ships on
      192.168.1.x). Put it on the machine's second NIC on that subnet with a
      static address; do not bridge it to the house network. `ping` it, then
      open UFACTORY Studio at `http://<ip>:18333` (the simulator served the
      same port). The SDK uses ports 502 and 30000 to 30003.
- [ ] Firmware: read it in Studio and record it. The simulator was v2.4.0.
      The F/T reader on the report port (200 Hz, section D) needs firmware
      2.7.101 or later (PLAN.md, F/T reading on the real arm, 2026-12-22): if
      the shipped version is older, say so to the owner before upgrading, and
      otherwise do not upgrade on the first day unless UFACTORY's notes say
      the shipped version has a known fault. Write the version in
      `results/area-6-arm.md`.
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
      (set by an earlier session; Viam's `cup` frame was one source, Viam is retired), so its FK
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
      ceiling is 1120 mm and the camera undersides 1187 mm by design, at least
      1168 mm, on frame v4, cell-decisions 31). The boundary bounds the TCP,
      so the controller must hold the full per-tool TCP offset (section E):
      with the offset left at the bare tool the tip ends 18.6 mm past the
      lower ring rail at +-1050 mm (cup, 64.6 mm short) or 50.1 mm past it
      (vacuum gripper at the old 95 mm estimate; results/area-3-tool-stack.md
      section 3). Then `set_reduced_mode(True)` (the boundary takes effect
      only on re-enabling the mode). The #107 read-back refuses to run if the
      controller reports a wider box or a wrong TCP offset.
- [ ] Test the boundary: a deliberate slow move (speed 30) toward (1100, 0,
      100) must stop with an error; clear it with `clean_error()`.
- [ ] No unguarded descents (PLAN.md, 2026-12-22; #146): before the first real
      pick or set-down the F/T sensor is zeroed with a plausibility check and
      the force guards are on; no descent runs with the guard off. Gates
      before the first pick: #124 (staleness of the F/T reading by sample
      counter, zero at start) and #134 (the F/T interface on the real arm). The
      reader is a thread on the controller's report port 30000 (200 Hz,
      firmware 2.7.101 or later), not polling over port 502, with the
      controller's own F/T collision detection (`set_ft_collision_detection`,
      5 to 200 N) set underneath as a backstop. To measure on arm day: the
      achieved sample rate, the backstop threshold, the zero drift and the
      stop latency of the descent at 80 mm/s (`SortSettings.slow`, #38).
- [ ] Software z floor per region (PLAN.md, 2026-12-22; #118): a floor each
      for the pile, the pads, the station and the reject area; a move below it
      is refused with its own stop code, like the ceiling's -920. Set the
      floors from the measured surfaces, the pad stack tops and the tool length
      in the cell profile (#184), and test each with one deliberate slow move
      toward it. It sits under the force guard and over the controller
      boundary above. To measure on arm day: the surface heights the floors
      come from.
- [ ] A held phone drops at an e-stop or power loss (PLAN.md, 2026-12-22):
      every loaded carry stays over the table outline, so the phone lands on
      the table. Check each carry path of the first pick against that. The
      software stop `emergency_stop()` assumes the vacuum holds; expect a
      phone on the table under the stop point. What the gripper really does
      with a held phone on power cut is a bench-day measurement.
- [ ] The error-recovery policy switch is in (results/area-6-hardware.md):
      `SortSettings.auto_recover` (default True) is ANDed with the backend's
      `Arm.auto_recover_allowed`, which is True on `FakeArm` and `SimArm`
      and False on `RealArm` (dry run included), on `ViamArm` (dormant, Viam is retired) unless built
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

- [ ] Fit the stack in this order, flange first (PLAN.md, Tool stack order,
      2026-12-22): F/T sensor (61.6 mm flange to flange, from the vendor STEP,
      results/area-3-tool-stack.md section 7; **to confirm with a caliper on
      the real sensor**), the camera stand's 3 mm plate, then the xArm Vacuum
      Gripper (126.5 mm from its mounting face to the cup lips of the five-cup
      pad, vendor STEP). Fit one DP-30 cup in the centre port and the four M5
      plugs in the outer ports (the five-cup fit lost its corner cups by
      overhang on 21 of 24 sim picks; the DP-15 cups lost phones in the lift, 8
      of 12 stacked or tilted picks). Vendor catalogue body 122.5 x 91.6 x
      75 mm (`cell/tools.py`); the STEP reads 75.0 x 131.5 x 91.6 mm. Mass
      610 g, -55 kPa rated.
- [ ] Measure the TCP. The modelled values are, with the F/T sensor and plate
      (64.6 mm) in front of the tool: **191.1 mm** on the five-cup vacuum
      gripper (`vacuum5`, 126.5 + 64.6) and **264.6 mm** for the sim's single
      cup (`cup30`: its 200 mm stalk + 64.6; a sim design, not the DP-30 in
      the gripper's centre port) (results/area-3-tool-stack.md section 3). The
      old 95 mm estimate is wrong by 96.1 mm on this stack. Measure the real
      distance flange to cup tip with the cup uncompressed and compressed, and
      verify by a touch-off (FMEA P11b): to measure on arm day.
      `set_tcp_offset([0, 0, z_tcp, 0, 0, 0])` with the full offset, and
      `set_tcp_load(mass_kg, cx, cy, cz)` with the payload the controller
      sees: gripper 610 g plus the F/T sensor (600 g published with its
      adapter, `FT_SENSOR_MASS_KG`, not yet added to any tool mass), the plate
      (about 40 g) and the D405 (58 g); the total and its centre are to
      measure on arm day. The Docker simulator kept a 200 mm TCP offset
      across sessions, so check `get_tcp_offset()` after a power cycle. Put
      the same number in the cell profile (#184, the real runner's only
      configuration), in `RealArm(tool_length_mm=...)` (the ceiling check
      reads the flange 96.1 mm low if it is left at 95) and in the sim's
      stack (`cell/tools.py`, `FT_SENSOR_HEIGHT_M`); the #107 read-back
      refuses a wrong offset.
- [ ] Vacuum feedback: `set_vacuum_gripper(True, wait=True)` then
      `get_vacuum_gripper()`; the simulator always answered -1 because it has
      no device. On the arm: 1 when a phone is held, 0 when not; the loop's
      "holding" test is this bit, and it alone confirms a grip, with no
      vacuum transducer (PLAN.md, Grip confirmation, 2026-12-22). Time from
      command to the held bit on a flat phone (the sim assumed under the 3 s
      timeout, code 41 past it). The carry acceleration cap that the weakest
      passing seal survives comes from bench B (#13) and goes into the cell
      profile; to measure on bench day.
- [ ] The cup's lip: hold a phone 50 mm off centre and read the tilt; that
      is the lip bending stiffness (the MuJoCo table says 1 N.m/rad gives
      4 degrees and 10 mm of sag on a 228 g phone at 33 mm off centre) and
      goes into `SimArm` as the hang model. The loop's set-down uses the
      hang the wrist camera measures after the lift (2 to 7 mm in the sim).
- [ ] Leak test on the lots: a camera bump, a curved back, a cracked screen,
      a case. Note which the DP-30 holds. If cases defeat it, the xArm
      Gripper G2 (`fingers`, 84 mm stroke, phones under 78 mm wide only,
      24 of 25 in the sim at 0.7 s more per cycle) is the fallback the loop
      already runs behind the same calls, as a lone-phone fallback only
      (PLAN.md, Grasp planner order); the BIO Gripper G2 with reversed
      fingers (`bio`, 20 N, 24 of 24, 1.1 s more) for cracked screens, whose
      sim model is the wrong shape (#167).
- [ ] The D405 on the UFACTORY camera stand (not the old 60 mm bracket): on
      the stand's tab, **51.5 mm** out along the flange's x, 9 mm across
      (-9 mm in y) and **83.9 mm** down the tool axis from the flange face
      (22.3 mm from the stand face plus the F/T sensor's 61.6 mm), 52.3 mm
      off the tool axis (`WRIST_CAMERA_OFFSET` = 0.0515, -0.009, 0.0223 m,
      stand CAD and datasheet, results/area-3-tool-stack.md section 1),
      looking along the tool. The image yaw (90 deg assumed) and whether the
      camera sits at -9 or +9 mm are assumptions that the hand-eye solve of
      section F settles. Cable along the arm with slack at every joint,
      checked through a full joint-6 turn. 640 x 480 in the config. The stand
      as drawn overlaps the vacuum gripper body by 5 to 7 mm
      (results/area-3-tool-stack.md section 7, sliding the plate 4 mm out on its
      slots leaves 1 to 3 mm): check it clears the body before it is tightened,
      or it does not mount at all; a spacer or a turned tool may be needed.
- [ ] Real wrist view, before any real pick (PLAN.md, Wrist view with the
      vacuum gripper, 2026-12-22): with the gripper fitted, look at the live
      wrist image at the loop hover (TCP 150 mm, camera about 257 mm over the
      table in the model) and record how much of the 120 px refine patch the
      gripper hides. The sim says 81.7 % of the patch and 31.6 % of the image
      (results/area-3-tool-stack.md section 4, wrist-view-v1); the measured
      figure is to measure on arm day. **The first real picks wait for this
      measurement.** If the view fails, the options are a bracket the body
      cannot shade (decided after the measurement, not before), or
      overhead-only first picks with their FMEA rows. The bench-day D405
      dark-glass step (#185) runs first.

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
      `get_position()`, capture the camera (through pyrealsense2, PLAN.md
      Frames path for the real loop), `detect_board` with the real K from `calib/`. Never use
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
      0.11 px rms, offset (60.4, 0.3, 0.0) mm against the mounted 60 mm (the
      old bracket, legacy pose). Accept under 2 mm and 0.2 degrees; the solved
      offset is compared with the stand pose of section E (51.5 mm out, -9 mm
      across, 83.9 mm down the tool axis from the flange face), and it also
      settles the assumed 90 degree image yaw and the sign of the 9 mm.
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
- [ ] Dropped: Viam: `viam/run.sh cell-local-real` with the arm's IP in the `arm850`
      stanza's `host` (today 127.0.0.1). The simulator patch flag
      `VIAM_XARM_TOLERATE_ENABLE_TIMEOUT` is not set in that config, so a
      silent servo-enable register is an error, as it should be. Re-test the
      module's error recovery against the real controller; measure whether
      the 60 deg/s servo-mode transit cap (C60 on the simulator at about 1000 to 1200 mm/s) still
      binds (Area 4 step 3).

## H. The under-view station box (Area 7 step 4)

- [ ] Build: 250 x 200 x 200 mm outer, 6 mm walls, open top, matte black
      inside; camera at the bottom with its lens 20 mm above the tabletop
      looking up (a RealSense D405 read through the same pyrealsense2 frames module as
      the other cameras, colour only; PLAN.md, Station camera, 2026-12-22; a
      third D405, serial in the cell profile #184);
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
   0.20 m tool (861 points, results/phase-1-cell.md). The stack's 191.1 mm TCP
   (section E) puts the flange 96 mm higher than the 95 mm estimate at the same
   table height, so the real figure with the vacuum gripper is to measure on
   arm day (or by re-running `reach-v2.py` with `STACK=stand`). The pile patch
   (0.36 m at (0, 0.457)), all 18 brand pads and the reject area, and the
   station hover must be inside: 12 outer pads at 0.70 m (azimuth 192 to
   348 degrees, two per brand, corners at 0.787 m) and 6 inner pads at 0.46 m
   (azimuths 188, 211, 234, 306, 329, 352 degrees, one per brand), each
   0.17 x 0.09 m with the long side radial (`pad_layout()` in
   `cell/geometry.py`, cell-decisions 30; the reject area is at the west end
   of the outer arc). Then slow moves
   (speed 100) to the four pile corners, each of the 18 pad centres and the
   reject area, and the station hover, and back to a park pose above the station.
2. First picks: one uncovered phone at `SortSettings` slow settings
   (approach 80 mm/s, transit 250 mm/s, joint 60 deg/s), then a flat pile.
   Acceptance: 20 of 20 on uncovered phones placed within 10 mm of the pad
   centre (the sim: 1 to 3 mm, the overhead saw 2 to 11 mm) before any
   speed is raised. The wrist's three handlers (nothing seen, moved more
   than 15 mm, covered) should fire as they did in the sim's sort-v5; log each.
   No real pick runs until a real run writes its records (PLAN.md, Records
   gate the first real pick, 2026-12-22): the run record on the real path
   (#140) and the model identity with one brand-threshold source (#137), a
   `<batch>-<seq>` id per pick with its frames, and an operator-entered phone
   count, so that phones in = correct + unknown + wrong + reject + operator
   items reconciles to zero. Also required first: the F/T sensor zeroed and the
   force guards on (section D), the software z floors (D) and the wrist view
   measured (E).
3. A presorted lot: dump one brand's lot (20 to 24 phones; 24 is the capacity of three pads of eight, owner 2026-12-20; overflow is a separate challenge; the single-brand lot is a lot size for this step only, not the pilot batch) and run it through the real-cell runner, which is issue #189 and is not written yet: this step cannot be run until it exists, and its command is to be written there (the sim's `sort-v5.py` does not run the real backends and is not the runner). The runner takes its configuration from the cell profile (#184) and the station. Acceptance: every phone on its
   brand's pad or in the unknown bin, none on a wrong pad; the count of
   correct-pad placements over phones in reported with a binomial 95 %
   interval (`picks_ok` is not the yardstick; CLAUDE.md, Working rules); the
   unknown fraction recorded per lot (the sim: 0 of 9 with the station, 3 of
   24 on the benchmark; the plan accepts fewer than 2 percent wrong among
   confident answers). The interim finish line (PLAN.md, 2026-12-22) is judged
   on batches of 40: at least 224 of 240 on the correct pad over a day's six
   batches and no batch under 34 of 40; arm day only reports against it.
   Cycle time: the finish line asks a median successful pick of at most 15 s
   wall and a batch of at most 25 min; the sim gave 12 to 14 s at the slow
   settings (the simulator's controller 12.1 to 12.9 s without the detour,
   14.0 with); the real figure is to measure on arm day.
4. The mixed lot: the held-out lot from camera day, never trained on, made
   up as a batch of 40 loose mixed phones (PLAN.md, Batch definition,
   2026-12-22), the pads emptied first. Sort it through the real-cell runner
   (#189); the count per pad against the written list is the number. Pass:
   zero on a wrong pad (the finish line allows at most 2 and is stricter for
   the commissioning lot), at least 34 of 40 on the correct pad, unknown at
   most 15 % (interim finish line, PLAN.md; PLAN-v2 open question 2 stands
   until the owner answers it), nothing left in the pile, no phone dropped off
   the table, transit drops at most 1 % of carries, and the count reconciles
   to zero. Operator items are recorded: the line allows at most 12 per day.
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
      `get_vacuum_gripper` is the real signal (and alone confirms a grip); seal on bumps, cases and
      cracked glass measured on the lots (section E).
- [ ] Dropped (Viam is retired, PLAN.md row "Viam retired"): the Viam module's
      simulator patch and its recovery re-test on hardware.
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
- [ ] Dropped (Viam is retired; viam-server never runs on the cell PC): local
      Viam with no auth on localhost.

## Who and what the owner must provide

The arm, control box and power; the second NIC and a static address on the
controller's subnet; the base plate and bolts; the owner at the e-stop and a
second person at the PC for every run in sections C to I; the answer to
PLAN-v2's open question 2 (unknown-bin size) before the acceptance tests,
for now the interim finish line's 15 %. Question 3 (frame rate) is decided:
the D455s stream 1280 x 720 depth aligned to colour at 30 fps (PLAN.md, D455
stream mode, 2026-12-22; the 15 fps fallback applies if the cameras share one
USB 3 controller, to confirm on bench day).
