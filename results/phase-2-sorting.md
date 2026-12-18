# Phase 2: arm interface, SimArm, sorting runs, drive tuning and the SDK mirror

Moved from RESULTS.md on 2026-12-18 (PLAN-v2 area 10 step 2); text unchanged. Arm contract, SimArm, MirrorArm through the xArm SDK, the latency probe, drive tuning, sort-v3, sort-bench-v1 and the speed run.

## Phase 2 step 1: arm interface (cell/arm.py, cell/arm_real.py, cell/arm_fake.py)

- Built: `cell/arm.py` defines the abstract `Arm`, the subset of UFactory's
  `XArmAPI` the sorting program uses, with the SDK's names, argument order,
  defaults, units (mm, degrees, mm/s, deg/s) and return conventions (setters
  return an int code, 0 on success; getters return `(code, value)`). Methods:
  `connect`, `disconnect`, `connected`, `motion_enable`, `set_mode`,
  `set_state`, `get_state`, `get_err_warn_code`, `clean_error`,
  `emergency_stop`, `set_position`, `get_position`, `set_servo_angle`,
  `get_servo_angle`, `set_vacuum_gripper`, `get_vacuum_gripper`,
  `set_gripper_enable`, `set_gripper_position`, `get_gripper_position`. One
  addition the SDK lacks: `move_to_pose_mm(x, y, z, tool_down=True,
  yaw_deg=0, speed, wait=True)`, which fills roll/pitch for a tool pointing
  straight down. `is_radian` is accepted for signature compatibility and
  refused with code 12 (PARAM_ERROR) if set: the contract is degrees only.
  The module also carries the return codes, states and the 850's joint and
  TCP limits as constants so no other module needs the SDK.
- Backends: `RealArm(ip, dry_run=False)` is a pass-through to `XArmAPI`
  with unit and range checks in front (a bad call is refused with the SDK's
  own code before anything is sent) and `dry_run=True`, which logs each
  call on the logger `cell.arm_real` and runs it against an in-memory fake;
  the SDK is not imported in dry run. `FakeArm` keeps pose, joints, vacuum
  and gripper state in memory with no kinematics (a Cartesian move changes
  the pose, a joint move the angles), a distance-over-speed time model on a
  virtual clock (`advance(s)`; `realtime=True` sleeps instead), and the
  SDK's readiness rules: not connected -1, motors off / mode or state wrong
  9, error present 1 until `clean_error` then `motion_enable(True)` and
  `set_state(0)`, `emergency_stop` leaves state 4 with the arm where it was.
  Test hooks: `inject_error(code)`, `object_under_cup`, `calls`.
  `SimArm` (Isaac) is not written yet; it implements the same abstract class.
- SDK installed in `~/env_isaacsim`: xarm-python-sdk 1.18.16 (also pytest
  9.2.0). Signatures and docstrings were read from the installed package
  (`xarm/wrapper/xarm_api.py`, `xarm/x3/base.py`, `xarm/x3/code.py`,
  `xarm/core/config/x_config.py`).
- Pose convention: tool straight down is roll 180, pitch 0, any yaw (yaw turns
  the tool about the vertical; with the SDK's fixed-axis RPY,
  `Rz(yaw) Ry(0) Rx(180)` maps the tool z axis to -z for every yaw, checked
  numerically in the tests). Source: the SDK's initial pose
  `[201.5, 0, 140.5, pi, 0, 0]` in `x3/base.py` (all joints zero, flange
  down), the `set_position` docstring note that the xArm 5, whose tool can only
  point down, must use roll 180 and pitch 0, and its worked example
  `set_position(x=300, y=0, z=200, roll=180, pitch=0, yaw=0)`. To confirm on
  the real 850 by reading `get_position()` at the zero pose.
- 850 limits used for the range checks, from the SDK's `x_config` for device
  type 12: joints +-360, +-132, -242..3.5, +-360, +-124, +-360 deg; TCP x, y
  within +-1000 mm, z within -400..1300 mm; TCP speed up to 1000 mm/s, joint
  speed up to 4 rad/s (SDK caps; the 850's rated joint speed is 180 deg/s).
  SDK defaults when speed is omitted: 100 mm/s, 2000 mm/s^2, 20 deg/s,
  500 deg/s^2.
- Tests: `tests/test_arm.py`, 86 passed in 0.3 s
  (`source ~/env_isaacsim/bin/activate && python -m pytest tests/test_arm.py -q`).
  They run every contract case on both `FakeArm` and `RealArm(dry_run=True)`:
  signatures and defaults against the installed `XArmAPI`, bring-up sequence,
  not-connected and not-ready codes, mm/deg round trips, relative moves, the
  bad-call codes (-6 TCP limit, -7 joint limit, -8 speed out of range, 12
  param error), tool-down pose filling, vacuum states (-1, 0, 1 and the 41
  timeout), finger gripper, error-clear-re-enable sequence, emergency stop,
  the time model and wait timeout (100), dry-run logging, a pass-through to
  a real `XArmAPI` built with `do_not_open=True` (returns -1, nothing sent),
  and a pick-and-place sequence written only against the contract.
- Not done: nothing has run against a real controller; `RealArm` without
  `dry_run` is untested until the arm arrives.

## Phase 2 steps 2 to 4: simulator arm backend, perception stub, first pick

### cell/arm_sim.py (SimArm) and sim-arm-v1.py
- `SimArm` implements the `cell.arm.Arm` contract on the Isaac 850: it
  subclasses `FakeArm` for the controller bookkeeping and replaces motion and
  the vacuum gripper. Cartesian moves are straight lines in TCP space with a
  trapezoidal profile (speed, mvacc from the call), tracked every frame by the
  Jacobian IK with a 0.15 rad lead cap; joint moves interpolate joint targets;
  every move blocks until settled (1 mm, 0.3 deg) or times out (code 100).
- Frames: the model's link6 axes already follow the SDK convention (tool down
  = roll 180, pitch 0, x forward) and the SDK's flange face sits (51.5, 0,
  97.5) mm from link6's origin in link6's frame, measured at the all-zero pose
  (link6 at (150, 0, 238) mm against the SDK's flange (201.5, 0, 140.5)).
  These are constants; `calibrate_zero()` re-measures them (teleports the arm
  to zero, so only with nothing near it). The TCP is `tool_length` (0.20 m)
  along the tool from the flange face.
- Suction: an Isaac surface gripper on link6 with one attachment joint at the
  cup tip, forward axis along the tool, 20 mm grip distance, 40 N coaxial and
  20 N shear limits. Three things had to be right, found one at a time: the
  joint must exist before the timeline plays, must be excluded from the arm's
  articulation (`physics:excludeFromArticulation`), and must be left enabled
  for the plugin to drive; created after play it pinned the flange to the
  world and every move failed. `GripperStatus` is numeric (Open 0, Closing 1,
  Closed 2) and `get_gripped_objects` returns a nested list.
- Pick-and-place through the interface only (`move_to_pose_mm`,
  `set_vacuum_gripper`): a face-down phone tilted 6 deg on the pile was
  gripped at the face centre + 2 mm, lifted, carried to (0.35, -0.65) and
  released 1 mm from the target; every move settled within 0.8 mm and 0.1 deg.
  13.8 s of simulated time for the six moves at 60 to 250 mm/s, so about
  260 phones/hour at these conservative speeds before any tuning.
- The first attempt failed on a 12 deg tilted phone because the cup was aimed
  at the bounding-box top (the high corner), 18 mm above the face centre.


## Control stack step 2: MirrorArm, controller motion with Isaac physics (mirror-v1.py)

- `cell/arm_mirror.py`: every command goes to the UFACTORY controller through
  the SDK; Isaac follows. Getting the following right took six runs, each
  with a lesson worth keeping:
  1. The surface gripper's attachment joint must exist before the timeline
     plays, stay enabled and be excluded from the articulation; created
     after play it pinned the flange to the world.
  2. The controller refuses a straight-line (Cartesian) move whose path
     passes close to the base with error 23 (joint limit) and then refuses
     every command until `clean_error`. Transits now go in joint space
     through the controller's IK (`move_joint_space_to_pose_mm`), choosing
     the wrist branch nearest the current joints, and the loop recovers from
     controller errors. The straight-line error is kept in the test as a
     reminder.
  3. Isaac runs slower than real time (0.35 with three cameras rendering),
     so the controller's live angles cannot be copied straight in; the model
     lagged by up to 126 deg and then caught up violently. The mirror records
     (wall time, angles) and replays them at simulation pace, recording only
     motion, ramping each batch from the current pose, interpolating between
     samples and capping the target change at 1 deg per frame.
  4. The SDK's background report refreshes every 80 to 100 ms, which made
     18 deg target jumps; `get_servo_angle(is_real=True)` reads servo feedback
     the simulator leaves at zero. The mirror polls `get_servo_angle()` each
     step (0.1 ms against the Docker controller).
  5. Phones were still lost at lift-off in both the mirror and the sim-only
     arm: a frame-by-frame probe showed the cup bouncing (33 to 27 mm and up
     again) with the drives lagging their targets by 2.7 deg. The asset's
     drives are underdamped by a factor of hundreds; with the effort caps
     raised they rang after every target change and broke the cup's 20 N
     shear limit. `SimArm.tune_drives` sets damping to a tenth of stiffness;
     the same flat phone then lifts cleanly in both modes.
  6. A catch-up tolerance of 0.15 deg was never met (drive sag), so every
     move waited out a 30 s timeout: picks took 115 to 165 s. Now 0.4 deg or
     stop when the error plateaus.
- Result after fix 5 (with fix 6 still pending in that run): 6 of 8 picks
  placed within 0 to 3 mm of their zone centres, pile emptied; the two
  "failures" were the first transit refused with -7 by an unwrapped branch
  (fixed), after which the retry placed the phone anyway. At rest the model
  matches the controller's TCP within 4 to 6 mm and 0.4 deg; the mirror's
  real-time factor was 0.35 with three cameras.
- Reading: the mirror now works and reproduces the controller's behaviour,
  but every move costs the real-time ratio plus catch-up. It is the
  verification mode; the daily driver should be SimArm with the controller
  as IK oracle, and cameras rendered only for snapshots (CameraRig), which
  brings the sim close to real time. A pathway latency probe
  (mirror-latency-v1.py) measures each stage and a 30 Hz physics step.

### mirror-latency-v1.py (where the mirror's lag comes from)
- Measured with no cameras, Docker controller at 127.0.0.1:
  - One simulation step costs 8.8 ms of wall time for 16.7 ms of simulated
    time: Isaac runs at 1.5 times real time without rendering. The 0.35
    factor seen in the sorting runs was entirely the three 720p cameras
    (46 fps bare, 21 with one camera, 14 with two).
  - SDK poll (`get_servo_angle`) 0.04 ms; the controller starts moving 31 ms
    after `set_servo_angle` returns.
  - End to end on a 40 deg joint move at 60 deg/s: the controller passes the
    halfway point at 0.41 s, the replayed target at 0.42 s, the Isaac joint
    at 0.58 s; controller done at 0.76 s, Isaac done at 1.60 s.
  - With physics at 30 steps per second the factor is 3.45 and the drive
    still holds within 0.15 deg; the Isaac joint is done at 1.22 s.
- Reading: the pathway is not the problem; the drive is. With damping at a
  tenth of stiffness (the ringing fix) a 5 deg target step takes 66 frames
  (1.1 s simulated) to settle within 0.2 deg, so the model trails the
  controller by about 0.17 s and dawdles at the end of each move. The
  damping ratio needs tuning between "rings" (0.0004) and "crawls" (0.1).
  With cameras rendered only for snapshots the replay is unnecessary in
  principle (the sim is faster than the controller); it is kept because it
  also protects against stalls.

### Drive tuning (probe sweeps, 2026-12-17 night)
- The uf850 asset gives joint 1 a PhysX `jointFriction` of 9.6 (the other
  joints 0). With it, a 5 deg step on joint 1 peaks at 15 deg/s whatever the
  effort cap (1000, 5000 or 20000 N.m all the same) and settles in 59 frames.
  SimArm now zeroes joint friction on the model; the real arm's friction is
  its controller's business.
- Damping sweep (step responses, 0.2 deg settle band, friction zeroed):
  as shipped (damping/stiffness 0.0004) rings; 0.005 overshoots 1.5 deg on
  joints 1 and 2; 0.01 overshoots 0.9 deg; 0.02 overshoots 0.08 deg and
  settles a 5 deg step in 2 frames, a 60 deg step in 0.33 s, at the rated
  180 deg/s; 0.04 is clean but 40 % slower on small steps; 0.1 crawls (a
  5 deg step took 1.1 s, the lag seen in the mirror latency probe).
  SimArm uses 0.02.

### sort-v3.py (SimArm, controller as IK oracle, cameras on demand), first pass
- Run before the friction and damping fixes (damping still 0.1): 7 of 12
  picks placed within 0 to 2 mm at 16 to 19 s of simulated time each, about
  210 phones/hour, pile all but emptied. The joint-space transits through the
  controller's IK worked across the base; the failures were two wait
  timeouts on slow moves, one phone lost on a carry and one phone knocked
  out of the envelope. Rerun with the tuned drives pending.

### Sorting with tuned drives (sort-v3.py and mirror-v1.py, same 10- and 8-phone piles)
- SimArm with the controller as IK oracle, cameras rendered on demand: 7 of
  10 placed within 1 mm, 10.6 to 13.1 s of simulated time per cycle (about
  300 phones/hour at the conservative speeds), pile emptied. The three
  failures were one zone (echo): the straight-line descend there timed out,
  the Jacobian tracker could not follow from the wrist branch the oracle had
  chosen for the transit. Fix in progress: straight lines are now executed as
  joint interpolation between oracle-solved waypoints too.
- MirrorArm (controller moves, Isaac follows): 8 of 8 placed within 3 to
  4 mm, 11.7 to 14.6 s of wall time per cycle (274 phones/hour, the
  controller in real time), pile emptied; model within 2 mm and 0.13 deg of
  the controller at rest; the simulation's real-time factor 1.41 with the
  two cameras paused between snapshots. The mirror is now a faithful,
  real-time verification mode.

### sort-bench-v1.py, first pass (SimArm, oracle transits, before the waypoint fix)
- 4 random layouts x 8 phones, one Isaac session, 6.5 min wall: 27 of 35
  picks placed, every pile emptied, mean cycle 11.7 s simulated (9.5 to
  14.8), about 310 phones/hour at 250 mm/s transits and 80 mm/s approaches.
- 6 of the 8 failures are the same defect as sort-v3's: the straight-line
  set-down at some zones (bravo, delta, golf) timed out from the wrist branch
  the oracle chose for the transit; the other two were a phone pushed out of
  the envelope by an earlier miss. The oracle-waypoint straight lines are in
  the queued rerun.

### Sorting with the finished SimArm (sort-v3.py, sort-bench-v1.py, 2026-12-18 early)
- Three more defects fell on the way to this: the asset's wrist joints
  (stiffness 189 and 75 N.m/rad) sag 0.3 deg under the tool, so they get a
  2000 N.m/rad floor; the controller's kinematic model and the USD asset
  disagree by 2 to 3 mm at the TCP, so every oracle-solved line now ends
  with a few closed-loop Jacobian steps on Isaac's own TCP; and a slow
  retreat after release was counted as a failed pick although the phone was
  down (a run that read 0 of 32 had in fact emptied every pile).
- sort-v3 (10 phones): 10 of 10 placed 1 to 3 mm from their zone centres,
  12.0 s of simulated time per cycle (10.4 to 13.3), 301 phones/hour at
  250 mm/s transits and 80 mm/s approaches, pile emptied.
- Benchmark, 4 random piles x 8 phones: 29 of 34 picks placed, every pile
  emptied, 12.0 s per cycle (9.7 to 14.2), 300 phones/hour, 6.4 min wall
  for the lot (the sim runs above real time with cameras on demand). Three
  of the five failures are set-downs that touched the stack early because
  the phone hangs a few millimetres lower on the cup than assumed; the
  set-down height now uses the hang measured after the lift. The other two
  were phones pushed out of the envelope by those early touch-downs.
- The mirror (controller moving, Isaac following) and the sim-only arm with
  the controller as IK oracle now give the same result on the same piles:
  the oracle arm is the daily driver (fast, deterministic), the mirror the
  verification mode for controller timing and error behaviour.
- Benchmark after the hang-aware set-down (4 x 8 phones): 30 of 33 picks,
  every pile emptied, 11.9 s per cycle, 304 phones/hour, 6.3 min wall. The
  two primary failures are set-downs at the bravo and delta zones that
  stopped 44 to 48 mm short: the straight line to those poses crosses a
  wrist branch change and the fallback tracker cannot finish it. The loop
  now retries such a set-down with the tool turned half a turn (the same
  placement for a rectangle). The mirror reconfirmed 8 of 8 at 12.7 s.


### Speed: twice the settings (sort-bench-v1.py with FAST_MM_S etc., sort-bench-fast.log)
- Transit 500 mm/s and 5000 mm/s², approach 150 mm/s, joint transit 120 deg/s
  and 1100 deg/s² (the SDK caps joint acceleration at 1146): 23 of 24 picks
  over 3 layouts, 6.9 s per cycle (5.7 to 8.6), about 520 phones/hour against
  12 s and 300/hour at the old settings. All piles emptied. The one failure
  was a 74 deg joint transit that did not settle inside the 3 s wait (code
  100) and was retried later. 1200 deg/s² is refused with code -8, so the
  knobs are bounded by the SDK's own limits, as on the real arm.

