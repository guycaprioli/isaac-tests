# SDK or Viam for the arm: decision memo (PLAN-v2 area 4 step 4, 2026-12-18)

The sorting loop (`cell/sorting.py`) is written against `cell/arm.py`, the xArm SDK's shape,
and runs unchanged on three backends: `RealArm` (xarm-python-sdk 1.18.16 straight to the
controller), `ViamArm` (gRPC to viam-server and the `viam:ufactory` module), and the Isaac
mirrors of both (`MirrorArm`, `ViamMirrorArm`), which let the controller move while Isaac
supplies physics, cup and cameras. Every number below was measured against UFACTORY's 850
controller simulator (firmware v2.4.0) in Docker; the sources are results/phase-2-sorting.md,
results/viam.md, results/area-4-motion.md and results/area-5-viam.md.

## What each path measured

| | SDK (mode 0, the controller plans) | Viam (module streams servo targets, mode 1) |
|---|---|---|
| Cycle, same 8-phone pile, controller moving | 12.7 s (`logs/mirror-v1.log`) | 13.2 s lines planned, transits capped 40 deg/s; 11.9 s at cap 60; 14.1 s everything planned; 30.0 s with direct mode-0 transits (`mirror-v2*.log`) |
| Cycle, Isaac alone, ground truth | 11.7 s at the default speeds, 32 of 32; 6.9 s at twice the speeds, 23 of 24 (`logs/sort-bench-truth-fixed.log`, `logs/sort-bench-fast.log`) | not applicable (Isaac is the physics, not the motion) |
| Speed sweep (step 1, `logs/speed-v1.log`) | 112 of 112 picks at every setting from 60 to 150 deg/s transits, 150 to 400 mm/s lines, 80 to 150 mm/s approach: no controller error, set-down fault, drop or fling; the controller's motion 11.8 s a pick at the defaults, 9.0 s at 150 deg/s, 6.9 s with the approach at 150 mm/s (`SortSettings.swept()`); nothing broke inside the SDK's caps | servo-mode transits trip C60 ("linear speed exceeds limit in ServoJ mode") above 60 deg/s: 70 once in 12, 80 and up as a rule; flange speed 1000 to 1200 mm/s as sampled |
| Blended approach (step 2) | the controller runs a `radius` line into the next command: the descend 1.95 to 0.93 s (`logs/blend-probe-v1.log`); in the loop 12.1 to 11.2 s a cycle, 10.1 s with the fast lift, 8 of 8 with the same landings and seals (`sort-bench-step2-*.log`) | the motion service plans lines; no `radius` in the Viam arm API, a blend would be a planned multi-waypoint move (not measured) |
| Straight-line accuracy | the controller's own line; the Isaac model follows within 1.8 to 3.1 mm, 0.13 to 0.20 deg (the asset's kinematics, not the controller's) | linear constraint 2 mm / 2 deg: 0.0 mm off the line at 20 Hz sampling, lands within 0.2 to 0.4 mm; unconstrained module moves bow 3.3 mm over 130 mm, 19.6 mm over 300 mm |
| Failure modes seen | wait timeouts (code 100) when a 74 deg transit did not settle in 3 s at 120 deg/s; the set-down fault (a loop bug, fixed); error 23 on a line through the base (expected) | C60 above the cap; the module's own error recovery loops on the simulator (5 s servo-enable timeout per round, a move that never returns); the first one or two transits after a fresh viam-server fail at once (code 1) while the module re-enables; the planner refuses joint 6 at exactly 360 deg |
| Planning and obstacles | none: joint-space transits arc round the base, the reach map and `cell/geometry` are ours, nothing avoids a bin or the station box | motion service with the tables, 22 frame pipes and the cup capsule declared (`ViamArm.world_state`): routes round a 180 mm block (2.06 s vs 1.44 s free), refuses a constrained line through an obstacle in 50 ms; planning each transit costs about 0.9 s a cycle |
| Tool and cell geometry | TCP offset in the controller (`set_tcp_offset`), tool mass as `set_tcp_load`; the cell exists only in our code | the `cup` frame child of the arm (15 x 200 mm capsule) and the world state; `get_pose("cup", "world")` is the TCP |
| Error handling | the controller's codes come back on every call; `SortSettings.auto_recover` ANDed with `Arm.auto_recover_allowed` (False on RealArm): the loop stops and leaves the error standing for a person; nothing clears it unattended | the module clears controller errors itself in `checkReadyState` and re-enables, so a real arm driven through Viam recovers without a person unless that is changed; `ViamArm.recover` cancels a hung move's future |
| Inverse kinematics | `get_inverse_kinematics` from the controller (the IK oracle every plan, reach and calibration script uses) | none in the Viam arm API; direct mode-0 moves need the SDK oracle anyway |
| What runs where | one Python process on the cell PC, TCP 502 and 30002 to the controller | the loop process -> viam-server (localhost 8080, gRPC) -> `viam:ufactory` module (Go) -> controller; cameras -> realsense module -> viam-server |

## What each costs to operate

| | SDK | Viam |
|---|---|---|
| Processes | the loop | the loop, viam-server, the arm module, the camera module(s), the vision module (`~/env_gputest`), on hardware the realsense module; `viam/run.sh` cold start 7.3 s, `status.py` to see them ready |
| To build or patch | pip package | the arm module from source (Go 1.27 in `~/viam/go`, no binary release for a local config) plus `viam/ufactory-module-sim.patch` re-applied at each module upgrade (simulator only, off in `cell-local-real.json`); the realsense module from source in Viam's jammy container (2.5 min with the conan cache) |
| Versions to pin | xarm-python-sdk 1.18.16 | viam-server 1.0.0, module v1.1.38, realsense 0.23.0, viam-sdk 0.86.1 in three venvs (`viam/VERSIONS.md`) |
| Config | none beyond the IP | JSON per cell variant (`viam/cell-local*.json`); API keys before the PC is on any network beyond the controller's subnet |
| When the network is down | the PC to controller link is the only one; a lost link mid-move is a controller matter either way | the same link, plus localhost gRPC; viam-server runs without the cloud (no account here) |
| What it gives the rest of the cell | nothing beyond the arm | the cameras (realsense module, verified), the detector as a vision service, local data capture (15.8 MB/h colour), one API for a second machine or a fleet later |

## What the real controller will change

- The simulator never answers the servo-enable register (0x0B); the real 850 does, so the
  module's 5 s timeout per mode switch and per start disappears. Direct mode-0 transits through
  Viam (120 deg/s with no C60) then cost the module's set-up round trips instead of 5 s; that
  is the one measurement (arm-day section G) that could make the Viam path as fast as the SDK's.
- C60 is the controller's servo-mode Cartesian limit, consistent with the SDK's 1000 mm/s TCP
  cap, so the 60 deg/s servo cap is expected to hold on the real arm; the SDK path never meets
  it because the controller plans.
- The first days run in reduced mode (200 mm/s, 60 deg/s, arm-day section D): neither path's
  top speed matters until the acceptance tests pass. Acceleration limits follow from the tool
  mass (area 8), which the owner names.
- `check_joint_limit=False` (a simulator quirk) goes; the module's recovery behaviour and the
  "paused controller never answers `set_tcp_offset`" case (`MirrorArm.connect`) are re-tested.
- Every sim-only cycle time (the 6.9 s doubled run, the sweep) is unvalidated until arm-day
  section I step 5; the controller's own times (`ctrl_s` in the sweep) are the better guide.

## Recommendation

**First real runs: the SDK path (`RealArm`) for motion; Viam for cameras, vision and data.**
The controller plans every move (no servo cap, no streaming to keep inside the Cartesian
limit), the error policy stops the loop and leaves the error for a person (the module would
clear it), there is one process between the loop and the arm, the arm-day checklist is written
for it, and the numbers that matter (12.7 s a cycle with the controller moving, 32 of 32 on
the bench, the sweep below) were produced by the controller itself. Viam already earns its
place on the camera side (the realsense module, the drop-in sim module, the data manager) and
stays running on the vision config.

**Production: decide after arm day, by two measurements.** (1) The cost of a mode switch on the
real controller: under about 0.3 s makes direct mode-0 transits through Viam viable and the
Viam path's cycle equal to the SDK's within noise; over about 1 s keeps the servo cap and a
cycle 1 to 2 s slower (11.9 against 12.7 s was the cap-60 run on a single pile; the SDK mirror
at the swept speeds is the comparison to beat). (2) Whether the module's self-recovery can be
turned off or made to stop, so the error policy is ours again. If both go Viam's way, move the
arm behind Viam when the cell gains obstacles the loop must plan round (the station box, bins
on the table) or a second machine, since obstacle planning and the fleet view are what Viam
adds and the SDK path will never have. If either fails, keep motion on the SDK and Viam on the
cameras for good; the loop's contract makes the swap a one-line backend change either way.

Conditions that flip the recommendation now, before arm day: a cell layout in which a transit
must pass an obstacle (the SDK path has no planner); a requirement to run the loop from a
second machine (gRPC is there, the SDK's TCP is not meant to be shared); or the real
controller refusing the SDK's blended lines or mode-0 moves at the swept speeds while the
module's streaming passes (not expected, the opposite was measured here).

## Adapter contract (issue #74, 2026-12-20)

`RealArm`, `ViamArm` and the mirror's `_ViamShim` answer motion calls the same way. A relative
`set_position` treats an omitted field as a zero delta and adds a given one to the current value
once (before the fix the two Viam adapters added the current pose twice: z=-5 from
[400, 20, 100, 180, 0, 10] went to [800, 40, 95, 360, 0, 20]); an absolute call keeps omitted
fields where they are. A NaN, inf, None-in-a-list or wrongly shaped request is refused with
`CODE_PARAM_ERROR` before the current pose or angles are read and before anything is sent; the
resolved absolute target is then range-checked (`CODE_TCP_LIMIT`, `CODE_JOINT_LIMIT`) before
dispatch. `RealArm` still sends the relative request as asked once it has passed. An explicit
`False` from `MotionClient.move` (viam-sdk 0.86.1 returns `response.success`) is a failure,
`CODE_HAS_ERROR` on `ViamArm` and `error_code` on the shim; `None` (the arm API's moves) is
success. The helpers are `cell.arm.resolve_pose_target`, `resolve_joint_target` and
`check_joint_request`; the cases are in `tests/test_arm_adapters_relative.py`
(results/area-5-adapter-contract.md). Relative moves through Viam are checked with mocked clients
only; no caller in the repo uses them. Motion through Viam stays opt-in: nothing selects
`ViamArm` or `ViamMirrorArm` except scripts that construct one by name, and live obstacles stay off
by default; the camera and data role needs neither.
