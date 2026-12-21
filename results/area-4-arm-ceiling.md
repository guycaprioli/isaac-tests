# Area 4: the arm's z ceiling, layers 1 and 2 (issue #66)

Branch `issue-66-ceiling-software`. Layer 3 (the controller's own boundary, bench day, #76) is not part of this work
and issue #66 stays open for it.

## The owner decision
Issue #66 comment, 2026-12-20 15:00 UTC: three layers, in this order. (1) A software z limit in `cell/arm.py` and
`cell/arm_real.py` that refuses any target or planned transit above it before the command is sent. It gets a code of
its own and is never auto-recovered; today's `cell.link_watch` detection becomes a refusal. (2) The same height in the
sim and bench Viam motion configs, so Viam-planned paths respect it, with a transit check that shows a refused path.
(3) The controller's own boundary, set and probed on the bench day. The quad is not mounted until layer 3 is verified.
This work builds layers 1 and 2.

## The ceiling and its clearance
- Quad camera underside: **1.170 m** world z. That is the 1.20 m lens reference minus the 30 mm camera body
  (`cell.link_watch.CAMERA_BODY_M`), as in results/area-3-quad-ceiling.md. World z is the SDK base frame's z: the arm
  base sits on the tabletop at z = 0 (`cell/arm.py` module docstring; the Viam configs put `arm850` at the world origin).
- Clearance: **50 mm**, so the default ceiling is **1.120 m** (`cell.arm.DEFAULT_CEILING_Z_M`, from
  `QUAD_UNDERSIDE_Z_M - CEILING_CLEARANCE_M`). The 50 mm is a budget, not a measurement:
  - 20 mm for the quad's as-built height. The frame is not built yet (owner, 2026-12-19: frame in two weeks), and 1.17 m
    is a drawing figure.
  - 20 mm for the vacuum hose and cable dress over the wrist, which is in neither kinematic model.
  - 10 mm for kinematic model error. The Viam module's link boxes and the controller's model already land 1 to 2 mm
    apart (`ViamMirrorArm`'s settle tolerance note). The 2-degree joint-path sampling misses at most a fraction of a
    millimetre at the top (sagitta), and the controller tracks a joint move closely.
- What it costs the loop: nothing measured so far. The highest planned point of any link over two full detector-pipeline
  sorts is 0.903 m (results/area-3-quad-ceiling.md, high40 seed 100). That is **217 mm under 1.120 m**. All 11
  routine Viam targets below plan with the slab in place.
- One setting: `Arm.ceiling_z_m` (metres, world z) on every backend, changed with `arm.set_ceiling(z)`;
  `set_ceiling(None)` switches it off. It is on by default.

## Layer 1: the software wrapper
Where (commits c72bd78 and f5bde2a):
- **`cell/arm.py`** (the shared base `Arm`): `CODE_CEILING = -920`, plus the constants above. `check_ceiling_poses`
  checks the TCP z of a target or waypoint. When the backend knows its tool length (`tool_length_mm`, or `tool_length`
  in metres) it also checks the flange, which sits `tool_length` behind the TCP along the tool axis (`pose_heights_mm`,
  `tool_axis`). `check_ceiling_joints` checks the whole straight joint path when the backend has forward kinematics
  (`joint_path_top_mm`). A refusal returns -920 before anything is sent. It prints one line,
  `RESULT ceiling refused: <what> would take the <part> to z <z> mm, <d> mm above the <c> mm ceiling[ at <f>% of the joint path]; target [...]; code -920, nothing sent`,
  and adds a record to `arm.ceiling_refusals`. The base's `move_joint_space_to_pose_rpy_mm` checks the target pose before
  asking for IK.
- **FakeArm**: checks every resolved `set_position` target (absolute, relative, or with fields left out). Joint paths
  are checked through an optional `fk_fn` stub (tests).
- **SimArm** (and MirrorArm, which is a SimArm): every `set_position` target. Every `set_servo_angle` path is checked by
  forward kinematics on the stage's joints and the hull points of every link and the tool (`link_fk().path_max`, every
  2 degrees of the largest joint's travel). This is the `cell.link_watch` detection turned into a refusal. It runs after
  the existing `transit_checks`, so `SortSettings.ceiling_z_m` / `CeilingCheck` still log, count and (with
  `ceiling_raise`) raise as before. The oracle transit checks its target pose before the IK. MirrorArm resolves the
  target against the controller's pose and joints before forwarding to the controller. ViamMirrorArm's oracle transit
  also checks its target pose first.
- **RealArm** (`cell/arm_real.py`):
  - Poses: the absolute target is resolved before the SDK gets anything. Fields left out come from `get_position`, and
    a relative target is resolved once and reused by both checks.
  - Joint moves: on hardware the path is checked with the controller's own forward kinematics (SDK
    `get_forward_kinematics`, a read, every 5 degrees). It fails closed: when the FK does not answer, the move is
    refused (-920, "cannot be computed").
  - New `tool_length_mm` argument (the controller's TCP offset) for the flange check.
  - In a dry run the stand-in FakeArm's own ceiling is switched off, so a move is refused once, by the wrapper.
  - The transit helper checks the target pose before the IK.
- **ViamArm**: every resolved `set_position` target (TCP and flange, using `tool_length_mm`). Joint moves are not
  checked in layer 1 (no forward kinematics on this client); they are noted once.
- **`cell/motion_outcome.py`**: -920 is a **fault** named "ceiling refusal". A fault stops the run with
  `stop_reason` "fault: ceiling refusal (code -920, ...)". Auto-recovery only clears positive controller codes, so it
  never applies.
- **Coming down is always allowed.** The highest TCP point of a straight line is one of its ends, and the start is where
  the arm already is. So checking the target covers the line, and a move down from above the ceiling passes. Joint
  paths follow the same rule. A move is refused when its target is above the ceiling, or when the path rises above the
  ceiling higher than its start. A move that only brings an arm down from above (one a person jogged up there) is
  allowed, with a RESULT note.

Codes: -920 is free. The neighbours are cell.guarded's -901..-907 and cell.sorting's -911..-914 (read, not edited);
`motion_outcome.py` uses -999 internally.

### Tests (`tests/test_arm_ceiling.py`, 32)
CPU suite `~/env_mujoco/bin/python -m pytest -q tests`: **1035 passed, 25 skipped**. The base was 1005 / 23. The 30 new
tests run here. The two that need the Viam SDK skip here (and in CI) and pass in `~/env_viam`, where the two SimArm cases
skip because that venv has no pxr.
- Setting: the default is 1.17 − 0.05; `set_ceiling` refuses NaN, inf, strings and bools. The flange height follows the
  tool axis (down +L, up −L, horizontal 0). -920 is a fault that `check(auto_recover=True)` never recovers, and it is not
  one of the existing -9xx codes.
- FakeArm:
  - A target above is refused and the arm stays put; one RESULT line names the target and the ceiling.
  - Below passes. The boundary: 1120.0 mm passes, 1120.1 mm is refused (also at a 1.0 m ceiling).
  - `None` disables the check.
  - Relative and partial targets are resolved first, and moving down from above is allowed.
  - The pose helpers are refused before the IK is called.
  - The flange is checked when a tool length is known.
  - A joint path over the ceiling is refused although both ends are below it (stub FK, a hump to 1200 mm).
  - A joint move down from above is allowed; one that goes higher, or ends above, is not.
  - Without FK, joint moves pass with a single note.
- RealArm, dry run:
  - Refused targets send nothing: no `set_position` in `calls`, and the stand-in controller has not moved.
  - Below, boundary and disabled behave as on FakeArm. The stand-in's own ceiling is off.
  - Partial and relative targets are resolved with exactly one `get_position`; a fully given target needs no read.
  - Joint paths are checked through the stub FK (absolute and relative). Without FK there is one note.
- RealArm on the hardware path (stub controller):
  - The joint path uses the controller's FK; nothing is sent when it is refused.
  - When the FK does not answer, the move is refused; with the ceiling off it is sent.
  - A transit target above the ceiling is refused before the IK.
  - `tool_length_mm` adds the flange check.
- ViamArm (mocked transport):
  - A target above is refused before dispatch. Below, boundary and disabled behave as above. The flange is checked from
    `tool_length_mm`.
  - Joint moves pass with one note.
  - Layer 2: the WorldState carries the slab, its underside at the ceiling, and it follows `set_ceiling`, including
    `None`.
- SimArm: `joint_path_top_mm` on the synthetic chain from test_link_watch gives every link's highest point, including the
  top in the middle of a path. The refusal goes through the base check.
- The Viam configs: every config with `arm850` has the static `ceiling` frame with its underside at
  `DEFAULT_CEILING_Z_M` (test_every_arm_config_has_the_static_ceiling_at_the_default).
- Two existing tests changed, test-side only: in `tests/test_arm_adapters_relative.py` the TCP-envelope case
  (-6 above 1300 mm) switches the ceiling off, and the Viam mock helper stubs the two new checks.

### GPU check (`ceiling-sim-v1.py`, and scenario-v1 with the default ceiling)
Ran under `scripts/with-gpu-lock.sh --wait-max 21600 issue-66-ceiling`, 17:12 to 17:27 UTC, after the baseline
recording. 850 on the stage, SimArm with a 200 mm cup, ceiling left at its default 1.120 m.

`ceiling-sim-v1.py` (logs/ceiling-sim-v1.log): 10 of 11 probes as expected, 2 refusals.

| probe | code | moved | note |
|---|---|---|---|
| line to TCP (300, 0, 400) | 0 | 667.6 mm | runs |
| line to TCP (300, 0, 1130): TCP 10 mm over | **-920** | 0.0 mm, 0 ms | refused, nothing sent |
| line to TCP (300, 0, 1000) tool down: flange 1200 mm | **-920** | 0.0 mm, 0 ms | refused for the flange, 80 mm over |
| line to TCP (300, 0, 920) tool down: flange 1120.0 mm, the boundary | 100 | 485.7 mm | passed the check and was sent; the move then timed out at z 881.6 mm, 38 mm short (code 100, wait timeout, a soft code: the 850 near its reach at x 300, not the ceiling) |
| line back to (300, 0, 400) | 0 | 485.8 mm | runs |
| joint move to q_low [0,0,-60,0,60,0] | 0 | 126.2 deg | path top link3 898.1 mm |
| joint move to q_up [0,-10,-90,0,100,0] | 0 | 40.0 deg | path top on the stage: tool 1111.8 mm, **under** the ceiling (see below) |
| joint move to q_high [0,-20,-80,0,100,0] | 0 | 10.1 deg | path top 1110.2 mm |
| q_up again, link_watch detection at 1.17 m installed | 0 | 10.1 deg | marked NOT as expected: the probe expected a refusal; the detection agrees with the refusal check (0 of 1 transits cross 1.170 m, top 1.112 m) |
| q_up, ceiling None | 0 | 0.1 deg | runs |
| back to q_low from q_up | 0 | 39.9 deg | runs |

- The miss is in the probe, not the check. v1 read the controller's FK for q_up (1111.8 mm, rpy (0, 0, -180), tool
  up) as the flange, so it expected the cup near 1312 mm. But **the Docker controller's FK already carries a 200 mm
  tool**: at all joints zero it gives (150, 0, 38) mm, tool down, against the flange's (150, 0, 238) mm that
  `SimArm.SDK_ZERO_FLANGE_M` pins, while the SDK's `tcp_offset` attribute reads [0, 0, 0, 0, 0, 0] on the same
  connection (scratchpad fk_probe, re-run 18:10 UTC, read only). So 1111.8 mm is the cup, not the flange, and q_up
  never put anything over the ceiling. The stage agrees with the controller within about 2 mm wherever both were
  read: q_up TCP 1110.1 against 1111.8, q_low 813.6 against 815.9, [0,0,-100,0,10,0] 1073.8 against 1074.9 (v2 log).
  The refusal check and the detection agreed on every move.
- Cost of the joint-path check: 2.7 ms per 30-degree joint move (stage FK every 2 degrees).

`ceiling-sim-v2.py` (logs/ceiling-sim-v2.log, 18:04 UTC): 12 of 12 probes as expected, 2 refusals (the same two line
targets). It looked on the stage for an upright joint set over the ceiling and did not find one: the highest of five
candidates peaked at 1089.0 mm (tool, [0,0,-100,0,10,0]), so its "over the ceiling" probes ran, as the check should
let them. It did print the stage pose at q_up, TCP (515.4, 0.0, 1110.1) rpy (0.0, -0.2, -180.0), which is how the
200 mm in the controller's FK came to light.

`ceiling-sim-v3.py` (logs/ceiling-sim-v3.log): takes [0,0,-100,0,100,0] and [0,10,-120,0,110,0], whose controller FK
puts the cup at 1248.2 and 1281.8 mm. Ran 18:37 UTC under the GPU lock: **11 of 12 probes as expected, 5 refusals.**
- The stage puts the tool's highest point at 1253.3 mm and 1294.8 mm at those targets. After the move with the
  ceiling off, the TCP was at 1282.2 mm against the controller's 1281.8 mm. The tool's top sits a little above the
  TCP because the cup is tilted.
- **The joint move to [0,10,-120,0,110,0] is refused: -920, 0.0 mm and 0.0 deg of motion, 5 ms.** RESULT line: "set_servo_angle
  would take the tool to z 1294.8 mm, 174.8 mm above the 1120.0 mm ceiling at the target; ... code -920, nothing
  sent".
- With the link_watch detection at 1.17 m installed: the detection logs the crossing first ("transit 1 would take tool to
  1.316 m, 146 mm over the 1.170 m ceiling, at 83% of the path"), then the wrapper refuses (-920, no motion). Both
  layers see the same move.
- With the ceiling off (None) the move runs (912.5 mm of TCP travel, 59.8 deg), and the detection logs the crossing.
- **The miss: the move back down to q_low was refused** (-920, "would take the tool to z 1316.0 mm, 196.0 mm above
  ... at 17% of the joint path"). The arm stood with the tool top at 1294.8 mm. The straight joint path back to q_low
  climbs to 1316.0 mm (17% along it) before it comes down. Going up, the same path peaked at 83%. So this move does
  not only come down. It climbs 21 mm first, and the rule refuses any joint path that rises over its start. The
  probe's expectation ("only down") was wrong, but the result matters. An arm left over the ceiling cannot always come
  back with one straight joint move. Three ways that are allowed today: a straight line down (its highest point is
  where it starts, and the target is under the ceiling), a joint move that only lowers (for example j2 or j3 first,
  which do not raise the hump), or an operator switching the ceiling off. See the hand-over: whether to relax the rule
  for recovery moves is a decision, not a fix.
- Cost unchanged: 2.7 ms per 30-degree joint move.

Scenario heap_covered seed 100, default ceiling (`CEILING_Z_M=1.17 TAG=@arm-ceiling`;
logs/ceiling-arm-heap_covered-100.log, results/scenarios/heap_covered@arm-ceiling-100.json):
- **0 ceiling refusals.** The detection checked 105 planned joint transits against 1.170 m: 0 would cross. The highest
  planned point was link3 at 0.890 m (clean-up scan), 230 mm under the 1.120 m refusal ceiling.
- picks_ok 20/22, all 20 phones on pads, cycle 13.9 s, wall 7.4 min. Earlier runs of the same scenario and seed on
  older code also placed 20 of 20 (heap_covered-100.json: 20/23, cycle 14.4 s; heap_covered@a3off-100.json: 20/23,
  14.1 s). These are not an A/B (different code), only a sign that the default ceiling does not get in the loop's way.

## Layer 2: Viam
Versions (viam/VERSIONS.md, checked on agent1 2026-12-20):
- viam-server 1.0.0 (git 97e1c25)
- the ufactory module v1.1.38, built on `go.viam.com/rdk v1.12.0`
- viam-sdk 0.86.1

The motion service in that RDK supports both kinds of static obstacle. The installed source is
`~/viam/gopath/pkg/mod/go.viam.com/rdk@v1.12.0`:
- WorldState obstacles, passed with each `Move` (`motion.MoveReqFromProto` → `ObstaclesInWorldFrame`).
- Frame-system geometry. `motionplan/armplanning/context.go` splits the frame-system geometries into moving and static
  sets, and `NewConstraintChecker` tests the moving chain against the static ones as well as the obstacles.

There is no separate "workspace bound" in this version, so the bound is a slab, in both places:
- **WorldState** (`cell/arm_viam.py`): `ViamArm.ceiling_geometry()` is a 4 m × 4 m × 100 mm box with its underside at
  `ceiling_z_m` (label `ceiling`). It is added to the static obstacles that every planned move carries (the transits,
  and the straight lines under a linear constraint). It follows `set_ceiling`, and `None` removes it.
- **viam-server configs** (sim `viam/cell-local.json`, `cell-local-cameras.json`, `cell-local-capture.json`,
  `cell-local-vision.json`; bench `viam/cell-local-real.json`): a static `ceiling` component (`rdk:builtin:fake`
  generic, frame parent `world`, the same box, centre z 1170 mm, underside 1120 mm). Any motion-service plan on these
  configs, from any client, is bounded by it. A unit test keeps the configs and `DEFAULT_CEILING_Z_M` in step. The
  running copies under `~/viam/config/` were **not** changed; `viam/run.sh` reports the difference when one of them is
  started.

### The check: `viam-ceiling-v1.py` (plan only, nothing moves)
The script uses the builtin motion service's `DoCommand {"plan": <MoveRequest JSON>}`. In builtin.go, DoPlan "generates
and returns a Trajectory for a given motionpb.MoveRequest without executing it". It ran against the 850 on the Docker
controller simulator, planning from its current joints ([-53.6, 44.9, -232.1, 0, 83.0, 90.0], TCP z 150 mm).

It ran under `scripts/with-controller-lock.sh issue-66-ceiling`. Phase 1 used viam-server as found: 19 h up on
`~/viam/config/cell-local-vision.json`, no static ceiling, no client connected. Phase 2 restarted it on the branch's
`viam/cell-local.json` (static ceiling; 3/3 ready). It was then restarted on `~/viam/config/cell-local-vision.json` as
before (7/7 ready, 15:07 UTC). Logs: `logs/viam-ceiling-v1-noslab-config.log`, `logs/viam-ceiling-v1-slab-config.log`.

| goal (given to the planner as a flange pose; the numbers came from the controller's FK, see the note below) | no slab (phase 1) | slab in WorldState | static slab in config only | layer 1 on the same target (200 mm cup) |
|---|---|---|---|---|
| tool up, flange (513, 0, 1112), cup over the ceiling; joints [0, -10, -90, 0, 100, 0] | **planned** (2 waypoints, 60 ms) | **refused** in 7 ms: "fatal early collision: obstacle constraint: violation between ceiling and cup_origin geometries" | **refused**: "all IK solutions failed constraints ... robot constraint: violation between ceiling_origin and cup_origin geometries" | -920 (TCP 1312 mm) |
| high but under, flange (677, 0, 920) tilted up 20 deg; joints [0, -20, -80, 0, 100, 0] (cup tip about 1108 mm) | planned | planned | planned | 0 |
| flange over, (294, 0, 1248); joints [0, 0, -100, 0, 100, 0] | "zero IK solutions" (out of the module's model) | same | same | -920 (flange 1248 mm) |

Note on the goals (found after the run, in the GPU check below): the Docker controller's FK carries a 200 mm tool,
so the three "high" poses are where those joints put the **cup** on the controller, not the flange. The planner was
given them as flange poses, so they are 200 mm higher (along the tool) than those joints' real flange. That does not
change what the check shows: the planner's own model reached the tool-up and the high-under goals with no slab (it
planned them), refused the tool-up one with either slab because the cup collides with it, and still planned the one
under it. The 1248 mm goal was out of reach because it is 200 mm beyond what those joints reach with the flange.
The script's docstring and labels say "flange pose from the controller's FK, TCP offset 0"; read "pose" for that.

Routine targets, all **planned** with the slab: the pile hover (0, 457, 300), the eight pad hovers at TCP 300 mm on
their set-down yaw, the station hover (0, -330, 350), and a straight 150 mm descent under the linear constraint. That is
**11/11** with the WorldState slab on the no-slab config, and **22/22** on the slab config (WorldState slab, and config
slab alone). Plan times are 18 to 80 ms for the pads, about 2.0 s for the pile hover and 0.8 s for the station hover,
the same with or without the slab.

A first run used tool-down TCP targets at (300, 0, 850 / 900 / 950). The planner found all three unreachable even with
no slab, so they showed nothing (`logs/viam-ceiling-v1-*-run1.log`). The goals above come from the controller's own
forward kinematics (SDK `get_forward_kinematics`, a read).

The refusals happen at the goal: a goal state in collision has no plan. Between two legal states the planner routes
around the slab rather than refusing, which is the behaviour wanted. `mirror-v2.py` was not used, because it needs Isaac
and the GPU was taken. The plan-only check exercises the same motion service and the same WorldState that
`ViamArm._move_coro` sends.

## What is not covered
- **SDK-only real-arm moves.** On the real arm driven directly by `RealArm` (no Viam), layer 1 checks the TCP and the
  flange for poses, and the TCP and flange along joint paths by the controller's FK. The wrist body and the forearm in
  between are not checked there. The Viam slab (link boxes plus the cup) covers them only for motion-service plans, and
  layer 3 is the backstop.
- **Moves that bypass the motion service.** ViamArm joint moves (`move_to_joint_positions`) and jogs from the Viam app
  are checked by neither layer 1 (no FK on the client) nor layer 2. Only layer 3 holds them.
- A straight line that also turns the tool is checked at its two ends only. The loop's lines keep their orientation.
- FakeArm, and a RealArm dry run without a stub FK, do not check joint paths (one RESULT note per arm).
- **Recovery from over the ceiling.** A joint move from over the ceiling is allowed only if it never rises above its
  start. One straight joint move back to a routine pose can climb first (ceiling-sim-v3: 1294.8 mm to 1316.0 mm) and
  is then refused. Recovery is a straight line down, a lowering joint move, or the ceiling switched off by an
  operator.
- The flange check needs the tool length. RealArm defaults to 0 (TCP only) until a caller passes `tool_length_mm`. The
  UFACTORY F/T sensor sits between the flange and the tool and adds its own height to it.

## Hook for the sorting loop (not done here: `cell/sorting.py` is another session's, issue #98)
The arm's ceiling is on by default, so the loop is already protected and needs no change to be safe. A -920 from any
move goes through `cell.motion_outcome.check` as a fault and stops the run with "fault: ceiling refusal (code -920 ...)".
Two small edits for the coordinator:
1. A `SortSettings.arm_ceiling_z_m: Optional[float] = cell.arm.DEFAULT_CEILING_Z_M`, applied once at the start of
   `sort_pile` (and the clean-up pass) with `arm.set_ceiling(s.arm_ceiling_z_m)`, so a scenario can change the value or
   switch it off from the settings. Keep `ceiling_z_m` / `ceiling_raise` as the detection (link_watch) they are today.
2. Check that every arm-command result in sorting.py goes through `motion_outcome.check`. A move that compares
   `code < 0` by hand as a "refusal" would treat -920 as a retryable refusal. Only the classification was checked here
   (`tests/test_arm_ceiling.py::test_ceiling_code_is_a_fault_never_recovered`).

## What layer 3 (bench day, #76) still has to verify
- **Set the controller's boundary.** Use UFACTORY Studio's safety boundary (or the SDK reduced-mode TCP boundary,
  `set_reduced_tcp_boundary` / `set_fense_mode`) at the same z, following the manufacturer's procedure.
- **Probe each layer.** Probe above the limit with layers 1 and 2 switched off (`set_ceiling(None)`, no Viam), and check
  that the controller itself refuses. Then probe with each layer on in turn, and record the refusing layer and its code
  per probe.
- **Measure the real heights.** The quad underside as built, and the arm base's mount height against the tabletop (the
  configs assume base z = world z = 0). Also the hose and cable loop above the wrist, with the F/T sensor's height in the
  tool stack. Then re-derive the 50 mm clearance from these and set `RealArm(tool_length_mm=...)`.
- **Bench config.** Run `viam-ceiling-v1.py` once on `cell-local-real.json`; the slab is already in it.
- **The controller's active TCP offset.** Read it from the FK at all joints zero (flange (150, 0, 238) mm with none),
  not from the SDK's `tcp_offset` attribute: on the Docker controller the attribute reads 0 while the FK carries a
  200 mm tool. `RealArm` reads the controller's FK as the TCP and puts the flange `tool_length_mm` behind it, so
  `tool_length_mm` must equal the offset the controller has active, or the flange check is off by the difference.

## Hand-over
Done:
- **Layer 1.** Every arm wrapper (FakeArm, SimArm, MirrorArm, RealArm, ViamArm) refuses a target, a flange position or a
  joint path above `ceiling_z_m` with -920 before sending, and prints one RESULT line. The default is 1.120 m (quad
  underside 1.170 m minus a 50 mm budget); `None` disables it. The link_watch detection still works beside it.
- **Layer 2.** The slab is in every planned Viam move's WorldState and as a static frame in the sim and bench
  viam-server configs. A reachable tool-up goal that plans without it is refused by either slab, and the loop's 11
  routine targets plan with it (11/11, 22/22).
- **Tests.** 32 new tests (30 run in the CPU venv); suite 1035 passed, 25 skipped.

Not done:
- **Decision for the owner: recovery moves.** ceiling-sim-v3 shows that a straight joint move from over the
  ceiling back to a routine pose can be refused, because it climbs 21 mm before it comes down. Today's rule refuses
  any joint path that rises over its start. Either keep it and recover by a straight line down or a lowering joint
  move (my recommendation: the loop never goes there, so recovery is an operator's job anyway), or allow a small climb
  when the target is under the ceiling. The second needs its FMEA row first.
- The sorting.py hook is written up above for the coordinator.
- Layer 3, on the bench day.

GPU (v1): the line refusals work on the stage (TCP 10 mm over and flange 80 mm over, both -920 with 0 mm of
motion), the routine heap_covered run had 0 refusals (top 0.890 m, 230 mm under), and the joint-path check costs 2.7 ms
a move. The Docker controller's FK carries a 200 mm tool while the SDK's `tcp_offset` reads 0; with that read right the
stage and the controller agree within about 2 mm (see the GPU check and the layer 3 list).

GPU (v3): a joint move over the ceiling is refused on the stage (tool 1294.8 mm at the target, -920, no motion), with
the link_watch detection logging the same crossing beside it. With the ceiling off the move runs. The move back
down was refused because its path climbs first (above).

Next steps start at: the recovery-move decision above, then #76.
