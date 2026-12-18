# Control stack: Viam

Moved from RESULTS.md on 2026-12-18 (PLAN-v2 area 10 step 2); text unchanged except one added heading (the module build and ViamArm bullets sat under the detector-v1 section).

## Control stack: Viam, first pass (viam-v1.py, ~/viam)

- viam-server 1.0.0 (the stable x86_64 AppImage) runs as the user from a
  hand-written local config with no Viam account: `~/viam/config/cell-local.json`,
  started with `-config ... -no-tls`, serving gRPC on 127.0.0.1:8080. The
  Python SDK (viam-sdk 0.86.1 in `~/env_viam`) connects to it insecurely
  with no auth section and lists its resources.
- The UFACTORY arm driver is the registry module `viam:ufactory`
  (github.com/viam-modules/viam-ufactory-xarm, Go, v1.1.38), with models
  xArm6, xArm7, lite6 and xArm850, plus gripper, vacuum_gripper and
  ft_sensor; attributes host, port 502, speed_degs_per_sec (0.25-180),
  acceleration_degs_per_sec_per_sec (up to 1145), collision_sensitivity,
  and do_command for set_speed, set_acceleration, clear_error, get_state,
  get_error and manual mode; it reads mode and state from report port
  30002 and move telemetry from 30000 (firmware 2.1.0+), both of which the
  Docker controller exposes.
- A machine running from a local config does not fetch registry modules:
  viam-server logs "expected ExePath to be absolute path, got ''" and the
  arm stays in "model viam:ufactory:xArm850 not registered". The module
  has no prebuilt GitHub release, so it must be built from source (Go
  1.26+; a user-space Go 1.27.5 is in `~/viam/go`, the source in
  `~/viam/src/viam-ufactory-xarm`) and declared as a local module with
  `executable_path`. The build is the next step.
- Where Viam fits: a machine-level API (arm, camera, vision, motion
  service with planning and collision geometry) in front of the same
  controller the SDK talks to. Our `cell/arm.py` contract maps onto the
  Viam arm API directly (joint and pose moves, stop, is_moving,
  do_command for the vacuum and errors), so a `ViamArm` backend is a
  small file once the module runs.


### The ufactory module built from source, and ViamArm (viam-v2.py, cell/arm_viam.py)
- Module built from source (`go build`, 109 MB binary) and declared as a
  local module: viam-server loads it, detects device type 12 (the 850)
  on the Docker controller and constructs the arm with its xArm850
  kinematics. Through the Viam Python SDK: get_joint_positions 0.6 ms,
  get_end_position 0.8 ms, joints identical to the xArm SDK's reading
  (0.00 deg); Viam reports the flange pose while the SDK reports the TCP
  with the 200 mm tool offset still set in the controller (z 450 vs 250).
- One simulator quirk: the Docker controller never answers the
  servo-enable register 0x0B (a raw SDK `motion_en` waits out a 15 s
  timeout too; the SDK wrapper only skips the call because the arm
  already reports ready). The module sends it on every setup, waits 5 s,
  and then refuses to move ("clear the error status"). A 12-line patch
  (viam/ufactory-module-sim.patch, behind an environment flag) logs the
  timeout and carries on; with it, a joint move through Viam (+20 deg J1,
  +15 deg J4) lands within 0.06 deg of the target, the SDK sees the same
  angles, the return move takes 0.43 s, and do_command get_state answers.
  The first move after a module start pays the 5 s timeout once.
- What Viam adds over the bare SDK: a typed network API for the arm (and
  the same for cameras and vision models), a motion service with
  kinematics and collision geometry for the 850 built in, logging,
  and fleet tools once a cloud account exists; the CLI and registry need
  that login. What it costs: one more process and protocol between us
  and the controller, mode 1 servo streaming (the module paces the
  trajectory itself) instead of the controller's planner, and simulator
  quirks like the one above.
- `cell/arm_viam.py`: ViamArm, the arm contract over the Viam SDK (own
  event loop in a thread, mm and degrees, xArm roll-pitch-yaw converted to
  Viam's orientation vector exactly: round trips to 1e-6 deg, and the TCP
  pose read through Viam matches the SDK's within 0.2 mm and 0.0 deg once
  the 200 mm tool offset is applied, Viam reporting the flange). Against
  the Docker 850 (viam-v2.py): joint move 15 deg in 0.27 s landing within
  0.1 deg; TCP move of 60 mm with the tool down in 0.55 s landing within
  0.2 mm, SDK agreeing; move_to_pose_mm from the shared contract works;
  vacuum and error commands answer; medians: joint read 1.5 ms, pose read
  1.1 ms, do_command 1.0 ms. Two Viam-side requirements found on the way:
  the arm component needs a `frame` entry for move_to_position to plan
  (else "not found in robot frame system"), and the planner refuses joint 6
  at exactly 360 deg (the simulator had it there), so the loop's
  nearest_branch unwrapping matters here too.


### The sorting loop through Viam (cell/arm_mirror_viam.py, mirror-v2.py)
- ViamMirrorArm: the Isaac mirror with the xArm SDK object swapped for a
  shim over ViamArm. Commands go gRPC -> viam-server -> ufactory module ->
  controller; moves are submitted on the SDK's event loop so the mirror
  keeps stepping and polling the controller's joints through Viam while
  the arm moves. Joint-space transits become Viam move_to_position (the
  module's own IK, joint-interpolated); straight lines are not in the
  Viam arm API (that is the motion service, not yet used), so approach
  and retreat moves are joint-interpolated too, over at most 150 mm.
- Mirror fidelity through Viam: Isaac lands 1.8 to 3.1 mm and 0.13 to
  0.20 deg from where the controller reports the tool, real-time factor
  1.2 while mirroring.
- Pass 1, 3 of 8: controller error C60 "linear speed exceeds limit in
  ServoJ mode" on the long transits at 60 deg/s. The module streams servo
  targets (mode 1) at the joint speed asked for and the controller trusts
  it; at 0.7 m reach that is over the Cartesian limit the controller's own
  planner (mode 0, the SDK path) would have respected. Reproduced without
  Isaac: 60 deg/s trips it on some transits, 30 deg/s on none. After the
  error the module's recovery loops on the simulator (re-enable, 5 s
  servo-enable timeout each round) and the move never returns. Fixes:
  transits through Viam capped at 40 deg/s, and a hung move's future is
  cancelled on recover().
- Pass 2, 6 of 8 with no controller errors: the two misses were arrived
  moves 1.04 mm from target that the mirror's 1 mm settle check turned
  into timeouts (the module's kinematic model lands 1 to 2 mm from the
  controller's own figure). Settle tolerance 3 mm for the Viam mirror.
- Pass 3: 8 of 8, 14.0 s per cycle (10.2 to 18.5), 257 phones/hour wall
  clock against 12.7 s and 8 of 8 for the SDK mirror. The gap is the
  40 deg/s cap and the one-time 5 s servo-enable timeout at module start.
- Reading: Viam carries the whole loop against the same controller, with
  the arm contract unchanged above it. Its servo-streaming motion needs
  either a speed cap or the motion service's planning in front of it to
  stay inside the controller's Cartesian limits, where the SDK's mode 0
  moves get that from the controller for free.

### Cameras through Viam (viam/sim_camera, viam-cam-pub-v1.py, viam-cam-v1.py)
- Isaac cannot live inside a Viam module process, so an Isaac script renders
  cam1 and a wrist-height camera and publishes colour PNG, 16-bit depth and
  intrinsics plus pose to `~/viam/exchange/<camera>/` with atomic renames;
  a Python Viam module (`isaac:camera:sim`) serves them as a standard camera
  component. viam-server loads it next to the arm from
  viam/cell-local-cameras.json.
- Through the SDK: a 1280x720 colour frame in 2 ms, colour plus depth in
  15 to 29 ms, a 230k-point cloud (every second pixel, 2.8 MB PCD) in 18 to
  24 ms; frames 0.25 s old at a 5 Hz publish rate (render plus write
  144 ms per round for both cameras, so up to about 7 Hz).
- Geometry check: the point clouds put back into the world through the
  published camera pose give the table at z +0.6 mm (cam1, 97% of points,
  sd 0.5 mm) and +1.0 mm (wrist, sd 0.1 mm), the millimetre rounding of the
  depth image, with the phones as 5.8k (overhead) and 85k (wrist) points 6
  to 44 mm up. So Viam's vision services (detections-to-segments,
  obstacles_pointcloud, an ML detector on the colour frame) can be run on
  the simulated cell with the same calls the RealSense module answers.
- Two SDK notes: the Python client has get_images only (no get_image), and
  the module's depth goes out as image/vnd.viam.dep ("DEPTHMAP", two
  big-endian uint64 sizes, big-endian uint16 millimetres), which the probe
  decodes with the same layout; a Viam-side consumer has not yet confirmed
  that framing, so it is self-consistent rather than verified.

### The detector as a Viam vision service (viam/sim_vision, viam-vision-v1.py)
- The Phase 3 nano YOLO runs inside a Python Viam vision service
  (`isaac:vision:yolo`) that depends on a camera component, next to the
  arm and the two sim cameras in one viam-server. The publisher now also
  attaches the stage truth (per-phone pixel boxes, model, pose) to each
  frame so the service can be scored through the same API.
- cam1 (overhead, 8 phones): 8 detections in 34 ms median through Viam
  (87 ms the first call); 7 of 8 phones found at IoU 0.5, all 4 uncovered
  ones, 1 extra box; model right on 2 of the 7 (the identity weakness seen
  in the held-out evaluation, worse on this one layout). Object point
  clouds: 8 objects in 51 ms, about 5k points each; centroids 18 mm from
  the nearest truth phone on average, top heights 12 mm high: the per-box
  segmentation keeps neighbours' pixels, so this is a coarse 3D cue, not
  the millimetre geometry that `cell/perception_vision.py` gets from masks.
- wrist (0.30 m over the pile): 11 detections in 37 ms; 6 of 8 found, all
  uncovered ones, 5 extra boxes (the detector has seen few views this
  close); object point clouds 11 in 251 ms, 56k points each.
- Reading: Viam's camera and vision APIs carry the sim end to end (image,
  depth, detections, per-object point clouds at 30 to 50 ms per call),
  with the detector swapped in behind the vision interface where the
  mlmodel service or a registry YOLO module would sit on the real cell.
  Accuracy is the detector's and the per-box segmenter's, not the
  transport's; the loop keeps the mask-based geometry for picking.

### Viam motion service (viam-motion-v1.py)
- get_pose reports the flange in the world frame (the arm's `frame` entry
  in the config makes this work). Moves are flange poses; the tool-down
  flange sits 200 mm above the TCP.
- Straight lines: under a linear constraint (2 mm, 2 deg) a 130 mm descend
  and lift and a 300 mm lateral move stayed on the line to within the
  20 Hz sampling (0.0 mm) and landed within 0.2 to 0.4 mm, taking 0.67 s
  and 2.2 s at the 40 deg/s joint setting; the same moves unconstrained
  (the module's joint interpolation) bowed 3.3 mm over 130 mm and 19.6 mm
  over 300 mm and were faster (0.42 s, 1.44 s).
- Obstacles: a 0.6 x 0.05 x 0.5 m wall declared in the world state across
  the pile-to-zone path made the planner route round it: 7.1 s instead of
  3.7 s, the flange clearing the slab by 265 mm where the unconstrained
  path went straight through its volume. The planner knows the arm's own
  geometry, not the 200 mm tool, so tool clearance is ours to add (a tool
  geometry on the arm frame, or padding on the obstacles).
- Consequence for the loop: ViamArm.set_position now plans a straight line
  through the motion service by default and ViamMirrorArm uses it for
  approach, descend, lift, place and retreat; transits stay joint moves.
- Pass 4 (CORRECTED by the 2026-12-18 audit: the motion client was never attached in this run, every move was the module's own move_to_position; the 13.2 s is a module-move figure and the differences between passes 3, 4 and 5 are noise). The original text follows. Pass 4 of the Viam mirror sort (mirror-v2.log) with approach, descend,
  lift, place and retreat as straight lines through the motion service:
  8 of 8, 13.2 s per cycle (10.3 to 14.8), 274 phones/hour, against 14.0 s
  with joint-interpolated short moves; mirror fidelity unchanged (1.8 to
  3.1 mm, 0.2 deg). The SDK mirror's 12.7 s is now 0.5 s away, the rest
  being the 40 deg/s transit cap.

### The tool and the cell in Viam's planner (viam-motion-v2.py)
- A `cup` frame child of the arm at the TCP with a 15 mm x 200 mm capsule
  back to the flange; `get_pose("cup", "world")` reads the TCP exactly
  200 mm below the flange. `ViamArm.world_state()` declares both table
  tops (15 mm margin) and the 22 frame pipes as capsules.
- A 180 mm block under a 400 mm straight lateral path at hover height:
  the flange alone (350 mm up) clears it, the cup does not; the planner
  lifted the flange to 387 mm over the block (cup tip 187 against a 180
  top) and swung 43 mm sideways, in 2.06 s against 1.44 s for the free
  line. The same move under a linear constraint is refused outright:
  "collision between block and cup_origin", in 50 ms, which is the right
  answer for a line through an obstacle.
- With the tables declared, a straight descend to the 10 mm pick height
  plans and lands within 0.4 mm in 0.72 s; transits with the whole cell
  declared take the same time as before (1.3 to 3.7 s). The frame pipes
  are all beyond the arm's reach, so in practice the tables and whatever
  else sits on them are the obstacles that matter.
- Pass 5 (CORRECTED likewise: no transit in this run was planned, world_state() was never sent from the loop, the 0.9 s planning cost is noise). The original text follows. Pass 5 of the Viam mirror sort with every move planned (transits through
  the motion service with the tables, frame and cup declared): 8 of 8,
  14.1 s per cycle (10.3 to 18.5), 255 phones/hour, against 13.2 s with
  transits as the module's own joint moves. Planning each transit against
  24 obstacles costs about 0.9 s per cycle; `ViamArm.plan_transits`
  switches it off where speed matters more than clearance.

## Correction pending (2026-12-18, late): were the mirror-v2 passes 4 and 5 really planned?

The Area 5 agent found that the Viam Python SDK builds a client for a
resource type only if that type's package was imported before the robot
connected, and that `ViamArm._connect` imported the motion client after
connecting, inside a try/except that silently left `_motion` as None.
The standalone probes viam-motion-v1 and v2 imported the motion client at
the top of the file, so their measurements (straight lines within 0.4 mm,
planning round declared obstacles, the cup geometry) stand. The mirror-v2
passes 4 ("motion-service lines", 13.2 s) and 5 ("every move planned",
14.1 s) were run from mirror-v2.py, which does not import that package, so
their moves may have been the module's own joint interpolation, and the
cycle-time differences between passes 3, 4 and 5 may be noise rather than
the effect of planning. The fix is in `cell/arm_viam.py` (imports before
connect, a refresh fallback); the check is a five-line connect test with
the old code against a live server, then a rerun of mirror-v2 with
transits actually planned. Until that is done, treat the pass 4 and 5
claims about planning in the loop as unverified; the 8 of 8 results
themselves are unaffected.
