# Results

Machine, environments and known issues are in CLAUDE.md. Scripts print
`RESULT ...` lines; full logs sit next to each script as `name.log`.

## 2026-12-17

### lite6_smoke.py
62.4 fps with a window (probably capped by the display).

### camera_load.py (headless, 1280x720 colour + depth per camera, copied to CPU each frame)

| cameras | fps  | GPU memory (MB) |
|---------|------|-----------------|
| 1       | 43.4 | 2147            |
| 2       | 27.7 | 2381            |
| 3       | 20.3 | 2680            |
| 4       | 16.0 | 2916            |
| 5       | 13.2 | 3151            |

About 270 MB of GPU memory per added camera. No Xid errors in dmesg afterwards.
CPU governor was on powersave.

### two_cams.py (v1)
- Overview camera at 1.6 m: a phone is about 85 px long.
- A bright spot hid the dark phone nearest the arm.
- Wrist camera saw the table but was tilted and upside down.

### two_cams-v2.py (even light, wrist camera aimed from the end link's start pose)
- Bright spot gone: all five phones visible in overview-v2.png under the dome light.
- Wrist camera the right way up (same "up" as the overview camera) but tilted:
  looking (0.24, 0.00, -0.97), about 14 degrees off straight down toward +X.
- Cause: the camera was aimed from the end link's pose before the simulation
  started. During the first 200 frames the arm settled under its joint drives:
  the end link moved from (0.118, 0, 0.162) m to about (0.130, 0, 0.171) m and
  pitched about 14 degrees, taking the camera with it.
- The end effector in the start pose sits over the near end of the dark phone,
  so part of that phone is under the arm in the overview. That is the arm's
  pose, not a lighting problem.

### two_cams-v3.py (wrist camera levelled after the arm settles)
- Lets the arm settle for 200 frames, reads the camera's real world pose from
  the renderer (camera_params annotator), works out the link's real pose from
  it, and sets a new camera transform that looks straight down. One correction
  pass was enough; the second pass measured 0.0 degrees residual.
- Wrist camera at (0.190, 0.000, 0.171) m looking (0.00, 0.00, -1.00).
  Depth range across the frame 0.158 to 0.166 m (phone top to table top), so
  the view is flat.
- wrist-v3.png shows the dark phone as a rectangle with edges parallel to the
  frame. The darker patch on it is the arm's own shadow under the dome light.
- USD does report the settled link pose after play (0.130, 0, 0.171 m), so
  reading the link transform after settling would also have worked. The
  renderer readout was kept because it is the ground truth for the picture.
- Note for the next step: the camera is bolted to the end link, so when the arm
  moves the camera tilts with the flange, as a real wrist camera would. Keeping
  it straight down then is a matter of commanding the flange to point down.

### two_cams-v4.py (arm moved so the wrist camera sits over a chosen phone)
- `PHONE=phone3` (default) picks the phone; the camera goal is 0.25 m above the
  table top over the phone's centre, looking straight down.
- Joints are found by a closed-loop damped-least-squares IK in the running sim:
  the physics Jacobian of link6 (world frame, linear rows then angular rows,
  checked by nudging each joint), the link pose from USD, and the link's
  settled orientation kept so the camera stays level.
- Result: camera at (0.300, 0.120, 0.255) m, 0.1 deg off straight down,
  0.1 mm from phone3's centre; depth 0.241 to 0.250 m across the frame.
  Joints (deg): 31.3, 9.2, 42.8, 75.5, -21.7, -157.8. Converged in 27 updates
  of 6 frames.
- Two things bit on the way:
  - The asset's joint drives are weak. Joint 4 turns at about 6 deg/s with
    its 32 N.m effort cap (the 180 deg/s velocity limit is never reached);
    raising the cap to 300 N.m gives a 57 deg step within a second. The
    drives need retuning to the real arm's spec when the 850 model goes in.
  - Integrating IK targets with slow joints winds the targets up (joint 4's
    target ran to its 360 deg limit) and the arm keeps moving after the pose
    is reached. Fix: a target may lead its joint by at most 0.05 rad, and the
    move counts as done only when every joint is within 0.6 deg of its target.
    Runs without that ended 4.6 and 12.4 deg off vertical.
- Headless the sim does about 50 frames/s with no cameras rendering.

## Phase 1: digital model and frame check

### cell-v1.py (tables and braced pipe frame)
- `cell/geometry.py` holds the dimensions from the build instructions in
  metres; `cell/build.py` builds the scene. Origin at the arm centre mark,
  tabletop z = 0, x along the seam. 22 pipes: 4 columns, 8 rails, 8 braces,
  2 camera pipes. Camera pipes rest on the top ring, axis at 1.719 m;
  D435 lens height assumed 1.640 m (underside 1.627 m, above the 1.50 m
  minimum). Renders: cell-v1-top/side/oblique/cam1/cam2/wrist.png.

### cell-v2.py (what the cameras see)
- D435 at 1.64 m: footprint 2.27 x 1.28 m, 0.56 px/mm. A 150 x 75 mm phone
  measured 86 x 42 px in the render (3612 px area); a phone at 45 degrees
  fits a 91 x 90 px box.
- D405 at 0.25 m: footprint 0.47 x 0.27 m, 2.70 px/mm, phone 405 x 202 px.
- Coverage of the 0.85 m reach disc on the table: 100 % seen by at least
  one D435, 27 % by both; the overlap band is 0.36 m wide across the seam
  (y from -0.18 to +0.18 m). Footprints reach x = +-1.14 m and y = +-1.10 m;
  the table edges are at +-1.22 m, so the table corners and the outer strips
  are unseen, and the arm cannot reach them anyway. One camera alone would
  need to be 2.18 m up to span the reach disc across the seam.
- Plan view with footprints and reach circles: cell-v2-coverage.png.
- Lesson: the Replicator instance segmentation only names prims that carry
  a semantic label (`isaacsim.core.experimental.utils.semantics.add_labels`,
  keyword `taxonomy`); unlabelled prims come back as UNLABELLED.

### cell-v3.py (UFactory 850 in the cell)
- The Isaac library's `uf850` asset loads cleanly: joints joint1..6, limits
  +-360, +-132, -242..3.5, +-360, +-124, +-360 deg and 180 deg/s, matching
  the vendor's published figures. Its ready pose puts the flange at
  (0.796, 0, 0.287) m with the tool axis 33.6 deg from vertical.
- Shipped drives are slow (joint 1 about 11 deg/s under its 200 N.m cap). With
  every effort cap raised to 1000 N.m and the shipped gains kept, a 57 deg
  step gives peak speeds of 171 to 180 deg/s and settles within 0.5 deg in
  0.3 to 1.2 s. The velocity limit now binds, as on the real arm; speed and
  acceleration realism will come from the motion profile in Phase 2, the
  drives only track it.
- `cell/ik.py` is the v4 IK as a module, plus `tool_down_rotation` (least
  rotation that points the flange z axis straight down) and a kinematic mode
  for sweeps. From the ready pose the camera reached (0.600, 0.000, 0.249) m,
  0.3 mm off, 0.1 deg off vertical, in 13 updates (6 s wall) with the lead
  band at 0.15 rad. Joints there: 0, -37.2, -60.1, 0, -22.9, 0 deg.
- The wrist camera transform is now set analytically from the tool-down
  rotation (offset 60 mm along world x from the flange), no levelling pass.

### tool-v1.py (vacuum cup against finger gripper, geometry only)
- 200 random piles of 6 to 12 phones in a 0.6 m patch, loose and mixed: about
  half the phones end up lying on another phone. Per pass (before any pick):
  - A suction cup of 20 / 30 / 40 mm can land on exposed flat top surface of
    99 / 97 / 93 % of all phones, and 100 % of the phones with nothing on top.
  - Fingers closing across the phone's width (86 mm stroke, 12 mm fingers,
    5 mm clearance) can close on 62 % of all phones, 96 % of the top ones.
    Across the length never: 150 mm against an 86 mm stroke.
  - A cased phone (about 82 mm) leaves 4 mm inside the stroke; bare phones
    are 70 to 78 mm.
- Vendor figures found: xArm Gripper G2 stroke 84 +-1 mm, 10 to 50 N,
  800 g, 5 kg payload; the original gripper 86 mm, 30 N, 802 g. xArm Vacuum
  Gripper: built-in pump, five cups, up to 5 kg, 610 g, 122.5 x 91.6 x 75 mm,
  -55 kPa. Cup diameters were not in the listings.
- Reading: suction wins for loose, mixed piles. It works face up or down,
  needs no side clearance, and handles any width. The stock vacuum gripper
  body is wide (five cups over about 120 x 90 mm); for picking one phone out
  of a pile a single cup of 20 to 30 mm on a short stalk, fed from that
  gripper or a separate pump, keeps the footprint small. Fingers would need a
  second strategy for every phone whose sides are blocked, and a stroke
  margin of 4 mm on cased phones is not comfortable. Not modelled: cup seal on
  camera bumps and curved edges, and how piles behave as phones are removed.
- Figure: tool-v1-layouts.png (green both, blue cup only, red neither).

### light-v1.py (even dome light against four LED bars on the lower ring)
- Setup: glossy phones (UsdPreviewSurface, roughness 0.12) and matte ones,
  the 850's wrist camera over a dark glossy phone at (0.60, 0), the four bars
  (600 x 40 mm panels, 300 000 units) on the lower ring aimed at the arm
  centre, emitters just inboard of the bar bodies. Three lightings: dome
  only, bars only, both. Images light-v1-<lighting>-<camera>.png.
- Dome only: nothing saturates. Dark glossy phone mean 58, max 175 in the
  overhead views; the matte dark phone looks the same.
- Bars only: each overhead camera sees three mirror images of the bars on the
  tabletop, at about x = +-0.68 m (side bars) and y = -0.86 m / +0.86 m (the
  bar across the far end), from the geometry camera 1.64 m up, bars 1.07 m
  up and 1.12 m out. A glossy phone lying on one of those streaks saturates:
  the dark glossy phone at (0.60, 0) had 4 % (cam1) and 10 % (cam2) of its
  pixels at 255. The wrist D405 saw a bar reflection next to the phone and a
  bright edge, no saturation. Matte phones stayed well exposed (max 215).
- Both: the same highlights on top of the even light.
- Reading: lights on the lower ring reproduce the v1 bright spot wherever a
  glossy screen sits near the reflection loci, which lie at 0.7 to 0.9 m
  from the centre, inside the working area. Raising the bars does not move
  the loci much. What helps: broad diffuse light (bounced or through a
  diffuser), cross-polarised lights and camera filters, shading the bars
  from the cameras' mirror paths, or exposure control per image. The sim
  will keep both lightings switchable; the vision work should train on both.
- Caveat: the sim table uses the default material, which is glossier than
  bare maple; the streaks on the table are stronger than real life, the
  phone highlights are not.

### light-v2.py (a lit white cover over the frame)
- Guy's idea: a white cover on top of the frame, lit from below, to diffuse the
  light. Modelled as what it is optically: a 2.24 x 2.24 m area light facing
  down just above the camera pipes, with the same total power as the four
  bars (so 61 times lower luminance), plus a run with the canopy and the bars
  at half power. Same phones and cameras as light-v1.
- Saturated pixels on the dark glossy phone, cam1 / cam2:
  even 0 / 0 %, bars 4.2 / 10.4 %, canopy 0 / 0 %, canopy + half bars 0.7 / 0.1 %.
  Peak value on that phone: even 158, bars 255, canopy 195, canopy + half
  bars 253. Overall exposure under the canopy matches the even light (light
  glossy phone mean 233, dark matte 126).
- Reading: the diffuse cover removes the bright spot at equal power because a
  mirror shows the source's luminance, not its power, and the cover spreads
  the same light over 60 times the area. The screen reflects the cover as a
  uniform light grey, which costs a little contrast on the screen face and
  nothing for detection. Any bar left shining directly puts its small
  mirror image back, dimmer. The cover has to sit above the cameras, which
  hang below the camera pipes, so a sheet on the top ring works and also
  blocks room light.
- Images light-v2-<lighting>-<camera>.png.

### clearance-v1.py (how high and how far the 850 gets, against the frame)
- Kinematic IK searches from the asset's ready pose, cell built without
  collision (contacts fight a teleporting IK; an earlier run with collision
  and a short settle had the arm folded onto the table and gave nonsense).
- Sideways at table height: flange out to 0.918 m, a 0.20 m tool tip to
  1.118 m from centre (the quoted 0.85 m reach is to the wrist centre). The
  nearest frame parts at that height are the columns at 1.559 m: 0.44 m
  margin; the table edge is at 1.219 m.
- Lower ring (rails at 1.097 m from centre, 1.046 to 1.088 m up): the tool
  tip gets out to 0.998 m at 0.25 m below the ring and 0.758 m at ring
  height. Margin 0.098 m with the arm centred, 0.048 m if it sits 50 mm off
  centre, which is the document's 2 in rule confirmed.
- Overhead: the local IK could not turn the tool from the ready pose to
  straight up (a 150 deg reorientation), so this number comes from the
  datasheet instead: flange Z up to 1.214 m, tool tip 1.414 m with a 0.20 m
  tool. Camera undersides at 1.627 m leave 0.21 m, the camera pipes 0.28 m.
  A search with a hand-picked seed can confirm it later if needed.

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

## Phase 3 step 1: phone stand-ins

### phones-v1.py (textured USD phone boxes, eight fake models)
- No real phone models exist yet, so `cell/phones.py` invents eight:
  alpha, bravo, charlie, delta, echo, foxtrot, golf, hotel. Each is a box of
  140.5 to 164.5 x 68.5 to 79.5 x 7.2 to 8.9 mm with a fixed back colour
  (graphite, pale blue, forest green, white, red, black, lavender, sand), a
  back finish (roughness 0.30 to 0.60), a camera bump (dark rounded rectangle
  with 1 to 4 lenses in a row, column, 2x2 grid or triangle, at a per-model
  position), a logo mark (ring, triangle, bar, diamond, hexagon, square,
  chevron), a bezel width (2 to 4 mm), a notch style (punch hole, left hole,
  notch, none) and a mass of 0.170 to 0.228 kg. The catalogue is `MODELS`;
  the size, mass and roughness limits are constants the tests check.
- Per-instance variation comes from a seed: back colour shifted up to 4 %,
  0 to 8 light scratches and corner scuffs, a random wallpaper (gradient,
  shapes, sometimes an icon grid) or an off screen (40 %), faint smudges on
  the glass. The same (model, seed) always gives the same pixels.
- Each phone is one `UsdGeom.Mesh` box (8 points, 6 quads) with faceVarying
  `primvars:st`: every face maps the whole 0..1 texture square, counter-
  clockwise, with the phone's top end (+x, where the cameras sit) at s = 1 on
  both the screen (+z) and the back (-z), so neither face is mirrored.
  Three `UsdPreviewSurface` materials bound through `materialBind` subsets:
  screen roughness 0.1, back 0.3 to 0.6 by model, sides 0.7; each reads a
  PNG beside the file through `UsdUVTexture` with a relative path
  (`./screen.png`). Textures are 512 px on the long edge (512 x 238 to 250
  for the faces, 512 x 32 for the side strip). PNG files are 0.3 to 17 kB
  because the drawings are flat; the whole set of 24 phones is 0.34 MB.
- Physics: `RigidBodyAPI` and `MassAPI` on the root `/phone` Xform,
  `CollisionAPI` on the mesh with `physics:approximation = boundingCube`, and
  a physics material (friction 0.5 / 0.4, restitution 0.05). Semantics:
  `UsdSemantics.LabelsAPI` with taxonomy `class` = `phone` and `model` = the
  model name on the root, so Replicator's semantic and instance annotators
  can key on either. Ground-truth attributes `phone:model`, `phone:seed`,
  `phone:size` on the asset and `phone:faceUp`, `phone:yaw` on a spawned
  prim. Metres, z up, origin at the body centre, screen on +z.
- Files: `assets/phones/<model>_s<seed>/phone.usda` plus `screen.png`,
  `back.png`, `sides.png`; 8 models x seeds 0, 1, 2 = 96 files, generated in
  2.0 s, all 24 pass the checks in `phones-v1.py` (mesh, UVs, subsets,
  materials, texture resolution, roughness ranges, physics APIs, mass range,
  labels). Contact sheet: phones-v1-textures.png.
- Spawning, from any script with a stage (plain USD or inside Isaac):
  `from cell import phones as P`;
  `P.spawn_phone(stage, "/World/phones/p0", "bravo", (0.30, -0.20, 0.05), yaw_deg=30, face_up=False, seed=1)`
  references the cached asset (generated on first use) and poses it: face
  down is a 180 deg turn about x then the yaw, so the screen looks at -z.
  `P.random_pile(stage, 20, 0.5, numpy.random.default_rng(7))` scatters 20
  phones over a 0.5 m square at the origin (`centre=`, `table_z=` to move
  it), random model, seed 0 to 2, yaw and face up or down, each 3 cm above
  the table plus 1.2 cm per phone so they fall and settle under physics
  (needs a physics scene and a colliding table, as `cell/build.py` makes).
  In the check run the pile of 20 held 8 face down and all eight models.
- Tests: `pytest tests/test_phones.py` in the Isaac venv (pytest installed
  there), 11 tests: catalogue ranges and distinctness, box geometry, UV layout
  per face (unit square, not mirrored, top end shared by screen and back),
  material subsets and texture paths, physics and labels, texture size,
  determinism and instance variation, spawn pose face up and down, pile
  bounds. All pass, 1.7 s. No Isaac Sim was started; rendering the assets
  under RTX is the next check.
- Not done: rounded corners and a case (the box collision is right for the
  pile physics; an opacity cutout could round the visible corners later),
  and real CAD or scans, which replace a model's USD without changing
  `spawn_phone` or `random_pile`.

### phones-v2.py (the stand-ins in the cell, under physics and RTX)
- 16 phones from `cell.phones.random_pile` dropped over (0.55, 0) in a 0.45 m
  patch, 240 frames to settle: 10 on the table, 6 on other phones, centre
  heights 4 to 28 mm, tilts up to 15 deg (median 4). Nothing flew or sank.
- Textures render under RTX from the relative PNG paths; both D435s see all
  16, the D405 parked 0.25 m over the pile sees 15 (0.9 mm, 0.10 deg from
  its goal). The semantic segmentation of cam1 returns
  `{'class': 'phone', 'model': '<name>'}` per phone, so model ground truth is
  available to the perception stub without any lookup.
- Images phones-v2-cam1/cam2/wrist/oblique.png.

## Phase 2 step 7: calibration routine

### cell/calibration.py, calib-v1.py, tests/test_calibration.py (synthetic proof)
- What: the routine the real cell will run to measure the two D435
  camera-to-base transforms and the D405 camera-to-flange transform, written
  against OpenCV only and proved on synthetic data, so that later only the
  image capture changes (sim renders first, RealSense frames on the real
  cell). OpenCV 5.1.0 (`opencv-contrib-python-headless`) is now in the Isaac
  venv; numpy stayed at 2.3.1. 26 pytest tests pass in the venv.
- Board: ChArUco 10 x 7 squares of 40 mm, 30 mm markers, DICT_5X5_100,
  printed area 400 x 280 mm on a landscape A3 page at 300 dpi
  (calib-v1-board.png carries the dpi; print at 100 % and measure a square).
  From the tabletop the D435 sees its squares at 22 px, from 0.8 m at 46 px.
- Conventions (in the module docstring): `T_a_b` is the pose of frame b in
  frame a, "b-to-a transform"; base = the sim world frame of cell/geometry.py
  (arm centre mark, x along the seam, z up, metres); cam = OpenCV camera
  (x right, y down, z forward; a USD camera is a half turn about x away,
  `T_USD_FROM_CV`); board = OpenCV's board frame, origin at the outer corner,
  z into the page. xArm SDK poses are [x, y, z, roll, pitch, yaw] in mm and
  degrees with R = Rz(yaw) Ry(pitch) Rx(roll) (fixed-axis RPY, xArm user
  manual; tool straight down is [.., 180, 0, 0]). To be checked against
  `get_position()` on the real arm before the first run.
- Solver: `cv2.calibrateRobotWorldHandEye` (Shah) gives the closed form. For
  the wrist camera (eye-in-hand) it is used as documented; for the overhead
  camera (eye-to-hand, board carried on the flange) the base and flange swap
  roles, which the module docstring spells out. `refine_hand_eye` then
  minimises the reprojection error of every corner over both unknowns
  (scipy least_squares, 12 parameters), which is where most of the accuracy
  comes from; it also reports the reprojection rms, the quality figure to
  watch on the real cell. `calibrateHandEye` methods (Tsai, Park, Horaud,
  Daniilidis) are available for a cross-check; Li and Daniilidis were the
  least stable on 15 noisy poses.
- Pose planner: `plan_calibration_poses` gives 15 flange poses per camera from
  the design transforms (calib-v1-poses.json, xArm style). Overhead: flange up,
  tilted up to 25 deg, rolled, at 0.45 to 0.80 m under cam1 over a 0.3 m disc,
  so the board is 0.84 to 1.2 m from the camera (board tilt is three to four
  times better determined there than on the table). Wrist: camera 0.30 to
  0.55 m over a board at (0.55, 0) on the table, up to 25 deg off vertical,
  rolled. Reach is a 0.80 m sphere test and an 80 px image margin; joint
  limits are for the sim's IK to confirm. Figure: calib-v1-poses.png.
- Accuracy against the ground truth (truth set 1 deg and a few mm off the
  design values; 15 poses, 0.3 px Gaussian corner noise, 20 noise draws):
  - Overhead D435 camera-to-base: mean 0.29 mm, 0.015 deg; worst draw 0.52 mm,
    0.029 deg (closed form alone 1.36 mm, 0.18 deg, worst 2.29 mm, 0.35 deg).
  - Wrist D405 camera-to-flange: mean 0.09 mm, 0.037 deg; worst 0.20 mm,
    0.101 deg (closed form alone 0.25 mm, 0.064 deg).
  - Both inside the 2 mm / 0.2 deg target in every draw. With 8 poses:
    0.36 mm / 0.019 deg and 0.12 mm / 0.044 deg. With 1.0 px noise: 0.96 mm /
    0.052 deg and 0.30 mm / 0.122 deg (worst 0.336 deg). With 0.05 mm /
    0.01 deg noise on the reported flange poses: 0.36 mm / 0.019 deg and
    0.29 mm / 0.079 deg.
  - Rendered path (the page warped into each camera with cv2.warpPerspective,
    then `detect_board`): 15/15 boards found with all 54 corners for both
    cameras, per-view PnP error 0.7 mm / 0.04 deg (D435) and 0.4 mm /
    0.016 deg (D405), calibration error 0.20 mm / 0.010 deg (overhead) and
    0.19 mm / 0.049 deg (wrist). Example views: calib-v1-overhead-render.png,
    calib-v1-wrist-render.png.
- Lessons: the wrist solve looked weak (0.2 deg) until the planner's tilt
  spread was fixed; wrist poses that all look straight down leave the camera
  roll about its own axis coupled to the board's yaw. A fronto-parallel
  board gives a single-view tilt error of 0.1 to 0.2 deg at 0.9 m (planar
  PnP ambiguity); tilted views and the joint refinement remove it. The
  closed form alone is good to 1 to 2 mm at 0.3 px and degrades about
  linearly with pixel noise; the refinement is three to five times better.
- Remaining in the simulator (sim owner): texture a 420 x 297 mm plane with
  calib-v1-board.png (board frame at `CharucoSpec.H_px_from_board`, z into
  the page), mount it on the flange at `nominal_board_on_flange` for the
  overhead run and lay it at `nominal_board_on_table` for the wrist run;
  drive the arm through calib-v1-poses.json with the v4 IK (dropping poses
  the joint limits refuse), capture each camera at 1280 x 720 with
  `camera_matrix_from_fov` (check the sim's principal point: W/2 against
  (W-1)/2 is 0.9 mm at the table), convert USD camera poses with
  `T_USD_FROM_CV`, and compare the solved transforms to the stage's.
- Remaining on the real cell: print and measure the board; read the RealSense
  intrinsics (`camera_matrix_from_realsense`, D435 colour reports zero inverse
  Brown-Conrady coefficients, the D405 a direct model); confirm the SDK's RPY
  convention and that `get_position()` reports the flange with no tool offset;
  mount the board on a plate on the flange for the overhead run (plate
  standoff enters `T_flange_board`, which the solve returns anyway); capture
  at each pose after the arm settles; expect a reprojection rms of 0.3 to
  0.5 px on real images and errors a few times the synthetic ones; cam2 is
  the same run with the board poses mirrored in y.

### light-v3.py (flat against pitched white cover, path traced, bars pointing up)
- Path tracing (32 spp x 24 frames per shot) so light really bounces: a real
  matte white sheet (roughness 1.0, albedo 0.92) over the frame, the four
  bars on the lower ring turned to face up, a matte maple table. Covers:
  none, flat at 1.80 m, pitched with eaves at 1.80 m and a ridge 0.60 m
  higher along the seam. Dark glossy phones at 0.3, 0.6, 0.9 m along x and
  0.6 m along y and the diagonals; table brightness measured over its
  labelled pixels.
- No saturated pixel on any phone under either cover. Tabletop mean
  brightness: none 37, flat 183, pitched 171 (std 9 for both, so equally
  even). The flat sheet returns about 7 % more light for the same bars.
  Glossy phone brightness depends on where they lie: near a camera's foot
  they mirror the lit cover (mean 80 to 125), farther out they mirror the dark
  room (mean 20 to 45), as the geometry predicts; a real room ceiling would
  fill in the far reflections a little.
- Reading: roof shape is not an optical decision. Flat is marginally brighter;
  a pitched roof puts the bars 1.2 m instead of 0.65 m from the cover, which
  spreads their hot spots, and gives headroom. Choose by fittings, headroom and
  how the sheet is tensioned. What matters is that the cover is wide, matte
  and lit from below, with no bar shining straight at the table.
- Note: my first pitched run had the halves sloping the wrong way (a valley);
  the numbers above are from the corrected run. Images light-v3-<cover>-<camera>.png.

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

### cell/perception.py (ground truth for now)
- `Detection` records (centre, face-centre height `z_top`, yaw, face up,
  tilt, size, covered, model) and `Perception.pick_order()`: uncovered phones
  only, flat enough for a vertical cup (tilt under 10 deg) before tilted
  ones, highest first. `GroundTruthPerception` reads the stage; a vision
  implementation fills the same records later. 4 unit tests on plain USD.
- Drop zones: eight, one per model, on a 0.68 m arc to the west of the arm
  (`cell.geometry.drop_zones()`), long side tangential, inside reach.

## Control stack step 1: the real SDK against UFACTORY's Docker controller

### arm-docker-v1.py (xarm-python-sdk 1.18.16 against the 850 controller simulator)
- Container `uf_software` from `danielwang123321/uf-ubuntu-docker` (the image
  UFACTORY's support article names; 356 MB; created 2024-08-08), ports
  18333 (Studio), 502 to 504 and 30000 to 30003 bound to 127.0.0.1 only.
  `/xarm_scripts/xarm_start.sh 6 12` starts `xarm6-type12-controller`, type
  12 = UFACTORY 850, firmware v2.4.0. The SDK needs
  `XArmAPI(ip, baud_checkset=False, check_joint_limit=False)` against the
  simulator (its serial number is empty and the limit check parses it).
- Zero pose: `get_position()` at all joints zero is [150.0, 0.0, 238.0,
  180, 0, 0]. That is the Isaac model's link6 origin and axes exactly, so
  SimArm's frame correction is identity and its flange offset is zero; the
  [201.5, 0, 140.5] in the SDK source is another model's pose, and the 51.5 /
  97.5 mm offset recorded for cell-v3 and sim-arm-v1 above was wrong (fixed
  in `cell/arm_sim.py`). Tool down is reported as roll -180 (same as 180).
- Controller IK and FK are exposed (`get_inverse_kinematics`,
  `get_forward_kinematics`) and round-trip: [500, 100, 150, 180, 0, 30] ->
  joints [11.3, -46.8, -57.4, 0, -10.6, -18.7] -> the same pose.
- Timing at the sim's speeds: (500, 100, 150) from zero at 250 mm/s 1.9 s;
  90 mm descents at 80 mm/s 1.4 s; a 1.0 m transit at 250 mm/s 4.4 s. All
  arrive 0.0 mm off.
- Near-base tool-down poses that the sim's Jacobian IK could not reach,
  (325, 2, 80), (250, 0, 80) and (200, 0, 80) mm at yaw 157, are all
  reachable for the controller (code 0, 0 mm off); the first took 6.4 s,
  a joint reconfiguration. So the sorting failures were our IK's, not the
  arm's. Consequence: use the controller's IK (or an analytic one) for
  reachability, and mirror the controller in Isaac rather than drive Isaac
  with our own IK.
- Codes: TCP outside the envelope -6, joint limit -7, speed too high -8,
  exactly what `cell/arm.py` and FakeArm assumed. `set_vacuum_gripper` is
  accepted (code 0) but the simulator has no gripper device, state stays -1.

### reach-v2.py (reach map from the 850 controller's own IK)
- Grid of 50 mm over the table, tool straight down at 12 mm above the table,
  yaw 0 or 90, TCP offset set to the tool length, joint limits with a 2 deg
  margin. Takes seconds against the Docker controller.
- 0.20 m tool: pickable from 0.15 to 0.80 m radius in every direction, 861
  grid points, about 2.15 m2, the inner hole being the base itself. 0.10 m
  tool: 0.05 to 0.80 m, the same area. The whole pile patch (0.45 m at
  (0.55, 0)) and all eight drop zones at 0.68 m are pickable.
- The Isaac-side Jacobian sweep (reach-v1.py) was stopped: it under-reports
  (local method, no branch choice) and took hours; the controller's answer
  is authoritative. Map: reach-v2-map.png.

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

## Perception from images: the geometry half (cell/perception_vision.py, vision-v1.py)

- Overhead camera, with the simulator's instance masks standing in for a
  detector and the real depth image and intrinsics: on a 10-phone pile all
  10 found; uncovered phones located within 0.6 to 1.2 mm and 0 to 0.2 deg of
  yaw, face height (a plane through the mask evaluated at the footprint
  centre) within 0.3 mm on average, tilt right to a degree, "covered" right
  on 9 of 10 (another phone's pixels higher than the face inside the box).
  Partly hidden phones come out with the centroid and yaw of their visible
  part (up to 43 mm and 51 deg off), which is fine because they are picked
  last and re-seen after the phone on them has gone. Model labels come from
  the simulator's semantic segmentation until a classifier exists.
- Wrist camera at the 250 mm hover: a plane through the face near the
  projected centre gives height to a millimetre and tilt to half a degree
  once two traps are handled: the 200 mm stalk runs through the view and
  ends at the cup over the phone, so only points within 2 cm of the overhead
  height estimate are used, and the cup hides the middle of the face, so the
  centre is the midpoint of the face's extents rather than the mean (the
  mean was 12 to 14 mm off). Rerun with both pending.
- What a real detector and classifier must supply: the mask (or box) per
  phone and the model name; everything else is geometry that works.
- Rerun with both traps handled: wrist height 25.3 / 14.9 / 15.3 mm against
  truth 24.7 / 15.1 / 15.3, tilt 8.6 / 4.9 / 0.0 deg exactly right, centre
  3.5 to 7.3 mm off (the cup still hides the middle). The loop therefore
  takes height and tilt from the wrist and keeps the overhead centre unless
  the wrist disagrees by more than 10 mm or the phone was partly hidden.

### sort-v4.py (the loop on camera perception instead of ground truth)
- Overhead masks + depth locate, wrist depth refines height and tilt at the
  hover, SimArm with the controller as IK oracle, cameras rendered only for
  the two snapshots per pick: 10 of 10 phones sorted, 12.3 s per cycle
  (10.7 to 13.4), 292 phones/hour, pile emptied. Placement checks that the
  overhead camera could see landed 2 to 11 mm from the zone centres (one at
  35 mm); zones outside the pile camera's footprint are not checked by it.
- The only synthetic inputs left in the loop are the per-phone mask and the
  model label, both from the simulator's segmentation.

### Speed: twice the settings (sort-bench-v1.py with FAST_MM_S etc., sort-bench-fast.log)
- Transit 500 mm/s and 5000 mm/s², approach 150 mm/s, joint transit 120 deg/s
  and 1100 deg/s² (the SDK caps joint acceleration at 1146): 23 of 24 picks
  over 3 layouts, 6.9 s per cycle (5.7 to 8.6), about 520 phones/hour against
  12 s and 300/hour at the old settings. All piles emptied. The one failure
  was a 74 deg joint transit that did not settle inside the 3 s wait (code
  100) and was retried later. 1200 deg/s² is refused with code -8, so the
  knobs are bounded by the SDK's own limits, as on the real arm.

## Calibration in the simulator (calib-v2.py, calib-v3.py)

- The printed ChArUco page (calib-v1-board.png, 10x7 of 40 mm) is mounted on
  the flange at the nominal offset as a textured quad; the overhead camera
  cam1 images it at each pose; `cell.calibration` detects the board and
  solves camera-to-base and board-to-flange, then refines on reprojection.
- The planned poses from calib-v1 (design transforms, reach sphere only)
  were mostly unreachable: the controller's solutions put joint 2 at 135 to
  152 deg, past its 132 deg limit, so 12 of 15 were refused with code -7.
  The three that worked already gave the camera to 0.9 mm and 0.07 deg.
- calib-v3 plans its poses through the controller's own IK instead: random
  flange-up poses under the camera (board normal within 40 deg of up,
  spread 8 cm or 15 deg apart) kept only when the solution is 2 deg inside
  every limit; 16 kept from 202 candidates. All 16 detected (13 to 46
  corners, 0.10 to 0.17 px reprojection, board 0.96 to 1.23 m from the
  camera). Closed form (Shah): camera-to-base 0.6 mm and 0.017 deg off the
  stage truth, board-to-flange 0.2 mm and 0.027 deg off the mounting used;
  refined on reprojection: 0.40 mm, 0.034 deg, 0.10 px rms. Solved camera
  position (0.5, 456.9, 1639.9) mm against truth (0, 457.2, 1640).
- So the calibration pipeline (board, detector, solver, refinement) holds
  together end to end on rendered images with the real arm's kinematics;
  what the real cell adds is lens distortion, sensor noise and the true
  board-mounting error, which the same solve absorbs into Y. The pose
  planner should be reused on the real arm: plan through the controller's
  IK, never from the design transforms alone.

## Phase 3 step 3: training-image writer (dataset-v1.py)

- Per layout: 2 to 12 phones piled on a random patch near the pile centre,
  dome light level and tint random, each of the four LED bars off (30%) or
  at a random level and tint, the table finish random (maple shades or
  grey), the overhead camera jittered up to 15 mm and 1.5 deg (3 deg about
  the axis), and a free "hand" camera at a random hover 0.18 to 0.40 m over
  the pile with up to 12 deg of tilt, standing in for the wrist D405 (no
  stalk or cup in view: the loop's wrist pictures have those).
- Output: PNG colour, 16-bit depth in millimetres, and COCO annotations
  with bbox, polygon mask and category = model, plus the stage truth per
  instance (centre, face height, yaw, tilt, face up, covered) and the
  camera's world matrix and intrinsics per image, and the lighting draw per
  scene.
- Smoke run, 6 layouts: 12 images, 94 instances, 2.1 s per layout
  (3300 images per hour headless; physics settle is 2 s of sim per layout
  and dominates). Boxes and masks overlaid on the images line up with the
  phones, back and front labelled from the truth.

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

## Phase 3 step 4: detector smoke test (detector-v1.py, runs/detector-v1)

- Nano YOLO (yolo11n, pretrained) fine-tuned 30 epochs on the 600 sim
  images at 1280 px in 6.8 min on the 5060 Ti (torch 2.11 cu128,
  ultralytics 8.4 in ~/env_gputest), evaluated on 80 held-out images from
  40 fresh layouts: mAP50 0.80, mAP50-95 0.60, precision 0.82, recall 0.69.
- Overhead camera: uncovered phones found 100 of 102; all phones 223 of
  266 (the misses are the partly hidden ones, which are picked last and
  re-seen anyway); box centre within 3.7 px of the annotation on average
  (about 7 mm at 0.56 px/mm, before the depth geometry refines it); model
  named right on 174 of the 223 found, per-model AP50 0.63 (foxtrot) to
  0.93 (echo).
- Hand camera: uncovered 89 of 96, all 209 of 250, centre 14 px on 1280
  (close range, so about 3 mm).
- Reading: the pipeline from sim to a trained detector closes, and a
  small model on 600 images already finds nearly every pickable phone;
  model identity is the weak part and is where real photos and more
  images go. The detector's job in the loop is the mask or box per phone;
  the centre, yaw, height and tilt still come from the depth geometry.
- Wrist camera (calib-v4.py): the board flat on the table at (0.45, 0.15),
  the wrist D405 (60 mm off the tool axis, looking along it, the stalk in
  view) imaging it from 16 tool-down poses 0.25 to 0.5 m up with up to
  25 deg of tilt, planned through the controller's IK (16 of 19 candidates
  reachable). All 16 detected (16 to 54 corners, 0.08 to 0.23 px).
  Camera-to-flange from the closed form: 0.50 mm, 0.013 deg off the stage
  truth; refined on reprojection 0.27 mm, 0.033 deg, 0.11 px rms; solved
  offset (60.4, 0.3, 0.0) mm against (60, 0, 0). Board-in-base 0.14 mm,
  0.038 deg off where it was put. So both hand-eye solves (overhead
  eye-to-hand, wrist eye-in-hand) close to a fraction of a millimetre on
  rendered images; the procedure is what the real cell will run, with the
  real arm's reported flange poses.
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
- Pass 4 of the Viam mirror sort (mirror-v2.log) with approach, descend,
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
- Pass 5 of the Viam mirror sort with every move planned (transits through
  the motion service with the tables, frame and cup declared): 8 of 8,
  14.1 s per cycle (10.3 to 18.5), 255 phones/hour, against 13.2 s with
  transits as the module's own joint moves. Planning each transit against
  24 obstacles costs about 0.9 s per cycle; `ViamArm.plan_transits`
  switches it off where speed matters more than clearance.
