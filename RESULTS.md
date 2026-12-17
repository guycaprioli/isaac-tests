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
