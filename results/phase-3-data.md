# Phase 3: phone stand-ins, training images and the detector

Moved from RESULTS.md on 2026-12-18 (PLAN-v2 area 10 step 2); text unchanged. phones-v1, phones-v2, dataset-v1, detector-v1. The calib-v4 and Viam-module bullets that sat under the detector-v1 heading are in results/calibration.md and results/viam.md.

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
