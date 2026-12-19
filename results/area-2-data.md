# Area 2: synthetic data and sim-to-real

## Depth noise in the writer (2026-12-18, main session)

- `cell/depth_noise.py`: RealSense-like noise for the sim's exact depth:
  sigma(z) = a + b z^2 per pixel plus a smooth low-frequency ripple of
  half that size, quantisation to the disparity step (z^2 x step),
  holes along depth edges (half the edge pixels) and random invalid
  pixels. Profiles D435 (a 0.5 mm, b 0.004 /m: 11 mm at 1.64 m) and D405
  (a 0.3 mm, b 0.002 /m: 0.4 mm at 0.25 m), after Intel's published
  figures (about 2 percent of range at 2 m for the D435, sub-millimetre
  near range for the D405). Four tests in tests/test_depth_noise.py.
- `dataset-v1.py` writes noisy depth by default (D435 for cam1, D405 for
  the hand camera) and keeps the exact depth under depth_exact/, with the
  profile named per image; DEPTH_NOISE=0 restores exact depth. Measured
  on the written files (dataset-noise-smoke): overhead error sd 13.0 mm,
  mean +0.2 mm, 1.0 percent holes; hand camera sd 0.6 mm, 0.7 percent
  holes.
- Consequence to carry into Area 3's evaluation: the overhead camera's
  0.3 mm face height and 1 degree tilt were artefacts of exact depth. At
  13 mm per pixel the plane fit over a phone's 3600 pixels still gives a
  usable centre and a coarse height; height and tilt for the pick must
  come from the wrist, which the loop already does.

## Step 5: under-view images for the station (2026-12-18, branch worktree-agent-a45bafbefbda21425, shared with Area 1 classify-v2)

What was built (`dataset-v1.py`, `STATION_VIEWS=1`):
- Per layout, after the pile captures (or instead of them with `STATION_ONLY=1`),
  each model of the phone set is held in turn at the station hover
  (`cell.geometry.station_hover`, TCP 0.35 m, the phone's upper face 6 mm
  under the cup tip as sort-brand-v1 measured) and the station camera
  (`cell.build.station`, looking up from the box floor) is captured. The hold
  is kinematic, no arm: a stand-in tool of cup (r 15 mm, 12 mm tall), stalk
  (r 12 mm, 188 mm) and a wrist cylinder (r 40 mm, 100 mm) standing up from
  the cup tip, the same sizes as `cell/arm_sim.py`'s cup30 build. Per view:
  yaw uniform, tilt 0 to 5 deg about a random horizontal axis, the hover
  jittered 10 mm in x, y, z, the cup 20 x 12 mm off the phone's centre in
  the phone's frame, texture seed 0 to 2, the station's two lights at one
  level per layout (2000 to 6000, tinted 10 percent) on top of the layout's
  dome and bar draw. Faces alternate per model and layout ((layout + i) mod
  2), so an even number of layouts gives both faces equally.
- COCO output as before: camera "station", depth with the D405 noise profile,
  the instance mask and bbox from the instance segmentation, truth with the
  held pose (x, y, z_top, z_bottom, yaw, tilt, tip, cup_offset, light) and,
  on every annotation of every camera, `screen_visible`: which face looks at
  that camera (face_up for the overhead and hand cameras, not face_up for
  the station). That field is what classify-v2 labels "screen" from.
- Two robustness paths, both from the smoke runs: (1) in the mixed mode the
  station camera's instance labels went missing after pile captures in the
  same process (the frames themselves were fresh: the right phone and face),
  so the held phone falls back to a depth mask (the band 25 mm under to 30 mm
  over its underside's distance, opened 5 x 5), recorded as
  `truth.mask_source` "depth" against "instance"; (2) a ghost check: the
  renderer once kept a removed held phone as a stale instance at the hover
  (dataset-station20a, from layout 3 to the end: a pale phone-sized slab
  fixed in the frame, depth 315 mm as the real phone's 317, no instance
  label, dataset-station20a-ghost.png). Any pixels at the hover depth outside
  the held phone's own instance now skip the frame and flush `/World/held`.
  Set a (940 ghosted frames of 1000) was dropped from training.
- `scripts/with-gpu-lock.sh <owner> <command>`: the lock protocol of
  CLAUDE.md as one wrapper (mkdir, poll 30 s up to 2 h, owner file, release
  on any exit).

Runs (station-only mode, catalogue, 50 layouts x 20 models each, under the
GPU lock): dataset-station20a SEED=200, 1000 views in 10.0 min (6029
images/hour) but ghosted from layout 3; dataset-station20b SEED=201, 1000
views in 9.8 min (6109 images/hour), clean (0 pixels at the hover depth
outside the held phone in all 1000 frames); dataset-station20c SEED=202,
the replacement for a, see below. Every view was captured on the first
attempt with an instance mask; 25 views per model and face per set. Phone
box about 300 to 380 px long at 1280 x 720 (crop sheet
dataset-station20-crops.png, one frame dataset-station20-frame.png). The
sets live beside the others in the main checkout (`dataset-*/` is
ignored); classify-v2 takes them by absolute path.

What the frames show, for the physical box (area 7): the camera sees the
phone against the lit white cover and the frame pipes through the box
opening, not against a dark interior, because the opening is wider than the
phone at 150 mm above the rim; the walls only darken the frame's left and
right fifths. The sort-brand-v2 station frames also carry the arm's forearm
beside the phone, which the stand-in does not model (a wrist cylinder only).

Hand-over (step 5). Done: `dataset-v1.py STATION_VIEWS=1` (with
`STATION_ONLY=1`, `STATION_MODELS=n`) renders the catalogue phones from
below as the station camera sees them, held under a stand-in tool at the
hover, both faces balanced, with `screen_visible` on every annotation of
every camera; 3000 views written in three 10-minute runs at about 6100
images/hour, 2000 of them clean (sets b and c) and used by classify-v2
(results/area-1-brands.md), set a dropped for a renderer ghost that the
writer now detects and skips. Not done: the mixed mode (pile and station in
one process) works through the depth-mask fallback but at four captures per
view (the instance labels of the station camera go missing after pile
captures; cause not found); the stand-in has no forearm; the station's own
light level is drawn per layout but its position is fixed, and real
under-view photos (presorted lots) are months away. Where the next step
starts: more station layouts need only new seeds (`SEED`, `LAYOUTS`,
`DATASET_DIR`), and `classify-v2.py STATION_DIRS=` takes any number of sets
by absolute path.

## Step 4: label-v1.py, the real-photo labelling tool (2026-12-18, branch worktree-agent-af7175880feb75266)

No camera exists yet, so the tool was built against a stand-in lot and the
numbers below are the tool's own behaviour on sim images, not a sim-to-real
figure. Workflow for the person: docs/labelling.md (ten lines per lot).

What was built:
- `cell/labelling.py` (no torch; imports in every venv) and `label-v1.py`
  (runs in `~/env_gputest`, no GPU lock). Given a lot folder
  `data/real/<date>/<lot>/<arr>_<lighting>/` with `cam*.png`,
  `cam*-depth.png` (16-bit mm, optional) and `meta.json`, the tool runs the
  one-class detector (`runs/phone-detector-v2`, 19 ms per 1280 x 720 image
  on the GPU) on every frame, gives every box the lot's brand (meta.json
  `brand`, else the folder name; `mixed` or `held_out` leaves the boxes
  `unlabelled`), proposes a mask per box and writes one `annotations.json`
  per lot in `dataset-v1.py`'s COCO layout: the writer's image keys (file
  paths relative to the lot, `depth_file`, `camera`, `fx` to `cy` and
  `camera_world` from meta.json when present) plus `capture`, `arrangement`,
  `lighting`, `review` and `review_reasons`; annotations with `bbox`, `area`,
  `segmentation`, `iscrowd`, `score` (detector confidence), `mask_source`,
  `edited`, and `truth` = `{lot_brand, screen_visible: null}`. Categories
  are the five brands plus `unlabelled`, fixed ids across lots.
- Masks: with depth of low noise (the border ring's adjacent-pixel sigma
  under 2 mm), the pixels inside the box nearer than the ring's far side by
  4 mm, then `cell.perception_detector.planar_sets` on camera-frame points
  (intrinsics from meta.json, else a pinhole at the D435 field of view) and
  the plane that reaches most sides of the box, then the largest: the box's
  own phone rather than the one lying across it. Noisy or missing depth
  falls to the module's colour split against the ring's median colour; a
  mask under a quarter of the box or not spanning it falls to the box itself.
  Polygons are external contours simplified to 1 px; small holes filled.
- Review flags per image: no boxes, a box under 0.5 confidence, two boxes
  overlapping by IoU over 0.4, a box over 1.8 times the lot's median box area
  (a merge), a box-only mask; the face pass adds `face unsure` and `brand
  disagrees`. `review.txt` lists them; `sheets/<capture>.png` shows every
  camera with boxes drawn (green, orange when flagged, index, score, S/B for
  the face, the mask outline in blue) and the overhead pile enlarged beside
  the full frame.
- LabelMe: a `<cam>.json` beside every image (rectangles labelled with the
  brand, `group_id` the annotation id, flags `screen`/`back`, image flag
  `review`). `--import` reads them back: an unmoved rectangle keeps its mask,
  score and classifier answer; a moved or new one gets a fresh depth or
  colour mask (or the box); a polygon shape is the mask itself
  (`mask_source labelme`); the label is the category (a new label becomes
  its own category); the RESULT line counts kept, moved, added, deleted.
- `--face`: classify-v2's screen probability fills `truth.screen_visible`
  (above 0.9 screen, below 0.1 back), leaves the rest null with the image
  flagged, and stores `pred` (brand, confidence, p_screen) per box; a
  confident brand other than the lot's flags `brand disagrees`.
- `--compare <truth coco>`: boxes found, extra and merged
  (`match_boxes`), polygon IoU of matched pairs by mask source,
  screen_visible agreement, lot label against the truth brand.
- `scripts/make-fake-lot.py`: regroups a writer set into the lot layout,
  each layout to the brand with most phones in it (so the other brands'
  phones are deliberate label noise), `--depth-noise D435` for the noisy
  variant; meta.json carries intrinsics, camera_world and the source image
  per camera. `tests/test_labelling.py`: 16 tests (masks from depth, planes
  and colour, polygons, the lot walk, the writer keys, review flags, the
  LabelMe round trip, the comparison). Suite 396.
- Side fix: `cell/perception_cloud.py` imported scipy at module level, which
  broke `cell.perception_detector` in `~/env_gputest` (no scipy there); the
  import is lazy again.

Stand-in lot: dataset-val20 (40 layouts, cam1 at 1.6 m and the hand camera
at 0.3 m, exact depth) regrouped into five lots (apple 12 arrangements,
samsung 9, google 8, other 6, motorola 5; 80 images, 537 truth phones of
which 196 uncovered and at least 60 percent visible), once with exact depth
and once with the D435 noise profile on both cameras. Detector at conf
0.25, imgsz 1280.

| | exact depth | D435 noise |
|---|---|---|
| proposals | 531 | 531 |
| truth phones found (IoU 0.5), visible ones | 196 of 196 | 196 of 196 |
| truth phones found, all (slivers and covered included) | 456 of 537 (0.849) | same |
| extra boxes, merged boxes | 75, 0 | 75, 0 |
| precision | 0.859 | 0.859 |
| mask sources (depth / colour / box) | 476 / 27 / 28 | 234 / 191 / 106 |
| polygon IoU cam1, matched pairs: mean, median, visible-only mean | 0.849, 0.957, 0.953 | 0.633, 0.663, 0.748 |
| polygon IoU hand: mean, median, visible-only mean | 0.801, 0.953, 0.931 | 0.796, 0.952, 0.927 |
| screen_visible filled by `--face` | 87.2% of boxes | same |
| screen_visible agreement with truth, filled boxes: cam1, hand, all | 0.950, 0.847, 0.902 | same |
| lot label right (by construction of the fake lot) | 184 of 456 | same |
| `brand disagrees` on the wrong-lot phones, on the right ones | 103 of 272, 3 of 184 | same |
| images flagged for review | 75 of 80 | 75 of 80 |

Reading the table: the detector finds every uncovered phone and the misses
are hidden slivers; the 75 extra boxes are second boxes on covered phones
and low-confidence doubles (43 images carry a box under 0.5), which the
review flags catch. The plane fit is what makes the masks: with depth gaps
alone the mean IoU was 0.66 (a covering phone lies tilted, so its depth
range overlaps the phone under it), with planes 0.85 on the overhead view
and 0.95 on the phones that are wholly visible. At D435 noise the overhead
camera cannot split a phone's thickness (11 mm sigma at 1.6 m) and falls to
colour (0.70 mean) or the box (0.47): real overhead masks will be rough; the
hand camera's depth at 0.3 m stays usable. The face pass fills 87 percent of
the boxes and is right on 95 percent of the overhead ones; the hand crops
are worse (0.85) because a crop in a pile often shows more of the covering
phone than of the box's own. The classifier flags 38 percent of the phones
that do not belong to the lot and 1.6 percent of those that do: a help for
spotting a mis-sorted phone, not a check. The review rate is high on these
dense sim piles (the flags are tuned for a look, not for silence); the
sheets make the look a few seconds per capture.

Import check: a copy of the google lot, one LabelMe file edited by script
(one box moved 12 x 6 px and flagged screen, one deleted, one added), then
`--import`: kept 91, moved 1, added 1, deleted 1; the moved box got a fresh
depth mask, the added one the box polygon, the kept ones their masks and
classifier answers; recall on the lot dropped by the one deleted true box,
as it should.

Hand-over (step 4, tool part). Done: `label-v1.py` proposes, writes the
writer-format COCO with the lot label, exports to and imports from LabelMe,
fills the face from classify-v2, draws sheets, and scores itself against a
truth file; tested end to end on the fake lots above. Not done: no real
photo has been through it (that is camera day, docs/camera-day.md section
9); the loader of classify-v2 (`load_items`) takes a present
`screen_visible` key as a value, so it must skip null before a real lot
trains anything (one line); the overhead masks at D435 noise are colour or
box masks and would not train a segmentation head (Segment Anything was
not used: no weights on the machine, nothing downloaded); the `pred` field
is dropped on moved boxes, so rerun `--face` after an import if the
classifier's answers matter. Where the next step starts: on camera day run
the ten lines of docs/labelling.md on the first lot, record the import's
correction count (that number against the sim's 4 merged of 110 is the
sim-to-real gap the plan asks for) and the `--compare`-style numbers on the
mixed lot once its grid photo is labelled; the fake lots stay reproducible
with `scripts/make-fake-lot.py` (under `data/`, ignored).

## Real data, day one: the D435 feeding the simulation (2026-12-18)

Branch `worktree-agent-af07a8723e29a4899` off `fix/wrist-cam-tilt`. The one
D435 on the machine (serial 244222072115, USB 2 link; results/hardware-log.md)
pointed across the room all day, so no phone was photographed: the capture
tool, the texture pipeline and the labelling path were built and tested on a
smoke frame and on synthetic input, and docs/photo-protocol.md says what the
owner should put under the camera. Scripts: `capture-v1.py` (`~/env_viam`),
`phones-v3.py` (`~/env_gputest`), `label-v1.py`; logs `logs/capture-v1-probe.log`,
`logs/capture-v1-smoke.log`, `logs/label-v1-smoke.log`, `logs/phones-v3-selftest.log`,
`logs/phones-v3-selftest.json`, `logs/dataset-real-selftest.log`.

### Step 1: capture-v1.py and the camera lock

- `capture-v1.py --lot <brand> --arr <n> --lighting <name>` writes
  `data/real/<date>/<lot>/<arr>_<lighting>/cam1.png`, `cam1-depth.png` (16-bit
  mm, aligned to colour) and `meta.json` (serial, firmware, USB level, mode,
  colour intrinsics and distortion, depth scale, exposure and gain, time, lot
  brand, arrangement, lighting, `serials` and `intrinsics` per camera, the keys
  `cell.labelling` reads); `--every S --count N` for a series;
  `--texture <model> --face screen|back` for
  `data/real/<date>/textures/<model>/<face>_<n>/`; `--probe` prints what the
  depth sees and saves nothing. Mode list 1280x720/6, 848x480/6, 640x480/15,
  640x480/30, the first that starts. 3 s of streaming before the first frame,
  then 5 frames: colour from the last, depth the per-pixel median of the
  valid readings.
- The camera lock: `~/.cell-locks/camera`, held by `capture-v1.py` for the
  whole call through `cell/locks.py` (mkdir, owner file, 30 s polls up to
  2 h, removed on exit however the call ends; 4 tests), or by
  `scripts/with-camera-lock.sh <owner> <command>`; CLAUDE.md and
  `scripts/check.sh --env` list it.
- First run (`logs/capture-v1-smoke.log`): 1280x720 at 6 fps for both streams,
  4.7 fps achieved over the settle, 77.0 percent depth coverage, centre pixel
  2.16 m, no phone. `label-v1.py` on that folder as a lot
  (`logs/label-v1-smoke.log`): 15 proposals on the room (sim-trained detector,
  no negatives of furniture), 13 box masks and 2 colour masks, image flagged
  for review with four reasons, sheet and LabelMe file written, 678 ms per
  image on the GPU. The lot layout and the labelling tool take a real frame
  unchanged.

### Step 2: phones-v3.py, textures photographed off real phones

`cell/texture_capture.py`, numpy and cv2 only (imports in `~/env_gputest`
and the Isaac venv; `cell/phones.py` now imports without pxr so the texture
helpers are reachable from the detector venv). Pipeline per capture: the
table is the largest plane in the depth image (RANSAC, 4 mm); the phone the
largest phone-shaped planar region standing more than 4 mm above it
(95 to 190 by 45 to 100 mm, rectangle fill above 0.6), or, with detector
boxes, the region lying mostly inside a box (the box is a hint, not a crop:
the first version cropped to the box and a short box on a two-tone Pixel
back shortened the phone by 15 mm); the colour difference against the table
inside the box when the depth shows nothing standing. The mask is tightened
with the colour edge (the D435 depth edge bleeds) and eroded one pixel (the
half-covered blurred pixels are not phone), its outline is cast onto the
fitted plane and the minimum-area rectangle taken in plane millimetres
(length, width, four corners back in pixels), and the colour image is
rectified by a homography to the stand-in's texture size (512 px along the
length) one millimetre inside the measured edge. The top end goes to the
right as `cell.phones.face_uv` expects: on a back the end with more edge
energy (the camera bump), on a screen the placement (top to the image right,
docs/photo-protocol.md) or `--top`. Output: `assets/phones/<model>_real/<face>.png`,
`sides.png` in the back's rail colour, `measure.json` with the measured size
beside the catalogue's and the difference; a phone outside the catalogue is
named `real_<n>` and gets a `model.json` of its measured size
(`cell.phones.generic_model`, brand "other").

`cell.phones.ensure_asset(model, seed, real_texture=True)` (and
`spawn_phone`, `random_pile`, `dataset-v1.py PHONE_SET=real`, with
`ASSET_DIR` to point elsewhere) builds `assets/phones/<model>_real/phone.usda`
once from whatever faces were photographed, generates the rest for the seed,
and records the real faces on the prim (`phone:realFaces`); the generated
per-seed path is unchanged (tests check both).

Synthetic test before any phone (`phones-v3.py --selftest`,
`tests/test_texture_capture.py`, 12 tests): a generated catalogue texture
"photographed" by a perspective warp onto a plane at 0.38 to 0.60 m, tilted
0 to 20 degrees, yawed 0 to 170 degrees, over a shaded noisy table, blurred
0.8 px, with the exact ray-plane depth put through `cell.depth_noise`'s D435
profile; five models (iphone_11, galaxy_s20, pixel_3, moto_g_power,
oneplus_7t), both faces, five poses, the detector running on every frame
(it fired on all 50, 2.4 boxes a frame).

| | backs (25) | screens (25) | all |
|---|---|---|---|
| recovered | 25 | 25 | 50 of 50 |
| length error, mean abs / max / signed mean (mm) | 0.82 / 2.59 / -0.45 | 0.33 / 0.99 / +0.19 | 0.58 / 2.59 |
| width error, mean abs (mm) | | | 0.37, max 2.23 |
| tilt error, mean abs (deg) | 0.15 | 0.15 | |
| top end by auto | 25 of 25 right | (taken as given) | |
| texture MAE against the original, mean / max (of 255) | 3.47 / 4.91 | 3.70 / 6.63 | 3.58 / 6.63 |
| grey correlation, mean / min | 0.889 / 0.796 | 0.832 / 0.626 | 0.860 / 0.626 |
| MAE of the crop turned 180 deg (what a wrong top would cost) | | | 23.4 mean |
| mask source | | | depth+colour, 50 of 50 |
| time per capture | | | 0.13 s |

By distance the length error stays under 0.8 mm mean (0.38 m 0.45, 0.42 m
0.63, 0.50 m 0.44, 0.60 m 0.74) and the MAE between 3.4 and 3.9. The one
low correlation (0.63) is the oneplus_7t screen, which is nearly flat; its
MAE is 2.35. Before the erosion the sizes read 1.3 to 2.5 mm long (the
blurred edge pixels counted as phone); before the box became a hint the
pixel_3 back at the tilt-0 pose came out 15 mm short with the wrong top
(`logs/phones-v3-selftest.log` keeps only the final run; the earlier numbers are
in this paragraph).

### Step 3: real data (none today), the render and the classifier check

No phone was under the camera (results/hardware-log.md, the second
2026-12-18 entry), so the real-texture path was run end to end on the
self-test's recovered textures instead: `phones-v3.py --selftest
--selftest-assets assets/phones-selftest` wrote the five models' recovered
screen and back (the pose-2 capture of each, 0.42 m, 12 deg tilt) as
real-texture folders; `ensure_asset(real_texture=True)` built the five
`phone.usda` files with `phone:realFaces` = screen, back, sides; and
`HEADLESS=1 LAYOUTS=3 SEED=3 PHONE_SET=real ASSET_DIR=assets/phones-selftest
DATASET_DIR=dataset-real-selftest python dataset-v1.py` under the GPU lock
(`logs/dataset-real-selftest.log`) piled them: 3 layouts, 6 images, 42
instances, 2.2 to 2.5 s a layout, the same rate as the drawn set. The
contact sheet `figures/phones-v3-real-selftest-sheet.png` (`phones-v3.py --sheet`)
shows each texture file beside its rendered crops from the overhead and hand
cameras: the recovered faces render the right way up with the top end at the
cameras' end, no mirroring, no seam.

classify-v2 on the rendered crops (`phones-v3.py --score dataset-real-selftest`,
`logs/phones-v3-score-selftest.log`; the same scorer on dataset-val20's drawn
textures is the baseline, `logs/phones-v3-score-val20.log`):

| uncovered crops | recovered textures (selftest render) | drawn textures (val20) |
|---|---|---|
| backs: n, raw right, confident, confident right | 10, 0.90, 9 (90%), 9 of 9 | 137, 0.87, 113 (82%), 112 of 113 |
| screens: n, raw "screen", confident brand | 4, 1.00, 0 | 92, 0.96, 0 |

So the classifier reads the recovered copies of its own drawn textures as
well as the originals, which is the pipeline check (rectification, scale,
orientation and colour survive a photograph-and-recover round trip at D435
noise); whether it reads real logos is still the open question, and the
same two commands answer it the day a phone is photographed.

Hand-over (real data, day one). Done: `capture-v1.py` (lot and texture
layouts, series, probe, the camera lock), `cell/texture_capture.py` and
`phones-v3.py` (texture pipeline, self-test, score, sheet),
`real_texture` assets in `cell/phones.py` and `PHONE_SET=real` in
`dataset-v1.py`, `docs/photo-protocol.md`; 418 tests in the Isaac venv
(396 before, plus 4 lock, 12 texture, 6 asset), 10 in the Viam venv, all
green; one smoke frame through the lot layout and `label-v1.py`. Not done:
no real phone photographed (the camera points across the room), so no
real texture, no real pile, no real classifier number; the second D435 the
owner mentions is not seen by `rs.context()` yet (one device enumerated),
and `capture-v1.py` takes one serial per call (`--serial`, `--cam cam2`
for the second); the screen face's top end is placement or `--top`, not
detected; the length reads 0.6 mm short on average after the one-pixel
erosion (a half-pixel cast would centre it). Where the next step starts:
point the camera down at a grey mat 0.4 m up, run the texture commands of
docs/photo-protocol.md on one phone, both faces, then `PHONE_SET=real
python dataset-v1.py` and `phones-v3.py --score` on its output; for piles,
`capture-v1.py --lot ...` and the ten lines of docs/labelling.md.
