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
