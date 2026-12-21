# Area 6: AprilTag fiducials on the table, an extrinsics check for every camera (issue #142)

Branch `issue-142-fiducials`, 2026-12-21, cut from `fix/wrist-cam-tilt` at c958d5a. Owner decisions: tags on the table
(2026-12-20), sim first and now (2026-12-21), the overhead cameras are a pair of RealSense D455 (cam1 over the pile patch at
y = +0.457 m, cam2 over the pads at y = -0.457 m). **Camera height: 1.2 m (owner decision of 2026-12-21, issue #162, sent to this
session mid-way).** The first version of this work was laid out for 1.64 m; everything below is the 1.2 m layout, every RESULT line and
table row says `h = 1.2 m`, and the 1.64 m runs are kept only where marked. `cell/geometry.py` still has `OVERHEAD_CAMERA_Z = 1.64`
(issue #162's branch changes it); this piece does not touch it: `cell.fiducials.OVERHEAD_Z` (1.2, overridable with the environment
variable `FIDUCIALS_CAMERA_Z`) is the height every pose and render here uses, and `fiducials-v1.py` and the `FIDUCIALS=1` cameras in
`scenario-v1.py` put the cameras at that height over the geometry's pipe positions. Nothing here moves the arm or changes the loop:
the check reads frames and reports.

What exists: `cell/fiducials.py` (layout, detection, per-camera pose solve, drift flag, `RunCheck` for a run),
`cell.build.fiducial_tags` (the tags as textured quads on the sim table), `fiducials-layout-v1.py` (the numbers and the figure),
`fiducials-noise-v1.py` (the check on synthetic frames), `fiducials-v1.py` (Isaac renders: cam1, cam2, wrist),
`FIDUCIALS=1` in `scenario-v1.py`, `fiducials-print-v1.py` (the sheets to print), `tests/test_fiducials.py` (26 tests, CPU).

## 1. Tag choice (h = 1.2 m)

**Family: AprilTag 36h11.** 6 x 6 data cells inside a one-cell black border (8 cells across), 587 codes of which 23 are used,
minimum Hamming distance 11, so a misread elsewhere on the table does not pass as a layout tag (the detector also ignores ids
that are not in the layout). Read by OpenCV's ArUco module (`cv2.aruco.DICT_APRILTAG_36h11`, OpenCV 5.1.0 in `~/env_isaacsim`,
`opencv-python-headless` in `requirements-ci-v1.txt`): CPU, **nothing was installed**. No reason found against it; 16h5 and 25h9
need fewer pixels per cell but misread far more often.

**Pixels on target, h = 1.2 m.** D455, 87 degree HFOV, 1280 px: f = 674.4 px, **0.562 px/mm** straight below the camera at the table
(the 0.56 of the issue, now right for the D455 at 1.2 m). Footprint 2.28 x 1.28 m (the 16:9 Isaac render of an 87 degree prim; the real
depth stream is 87 x 58, 1.33 m), centred at (0, +-0.457): cam1 sees x within +-1.138 m and y from -0.18 to +1.10 m, cam2 the mirror. Off
the nadir the range grows and the slant foreshortens the radial direction (`logs/fiducials-layout-v1.log`):

| tag (ids) | px/mm across / along the radius | tag across | px per cell |
|---|---|---|---|
| long-edge middle (1, 4) | 0.515 / 0.472 | 67 px | 7.7 |
| long-edge corners (0, 2, 3, 5) | 0.425 / 0.321 | 55 px | **5.2 (worst)** |
| short sides (6 to 13) | 0.43 / 0.33 | 56 px | 5.0 to 5.3 |

**Printed size: 130 mm** black square (162.5 mm plate with its one-cell white margin, one A4 sheet each). A tag wants about 5 px per cell to
read through a real lens; 130 mm gives 5.2 to 7.7 (100 mm would give 4.0 to 5.9, 120 mm 4.8). If the first real frames read fewer than seven per
camera, reprint at 160 mm on A4 landscape or A3 (6.4 px worst, `BIG_M`; the plates then end 80 mm inside the frame edge at the most exposed tag, so check
`fiducials-layout-v1.py` first). The wrist tags are **50 mm** (62.5 mm plate), unchanged by the overhead height: the D405 at its 0.35 m hover is at
1.93 px/mm, 96 px across, 12 px per cell.

**Count and placement** (figure `figures/fiducials-layout-v1.png`, positions in `cell/fiducials.py` `LAYOUT`; table frame, x along the
seam, y across, arm base at the origin). The 1.2 m footprint is smaller than the table (2.44 m), so the corners of the table fall outside it
and the tags stand inside it:

- **Fourteen overhead tags, ids 0 to 13.** Three along each long side at y = +-0.98 (x = -0.90, 0, +0.90; ids 0 to 2 north, 3 to 5 south) and four on each
  short side at x = +-1.0 (y = +0.35 and +0.65 for ids 6 to 9, north; -0.35 and -0.65 for ids 10 to 13, south). The outermost plate edge is at
  x = 1.081 and |y| = 1.061, inside the footprint (1.138 and 1.10) with 29 to 45 px to spare. **cam1 sees seven (0, 1, 2, 6, 7, 8, 9), cam2 seven
  (3, 4, 5, 10, 11, 12, 13), none in both**: at 1.2 m each footprint ends 0.18 m from the seam, so a tag wholly in view of both would have to straddle it,
  and the tables may shift at the seam (the gap is still unmeasured). Each camera therefore solves from the tags on its own table only.
- **Clear of the working footprints** (nearest plate edge, white margin included, from `fiducials-layout-v1.py`): the arm's 0.85 m reach **49 mm** (ids 1 and
  4, the long-edge middles; the corner tags 406 mm, the short sides 134 to 268 mm); the 0.36 m pile patch 268 mm; the nearest of the 18 pads or the reject area
  127 mm (id 4); the station 475 mm; the frame columns' flanges 125 mm; the table edge 144 mm. None is on the pile patch, a pad, the reject area or the
  station, and all fourteen stand beyond the arm's reach.
- **Nine wrist tags, ids 14 to 22** (50 mm), unchanged in position. The D405 sees only 0.66 x 0.37 m at its hover, so a wrist tag has to be near the thing
  it watches; that puts three of them inside the reach: 14, 15 and 16 at 0.25 m east, 0.25 m west and 0.25 m north of the pile centre (39 mm clear of the patch).
  Ids 17 to 22 stand on an arc of radius 0.90 m behind the pads (azimuths 200 to 340 degrees every 28), 19 mm outside the reach and 90 mm from the nearest
  pad. The overhead solve never uses ids 14 to 22 (20 to 30 px across at 1.2 m, 2.5 to 3.8 px per cell).
- **What the wrist sees** (24 tool yaws every 15 degrees, camera 60 mm out from the tool axis, 0.35 m up): over the pile centre one or two wrist tags wholly
  in frame at 17 of 24 yaws; over each of the **12 outer pads** one at the radial yaw (10 to 15 of 24 yaws); over the 6 inner pads (r 0.46 m) and the reject
  area **none**, they are 0.44 m or more from any tag. The issue asks for one over the pile and one over the pads: met for the pile and the outer pads, not
  for the inner pads.

Not satisfiable together, and what I did: the issue wants "none under ... a normal arm transit" and a wrist tag at the pile hover. The overhead tags obey the
first rule; the wrist tags cannot (the wrist must be able to see them at a hover, the cup works in the same circle). They are 39 mm or more from every place a
phone is picked or put, never under the cup's target, and used only by the wrist check. Section 5 shows what that costs.

## 2. The check: `cell/fiducials.py`

`check_frame(image, K, T_nominal, camera, ids=...)`: detect (`cv2.aruco`, sub-pixel corners), solve the camera pose in the table
frame from every detected tag's four corners at once (`solvePnP` SQPNP, then Levenberg-Marquardt), drop a tag whose corners miss the
joint solve by more than 2 px rms and solve again while three remain (a moved or misread sticker), compare with the pose the loop
uses, and return a `FiducialReport`: tags expected from the nominal pose, seen, used, dropped, missing; reprojection error (rms, max);
the camera's displacement (mm, deg); and **`table_mm`**, the number that decides: how far a tabletop point is mislocated when the camera
really at the solved pose is believed to be at the nominal one, worst over a 5 x 3 grid of points under the camera (+-0.8 m along
x, +-0.35 m across: the pile patch for cam1, the pads for cam2). A 5 mm shift reads 5 mm; 0.1 degree of tilt about 3.1 mm at h = 1.2 m.
Status: `ok`, `drift` over 3 mm, `refuse` over 10 mm, `too_few_tags` (under three used; not an error, never raises on a bad frame), `bad_fit`
(reprojection over 2 px). `RunCheck` collects the reports of a run and prints the summary.

Choices measured on the way:

- **Sub-pixel method.** OpenCV's `CORNER_REFINE_APRILTAG` put corners (+0.36, +0.25) px off the projected truth on rendered tags, `SUBPIX`
  (-0.13, -0.16) with half the scatter, so `SUBPIX`.
- **Principal point.** Isaac renders with the centre at ((W - 1) / 2, (H - 1) / 2). With it the overhead solve lands **0.5 to 0.7 mm and
  0.02 degree** from the renderer's camera pose (0.2 to 0.3 mm at the table); with `calibration.camera_matrix_from_fov`'s (W / 2, H / 2)
  it is 2.1 to 2.2 mm (1.8 to 1.9 at the table). `overhead_K` defaults to the first; a real camera brings its own `ppx, ppy`.

**Thresholds.** Drift **3 mm** at the table (the issue's start value), refusal **10 mm** (proposed, nothing is wired to it):

- Noise floor (`fiducials-noise-v1.py`, synthetic D455 frames at h = 1.2 m, 40 seeds a camera): a good camera reads 0.5 mm with no jitter, 0.9 mm
  mean and 1.3 to 1.7 worst with 0.3 px of random shift per tag, 1.2 to 1.3 mean and 2.0 to 2.7 worst with 0.5 px; **no false flag in 320 frames**. (The Isaac
  renders at h = 1.2 m, 0.9 to 1.0 px rms reprojection, read 0.2 to 0.4 mm over about 270 checks, section 4.)
- A real 3 mm shift reads 3.3 to 3.4 mm and is flagged 10 of 10 times per camera; 2 mm reads 2.5 and is not; 0.05 degree reads 1.9 to 2.0 (ok), 0.1 degree
  3.5 to 3.6 (drift). 5 mm and 0.5 degree reads 20.6 mm (synthetic, h = 1.2 m; 13 mm in Isaac at 1.64 m, section 3).
- Why 3: the table-frame calibration's acceptance is 2 mm and 0.2 degree between two cameras (docs/camera-day.md step 7, check 5a); 3 mm
  is that plus the check's own noise (about 1.5 mm worst at a realistic 0.3 px), 3 to 4 times its floor, and the issue's "few millimetres at the
  cup". It is a *calibration quality* flag, not a pick-failure threshold: `calib_off` (the perception's overhead pose 5 mm and 1 degree
  off, 30 mm or so at the table) sorted 10 of 10 (results/area-11-edge-cases.md) because the wrist look re-aims every pick.
- Why 10 for refusal: the loop's wrist look re-hovers when the phone is more than `moved_mm` = 15 mm from the overhead's aim and the
  cup is 15 mm in radius; at 10 mm the overhead aim has used two thirds of that margin and the wrist is no longer a backstop but the only
  aim. The owner may want another number; it is one constant (`REFUSE_MM`).

Tests (`tests/test_fiducials.py`, 21, 0.4 s): layout (unique 36h11 ids, corner order, every overhead plate beyond the reach and clear of
the pile patch, the pads and the station, seven tags each at 1.2 m, none shared), the tag plate decodes as its id, detection finds every
expected tag, `pose_from_usd`, a solved pose equals the rendered one (< 2 mm, < 0.1 degree), **the camera nudged 5 mm and 0.5 degree
flags (both cameras)**, thresholds (1 mm ok, 4.5 mm drift, 20 mm refuse, 0.05 degree ok, 0.2 degree drift), pixel noise does not flag,
two tags missing still solve, fewer than three is a status, **a tag under a phone** is missing and the rest pass (and a drifted camera
is still caught without it), **a moved sticker** (30 mm) is dropped as an outlier, the wrist with one tag, `RunCheck`.

## 3. The tags in Isaac Sim: `fiducials-v1.py` (h = 1.2 m)

`cell.build.fiducial_tags` writes each tag to `logs/fiducial-textures/` (320 px, 10 x 10 cells) and puts a quad with a
`UsdPreviewSurface` texture on the table at `TAG_Z` = 0.2 mm (paper sticker), upright toward +y, no collision. The cell is built as
`scenario-v1.py` builds it (uf850, tables, frame, 18 pads and the reject area, station, the D455 pair at `F.overhead_xyz` = **h = 1.2 m**, the D405 on the flange); headless under the GPU
lock, `logs/fiducials-v1.log` (frames `figures/fiducials-v1-*.png`; the first run at 1.64 m with the first layout is `logs/fiducials-v1-1p64m.log`
and `logs/fiducials-v1-run1.log`). Run 2026-12-21 10:13 UTC, 156 s.

- **Texture orientation is right:** all 23 tags decode (36h11 is not mirror symmetric, so a flipped texture would read nothing); every detection equals the
  geometric prediction from the stage pose (no missing, no unexpected, at all eight views).
- **cam1 and cam2 at the arm's start pose, h = 1.2 m: all seven expected tags read by each** (cam1 [0, 1, 2, 6, 7, 8, 9], cam2 [3, 4, 5, 10, 11, 12, 13]; none seen by both).
  Against the renderer's camera pose the solve is **0.31 mm and 0.015 degree (cam1) and 0.82 mm and 0.027 degree (cam2)**; reprojection 1.02 and 0.92 px rms; the check
  against the nominal pose reads **0.2 and 0.3 mm at the table**, status `ok`. The stage prim's pose equals the renderer's (0.00 mm) for every camera including the wrist.
  (At 1.64 m the arm in its start pose hid one tag per camera, section 5 item 2; at 1.2 m with the tags re-laid for it none is hidden at this pose, but the arm
  still covers tags at other poses during a run: section 4.)
- **Principal point:** with Isaac's (W/2, H/2) convention instead of the pixel-centre ((W-1)/2, (H-1)/2) the same frames read 1.3 mm at the table and 1.4 mm of camera
  offset against 0.1 to 0.3 mm: the pixel-centre one is right and is what `overhead_K` uses. (Worth 1 mm at the table; it matters against a 3 mm flag.)
- **cam1 nudged 5 mm in x and 0.5 degree about y in the stage:** status **`refuse`, 10.6 mm at the table**, solved displacement 5.5 mm and
  0.52 degree (the true 5 mm and 0.5 degree), flagged (`isaac` convention: 9.8 mm, `drift`).
- **The wrist** at 0.35 m (camera at z = 0.349 and 0.347 m, 0.2 to 0.3 degree off vertical): detections equal the geometric prediction at all six
  hovers: pile at tool yaw 0, 90, 180 degrees saw ids 14, 16, 15; yaw 270 none (predicted none); google-3 and motorola-2 radially saw 19 and 20.
  The pose solved from that **one** 50 mm tag is **4.6 to 5.7 mm and 0.32 to 0.47 degree off** the renderer's (2.8 to 7.5 mm at the table) with a
  reprojection of only 0.03 to 0.18 px: the single-tag planar-pose ambiguity, not a detection problem. Status `ok` or `drift` by the 3 mm flag, i.e. the flag cannot be
  used with one wrist tag (section 5 item 3).

## 4. In a scenario run: `FIDUCIALS=1 SCENARIO=clutter SEED=100` (h = 1.2 m)

`scenario-v1.py` with `FIDUCIALS=1` puts the tags on the table (all 23 by default; `FIDUCIALS_TAGS=overhead` leaves out the wrist tags), adds two render-only cameras at the
cam1 and cam2 pipe positions at **h = `FID.OVERHEAD_Z` = 1.2 m** with the D455 field of view (`fid_cam1`, `fid_cam2`; the loop's own cam1 is untouched: it keeps
`geometry.OVERHEAD_CAMERA_Z` = 1.64 m and the D435's 69.4 degrees until #162 and #156 land), and wraps `rig.capture`: on the first capture of the pile camera and every
`FIDUCIALS_EVERY`-th (default 5), and once more for the `-after` frame, the two extra cameras are rendered and `RunCheck.add` runs the check on them. A flagged frame prints
`RESULT fiducials flag ...` at once; at the end one line per camera (with `h=`) and `row["fiducials"]` in `results/scenarios/<name>.json`. Three modes:
`FIDUCIALS_VISIBLE=1` (default, the real cell's case: the tags are on the table for every camera) with `FIDUCIALS_MASK=1` (default) or `0`, and
`FIDUCIALS_VISIBLE=0` (the tags are shown only while the two fiducial cameras render, in a capture of their own).

Runs of `SCENARIO=clutter SEED=100`, 10 phones, h = 1.2 m, all 23 tags, one after the other under the GPU lock (`logs/scenario-clutter@fid-*-100.log`, rows
`results/scenarios/clutter@fid-*-100.json`). The control for the loop's numbers is the hidden-tag run: the tags do not reach the loop's cameras, so it is the run without
tags up to the extra captures. (The three 1.64 m runs of the first layout are `@nofid`, `@fiducials-overhead`, `@fiducials`; they showed the same effect, 28 strays against 10.)

| h = 1.2 m | hidden (control; `@fid-hidden`) | visible, no mask (`@fid-unmasked`) | visible, mask on the pile and the scan only (`@fid-masked-v1mask`) | visible, mask also on the clean-up's overhead frame (`@fid-masked`) |
|---|---|---|---|---|
| first frame | 10 for 10 phones, 13 boxes, 45 ms | **14** for 10, 38 boxes, 536 ms | 12 for 10, 39 boxes, 529 ms | 12 for 10, 39 boxes, 525 ms |
| picks ok of attempted, skipped | 13 / 13, 8 | 10 / 13, 24 | 13 / 13, 8 | **9 / 9, 27** |
| covered skips of hovers | 7 of 21 | 14 of 37 | 7 of 21 | **22 of 36** |
| clean-up scan ran | no | yes: 26 strays, 1 re-sorted | no | yes: 12 strays, 1 re-sorted |
| operator items the loop reports | 2 | **17** | 2 | **8** |
| wall time | 4.5 min | 13.1 min | 4.7 min | 8.3 min |
| fiducial checks per camera | 12, none flagged, worst 0.2 and 0.3 mm | 17, none flagged, worst 0.2 and 0.3 mm | 12, none flagged | 19, none flagged, worst 0.2 and 0.3 mm |
| tags seen per camera | 7 of 7 in every check | 7 of 7 | 7 of 7 | 7 of 7 |
| mask drops | none | none | 111 (ids 14 to 16 only) | 214 (ids 0, 1, 2, 6 to 9: 15; ids 14, 15, 16: 199) |

The same three configurations on a 3-phone run with a check on every capture, where the clean-up scan ran in all of them (`@fid-sanity-v1mask`, `@fid-sanity-masked`,
`@fid-sanity-hidden`; the first two were visible tags with the mask, the first before the clean-up's overhead frame was covered):

| h = 1.2 m, 3 phones | hidden (control) | visible, mask v1 | visible, mask v2 |
|---|---|---|---|
| clean-up strays | 2 (1 re-sorted) | **19** | 4 |
| operator items the loop reports | 0 | **15** | 3 |
| first frame | 4 detections for 3 phones, 35 ms | 5, 514 ms | 5, 509 ms |

What this shows:
- **The check is not affected by anything in the loop.** Seven tags of seven read by each camera in every one of about 270 checks over these runs, status `ok`, worst 0.2 and 0.3 mm at the
  table, whatever the arm was doing and whichever tags the detector was reading: at h = 1.2 m with this layout the arm never hid a tag (the first layout at 1.64 m lost one per camera).
- **The unmasked detector is the problem, again:** 14 detections for 10 phones on the first frame, 17 operator items and 26 strays (the clean-up scan at the tags' positions and out of
  reach), a run 3 times as long. The hidden-tag mode holds: 10 for 10, 13 boxes, the same picks and operator items as the control (13 of 13, 2), so `FIDUCIALS_VISIBLE=0` is a usable way to
  run the check with a loop that never sees the tags.
- **The mask as built (sim-side, `plate_mask`, section 5 item 1) removes most of the effect, not all of it.** Strays fall from 19 to 4 and operator items from 15 to 3 on the 3-phone run once the clean-up's overhead
  frame is covered (the first version missed it: `DetectorLoop.overhead_all` replaces the pile filter, so the first mask version never touched the overhead-only strays), but they do not
  reach the control's 2 and 0, and on the 10-phone run the loop with the tags in view and the mask on did worse than the control: 9 of 9 picks and 27 skipped against 13 and 8, covered skips 22 of 36 hovers
  against 7 of 21, 12 strays and 8 operator items (the first masked run, `@fid-masked-v1mask`, looked equal to the control only because its clean-up scan never ran: the run
  left nothing behind, and a result that does not exercise the path says nothing about it). Two runs of one seed differ in the details, so one run does not size the damage, but the direction is clear.
- **Why the mask leaks:** the tags are on the table, so the detector still draws boxes on them (39 boxes against 13, a frame 500 ms instead of 45 ms), and the height gate (4 mm) cannot tell a plate
  from a phone on the overhead's noisy depth: 96 detections on a plate read 4 to 18 mm high and were kept (ids 14, 15, 16: 4.1 to 7.6 mm mostly, id 14 up to 17.9; the thinnest catalogue phone is 6 mm).
  A height gate below 6 mm is below the noise, and one above it would hide phones lying on a plate. The three wrist tags that stand 35 to 45 mm from the pile patch account for 199 of the 214 drops and for most of
  what leaks. **What would work, not done here:** mask at the box, before any depth is read (project each plate's footprint into the camera and drop the detector's boxes that sit on it, wrist frame and
  overhead frame alike), or train the detector so it does not draw them (the owner's decision includes training with the tags in view). Either is a change to the production perception, which needs its
  FMEA row first, and is the follow-up (section 6).

## 5. What the sim showed that the plan did not say

1. **The detector reads the tags as phones** (section 4): with the ten overhead tags of the first layout on the table for every camera the end-of-run clean-up scan found 28 strays against
   10 and the loop reported 18 operator items against 2; with all 19 the first frame had 13 detections for 10 phones, three wrist tags 35 to 45 mm from the pile patch
   being inside the region the loop treats as the pile. The tags are black squares with a white margin, which the sim's phone detector (trained on dark screens) takes for
   a phone. **Owner decision, 2026-12-21 (relayed by the main session): "Keep the tags, mask them and train with tags in view".** All 23 tags stay (the nine wrist tags
   included, 14 to 16 among them); nothing is dropped. Consequences, as built here:
   - **The mask is a sim-side perception filter, `cell.fiducials.plate_mask`:** a detection is dropped from the loop's pile perception and its clean-up scan when its centre
     is on a plate (plate half-size plus 40 mm, the plate's yaw respected) **and** its top face is flat on the table (`z_top` at most 4 mm; a plate is 0.2 mm of paper, the
     thinnest catalogue phone is several mm). A phone lying on or across a plate stands proud, so it is kept and the loop still sees it. The filter changes what
     the detector reports, nothing else: no motion, no pick order, no threshold, no hook. Its effect on the loop is to give the run with the tags the same detections it would
     have had without them; a run without tags is untouched. `FIDUCIALS=1` turns it on with the tags visible (the defaults now: `FIDUCIALS_TAGS=all`, `FIDUCIALS_VISIBLE=1`,
     `FIDUCIALS_MASK=1`; `FIDUCIALS_MASK=0` shows the unmasked detector, `FIDUCIALS_VISIBLE=0` the hidden-tag option) and logs how many detections it dropped, per tag.
     5 CPU tests (`tests/test_fiducials.py`) cover it: a flat detection on a plate drops, one 15 cm away does not, a 7.5 mm phone on a plate stays, the plate's yaw, no pad
     or pile centre is on a plate.
   - **It is not loop behaviour in this piece, and it is not the real mask.** The real cell's equivalent (the detector or the loop ignoring the tag positions, which are
     surveyed on camera day) is a change to the production perception and needs an FMEA row before it is wired (failure modes to cover: a thin object such as a coin or a
     flat dark box lying on a plate within 4 cm is masked and so never reported; a plate that moved or came off; a tag position wrong in `LAYOUT`; the mask hiding a
     real stray in the clean-up scan). This piece shows, in the sim, that a detection-level mask removes most of the strays but not all (section 4); a box-level mask or a trained detector is what is needed.
   - **Training with tags in view** is a line for the synthetic-data work (see the hand-over), not a change here.
2. **At h = 1.64 m the arm in its start pose covered one overhead tag per camera; at 1.2 m none** (first layout, h = 1.64 m. At h = 1.2 m with the re-laid tags no tag was hidden in any of about 270 checks: seven of seven every time, section 4; the exposed ones would be the short-side tags 6 to 13, 134 to 268 mm beyond the reach, and the check needs three of seven) (cam1 id 9, cam2 id 8: both on the +x side, 1.05 m out). The overhead tags are
   beyond the 0.85 m reach, but the arm is at 0.3 to 0.5 m height and the camera is at 1.64 m, so a point on the arm at 0.8 m from the base hides a table point
   at 1.05 m on the far side of it (ray from cam1 at (0, 0.457, 1.64 m) to id 9 at (1.05, -0.25) is at (0.79, -0.08) at 0.4 m height, 0.80 m from the base). Every
   check of the run read six tags for that reason, never fewer. The check needs three, so it works; but "beyond the reach" is not "never covered".
   The tags nearest the arm's side of the seam (ids 6 to 9) are the exposed ones; the long-edge tags (0 to 5, rays at 1.1 m from the base or more) never were.
3. **A single 50 mm wrist tag solves the wrist pose only to about 5 mm and 0.5 degree** (section 3), however clean the detection (0.06 to 0.15 px
   reprojection): the planar pose ambiguity of a small tag at low perspective. The 3 mm flag cannot be used with one wrist tag; the wrist
   report is a coarse "the camera is where the arm's kinematics say, within about 10 mm and 1 degree" check. Better: two tags in view
   (the layout gives that nowhere), 80 mm tags (the largest that fit between the patch and the frame edge at the pile; about 3 mm), or the
   hand-eye board for the wrist and the tags for the overhead pair only.
4. **The inner pads and the reject area have no wrist tag in reach** (0.44 m from the nearest one). The issue's "one over the pads" holds for the 12
   outer pads only.
5. **The fiducial check is blind to what it does not see:** `expected_ids` lists the tags the nominal pose predicts, the report lists the ones missing
   (`never seen [9]`), but a tag lost to a phone or the arm is not told from a tag lost to a camera that moved so far it sees different ones; below
   three tags the status is `too_few_tags`, which an operator must read as "check the cell", not as "all well".
6. **Not done in this piece, by design:** the runtime wiring of the second threshold (refuse to start), the auditor note and the operator item, the ICD
   row and the FMEA row (the two sessions' PRs, #102 and #141, are still open), and the camera-day measurements (they need the table and the cameras).

## 6. Hand-over

**What is done.** AprilTag 36h11, laid out for the D455 pair at **h = 1.2 m** (0.562 px/mm at the table): fourteen 130 mm overhead tags (ids 0 to 13; cam1 sees seven,
cam2 seven, none shared, each at 5.2 to 7.7 px per cell, all beyond the arm's 0.85 m reach, 49 mm at the nearest, and clear of the pile, pads, reject area and
station) and nine 50 mm wrist tags (14 to 22); figure and printable sheets in `figures/`. `cell/fiducials.py` detects, solves each camera's pose in the table frame and
reports the deviation at the table in mm with a drift flag at 3 mm (noise floor 0.5 to 1.7 mm, a 3 mm shift reads 3.3 and flags 10 of 10); 26 CPU tests including the 5 mm
and 0.5 degree nudge, a missing tag, a tag under a phone, a moved sticker and the mask. **In Isaac Sim at h = 1.2 m** (`logs/fiducials-v1.log`, the `@fid-*` scenario runs): all 23 tags render and decode,
each camera reads all seven of its tags in every one of about 270 checks, the overhead solve is within 0.3 to 0.8 mm and 0.03 degree of the renderer's pose (0.2 and 0.3 mm worst against the nominal
at the table in a run), the nudged cam1 (5 mm, 0.5 degree) reads 10.6 mm and is refused, and no check in any run flagged. The wrist reads a tag at 5 of 6 hovers, one tag solves only to about 5 mm and 0.5 degree.
**Owner decision 2026-12-21: keep all 23 tags, mask them, train with tags in view.** The sim-side mask (`cell.fiducials.plate_mask`, on by default with `FIDUCIALS=1`) cuts the clean-up strays on a
3-phone run from 19 to 4 and the operator items from 15 to 3 (control 2 and 0), but does not make the loop with the tags in view equal to the control on the 10-phone run (9 of 9 picks and 27 skipped
against 13 and 8, 8 operator items against 2): section 4. The hidden-tag mode (`FIDUCIALS_VISIBLE=0`) does equal the control (13 of 13, 2 operator items, first frame 10 for 10). **What is not:**
a mask that holds: it needs to act at the detector's boxes (or the detector trained with the tags in view), a change to the production perception that needs an FMEA row first (a thin object on a plate
being masked, a moved or lost plate, a wrong `LAYOUT` position, a stray hidden in the clean-up scan), and surveyed tag positions from camera day; one seed and one run per mode, so the sizes are
indicative; the wrist check is coarse with one tag (5 mm and 0.5 degree); the runtime refusal, auditor note, operator item, ICD and FMEA rows are not wired; nothing was measured on hardware.
**For the synthetic-data work (a line, not a change here):** render the training images with the 23 tags on the table at their `LAYOUT` positions (`B.fiducial_tags`, the same textures), with phones lying
on and beside them, and the tags as background (no box), so the trained detector learns that the black squares are not phones; the unmasked sim detector (`phone-detector-v2`) reads them as phones.
The follow-up is a box-level fixture mask or that retrained detector, with its FMEA row. **Camera day picks it up** at docs/camera-day.md step 2b: print `figures/fiducials-print-v1.pdf`
at 100 percent, measure one tag per size, stick the fourteen overhead tags and the nine wrist ones (the owner keeps all of them) at the `LAYOUT` positions, survey each centre from the
base mark to 1 mm and put the surveyed values in `LAYOUT`, measure the sticker thickness for `TAG_Z`; with the cameras at their real height (set `FIDUCIALS_CAMERA_Z` or
`OVERHEAD_Z` to the measured one) run `F.check_frame(img, K, F.nominal_pose(cam), cam)` on the first colour frame of each overhead camera with its real intrinsics: expect
seven tags seen per camera (the sim never lost one with the arm in the cell), reprojection under about 1 px, and the deviation at the table is the mounting error to compare with check 5b of
step 7. If fewer than seven read, reprint at 160 mm. If the height ends up other than 1.2 m the layout must be re-checked with `fiducials-layout-v1.py` (a camera lower than
1.2 m loses the outer tags, one higher gains frame and loses pixels).
