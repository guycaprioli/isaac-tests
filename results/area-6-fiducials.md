# Area 6: AprilTag fiducials on the table, an extrinsics check for every camera (issue #142)

Branch `issue-142-fiducials`, 2026-12-21, cut from `fix/wrist-cam-tilt` at c958d5a. Owner decisions: tags on the table
(2020-12-20), sim first and now (2026-12-21), the overhead cameras are a pair of RealSense D455 at 1.64 m (cam1 over the pile
patch at y = +0.457 m, cam2 over the pads at y = -0.457 m). Nothing here moves the arm or changes the loop: the check reads
frames and reports.

What exists: `cell/fiducials.py` (layout, detection, per-camera pose solve, drift flag, `RunCheck` for a run),
`cell.build.fiducial_tags` (the tags as textured quads on the sim table), `fiducials-layout-v1.py` (the numbers and the figure),
`fiducials-noise-v1.py` (the check on synthetic frames), `fiducials-v1.py` (Isaac renders: cam1, cam2, wrist),
`FIDUCIALS=1` in `scenario-v1.py`, `fiducials-print-v1.py` (the sheets to print), `tests/test_fiducials.py` (21 tests, CPU).

## 1. Tag choice

**Family: AprilTag 36h11.** 6 x 6 data cells inside a one-cell black border (8 cells across), 587 codes of which 19 are used,
minimum Hamming distance 11, so a misread elsewhere on the table does not pass as a layout tag (the detector also ignores ids
that are not in the layout). Read by OpenCV's ArUco module (`cv2.aruco.DICT_APRILTAG_36h11`, OpenCV 5.1.0 in `~/env_isaacsim`,
`opencv-python-headless` in `requirements-ci-v1.txt`): CPU, **nothing was installed**. No reason found against it; 16h5 and 25h9
need fewer pixels per cell but misread far more often.

**Pixels on target.** D455, 87 degree HFOV, 1280 px: f = 674.4 px. Straight below the camera at 1.64 m that is **0.411 px/mm**
(the issue's 0.56 px/mm was the D435 at 69.4 degrees, f = 922 px; its 0.77 px/mm at 1.2 m is the quad, gone). Off the nadir the
range grows and the slant foreshortens the radial direction; for the layout below (`logs/fiducials-layout-v1.log`):

| tag (ids) | px/mm across / along the radius | tag across | px per cell |
|---|---|---|---|
| long-edge middle (1, 4) | 0.387 / 0.364 | 58 px | 6.8 |
| long-edge corners (0, 2, 3, 5) | 0.348 / 0.294 | 52 px | 5.5 |
| short edge, the camera's own side (6, 8 for cam1; 7, 9 for cam2) | 0.344 / 0.288 | 52 px | 5.4 |
| short edge, far side of the seam (7, 9 for cam1; 6, 8 for cam2), 38 px from the frame edge | 0.326 / 0.258 | 49 px | **4.8 (worst)** |

**Printed size: 150 mm** black square (a plate of 187.5 mm with its one-cell white margin, so one A4 sheet each). A tag wants
about 5 px per cell to read reliably through a real lens; 150 mm gives 4.8 to 6.8 px, 100 mm would give 3.2 to 4.5. If the first real
frames read fewer than seven per camera, reprint at 200 mm on A3 (6.4 px worst; `BIG_M`; every overhead plate then still ends
44 mm inside the table edge). The wrist tags are **50 mm** (62.5 mm plate): the D405 at its 0.35 m hover is at 1.93 px/mm, 96 px across,
12 px per cell.

**Count and placement** (figure `figures/fiducials-layout-v1.png`, positions in `cell/fiducials.py` `LAYOUT`; table frame, x along the
seam, y across, arm base at the origin):

- **Ten overhead tags, ids 0 to 9.** Three along each long edge at y = +-1.05 (x = -0.85, 0, +0.85; ids 0 to 2 north, 3 to 5
  south) and four on the short edges at x = +-1.05, y = +-0.25 (ids 6 to 9: 175 mm either side of the seam, so no tag straddles
  it while the seam gap is unmeasured). **cam1 sees seven (0, 1, 2, 6, 7, 8, 9), cam2 seven (3, 4, 5, 6, 7, 8, 9), four in both
  (6 to 9)**; every one wholly in the frame with 38 px or more to spare.
- **Clear of the working footprints** (nearest plate edge, white margin included, from `fiducials-layout-v1.py`): the arm's
  0.85 m reach 106 mm (ids 1 and 4; the corner tags 407 mm); the 0.36 m pile patch 319 mm; the nearest of the 18 pads or the reject area
  177 mm (id 4); the station 526 mm; the frame columns' flanges 125 mm; the table edge 75 mm. None is on the pile patch, a pad,
  the reject area or the station, and all ten stand beyond the arm's reach.
- **Nine wrist tags, ids 10 to 18** (50 mm). The D405 sees only 0.66 x 0.37 m at its hover, so a wrist tag has to be near the thing
  it watches; that puts three of them inside the reach: 10, 11 and 12 at 0.25 m east, 0.25 m west and 0.25 m north of the pile centre
  (35 to 45 mm clear of the patch). Ids 13 to 18 stand on an arc of radius 0.90 m behind the pads (azimuths 200 to 340 degrees every
  28), 19 mm outside the reach and 90 mm from the nearest pad. The overhead solve never uses ids 10 to 18 (20 px across, 2.5 px per cell).
- **What the wrist sees** (24 tool yaws every 15 degrees, camera 60 mm out from the tool axis, 0.35 m up): over the pile centre one
  or two wrist tags wholly in frame at 17 of 24 yaws (at tool yaw 0, 90 and 180 degrees in the Isaac run: ids 10, 12, 11; at 270 none); over each of
  the **12 outer pads** one at the radial yaw (10 to 15 of 24 yaws); over the 6 inner pads (r 0.46 m) and the reject area **none**, they are 0.44 m
  or more from any tag. The issue asks for one over the pile and one over the pads: met for the pile and the outer pads, not for the inner pads.

Not satisfiable together, and what I did: the issue wants "none under ... a normal arm transit" and a wrist tag at the pile hover.
The overhead tags obey the first rule; the wrist tags cannot (the wrist must be able to see them at a hover, the cup works in the same
circle). They are 35 mm or more from every place a phone is picked or put, never under the cup's target, and used only by the wrist
check. Section 5 shows what that costs.

## 2. The check: `cell/fiducials.py`

`check_frame(image, K, T_nominal, camera, ids=...)`: detect (`cv2.aruco`, sub-pixel corners), solve the camera pose in the table
frame from every detected tag's four corners at once (`solvePnP` SQPNP, then Levenberg-Marquardt), drop a tag whose corners miss the
joint solve by more than 2 px rms and solve again while three remain (a moved or misread sticker), compare with the pose the loop
uses, and return a `FiducialReport`: tags expected from the nominal pose, seen, used, dropped, missing; reprojection error (rms, max);
the camera's displacement (mm, deg); and **`table_mm`**, the number that decides: how far a tabletop point is mislocated when the camera
really at the solved pose is believed to be at the nominal one, worst over a 5 x 3 grid of points under the camera (+-0.8 m along
x, +-0.35 m across: the pile patch for cam1, the pads for cam2). A 5 mm shift reads 5 mm; 0.1 degree of tilt about 3.6 mm at 1.64 m.
Status: `ok`, `drift` over 3 mm, `refuse` over 10 mm, `too_few_tags` (under three used; not an error, never raises on a bad frame), `bad_fit`
(reprojection over 2 px). `RunCheck` collects the reports of a run and prints the summary.

Choices measured on the way:

- **Sub-pixel method.** OpenCV's `CORNER_REFINE_APRILTAG` put corners (+0.36, +0.25) px off the projected truth on rendered tags, `SUBPIX`
  (-0.13, -0.16) with half the scatter, so `SUBPIX`.
- **Principal point.** Isaac renders with the centre at ((W - 1) / 2, (H - 1) / 2). With it the overhead solve lands **0.5 to 0.7 mm and
  0.02 degree** from the renderer's camera pose (0.2 to 0.3 mm at the table); with `calibration.camera_matrix_from_fov`'s (W / 2, H / 2)
  it is 2.1 to 2.2 mm (1.8 to 1.9 at the table). `overhead_K` defaults to the first; a real camera brings its own `ppx, ppy`.

**Thresholds.** Drift **3 mm** at the table (the issue's start value), refusal **10 mm** (proposed, nothing is wired to it):

- Noise floor (`fiducials-noise-v1.py`, synthetic D455 frames, 40 seeds a camera): a good camera reads 0.5 mm with no jitter, 0.9 mm
  mean and 1.45 to 1.6 worst with 0.3 px of random shift per tag, 1.3 mean and 2.4 worst with 0.5 px; **no false flag in 320 frames**. The
  Isaac renders (1.0 px rms reprojection, texture blur) read 0.2 to 0.4 mm over 36 checks (section 4).
- A real 3 mm shift reads 3.5 mm and is flagged 10 of 10 times per camera; 2 mm reads 2.5 and is not; 0.05 degree reads 2.2 (ok), 0.1 degree
  4.0 (drift). 5 mm and 0.5 degree reads 23 mm (synthetic) or 13 mm (Isaac, section 3).
- Why 3: the table-frame calibration's acceptance is 2 mm and 0.2 degree between two cameras (docs/camera-day.md step 7, check 5a); 3 mm
  is that plus the check's own noise (about 1.5 mm worst at a realistic 0.3 px), 3 to 4 times its floor, and the issue's "few millimetres at the
  cup". It is a *calibration quality* flag, not a pick-failure threshold: `calib_off` (the perception's overhead pose 5 mm and 1 degree
  off, 30 mm or so at the table) sorted 10 of 10 (results/area-11-edge-cases.md) because the wrist look re-aims every pick.
- Why 10 for refusal: the loop's wrist look re-hovers when the phone is more than `moved_mm` = 15 mm from the overhead's aim and the
  cup is 15 mm in radius; at 10 mm the overhead aim has used two thirds of that margin and the wrist is no longer a backstop but the only
  aim. The owner may want another number; it is one constant (`REFUSE_MM`).

Tests (`tests/test_fiducials.py`, 21, 0.4 s): layout (unique 36h11 ids, corner order, every overhead plate beyond the reach and clear of
the pile patch, the pads and the station, seven tags each, four shared), the tag plate decodes as its id, detection finds every
expected tag, `pose_from_usd`, a solved pose equals the rendered one (< 2 mm, < 0.1 degree), **the camera nudged 5 mm and 0.5 degree
flags (both cameras)**, thresholds (1 mm ok, 4.5 mm drift, 20 mm refuse, 0.05 degree ok, 0.2 degree drift), pixel noise does not flag,
two tags missing still solve, fewer than three is a status, **a tag under a phone** is missing and the rest pass (and a drifted camera
is still caught without it), **a moved sticker** (30 mm) is dropped as an outlier, the wrist with one tag, `RunCheck`.

## 3. The tags in Isaac Sim: `fiducials-v1.py`

`cell.build.fiducial_tags` writes each tag to `logs/fiducial-textures/` (320 px, 10 x 10 cells) and puts a quad with a
`UsdPreviewSurface` texture on the table at `TAG_Z` = 0.2 mm (paper sticker), upright toward +y, no collision. The cell is built as
`scenario-v1.py` builds it (uf850, tables, frame, 19 pads, station, D455 cameras, the D405 on the flange); headless under the GPU
lock, 30 s (`logs/fiducials-v1.log`, the first run `logs/fiducials-v1-run1.log`; frames `figures/fiducials-v1-*.png`).

- **Texture orientation is right:** all 19 tags decode (36h11 is not mirror symmetric, so a flipped texture would read nothing).
- **cam1 and cam2 at the arm's start pose:** both read **six of the seven expected tags**, the seventh (cam1 id 9, cam2 id 8,
  the far short-edge tag) being under the arm, which in its start pose reaches over it at height (see section 5). Solved pose against the renderer's:
  cam1 0.52 mm and 0.016 degree, cam2 0.68 mm and 0.016 degree; reprojection 1.00 and 0.98 px rms; the check against the nominal pose reads 0.2 and 0.3 mm
  at the table, status `ok`. The stage prim's pose equals the renderer's (0.00 mm) for every camera including the wrist.
- **cam1 nudged 5 mm in x and 0.5 degree about y in the stage:** status **`refuse`, 13.2 mm at the table**, solved displacement 5.5 mm and
  0.51 degree (the true 5 mm and 0.5 degree), flagged.
- **The wrist** at 0.35 m (camera at z = 0.349 and 0.347 m, 0.2 to 0.3 degree off vertical): detections equal the geometric prediction at all six
  hovers: pile at tool yaw 0, 90, 180 degrees saw id 10, 12, 11; yaw 270 none (predicted none); google-3 and motorola-2 radially saw 15 and 16.
  The pose solved from that **one** 50 mm tag is **4.8 to 7.0 mm and 0.29 to 0.67 degree off** the renderer's (3.0 to 9.5 mm at the table) with a
  reprojection of only 0.06 to 0.15 px: the single-tag planar-pose ambiguity, not a detection problem. See the open items.

## 4. In a scenario run: `FIDUCIALS=1 SCENARIO=clutter SEED=100`

`scenario-v1.py` with `FIDUCIALS=1` puts the tags on the table, adds two render-only cameras at the cam1 and cam2 poses with the D455 field of
view (`fid_cam1`, `fid_cam2`; the loop's own cam1 is untouched, and on this base it still has the D435's 69.4 degrees until PR #156 lands),
and wraps `rig.capture`: on the first capture of the pile camera and every `FIDUCIALS_EVERY`-th (default 5), and once more for the
`-after` frame, the two extra cameras are rendered **in the same warm-up steps** as the loop's capture (no extra simulation time) and
`RunCheck.add` runs the check on them. The nominal pose for cam1 is the one the perception uses (`loop.frames.model`, so a `calib_off`
scenario would flag), for cam2 the design pose. A flagged frame prints `RESULT fiducials flag ...` at once; at the end one line per camera
and `row["fiducials"]` in `results/scenarios/<name>.json`. `FIDUCIALS_TAGS=overhead` (default) puts the ten overhead tags on the table,
`all` adds the wrist tags.

Three runs of `SCENARIO=clutter SEED=100` on this tree, one after the other under the GPU lock (`logs/scenario-clutter@*-100.log`,
rows `results/scenarios/clutter@*-100.json`):

| | control, no tags (`@nofid`) | the ten overhead tags, visible to every camera (`@fiducials-overhead`; visible was the only mode when it ran) | all 19 tags, visible (`@fiducials`) |
|---|---|---|---|
| first frame | 10 detections for 10 phones, 13 boxes, detector 40 ms | 10 for 10, **38 boxes**, 524 ms | **13 for 10**, 43 boxes, 529 ms |
| picks ok of attempted, skipped | 12 / 14, 22 | 12 / 13, 23 | 10 / 13, 25 |
| strays found by the clean-up scan | 10 | **28** | **27** |
| operator items the loop reports | 2 | **18** | **17** |
| wall time | 7.3 min | 11.4 min | 9.2 min |
| fiducial checks | none | cam1 and cam2: 18 each, none flagged, worst 0.3 mm | 18 each, none flagged, worst 0.3 and 0.4 mm |

(The older committed row `results/scenarios/clutter-100.json`, git a7aafca, read 12 of 13 and 2 operator items; the loop has changed since, and two
runs of one tree differ in the details anyway, so the control is the one to compare with.)

What the visible-tag runs show is a **detector problem, not a check problem**: the overhead YOLO detector reads the black tags as phones. The clean-up
scan's strays are at the tags' positions (cam1 boxes at (-0.903, 1.035), (-0.045, 1.033), (0.002, 1.004) at tags 0 and 1, at (1.064, 0.206), (1.019, 0.250),
(1.099, 0.237), (1.076, 0.286) at tag 8, at (-1.032, 0.203) at tag 6, with a "brand" read off the tag), each becomes a stray, the loop tries to
re-sort them and reports them. The check itself ran as designed in all of them: 18 checks per camera, none flagged, 0.3 to 0.4 mm worst, six or seven
tags read, never fewer (the others are under the arm at some capture: cam1 never read id 9 in the all-tags run, ids 7 and 9 in the overhead run; cam2 id 8, ids 6 and 8).

So `FIDUCIALS=1` is meant to keep the tags **hidden from the loop's own cameras by default** (their visibility is switched on only while the two fiducial cameras render, in a
capture of their own; one more warm-up of simulation steps per check, so the trajectory is not bit-identical to a run without it, as two runs of one tree
are not either) and `FIDUCIALS_VISIBLE=1` leaves them on the table for everyone, the real cell's case, which needs the detector trained with the tags in view
(or the loop given a fixture mask) before the real tags go down.

**Not verified on the GPU:** the hidden-tag mode (the default of `FIDUCIALS=1`) was written after the three runs above, when the lock queue was already
hours long (four runs of other sessions ahead at 08:05 UTC). Its run is queued (`scripts/with-gpu-lock.sh ... run142d.sh`: a 3-phone, 2-minute sanity run with a
check every capture, then the full `@fiducials-hidden` clutter run), and writes `logs/scenario-clutter@fid-sanity-100.log` and
`logs/scenario-clutter@fiducials-hidden-100.log` in this worktree when the lock comes. What to read in them: `RESULT fiducials: tags on the table: overhead ... shown to
the fiducial cameras only`, the first-frame line must read 10 detections, 13 boxes (as the control) and the strays and operator items must fall back to the control's
(about 10 and 2), with the same 18 checks per camera and 6 to 7 tags seen. If the hidden mode does not hold, use `FIDUCIALS_VISIBLE=1` (the tested path) and treat
the loop numbers as the detector's.

## 5. What the sim showed that the plan did not say

1. **The detector reads the tags as phones** (section 4): with the ten overhead tags on the table for every camera the end-of-run clean-up scan finds 28 strays against
   10 and the loop reports 18 operator items against 2; with all 19 the first frame has 13 detections for 10 phones, the three wrist tags 35 to 45 mm from the pile patch
   being inside the region the loop treats as the pile. The tags are black squares with a white margin, which the sim's phone detector (trained on dark screens) takes for
   a phone. The same will happen to the real detector unless it is trained with the tags in view, or the loop masks the known tag positions as fixtures, before the tags are
   stuck down; that is loop behaviour and not part of this piece. **Decision for the owner:** (a) keep the tags and train the detector and the clean-up with them on the
   table (hard negatives, or a fixture mask from `LAYOUT`), (b) as (a) without ids 10 to 12, which also stand where the pile is picked, (c) no wrist tags at all, the wrist
   checked by the hand-eye board only. A new issue for the detector or mask is the follow-up either way.
2. **The arm in its start pose covers one overhead tag per camera** (cam1 id 9, cam2 id 8: both on the +x side, 1.05 m out). The overhead tags are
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

**What is done.** AprilTag 36h11, ten 150 mm overhead tags (ids 0 to 9) and nine 50 mm wrist tags (10 to 18) laid out for the D455 pair at 1.64 m: seven overhead
tags in each camera (four shared), 4.8 to 6.8 px per cell, all ten beyond the arm's reach and clear of the pile, pads, reject area and station, figure and printable
sheets in `figures/`. `cell/fiducials.py` detects, solves each camera's pose in the table frame and reports the deviation at the table in mm with a drift flag at 3 mm
(noise floor 0.5 to 1.5 mm, a 3 mm shift reads 3.5 and flags 10 of 10); 21 CPU tests including the 5 mm and 0.5 degree nudge, a missing tag, a tag under a
phone and a moved sticker. In Isaac Sim the tags render as textures and all 19 decode; the overhead solve is within 0.5 to 0.7 mm and 0.02 degree of the renderer's
pose; the nudged cam1 is flagged at 13.2 mm; a `FIDUCIALS=1` clutter run (tags visible to every camera) made 18 checks per camera, none flagged, worst 0.4 mm, but the detector read the tags as phones (28 strays against 10, 18 operator
items against 2). **What is not:** the hidden-tag mode that is meant to keep the loop untouched is written but its GPU run is still queued (section 4), the detector or fixture mask that the real tags need is an open follow-up, the wrist
check is coarse with one tag (5 mm and 0.5 degree), the pile-side wrist tags disturb the sim detector (owner decision above), the runtime refusal, auditor note,
operator item, ICD and FMEA rows are not wired, and nothing was measured on hardware. **Camera day picks it up** at docs/camera-day.md step 2b: print
`figures/fiducials-print-v1.pdf` at 100 percent, measure one tag per size, stick the ten overhead tags (the nine wrist ones only if the owner keeps them) at the
`LAYOUT` positions, survey each centre from the base mark to 1 mm and put the surveyed values in `LAYOUT`, measure the sticker thickness for `TAG_Z`; then on the first colour frame
of each overhead camera run `F.check_frame(img, K, F.nominal_pose(cam), cam)` with the camera's real intrinsics: expect seven tags seen (six or seven with the arm
mounted), reprojection under about 1 px, and the deviation at the table is the mounting error to compare with check 5b of step 7. If fewer than seven read, reprint at 200 mm.
