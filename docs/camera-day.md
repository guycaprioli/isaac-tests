# Camera day: the two D455s on frame v4, the tables, no arm

PLAN-v2 Area 6 stage 1 (steps 1 to 4), Area 7 steps 2 and 3, and the
"Real-data protocol: presorted lots". Written 2026-12-18 before any hardware
exists, from `cell/geometry.py`, `results/phase-1-cell.md`,
`results/calibration.md`, `results/area-5-viam.md` and
`results/area-3-perception.md`. Every number below is the simulation's
prediction or the design value; the day's job is to measure the real one and
write it next to it in `results/area-6-cameras.md`.

Decision 2026-12-21 (owner, issue #162; supersedes the pair at 1.64 m of 2026-12-20, issue #150, and the quad of D435s at
1.2 m of 2026-12-19): the overhead cameras of the cell are a PAIR of RealSense D455s at a lens height of **1.2 m** on frame v4,
the whole frame lowered (docs/frame-build-v4-2026-12-21.md, docs/cell-decisions.md decisions 4 and 31), one over the pile
and one over the pads, with the triggered wrist pre-scan. The pair was ordered 2026-12-21. The D435s are no longer in the plan:
the D435 figures that remain below (serials, intrinsics, the first USB tests) are history from the stand-ins, kept because
they were measured. Step 5b is now "measure the D455 depth noise at 1.2 m against the model": the layout rests on a model
scaled from the D435's by the 50 mm / 95 mm baselines (results/area-3-view-fusion-v2.md, "D455 profile"; b = 0.0021 /m,
3.5 mm at 1.2 m) until a real D455 is measured. Timing: the owner moved the bench day to about 5 January 2027, after the
frame is built (docs/cell-decisions.md decision 32); the D455 figures here are the owner's decision as written, arithmetic or
sim results, none of them measured on a D455, and the day's job is still to write the real value next to each.

Frame of reference, as everywhere in the repo: origin at the arm's base
centre mark on the seam, tabletop z = 0, x along the seam, y across it, z up.
Metres in the code, millimetres in the xArm SDK.

What to have on the table before starting: the two tables set and level, the
frame assembled per the build instructions (v3, braced, with the v4 delta of
docs/frame-build-v4-2026-12-21.md: columns cut to 48-3/4 in), the two D455s with their 1/4-20 clamps, USB 3 cables long enough to reach the PC (see step 3), the
printed board (step 7), a tape measure, a straight edge or chalk line, a
feeler gauge or calipers for the seam, a dark glossy phone and a light matte
one, and the presorted lots (step 9). The D405 only matters if it can be held
over the table by hand or on a stand; its real work waits for the arm.

## 1. Measure the frame as built, before anything is mounted

1. Tabletop height above the floor: design 0.889 m (`TABLE_HEIGHT`, 35 in),
   top 44 mm thick. Measure at the four corners and the seam ends; record the
   spread (the sim treats the table as flat; a sag of more than 3 mm matters
   for the pick height later).
2. Seam gap: `SEAM_GAP` is 0.0 in `cell/geometry.py` until measured. Measure
   at three points along the seam with the gauge; also the step in height
   between the two tops. Enter the gap in `geometry.py`; rerun
   `tests/test_geometry.py`.
3. Columns: design centres at x = +-1.117 m, y = +-1.117 m (4 in in from the
   table edges), **1.238 m (48-3/4 in) tall** above the tabletop (frame v4; v3 was 1.676 m), 42.2 mm pipe. Top ring at
   1.238 m, lower ring at 0.627 m (24 in below it; v3 1.067 m). Measure the column-to-column distances on
   both diagonals (design 3.160 m, unchanged) and the ring heights; the four columns should be within 1/16 in of each other;
   a difference of more than 10 mm from design goes into `geometry.py`.
4. Camera pipes: parallel to the seam at y = +0.457 and y = -0.457 m
   (`CAMERA_PIPE_Y`, 18 in), resting on the top ring, so their axis is at
   **1.280 m** (`CAMERA_PIPE_Z`; 50-3/8 in, the ring axis plus one pipe diameter of 42 mm; v3 1.719 m). Measure the real axis
   height and the real y of each pipe at both ends (parallel to the seam within 5 mm over the length). The frame stands about
   2.2 m off the floor with the cover on it (frame v4, "Check overhead"): confirm nothing overhead is lower than 8 ft (2.45 m).

## 2. Mark the arm's base position (needed for the calibration and for arm day)

1. The base centre is the frame centre on the seam: halfway between the
   columns in x and on the seam line in y. Find it from the column diagonals
   (strings between opposite columns cross at the centre) and mark it on the
   tape or paper across the seam. The arm must end up within 50 mm of this
   mark (`ARM_CENTRE_TOLERANCE`; the lower-ring clearance margin was 98 mm
   centred and 48 mm at 50 mm off on the v3 frame, results/phase-1-cell.md, clearance-v1; the v4 lower ring at 0.627 m is at
   the edge of a tool-horizontal stretch, frame v4 section 3, and clearance-v1 is to be re-run on it, so the 50 mm rule is
   the more important here).
2. Mark the x axis: the seam itself. Mark +x along the seam and +y
   (cam1's side, the pile side, the north pipe at y = +0.457; cam2 and the pads
   are on the -y side, its pipe at y = -0.457).
3. Mark the 850's bolt pattern round the centre mark now if the base plate
   drawing is to hand; otherwise just the centre and the x direction.

## 2b. Fiducials on the table (owner decision 2026-12-21, issue #142)

The tags and where they go are decided: results/area-6-fiducials.md, figure `figures/fiducials-layout-v1.png`, positions in
`cell/fiducials.py` (`LAYOUT`). AprilTag family 36h11, twenty-three tags in two sizes, laid out for the overhead D455 pair at **1.2 m** (issue #162; the footprint at that height is 2.28 x 1.28 m and the table corners are outside it, so the tags stand inside x = +-1.08 m).

1. Print `figures/fiducials-print-v1.pdf` (A4, 15 pages: fourteen 130 mm overhead tags, ids 0 to 13, one per page; one page of
   nine 50 mm wrist tags, ids 14 to 22) at 100 percent, matt paper, no "fit to page". Measure one black square with
   calipers per size and write it in results/area-6-cameras.md (130 mm and 50 mm nominal): the solve scales with it.
   Reprint at 160 mm (`BIG_M = 0.160` in `cell/fiducials.py`; run `fiducials-layout-v1.py` to see the plates still fit the frame) if the first frames read
   fewer than seven overhead tags per camera: a tag needs about 5 px per cell and the worst of the layout has 5.2.
2. Stick every tag flat (spray adhesive, no bubbles or lifted corners), top edge toward +y, white margin left on. Measure
   each tag's centre from the arm base mark with the tape (+-1 mm) and write the surveyed x, y into the same file; if a
   surveyed centre is more than 3 mm from the design value, put the surveyed one in `LAYOUT` (the check is only as good
   as these numbers). Measure the sticker thickness and set `TAG_Z` (0.2 mm assumed).
3. Keep the tags off the pile patch, the pads, the reject area and the station: the layout already does; do not add one
   "just there". The fourteen overhead tags are all more than 0.98 m from the base, out of the arm's reach; the nine wrist
   tags are close to the pile (ids 14 to 16, 39 mm from the patch) and 0.90 m out behind the pads (17 to 22).
4. Each overhead camera must read at least three tags (the layout gives seven each, none shared: at 1.2 m the two footprints meet at the seam). After the cameras are
   up and levelled: run the first-frame check on a real colour frame (below), before the board calibration of step 7.
   Then step 7's table-frame calibration is checked against the tag solve, and the tags give the runtime drift check.

The first-frame check, once a colour frame of each overhead camera is saved (PNG) with its intrinsics:

```python
import cv2, numpy as np
from cell import fiducials as F, calibration as C
img = cv2.cvtColor(cv2.imread("cam1.png"), cv2.COLOR_BGR2RGB)
K = ...   # the RealSense colour intrinsics of that serial (step 6), as a 3x3; dist = its 5 coefficients (or None)
rep = F.check_frame(img, K, F.nominal_pose("cam1"), "cam1", dist=None)   # or the calibrated pose from step 7 instead of nominal
print(rep.line(), rep.flags)
```

Read: tags seen against expected, reprojection under about 1 px, and the deviation at the table, which on the first day
is the mounting error (compare with check 5b of step 7) and later the drift. The layout is for cameras at 1.2 m: if they
are mounted at another height, set `FIDUCIALS_CAMERA_Z` (or `F.OVERHEAD_Z`) to the measured one and re-run `fiducials-layout-v1.py` to see which tags are still wholly in the frame. Thresholds: flag over 3 mm, proposed
refusal over 10 mm (results/area-6-fiducials.md).

## 3. Mounting the cameras

1. Positions from `OVERHEAD_CAMERAS`: cam1 at (0, +0.457, 1.200) m, cam2 at
   (0, -0.457, 1.200), lens straight down. x = 0 means in line with the base
   mark: drop a plumb line from the clamp to the seam mark. Tolerance:
   +-10 mm in x and y (the calibration absorbs the rest), lens height 1.20 m +-10 mm (the frame doc's build check is 47 to
   47-1/2 in, 1195 to 1205 mm; px/mm changes 0.8 percent per 10 mm, computed; 1.20 m gives 0.56 px/mm). The camera
   underside must stay at or above 46 in (1.168 m, `CAMERA_MIN_UNDERSIDE_Z`: the 1.12 m software ceiling plus a 50 mm
   budget); the design underside is about 1.187 m. Measure the lens height and the underside and write both next to the
   design values; the 80 mm from the pipe axis to the lens is the v3 D435 figure, so the D455 clamp's offset is a value to
   measure. If the underside is under 1.168 m, shim the clamp (frame v4 step 7) and tell the arm-day owner, because the 50 mm budget under
   the housings is what the 1.12 m ceiling rests on.
2. Orientation: the D455 body is 124 x 26 x 29 mm, hung from its 1/4-20 clamp under the pipe with the long side (124 mm,
   which carries the 95 mm baseline) along the pipe, so the wide 87 degree depth axis runs along the seam. Footprint on the
   table at 1.2 m: 2.28 x 1.33 m per camera (87 x 58 degrees, computed; the sim renders 87 x 56.2 degrees: 2.278 x 1.281 m,
   results/area-3-d455-cell.md), the same ground a D435 covered at 1.64 m (100 percent of the 0.85 m reach disc, cell-v2),
   with an overlap band across the seam about 0.4 m wide, y = about -0.21 to +0.21 m (sim: 0.367 m, y = -0.18 to +0.18). The colour
   stream (90 x 65 degrees) sees more, 2.40 x 1.53 m (computed). Measure the real footprint from the frame edges and write it
   next to these. Level the camera in both axes with a small spirit level on the body; residual tilt comes out in the
   calibration.
3. Cabling: the D455 is USB 3 (USB 3.2 Gen 1, Type-C connector, as the owner's decision states; not re-read in the
   datasheet), so the cable's camera end must be Type-C. At 1280x720 depth plus colour at 30 fps the D435-era figure was
   about 220 MB/s per camera, and the D455's colour has 11 percent more pixels (1280 x 800); with two D455s and the D405 that
   is three USB 3 streams on one host (ICD CAM-19, docs/cell-decisions.md 20). Give each overhead camera its own USB 3 root
   controller if the PC has two (`lsusb -t` shows which root hub each lands on); if both must share one controller, run
   them at 15 fps. The cameras hang 1.2 m above the table and about 2.1 m above the floor, and the cables run along the
   camera pipe at about 2.2 m off the floor, so the stock 1 m cable will not reach the PC: use active USB 3 cables (3 to 5 m)
   or a powered USB 3 hub on the frame, never a passive extension. Route the cables along the camera pipe to a column and
   down it, cable-tied, clear of where the arm's cable will run. Keep them off the lower ring (0.627 m): the tool tip's
   farthest sideways reach at that height is about 1.10 m against the rail at 1.096 m (frame v4 section 3), so the ring can be
   touched; the columns are at 1.559 m and clear.
4. Do not touch the dock. If a camera is plugged into a port on the eGPU
   dock it shares the USB4 link with the GPU; use the PC's own ports.

## 4. The udev rules (the one sudo command) and the first frames

1. `sudo ~/viam/modules/realsense/install_udev_rules.sh` once (it copies
   `99-realsense-libusb.rules` into `/etc/udev/rules.d/` and reloads udev;
   viam-server skips a local module's `first_run.sh`, results/area-5-viam.md).
   Replug the cameras. Measured 2026-12-18 with the first D435 on this
   machine (results/area-6-hardware.md): the module opened the camera
   *without* the rules, because the logged-in user holds an ACL on
   `/dev/video*`; a viam-server started from a service or another user will
   not, so install the rules anyway.
2. The camera-only config exists: `viam/cell-local-cameras-real.json` is
   `cell-local-real.json` with the `arm850` and `cup` components, the
   `ufactory` module and the two YOLO vision services removed (no controller
   exists yet, `run.sh` would otherwise try to start the Docker 850, and the
   detector would take the GPU for nothing on this day). `cam1` and `cam2`
   at 1280x720, `wrist` at 640x480, `sensors` color and depth,
   `align_color_depth` true; `cam1` and `cam2` still carry the serials
   244222072115 and 243322071016 of the two D435s that stood in (no longer in the plan; replace both with the D455 serials
   from the delivery; both D435s streamed
   1280x720 colour and depth at 30 fps together on USB 3, with point clouds,
   results/area-6-hardware.md section 2); which is +y is for step 4 to
   decide, swapping the two serials if need be. Drop `wrist` from the config
   if the D405 is not plugged in (an absent camera is a resource build error
   that `run.sh` reports as not ready); the D405 seen so far has serial
   261122272404. USB: the module logs `USB Type Descriptor: 3.2` on a proper
   port; on a USB 2 link (`2.1`, as on the first test) 1280x720 builds but
   `get_images` answers `no frameset available`; 640x480 colour streams and
   depth comes at 6 fps with point clouds failing
   (`viam/realsense-live-test-8081.json` is that fallback, one camera on port
   8081).
3. `mkdir ~/.cell-locks/controller` (the lock covers viam-server restarts),
   then `viam/run.sh cell-local-cameras-real`. Expected: the realsense module
   logs `Realsense C++ SDK version: 2.57.7`, then per camera
   `[constructor] start for resource cam1 with serial number ...`,
   `Number of connected devices: 2`, a `DeviceInfo:` block with the USB type
   and firmware (the first D435 had 5.13.0.55 against a recommended
   5.17.0.10) and `using width: ... fps: ...` per stream. With blank serials
   the module takes the first unassigned device for each stanza, so cam1 and
   cam2 may be swapped.
4. Serial numbers: read them from `~/viam/logs/viam-server-latest.log` (or
   `rs-enumerate-devices` if librealsense tools are installed), put each into
   its stanza's `serial_number`, identify which physical camera is which by
   covering one lens, and name the +y camera cam1. Commit the config with the
   serials; copy it to `~/viam/config/` (`run.sh` says when the two differ).
5. First images: `CAMS=cam1,cam2 SAVE_DIR=results/area-6-cameras
   SERIAL_cam1=<serial> SERIAL_cam2=<serial> ~/env_viam/bin/python
   viam-realsense-v1.py` reads `get_properties` (intrinsics, saved as
   `<SAVE_DIR>/<serial>-intrinsics.json`, the file step 6 wants), fetches
   colour and depth with timings and saves `<cam>-color.png` and
   `<cam>-depth.png` (16-bit mm). Then
   `VIAM_ADDR=127.0.0.1:8080 ~/env_viam/bin/python viam-cam-v1.py` for the
   point cloud and the table plane fit, and `viam-cam-v2.py` for the depth
   framing.

## 5. What to check in the first images

1. Exposure under the lit cover: the sim's flat cover gave a tabletop mean of
   183 of 255 with a standard deviation of 9 across the table (light-v3).
   The cover is now at about 1.30 m and the bars at 0.67 m (frame v4), and
   the light-v3 re-run at those heights is pending (issue #162), so 183 / 9 is the v3 figure, not a v4 prediction. Read the mean and the standard deviation of the bare tabletop in each
   camera; a mean between 140 and 200 and a std under 20 is in range. If
   auto-exposure hunts between frames, fix exposure and gain in the camera
   (the RealSense module takes them as attributes in later versions; else
   `rs-sensor-control`) and record the values.
2. The lit cover: with the bars on, no bar may shine straight at the table.
   The sim's bare bars put mirror streaks on the tabletop at x = +-0.68 m
   and y = +-0.86 m, and a glossy phone there saturated 4 to 10 percent of
   its pixels (light-v1). Those loci are for the v3 bar height (1.109 m); the bars are now at 0.67 m, so look for bright bands anywhere, and for faint
   shadow bands on the cover from the two camera pipes (frame v4 step 8). Count pixels at 255 in each frame (target 0 on the
   tabletop) and write the loci you find.
3. Glare on glossy phones: put the dark glossy phone at (0.60, 0), then at
   (0.68, 0) and (0, 0.86), the streak loci. Count its pixels at 255 in both
   cameras: the sim's figure under the cover is 0 percent, under bare bars
   4.2 and 10.4 percent. Then the light matte phone (sim mean 233 under even
   light: it must not clip either).
4. The seam: it runs across the middle of both images along the x axis. Note
   how dark the line is (the detector was trained on seamless tables; a dark
   line through a phone's box is a sim-to-real difference to put in the
   writer) and whether the two tops differ in brightness.
5. Phone pixel size: lay a phone of known size at (0, 0.457), the pile
   centre, directly under cam1, and measure its long and short side in pixels in cam1. Expected
   0.56 px/mm: a 150 x 75 mm phone is 84 x 42 px (sim at 1.2 m, results/area-3-d455-cell.md); a 145 mm phone
   81 px. Acceptance: within 5 percent (0.53 to 0.59 px/mm); outside that,
   the lens height is off design and goes into `OVERHEAD_CAMERA_Z`. The colour stream at 90 degrees would give about 0.53 px/mm
   (computed), the lower edge of that window: measure in the stream the detector will receive, and write down which one it was.
6. Depth: the model says a D455 at 1.2 m is good to about 3.5 mm per pixel (`cell/depth_noise.py`, profile D455:
   0.5 mm + 0.0021 z^2, the D435's coefficients scaled by the baselines; a model, not a measurement, step 5b). The table plane fit over the bare tabletop
   (`cell.perception_vision.fit_plane`, which `viam-cam-v1.py` runs) must come
   out within 2 mm of flat with a residual standard deviation under 15 mm
   per pixel (a loose bound from the D435 era; write the measured value next to the model's 3.5 mm); holes (zero depth) under
   3 percent of the tabletop. A phone's 8 mm thickness is about 2.3 sigma per pixel at the modelled noise (computed), against
   under one sigma at the D435's 11 mm behind the conclusion of results/area-3-perception.md that the overhead locates and ranks and nothing more: whether
   it is resolved is for step 5b to measure, not to assume.

## 5b. Measure the D455 depth noise at 1.2 m against the model (decision 2026-12-21, issues #162 and #150)

The cell's layout and the pile-top-derived heights (#114, #161) rest on a depth-noise model for the D455 that was scaled from
the D435's by the baselines (b = 0.0021 /m, a = 0.5 mm: 3.5 mm per pixel at the 1.2 m to the tabletop), not measured. With a
D455 on its clamp at the design height (step 3), repeat the depth capture of step 5 with it: the same flat target (the
bare tabletop, then a flat board), and the same dark glossy and light matte phones. Write the measured per-pixel standard
deviation over a flat patch next to the model's 3.5 mm in `results/area-6-cameras.md`, with the lens height, the exposure and
the frame count. The range-squared shape needs a second range, and the frame fixes the camera at 1.2 m: put a flat board on
blocks with its top at 0.305 m (the top of a 12 in pile, range about 0.9 m), where the model gives about 2.2 mm (computed), and
write both. There is no D435 to measure beside it (the D435s are out of the plan), so the comparison is with the model's
absolute figures. If the measured values are far from the model's, say so there, because the layout rests on it.

## 6. Intrinsics from the cameras

1. The module's `get_properties` returns the colour intrinsics (fx, fy, ppx,
   ppy, distortion model and coefficients). `viam-realsense-v1.py` with
   `SAVE_DIR=calib SERIAL_<cam>=<serial>` saves them per camera as
   `calib/<serial>-intrinsics.json` (the folder `calib/` is new; the dict is
   what `camera_matrix_from_realsense` and `calib-table-v1.py` read).
2. `cell.calibration.camera_matrix_from_realsense(intrinsics)` turns that dict
   into OpenCV's K and distortion. Inverse Brown-Conrady with all-zero coefficients, which the first D435 reported, is
   accepted by the function; non-zero inverse coefficients raise, and then the depth-aligned colour stream (direct model) is
   the one to use. What a D455 reports is a value to measure. Design K for comparison (computed): the depth stream at 87
   degrees and 1280 px gives fx = 674 px (the sim's), the colour stream at 90 degrees and 1280 px gives fx = 640 px; the real
   fx should be within 3 percent. Measured on the first D435 (serial 244222072115, a stand-in, not the D455) at 1280x720:
   fx 910.69, fy 911.00, principal point (624.97, 364.58), `inverse_brown_conrady` with zero coefficients, so 1.5 percent
   under that camera's design and 70.2 degrees across; at 640x480 the colour stream was a 4:3 crop: fx 607.13, fy 607.33, pp
   (309.98, 243.05), 55.6 degrees. Those files do not apply to the D455.
3. The D405 (640x480 in the config) reports a direct Brown-Conrady model with
   real coefficients; save it the same way for arm day.

## 7. Table-frame calibration without the arm (Area 6 step 2)

The board: `calib-v1-board.png`, a ChArUco board of 10 x 7 squares of 40 mm
with 30 mm markers, DICT_5X5_100, printed area 400 x 280 mm on a landscape
A3 page at 300 dpi. Print at 100 percent (the PNG carries the dpi), measure
one square with calipers, and if it is not 40.0 mm put the measured value in
the placements file as `square_m` (the marker scales in proportion). Glue the
page to a flat board (foam core or MDF) so it lies flat, and measure that
plate's thickness: it goes in as `board_thickness_m`. Marker size matters at
this height: at 0.56 px/mm (1.2 m with the D455) a 30 mm marker is 17 px across (2.4 px per bit; the same pixel size as the D435
at 1.64 m that these figures were rendered at, by arithmetic, not re-rendered for the D455), and the default detector read 10 to 15 of the 35 markers on the
sim's crisp renders; `detect_board` now has a second pass (the image enlarged
twice, small-marker parameters) that brought a whole board in view to 45 to 54
of 54 corners, and the refined solve then met the targets (results/
area-6-hardware.md section 4). Real lenses blur more than the sim: if the
first pass reads under half the corners, print the same layout at twice the
size (`SCALE=2`: 80 mm squares, 60 mm markers, 34 px, on a plotter or four
A3 sheets glued to one board) rather than trust the second pass alone. Keep
every placement wholly inside both images; boards cut by an image edge gave
single-view poses 5 to 16 mm off.

Reference: the fiducial tags glued in step 2b (issue #142) are the second, independent reference for this calibration. Each
camera's pose is also solved from the tags it sees (at least three, tape-measured from the base mark), and the two solves,
the board's and the tags', are written next to each other per camera, with their difference in mm and degrees. No acceptance
number is set here: the tolerance belongs to #142, and the day's job is to measure the real difference. A later drift flag
(ICD v2 CAL-08) compares the live tag solve with the one saved here.

Why a different solve: the hand-eye solvers in `cell/calibration.py` need
flange poses, and there is no arm. Without it each camera's pose comes from
one PnP per board placement and a tape measurement of where the board lies
in the table frame: T_base_cam = T_base_board @ inv(T_cam_board). The table
plane from depth is the independent check.

1. The script exists, three ways in (its docstring has the details):
   `LIVE=1 CAMERAS=<serial1>,<serial2> ~/env_viam/bin/python calib-table-v1.py`
   streams the real cameras through pyrealsense2 (holding
   `~/.cell-locks/camera`), asks for the board centre x y and yaw per
   placement, saves `FRAMES` colour frames per camera on Enter into
   `calib-live-<date>/` with the intrinsics per serial and a
   `placements.json`, then solves (in `~/env_isaacsim` as a subprocess, since
   `~/env_viam` has no OpenCV); `RES=640x480 FPS=30` on a USB 2 link.
   `python calib-table-v1.py <placements.json | folder>` solves saved PNGs
   from any source (the file format is in the docstring: per placement the
   measured `centre_xy`, `yaw_deg` and the image list per camera; per camera
   the intrinsics file; the `board`, the measured `square_m`, and
   `board_thickness_m`, the height of the printed face above the tabletop:
   foam core or MDF; a 5 mm plate forgotten here lifts every solved camera
   by 5 mm, which check 5b would not catch). `SIM=1 HEADLESS=1` renders the
   placements in Isaac Sim and solves them the same way against the stage
   truth. `BOARD=a3` (this section's 10 x 7, `calib-v1-board.png`) or
   `BOARD=a4` (7 x 5 of 40 mm on A4, `figures/calib-a4-board.png`, 24 corners
   instead of 54, for the rehearsal done with the two D435 stand-ins on the boom stand at
   1.2 to 1.6 m). The board pose in the table frame comes from
   `nominal_board_on_table(spec, centre_xy, yaw_deg)` (printed face up, the
   board's x axis along +x of the table, from the id-0 marker corner) with
   the thickness added to z. Numbers in results/area-6-hardware.md.
2. Place the board so its long edge lies along a chalk line parallel to the
   seam at a measured y (the straight edge against the seam sets the line),
   and its outer corner at a measured x from the base mark. Measure both
   with the tape to the millimetre; the board centre is then
   (x_corner + 0.200, y_line + 0.140) for the board's own orientation, which
   `nominal_board_on_table` handles when given the centre. Yaw is 0 or 180
   by construction; mark which way the board's origin corner (the marker
   with id 0) points.
3. Placements per camera, at least four, spread over the footprint: for cam1
   centres near (0.5, 0.15) (the pile), (-0.5, 0.15), (0.5, 0.75), (-0.5,
   0.75), and one in the overlap band at (0, 0) seen by both cameras. Mirror
   in y for cam2. Capture ten frames per placement and average the detected
   corner positions, or run `detect_board` on each and keep the median pose.
4. Solve per placement, then `average_transform` over the placements for
   each camera, then the joint refinement (`cell.calibration.solve_table_camera`:
   the camera pose that minimises the reprojection error of every corner of
   every placement through the tape-measured board poses; the script does
   both and saves the refined one). Report, per placement, the distance of
   its camera pose from the average. Expect single placements 1 to 4 mm and
   up to 0.15 degrees apart: a flat board seen from this height has the planar-PnP
   tilt ambiguity (0.1 degree of board tilt is 3 mm of camera position at
   1.64 m, where these figures were rendered, and about 2 mm at 1.2 m, computed), largest for the board straight under the camera, and the
   tape adds its millimetre. The average cancels most of it when the
   placements mix yaw 0 and 180; the refinement is better still (sim: the
   average 1.2 mm, the refinement 0.7 mm on the synthetic warped-page check; on the Isaac renders at the plain A3 size the per-placement average missed the 2 mm target and only the refinement passed, and the SCALE=2 poster render gave 1.32 and 0.97 mm (results/area-6-hardware.md), on rendered views whose detector
   noise is 0.06 px). The acceptance is on the refined pose.
5. Checks: (a) the board seen by both cameras at (0, 0) must land at the
   same place in the table frame through both solved poses, within 2 mm and
   0.2 degrees (Area 6 step 2's acceptance); (b) the solved camera position
   against the tape measurement of the mounting, within 10 mm (the plumb
   line); (c) the table plane from the depth image (step 5.6) expressed in
   the table frame: normal within 0.3 degrees of +z and height within 3 mm
   of 0; (d) reprojection rms per view under 0.5 px (the sim had 0.10 to
   0.17 px; real lenses and printing add some).
6. The script saves the two poses as `calib/table-frame-<serial>.json`
   (`OUT_DIR` to change the folder) in the `T_base_cam` convention of
   `cell/calibration.py` (OpenCV camera frame; the sim's camera prims are a
   half turn about x away, `T_USD_FROM_CV`), with the K and distortion used,
   the reprojection rms, the per-placement spreads, the tape error and
   `camera_world_rowvec`, the USD camera-to-world in the row-vector layout
   `cell/perception_vision.py`'s `CameraModel.from_intrinsics` takes. Check
   5a (the shared board through both cameras) is scored on the board's
   position, 2 mm, for placements where both cameras see at least three
   quarters of the corners; the rotation difference is printed for
   information only, because a flat board's single-view tilt is loose by
   0.1 to 0.3 degrees at this range (planar PnP; synthetic A4 views at 1.3 m
   gave 0.03 to 0.31 degrees between two perfectly calibrated cameras), so it
   measures the board views, not the cameras. Check 5c (the depth plane) is
   not in the script: run `viam-cam-v1.py`'s plane fit and compare by hand.
   Arm day's hand-eye solve must agree with these within 2 mm.

## 8. Rebuild the sim from the measurements (Area 7 step 3)

Enter the measured table height, seam gap, column positions, ring heights,
pipe y and camera positions in `cell/geometry.py` (one commit), run
`tests/test_geometry.py`, then `HEADLESS=1 python cell-v3.py` under the GPU
lock for the coverage images and `cell-v2`'s px/mm print, and compare
`figures/cell-v3-cam1.png` with the real cam1 frame of the empty table: the seam, the
column feet and the pipe shadows should sit at the same pixels within 10 px.

## 9. The presorted-lot photos (the real-data protocol)

What this produces: brand-labelled real images with no hand labelling, for
Area 1 step 5 (the brand classifier on real crops, target confident accuracy
above 0.95) and Area 2 step 4 (300 labelled real images, the sim-trained
detector scored on them).

1. Lots: one per brand zone, Apple, Samsung, Google, Motorola and "other",
   20 to 40 phones each, presorted by hand and checked twice (one wrong phone
   in 40 is a 2.5 percent label error, which is above the 2 percent
   wrong-among-confident rule the threshold is set to; PLAN-v2). Include old
   and odd models, cases and no cases, cracked screens.
2. Per lot, a dozen arrangements: dump the lot in the pile patch (a 0.36 to
   0.45 m square centred at (0, 0.457), inside cam1's footprint), capture
   cam1 and cam2 colour and depth, shuffle by hand (turn some over, spread
   some, stack some), capture again. Vary across the arrangements: face up
   against face down (aim for half and half; the brand lives on the back,
   results/area-1-brands.md classify-v1 pass 3), loose against stacked, the
   lot also on the pads' side of the table under cam2.
3. Lighting variants, at least two arrangements each: the lit cover with the
   bars at full power (the default), bars at half power, cover off (bare
   bars), room light only. Record which.
4. Recording: a folder per capture, `data/real/<date>/<lot>/<arrangement>_<lighting>/`
   with `cam1.png`, `cam2.png`, `cam1-depth.png`, `cam2-depth.png` (16-bit
   PNG in millimetres, as the writer saves depth) and a `meta.json` with the
   lot brand, the arrangement number, the lighting, the camera serials, the
   exposure settings and the time. `data/real/` is new; add it to
   `.gitignore` like `dataset-*/` and back it up elsewhere (a day's captures
   at 1280x720 colour plus depth are about 4 MB a frame, under 2 GB in all).
   A paper log beside the table with lot, arrangement and lighting per
   capture is the cross-check for `meta.json`.
5. The mixed lot: one lot with a written list of every phone (brand and
   model), photographed once laid out in a grid with a card per phone, then
   dumped and photographed in six arrangements. This lot is the held-out set:
   it is never used for training or threshold setting, and its per-zone
   counts against the list are the acceptance number on arm day.
6. Keep a second mixed lot, also listed, for threshold calibration, so the
   held-out one stays untouched.

## 10. COCO for the real photos

1. The writer's format (`dataset-v1.py`): `images` with `id`, `file_name`,
   `depth_file`, `width`, `height`, `camera`, `fx`, `fy`, `cx`, `cy`,
   `camera_world`; `categories` with `id`, `name` and `brand`; `annotations`
   with `image_id`, `category_id`, `bbox` [x, y, w, h], `area`,
   `segmentation` polygon and `iscrowd` 0. Real images carry the same keys,
   with `camera_world` from the table-frame calibration, `fx` to `cy` from
   the real intrinsics, and no `truth` block.
2. `label-v1.py` (to write, Area 2 step 4): run the one-class detector
   (`runs/phone-detector-v2/weights/best.pt`, mAP50 0.92 on sim, in
   `~/env_gputest`, the `detect-boxes-v1.py` path) over every real image to
   propose boxes; every box in a presorted lot's image gets the lot's brand
   as its category; write `annotations.json` per lot folder in the format
   above, with `segmentation` as the box polygon until a mask exists.
3. Correct the boxes in LabelMe or CVAT run locally (no account), then
   export back to the same COCO file. Expect to fix merged boxes on touching
   phones (the sim detector merged 4 of 110) and boxes on cables or cases.
   Record how many boxes needed a correction: that number against the sim
   figure is the detector's sim-to-real gap before any fine-tuning.
4. Score: the sim-trained detector's mAP50 on the corrected real boxes, and
   the brand classifier's confident accuracy on the real crops with the lot
   labels, in `results/area-6-cameras.md`, against the sim's 0.92 and 1.00
   on 64 percent confident (classify-v1 pass 3).

## Acceptance for the day

- Frame and cameras measured and entered in `cell/geometry.py`; seam gap set.
- Both cameras streaming through `viam/run.sh cell-local-cameras-real` with
  their serials in the committed config; udev rules installed.
- Exposure in range, 0 saturated tabletop pixels under the cover, the glossy
  phone's saturated fraction recorded at the three places.
- Phone at the pile centre measures 0.53 to 0.59 px/mm (design 0.56, 84 x 42 px at 1.2 m).
- Table plane from depth within 2 mm of flat, residual under 15 mm per pixel; the D455's measured depth noise at 1.2 m
  written next to the model's 3.5 mm (step 5b).
- Table-frame calibration: reprojection rms under 0.5 px per view, the two
  cameras agree on the shared board within 2 mm and 0.2 degrees, the depth
  plane within 3 mm and 0.3 degrees of the solved table; each camera's tag solve and board solve written side by side.
- Five presorted lots and two mixed lots photographed (about 60 arrangements,
  120 frames per camera), COCO written with the lot labels, the held-out
  lot marked as such.
