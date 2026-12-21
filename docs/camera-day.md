# Camera day: the two D435s, the frame and the tables, no arm

PLAN-v2 Area 6 stage 1 (steps 1 to 4), Area 7 steps 2 and 3, and the
"Real-data protocol: presorted lots". Written 2026-12-18 before any hardware
exists, from `cell/geometry.py`, `results/phase-1-cell.md`,
`results/calibration.md`, `results/area-5-viam.md` and
`results/area-3-perception.md`. Every number below is the simulation's
prediction or the design value; the day's job is to measure the real one and
write it next to it in `results/area-6-cameras.md`.

Decision 2026-12-20 (owner, issue #150): the overhead cameras of the cell will be a PAIR of RealSense D455s at
1.64 m, one over the pile and one over the pads, no ceiling over the arm, with the triggered wrist pre-scan. The
D455 has the D435's depth field of view and mounts, so everything below holds with the D435s as stand-ins; the
one addition is step 5b, measure a D455 beside the D435s at 1.2 and 1.64 m if one has arrived, because the pair
decision rests on a baseline model (results/area-3-view-fusion-v2.md, "D455 profile") until a real one is measured.
The quad at 1.2 m is no longer the plan.

Frame of reference, as everywhere in the repo: origin at the arm's base
centre mark on the seam, tabletop z = 0, x along the seam, y across it, z up.
Metres in the code, millimetres in the xArm SDK.

What to have on the table before starting: the two tables set and level, the
frame assembled per the build instructions (v3, braced), the two D435s with
their clamps, USB 3 cables long enough to reach the PC (see step 3), the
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
   table edges), 1.676 m tall above the tabletop, 42.2 mm pipe. Top ring at
   1.676 m, lower ring at 1.067 m. Measure the column-to-column distances on
   both diagonals (design 3.160 m) and the ring heights; a difference of
   more than 10 mm from design goes into `geometry.py`.
4. Camera pipes: parallel to the seam at y = +0.457 and y = -0.457 m
   (`CAMERA_PIPE_Y`, 18 in), resting on the top ring, so their axis is at
   1.719 m (`CAMERA_PIPE_Z`). Measure the real axis height and the real y of
   each pipe at both ends (parallel to the seam within 5 mm over the length).

## 2. Mark the arm's base position (needed for the calibration and for arm day)

1. The base centre is the frame centre on the seam: halfway between the
   columns in x and on the seam line in y. Find it from the column diagonals
   (strings between opposite columns cross at the centre) and mark it on the
   tape or paper across the seam. The arm must end up within 50 mm of this
   mark (`ARM_CENTRE_TOLERANCE`; the lower-ring clearance margin is 98 mm
   centred and 48 mm at 50 mm off, results/phase-1-cell.md, clearance-v1).
2. Mark the x axis: the seam itself. Mark +x along the seam and +y
   (cam1's side, the pile side, the north pipe at y = +0.457; cam2 and the pads
   are on the -y side, its pipe at y = -0.457).
3. Mark the 850's bolt pattern round the centre mark now if the base plate
   drawing is to hand; otherwise just the centre and the x direction.

## 2b. Fiducials on the table (owner decision 2026-12-20, issue #142)

Before the cameras go up, glue the printed AprilTags (family, size and positions from issue #142, once decided)
to the table: the corners and the pad-side edge, none under the pile patch, the pads or the station. Measure each
tag's centre from the base mark with the tape (+-2 mm) and write the positions in results/area-6-cameras.md. Every
overhead camera must see at least three tags; the table-frame calibration in step 7 is then checked against the
tag solve, and the same tags give the runtime drift check later.

## 3. Mounting the cameras

1. Positions from `OVERHEAD_CAMERAS`: cam1 at (0, +0.457, 1.640) m, cam2 at
   (0, -0.457, 1.640), lens straight down. x = 0 means in line with the base
   mark: drop a plumb line from the clamp to the seam mark. Tolerance:
   +-10 mm in x and y (the calibration absorbs the rest; coverage changes by
   less than 1 percent), lens height 1.60 to 1.68 m (px/mm changes 2.5
   percent per 40 mm; 1.64 m gives 0.56 px/mm). The camera underside must
   stay at or above 1.50 m (`CAMERA_MIN_UNDERSIDE_Z`, 59 in); at the design
   height it is 1.627 m.
2. Orientation: the D435's long side (90 mm, the baseline) along the pipe, so
   the wide 69.4 degree axis runs along the seam. Footprint on the table at
   1.64 m: 2.27 x 1.28 m per camera (cell-v2), together covering 100 percent
   of the 0.85 m reach disc with an overlap band y = -0.18 to +0.18 m.
   Level the camera in both axes with a small spirit level on the body;
   residual tilt comes out in the calibration.
3. Cabling: the D435 is USB 3 (5 Gb/s) and at 1280x720 colour plus depth at
   30 fps moves about 220 MB/s. Give each overhead camera its own USB 3 root
   controller if the PC has two (`lsusb -t` shows which root hub each lands
   on); if both must share one controller, run them at 15 fps. The cameras
   hang 1.64 m above the table and about 2.5 m above the floor, so the
   stock 1 m cable will not reach the PC: use active USB 3 cables (3 to 5 m)
   or a powered USB 3 hub on the frame, never a passive extension. Route the
   cables along the camera pipe to a column and down it, cable-tied, outside
   the reach disc (the tool tip reaches 1.118 m sideways; the columns are at
   1.559 m) and clear of where the arm's cable will run.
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
   `align_color_depth` true; `cam1` and `cam2` already carry the serials
   244222072115 and 243322071016 of the two D435s on hand (both streamed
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
   Read the mean and the standard deviation of the bare tabletop in each
   camera; a mean between 140 and 200 and a std under 20 is in range. If
   auto-exposure hunts between frames, fix exposure and gain in the camera
   (the RealSense module takes them as attributes in later versions; else
   `rs-sensor-control`) and record the values.
2. The lit cover: with the bars on, no bar may shine straight at the table.
   The sim's bare bars put mirror streaks on the tabletop at x = +-0.68 m
   and y = +-0.86 m, and a glossy phone there saturated 4 to 10 percent of
   its pixels (light-v1). Look for bright bands at those places; count
   pixels at 255 in each frame (target 0 on the tabletop).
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
   0.56 px/mm: a 150 x 75 mm phone is 86 x 42 px (cell-v2); a 145 mm phone
   81 px. Acceptance: within 5 percent (0.53 to 0.59 px/mm); outside that,
   the lens height is off design and goes into `OVERHEAD_CAMERA_Z`.
6. Depth: the D435 at 1.64 m is good to about 11 mm per pixel (the noise
   model in `cell/depth_noise.py`: 0.5 mm + 0.004 z^2, after Intel's 2
   percent at 2 m). The table plane fit over the bare tabletop
   (`cell.perception_vision.fit_plane`, which `viam-cam-v1.py` runs) must come
   out within 2 mm of flat with a residual standard deviation under 15 mm
   per pixel; holes (zero depth) under 3 percent of the tabletop. A phone's
   8 mm thickness is not resolved; that is expected (results/area-3-perception.md:
   at this noise the overhead locates and ranks by height, nothing more).

## 5b. A D455 beside the D435s (decision 2026-12-20, issue #150)

If a D455 has arrived, clamp it next to cam1 and repeat the depth-noise capture of step 5 with it at 1.2 m and at
1.64 m, same flat target and the same dark glossy and light matte phones. Write both cameras' noise against range
side by side in `results/area-6-cameras.md`. The pair decision expects the D455 at 1.64 m to be about as quiet as
the D435 at 1.2 m (the model says 6.2 mm against 5.3 mm per pixel on the mound top); if the measured ratio is far
from the modelled 50/95, say so there, because the layout rests on it. Without a D455 on the day, the D435 pair at
1.2 and 1.64 m still checks the range-squared half of the model.

## 6. Intrinsics from the cameras

1. The module's `get_properties` returns the colour intrinsics (fx, fy, ppx,
   ppy, distortion model and coefficients). `viam-realsense-v1.py` with
   `SAVE_DIR=calib SERIAL_<cam>=<serial>` saves them per camera as
   `calib/<serial>-intrinsics.json` (the folder `calib/` is new; the dict is
   what `camera_matrix_from_realsense` and `calib-table-v1.py` read).
2. `cell.calibration.camera_matrix_from_realsense(intrinsics)` turns that dict
   into OpenCV's K and distortion. The D435 colour stream reports inverse
   Brown-Conrady with all-zero coefficients, which the function accepts;
   non-zero inverse coefficients raise, and then the depth-aligned colour
   stream (direct model) is the one to use. Design K for comparison:
   `camera_matrix_from_fov(1280, 720, 69.4)` gives fx = 924 px; the real fx
   should be within 3 percent. Measured on the first D435 (serial
   244222072115) at 1280x720: fx 910.69, fy 911.00, principal point (624.97,
   364.58), `inverse_brown_conrady` with zero coefficients, so 1.5 percent
   under the design and 70.2 degrees across. At 640x480 the colour stream is
   a 4:3 crop: fx 607.13, fy 607.33, pp (309.98, 243.05), 55.6 degrees.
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
this height: from 1.64 m a 30 mm marker is 17 px across at 1280x720 (2.4 px
per bit), and the default detector read 10 to 15 of the 35 markers on the
sim's crisp renders; `detect_board` now has a second pass (the image enlarged
twice, small-marker parameters) that brought a whole board in view to 45 to 54
of 54 corners, and the refined solve then met the targets (results/
area-6-hardware.md section 4). Real lenses blur more than the sim: if the
first pass reads under half the corners, print the same layout at twice the
size (`SCALE=2`: 80 mm squares, 60 mm markers, 34 px, on a plotter or four
A3 sheets glued to one board) rather than trust the second pass alone. Keep
every placement wholly inside both images; boards cut by an image edge gave
single-view poses 5 to 16 mm off.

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
   instead of 54, for the rehearsal with the two D435s on the boom stand at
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
   up to 0.15 degrees apart: a flat board seen from 1.64 m has the planar-PnP
   tilt ambiguity (0.1 degree of board tilt is 3 mm of camera position at
   that range), largest for the board straight under the camera, and the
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
- Phone at the pile centre measures 0.53 to 0.59 px/mm (design 0.56, 86 x 42 px).
- Table plane from depth within 2 mm of flat, residual under 15 mm per pixel.
- Table-frame calibration: reprojection rms under 0.5 px per view, the two
  cameras agree on the shared board within 2 mm and 0.2 degrees, the depth
  plane within 3 mm and 0.3 degrees of the solved table.
- Five presorted lots and two mixed lots photographed (about 60 arrangements,
  120 frames per camera), COCO written with the lot labels, the held-out
  lot marked as such.
