# Calibration: calib-v1 to calib-v4

Moved from RESULTS.md on 2026-12-18 (PLAN-v2 area 10 step 2); text unchanged except the calib-v4 heading, which was added because that entry was a bullet under the detector-v1 section.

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


### calib-v4.py (wrist camera, eye-in-hand)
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
