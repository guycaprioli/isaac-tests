# Top-level scripts

One row per `*.py` script in the repository root (and, for the superseded
ones, in `attic/`). "What it showed" carries the headline number from
RESULTS.md where there is one; the full story is in RESULTS.md under the
section named after the script. Status:

- `current`: the latest version of its line, or a probe still worth running.
- `superseded`: an earlier version whose later version covers it. These live
  in `attic/`, kept for the record, and run from the repo root with
  `PYTHONPATH=. python attic/<name>.py`.
- `one-off`: a probe or study kept for the record at the top level, because
  nothing later re-does the same measurement.

Run pattern for all of them: `python name.py 2>&1 | tee name.log | grep -E "RESULT|Error|Traceback"`,
in `~/env_isaacsim` unless the row says otherwise. `HEADLESS=1` runs without a
window where supported. Scripts that need the UFACTORY controller simulator
need the `uf_software` container (see `arm-docker-v1.py`); the Viam scripts need
`viam-server` on one of `viam/cell-local*.json` and run in `~/env_viam`.

| Script | What it showed | Status |
|---|---|---|
| `lite6_smoke.py` | First Isaac Sim run on this machine: the Lite6 asset in the grid environment at 62.4 fps with a window (display capped). | one-off: the first smoke test; `cell-v3.py` and everything after load the 850 in the full cell. |
| `camera_load.py` | Rendering cost of 1280x720 colour + depth cameras copied to the CPU each frame: 1 camera 43.4 fps, 5 cameras 13.2 fps, about 270 MB of GPU memory per camera. | current: the rendering-cost probe; rerun after any dock, driver or Isaac change (no camera_load-v2 exists). |
| `camera_load_gpu.py` | The same probe with the annotators on `device="cuda"`: 53.3 fps for 1 camera down to 19.3 for 5 (camera_load_gpu.log; not in RESULTS.md). | one-off: a variant of `camera_load.py`, not a new version; kept because its numbers are the GPU-side baseline. |
| `importer-v1.py` | Whether `omni.kit.asset_converter` and `omni.kit.tool.asset_importer` load, and an OBJ cube to USD plus a URDF import as proof. Stock: both extensions fail (libxml2.so.2), URDF still imports. With `source scripts/isaac-env.sh`: 0 errors, cube converted (1 mesh, 8 points, 12 faces, 0.1 s). | current: run stock and with isaac-env.sh after any Isaac upgrade (results/area-9-machine.md). |
| `two_cams.py` | Overview camera at 1.6 m shows a phone about 85 px long; a bright spot hid the dark phone; wrist camera tilted and upside down. | superseded by `two_cams-v4.py`. In `attic/`. |
| `two_cams-v2.py` | `EVEN_LIGHT` dome light removed the bright spot; the wrist camera, aimed before the arm settled, ended 14 deg off vertical. | superseded by `two_cams-v4.py`. In `attic/`. |
| `two_cams-v3.py` | Levelling the wrist camera from the renderer's pose after the arm settles: 0.0 deg residual, depth 0.158 to 0.166 m across the frame. | superseded by `two_cams-v4.py`. In `attic/`. |
| `two_cams-v4.py` | Closed-loop Jacobian IK parks the wrist camera 0.25 m over a chosen phone (`PHONE=phone3`): 0.1 deg off vertical, 0.1 mm off centre; found the Lite6 drives weak (joint 4 at 6 deg/s). | current: the last of the Lite6 line and the origin of `cell/ik.py`. |
| `cell-v1.py` | Tables and the braced pipe frame from the build instructions (`cell/geometry.py`, `cell/build.py`): 22 pipes, camera pipe axis at 1.719 m, D435 lens at 1.640 m. | superseded by `cell-v3.py`. In `attic/`. |
| `cell-v2.py` | What the cameras see: D435 footprint 2.27 x 1.28 m at 0.56 px/mm, a phone 86 x 42 px; D405 at 0.25 m 2.70 px/mm; 100 % of the reach disc seen by at least one D435, 27 % by both. | superseded by `cell-v3.py`. In `attic/`. |
| `cell-v3.py` | The UFactory 850 in the cell: asset joint limits match the vendor's, shipped drives slow (11 deg/s) until the effort caps are raised; the wrist camera reaches its goal 0.3 mm and 0.1 deg off. `ARM=lite6` falls back. | current: the cell builder's reference run. |
| `clearance-v1.py` | How high and far the 850 gets against the frame: tool tip to 1.118 m sideways (columns at 1.559 m), 0.098 m margin at the lower ring with the arm centred, 0.21 m under the cameras overhead (datasheet). | one-off: a settled frame-clearance study; `reach-v2.py` answers reach from the controller instead. |
| `tool-v1.py` | Vacuum cup against finger gripper on 200 random loose piles, geometry only: a 20 to 30 mm cup lands on 97 to 99 % of phones, fingers close on 62 %. Decided suction. | one-off: the tool decision study; no simulator, nothing later repeats it. |
| `tool-v2.py` | The four UFACTORY end effectors (cup30, vacuum5, fingers, bio, plus the DP-15 pad variant) as `cell/tools.py` specs on the sort-bench layouts (3 x 8 catalogue phones, one Isaac session per `TOOL=`), tool x condition success and cycle time; `TOOL=table` prints the table from the JSON files. Needs the container for the oracle. | current: the end-effector benchmark (results/area-8-tools.md). |
| `light-v1.py` | Four LED bars on the lower ring put mirror streaks on the table at 0.7 to 0.9 m from centre; a glossy phone there saturates (4 to 10 % of pixels at 255); the dome light does not. | superseded by `light-v3.py`. In `attic/`. |
| `light-v2.py` | A lit white cover over the frame at the bars' total power: 0 % saturation on the dark glossy phone against 4.2 / 10.4 % for bare bars. | superseded by `light-v3.py`. In `attic/`. |
| `light-v3.py` | Path traced, bars pointing up at a matte cover: flat and pitched covers both give no saturation and equal evenness (table std 9); flat about 7 % brighter. Roof shape is not an optical decision. | current: the lighting study the cover design rests on. |
| `reach-v1.py` | Isaac-side Jacobian IK sweep of the tabletop for tool-down picks. Stopped: it under-reports (local method, no branch choice) and took hours. | superseded by `reach-v2.py`. In `attic/`. |
| `reach-v2.py` | Reach map from the 850 controller's own IK: pickable from 0.15 to 0.80 m radius with the 0.20 m tool (861 grid points, 2.15 m2), the pile patch and all eight drop zones inside. Takes seconds. Needs the container. | current: the authoritative reach map. |
| `phones-v1.py` | Generated the eight textured phone stand-ins into `assets/phones/` and checked them with plain USD (mesh, UVs, materials, physics APIs, labels); contact sheet phones-v1-textures.png. No Isaac. | superseded by `phones-v2.py`. In `attic/`. |
| `phones-v2.py` | The stand-ins in the cell under physics and RTX: 16 phones settle (10 on the table, 6 on others, tilts to 15 deg), textures render, segmentation returns `{'class': 'phone', 'model': ...}` per phone. | current: the phone-asset check in the cell. |
| `calib-v1.py` | The camera calibration routine (`cell/calibration.py`) proved on synthetic data; made the ChArUco board (calib-v1-board.png, 10 x 7 of 40 mm, print at 100 %) and the planned poses (calib-v1-poses.json) the later passes use. No Isaac. | current: it made the board and poses. |
| `calib-v2.py` | First calibration in the simulator: the design-planned poses were mostly unreachable (12 of 15 refused with -7, joint 2 past 132 deg); the three that worked gave the camera to 0.9 mm and 0.07 deg. Needs the container. | superseded by `calib-v3.py` and `calib-v4.py`. In `attic/` (it reads calib-v1-board.png and calib-v1-poses.json from its own directory, so copy them next to it to rerun). |
| `calib-v3.py` | Overhead (eye-to-hand) calibration with poses planned through the controller's IK: 16 of 16 detected, camera-to-base 0.40 mm and 0.034 deg off truth after refinement, 0.10 px rms. Needs the container. | current. |
| `calib-v4.py` | Wrist (eye-in-hand) calibration with the board on the table: 16 of 16 detected, camera-to-flange 0.27 mm and 0.033 deg off truth after refinement, solved offset (60.4, 0.3, 0.0) mm against (60, 0, 0). Needs the container. | current. |
| `sim-arm-v1.py` | First pick and place through the SDK-shaped interface on `SimArm`: hover, descend, suction on, lift, carry, release; placed 1 mm from the drop zone in 13.8 s of simulated time. | one-off: the single-pick proof; the sorting loop (`sort-v4.py`) covers it. |
| `sort-v1.py` | First sorting loop in the sim on ground-truth perception, the loop still inside the script. | superseded by `sort-v4.py`. In `attic/`. |
| `sort-v2.py` | The loop moved into `cell/sorting.py`, same ground-truth perception and full camera rig. | superseded by `sort-v4.py`. In `attic/`. |
| `sort-v3.py` | SimArm with the controller as IK oracle and cameras rendered on demand: 10 of 10 placed 1 to 3 mm from the zone centres at 12.0 s per cycle (301 phones/hour) once the drives were tuned. | superseded by `sort-v4.py`. In `attic/`. |
| `sort-v4.py` | The loop on camera perception (overhead masks + depth, wrist depth at the hover): 10 of 10 sorted at 12.3 s per cycle (292 phones/hour); only the mask and model label are still synthetic. Needs the container. | current: the sorting loop's reference run. |
| `sort-bench-v1.py` | The loop over several random piles in one Isaac session: 30 of 33 picks over 4 x 8 phones at 11.9 s per cycle (304 phones/hour); at twice the speed settings 23 of 24 at 6.9 s (about 520 phones/hour). Needs the container. | current: the benchmark. |
| `vision-v1.py` | The geometry half of perception (`cell/perception_vision.py`) against ground truth: uncovered phones located within 0.6 to 1.2 mm and 0.2 deg from the overhead camera; wrist height to a millimetre and tilt to half a degree. | current: the check for `cell/perception_vision.py`. |
| `dataset-v1.py` | Training-image writer: random piles, lighting, table finish and camera jitter; RGB, 16-bit depth, instance masks and COCO annotations from an overhead and a hand camera at 2.1 s per layout (about 3300 images/hour). | current: Phase 3 data source. |
| `detector-v1.py` | Nano YOLO fine-tuned on 600 sim images at 1280 px in 6.8 min: mAP50 0.80, uncovered phones found 100 of 102 overhead, box centre within 3.7 px; model identity the weak part (174 of 223). Runs in `~/env_gputest`. | current: Phase 3 detector smoke test. |
| `catalogue-v1.py` | Builds the 20-model brand catalogue (`cell/catalogue.py`, four models per brand, 2010 to 2020, public dimensions) at three seeds each, 60 phones in 3.5 s with plain USD, and writes the contact sheet catalogue-v1-sheet.png. No Isaac. | current: area 1 step 1; rerun after editing the catalogue. |
| `arm-docker-v1.py` | The real SDK (`cell/arm_real.py`) against UFACTORY's Docker controller for the 850: zero pose [150, 0, 238, 180, 0, 0] matches the Isaac model exactly, controller IK/FK round-trip, error codes -6/-7/-8 as assumed, poses our IK could not reach are reachable. | current: the controller check, rerun whenever the container is rebuilt. |
| `mirror-v1.py` | MirrorArm (`cell/arm_mirror.py`): the SDK drives the controller, Isaac follows by replay. 8 of 8 placed within 3 to 4 mm at 12.7 s per cycle, model within 2 mm and 0.13 deg of the controller at rest. | current: the only runner of the SDK mirror (`cell/arm_mirror.py`), which stays the verification mode against the controller; `mirror-v2.py` drives the Viam mirror. |
| `mirror-latency-v1.py` | Where the mirror's lag comes from: one sim step 8.8 ms wall for 16.7 ms simulated (1.5x real time with no cameras), SDK poll 0.04 ms, controller starts 31 ms after the call; the lag was the drive damping, not the pathway. | one-off: `mirror-v2.py` reports cycle times, not these pathway timings, so nothing later repeats them. |
| `mirror-v2.py` | The sorting loop through Viam (`cell/arm_mirror_viam.py`): 8 of 8 at 14.0 s per cycle with joint moves, 13.2 s with straight lines through the motion service, 14.1 s with every transit planned against the declared cell. | current: the Viam verification mode. |
| `viam-v1.py` | First Viam pass: local viam-server with no cloud account, the `viam:ufactory` module must be built from source; once built, Viam and SDK joint readings agree to 0.00 deg and reads take 0.6 to 0.8 ms. | one-off: the connection probe; `viam-v2.py` tests the arm contract over the same path. |
| `viam-v2.py` | ViamArm (`cell/arm_viam.py`) against the Docker 850: pose conversion round-trips to 1e-6 deg, joint move lands within 0.1 deg in 0.27 s, TCP move within 0.2 mm, SDK agreeing. | current: the ViamArm check. |
| `viam-cam-pub-v1.py` | Isaac side of the Viam camera module: publishes cam1 and wrist colour, 16-bit depth and intrinsics to `~/viam/exchange/` with atomic renames at about 5 Hz (144 ms per round for both cameras). | current: needed to run the Viam camera and vision modules. |
| `viam-cam-v1.py` | The Viam camera module probe: colour frame in 2 ms, colour + depth in 15 to 29 ms, 230k-point cloud in 18 to 24 ms; point clouds put the table at z +0.6 mm (cam1) and +1.0 mm (wrist). | current: the camera-module check. |
| `viam-vision-v1.py` | The detector as a Viam vision service: 8 detections in 34 ms on cam1, 7 of 8 phones at IoU 0.5 (all uncovered ones), object point clouds in 51 ms with centroids 18 mm off (coarse per-box segmentation). | current: the vision-service check. |
| `viam-motion-v1.py` | Viam motion service: straight lines under a linear constraint stay on the line (0.0 mm) and land within 0.4 mm where the module's joint interpolation bowed 3.3 to 19.6 mm; a declared wall is routed round (7.1 s against 3.7 s). | one-off: `viam-motion-v2.py` is a different check (tool and cell geometry), not a rewrite, so this stays for the record of the straight-line and obstacle numbers. |
| `viam-motion-v2.py` | The cup capsule and the cell declared to Viam's planner: the planner lifts over a block the flange would clear but the cup would hit; a straight descend to pick height next to the declared table plans and lands within 0.4 mm in 0.72 s. | current: the planner-with-geometry check. |

Counts: 22 current, 14 superseded (in `attic/`), 8 one-off.
