# Local Viam deployment review (external, pasted by the owner 2026-12-20)

Companion to the single-batch technical review (../external-review-2026-12-19.md). Reviewed 14ce60e. Kept as
received; the embedded test is `verification/test_viam_frame_consistency.py`.

## Recommendation
Keep the local Viam server as the camera interface for the next single-batch milestone. Let the Python sorting
process own one detector, brand classification, target selection and batch state. Reserve normal arm and gripper
commands for the vendor SDK after the existing commissioning holds are cleared. Running a separate Viam detector
becomes useful if it can replace the existing detector path cleanly or serve multiple consumers with consistent
observations.

The two-camera test (results/area-6-hardware.md) streamed both D435s over USB 3 at 1280 x 720 with colour and depth.
The 13 and 16 ms median image call times are retrieval timings; they do not establish the age of the frame,
simultaneous capture or an end-to-end detection deadline. The simulator camera (viam/README.md) exercises the same
camera API. The division of responsibility follows docs/sdk-vs-viam.md.

## Engineering decisions
- V1. Select the hardware profile. viam/cell-local-cameras-real.json has two assigned overhead cameras and a wrist
  entry with no serial; viam/cell-local-real.json also declares an arm at localhost, a simulated cup geometry and
  blank camera serials; viam/run.sh prefers installed copies by name and takes a Docker controller path for UFACTORY
  configs. Start with the camera-only profile, select required cameras by serial, omit unused devices, record the
  loaded configuration and calibration IDs, verify camera startup without a controller simulator or arm module. The
  supplied service unit is a template selecting a simulation profile.
- V2. Choose a single detector. The Viam vision configuration selects detector-v1; the sorter (cell/loop_detector.py)
  defaults to phone-detector-v2 in its own worker. Log the checkpoint identity, preprocessing, class list and
  thresholds; compare one recorded frame through each; keep one authoritative inference path for the trial.
- V3. Guarantee a consistent observation. viam/sim_vision/vision_yolo.py capture_all_from_camera fetches another
  frame for object point clouds in a combined request; its frame helper discards returned metadata. Before using
  combined responses for coordinates, obtain one aligned colour/depth pair, run detection once, compute point clouds
  from those exact arrays and boxes, preserve acquisition time and frame identity, expose absent depth and invalid
  observations explicitly.
- V4. Check readiness and restart. viam/status.py checks resource status, not fresh calibrated images. With motion
  disabled, test frozen data, unavailable depth, a missing required camera and a service restart; invalidate old
  observations and plans; require fresh calibrated frames before a new pick; verify startup with no external network.

Expected on the reviewed revision: the V3 test fails once (first frame's image and detection, second frame's 3D label,
two acquisitions). After correction the labels agree and one acquisition occurs.
