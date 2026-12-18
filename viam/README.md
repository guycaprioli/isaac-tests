# Viam layer

- `cell-local.json`: a viam-server config with no cloud account: the
  `viam:ufactory:xArm850` arm on the Docker controller at 127.0.0.1:502,
  served on 127.0.0.1:8080 without TLS. Run it with
  `~/viam/bin/viam-server.AppImage -config ~/viam/config/cell-local.json -no-tls`.
- `ufactory-module-sim.patch`: applied to
  github.com/viam-modules/viam-ufactory-xarm at v1.1.38 (built with
  `go build -o bin/viam-xarm .`, Go 1.27 in `~/viam/go`). It adds a debug
  trace of every register sent and, when the module's environment has
  `VIAM_XARM_TOLERATE_ENABLE_TIMEOUT` set, tolerates the Docker
  simulator never answering the servo-enable register 0x0B. A real
  controller answers it, so the flag is for the simulator only.
- `../viam-v1.py`: the probe (run with `~/env_viam/bin/python`).

## Cameras from the simulator

- `sim_camera/`: a Python Viam module, model `isaac:camera:sim`, that serves
  frames an Isaac process publishes to an exchange folder (`dir` attribute):
  colour PNG, 16-bit depth in millimetres, intrinsics and camera pose. It
  answers get_images (colour as PNG, depth as Viam raw depth), get_point_cloud
  (binary PCD from depth and intrinsics) and get_properties. Started by
  viam-server through `run.sh` (the `~/env_viam` interpreter).
- `cell-local-cameras.json`: the arm config plus this module and two cameras,
  `cam1` and `wrist`, reading `~/viam/exchange/<name>/`.
- `../viam-cam-pub-v1.py` (Isaac venv) renders and publishes both cameras at a
  set rate; `../viam-cam-v1.py` (`~/env_viam`) fetches images, depth and point
  clouds through the SDK and checks the point cloud against the table.

## The detector as a Viam vision service

- `sim_vision/`: `isaac:vision:yolo`, a vision service running the Phase 3
  Ultralytics checkpoint (`runs/detector-v1/weights/best.pt`) on a camera it
  depends on; get_detections, get_detections_from_camera and
  get_object_point_clouds (depth pixels inside each box above the box's own
  background, as a PCD in the camera frame with a labelled box geometry).
  Runs under `~/env_gputest` (torch, ultralytics, viam-sdk).
- `cell-local-vision.json`: cameras config plus this module and two services,
  `yolo` on cam1 and `yolo-wrist` on wrist.
- `../viam-vision-v1.py` (`~/env_viam`) scores the detections and object point
  clouds against the truth the publisher attaches to each frame.

## The tool and the cell in the planner

- Every config now carries a `cup` component (`rdk:builtin:fake` generic) whose
  frame is a child of `arm850` at the TCP, 200 mm along the tool, with a capsule
  geometry (radius 15 mm, length 200 mm) running back to the flange. The motion
  service plans with it, and `get_pose("cup", "world")` is the TCP.
- `ViamArm.world_state()` declares the two table tops (top face 15 mm below the
  real one, so a 10 mm pick is not a collision) and the 22 frame pipes as
  capsules from `cell.geometry`; every planned move passes it.
