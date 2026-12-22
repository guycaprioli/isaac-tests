> **Archived evaluation (owner, 2026-12-22).** Viam is retired from the project: viam-server does not run on agent1 or the cell PC, and nothing here is on the loop's path. Kept for the record and as a dormant motion-planner option (`ViamArm`, `cell/obstacles.py`). See PLAN.md row "Viam retired" and docs/project-review-2026-12-21.md section 6.

# Viam layer

## Starting and stopping (one command)

- `run.sh <config-name> [--no-wait] [--timeout S]`: the cold start. `viam/run.sh cell-local-vision`
  resolves the name to `~/viam/config/<name>.json` (copying the repo file there if it is missing,
  and saying so if the two differ), checks the `uf_software` container is running and that the 850
  answers on ports 502 and 30002 (if not, `docker exec -d uf_software /xarm_scripts/xarm_start.sh 6 12`
  and a wait of up to 40 s), reports the age of the newest frame in each sim camera's exchange
  folder, stops the viam-server it started earlier (pid file `~/viam/run/viam-server.pid`, the whole
  process group so the modules die with it; never a server it did not start: a stranger on the bind
  port makes it exit 1 with the pid named), starts viam-server with `-no-tls` and its log appended to
  `~/viam/logs/viam-server-<name>.log` (`viam-server-latest.log` is a symlink to it), then runs
  `status.py` until every component and service in the config reports ready and prints the table.
  Exit 0 when all are ready, 2 with the names of the ones that are not (the server is left running
  for inspection), 3 if the server never answered. Measured cold starts: `cell-local` 5.8 s,
  `cell-local-vision` 7.3 s (results/area-5-viam.md). Hold `~/.cell-locks/controller` around it.
- `stop.sh`: stops that server (SIGTERM to the group, SIGKILL after 20 s) and removes the pid file;
  lists any viam-server it did not start and leaves it alone.
- `status.py CONFIG.json [--once] [--timeout S]` (`~/env_viam`): the machine status through the
  Python SDK as a table of name, api, model, state and error for every resource the config
  declares; a resource the server never lists (unregistered model, module that failed to start)
  shows as `missing`.
- `VERSIONS.md`: pinned versions (viam-server, module tags and commits, the patch, SDKs per venv,
  container digests) and the exact build commands.
- `viam-server.service`: a systemd user unit template (Type=forking over run.sh and the pid file).
  Not installed; the comments in it say how, no sudo.
- The simulator patch is in the binary but off unless the module's `env` sets
  `VIAM_XARM_TOLERATE_ENABLE_TIMEOUT`: the sim configs (`cell-local`, `-cameras`, `-vision`,
  `-capture`) set it, `cell-local-real.json` does not.

## Configs and the arm module

- `cell-local.json`: a viam-server config with no cloud account: the
  `viam:ufactory:xArm850` arm on the Docker controller at 127.0.0.1:502,
  served on 127.0.0.1:8080 without TLS. `viam/run.sh cell-local` starts it (by hand:
  `~/viam/bin/viam-server.AppImage -config ~/viam/config/cell-local.json -no-tls`).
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
  answers get_images (colour as JPEG, depth as Viam raw depth), get_point_cloud
  (binary PCD from depth and intrinsics) and get_properties. Started by
  viam-server through `run.sh` (the `~/env_viam` interpreter).
- `cell-local-cameras.json`: the arm config plus this module and three cameras,
  `cam1`, `wrist` and `station`, reading `~/viam/exchange/<name>/` (the same
  three stanzas are in `cell-local-vision.json` and `cell-local-capture.json`).
- `../viam-cam-pub-v2.py` (Isaac venv) renders and publishes the cameras at a
  set rate: cam1, the wrist-height camera and, with `STATION=1` (the default),
  the under-view station's camera from `cell.build.station` as `station`;
  `BOX=x,y,sx,sy,sz` stands an undeclared box on the table for the
  live-obstacle test. `../viam-cam-v1.py` (`~/env_viam`) fetches images, depth
  and point clouds through the SDK and checks the point cloud against the
  table; `CAMS=station` points it at the station camera.
- The station camera on hardware (Area 5 step 7): `cell-local-real.json` has a
  `station` stanza as a `viam:camera:realsense` at 640 x 480 with a blank
  serial. The owner's D405 (serial 261122272404) can be either the station
  camera or the wrist camera: put its serial in whichever stanza it is mounted
  as, and the other D405 stanza stays blank (or becomes a USB camera module if
  a webcam is used there instead).

## The RealSense module and the real-camera config

- `viam:camera:realsense` 0.23.0 (github.com/viam-modules/viam-camera-realsense, C++, Conan 2
  and CMake) is built from source in Viam's toolchain container, since the release has no binary:
  ```
  docker run --rm -v ~/viam/src/viam-camera-realsense:/src -v ~/viam/src/conan2-home:/root/.conan2 \
    -w /src ghcr.io/viamrobotics/cpp-sdk-conan-ubuntu:jammy bash -lc './bin/build.sh'
  ```
  then `tar xzf module.tar.gz` into `~/viam/modules/realsense/`. The binary links only system
  libraries (GLIBC 2.34 needed, the host has 2.43) so `run.sh` there is one `exec` line.
  `~/viam/src/conan2-home` is the container's conan home copied out once, so profiles, the viam
  remote and the package cache persist between builds.
- `cell-local-real.json`: the vision config with the sim camera module swapped for the realsense
  local module and three `viam:camera:realsense` cameras, `cam1` and `cam2` at 1280 x 720 and
  `wrist` at 640 x 480, `serial_number` "" until the serials are read from the module's startup
  log, `sensors` color and depth, `align_color_depth` true. With no camera plugged in each camera
  logs `[constructor] failed to start a device` and stays a resource build error; the module
  itself stays up. On hardware day run `sudo ~/viam/modules/realsense/install_udev_rules.sh`
  once (viam-server skips a local module's `first_run.sh`).
- `sim_camera` is a drop-in for the real module: source `color` as `image/jpeg`, source `depth` as
  `image/vnd.viam.dep` (the C++ SDK's `encode_depth_map` layout), a point cloud with
  `FIELDS x y z rgb` in metres, a `sensors` attribute, and the real module's other attributes
  accepted and ignored. `../viam-cam-v2.py` checks all of that against Viam-side consumers (the
  SDK's depth decoder and viam-server's `transform` camera, whose `rotate` step projects our
  depth bytes into a Go point cloud equal to the depth image pixel for pixel);
  `realsense-load-test-8081.json` and `sim-dropin-test-8081.json` are the two test configs for a
  second viam-server on port 8081. Details and numbers in `../results/area-5-viam.md`.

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

## Local data capture

- `cell-local-capture.json`: the vision config plus a `data_manager` service (sync off, no account)
  capturing colour JPEGs from `cam1-color` (a colour-only sim camera on cam1's exchange folder) at
  0.2 Hz and `arm850` joint positions at 1 Hz into `~/viam/data`: 15.8 MB per hour measured
  (1.34 GB per hour if depth is added). `data-README.md` has the layout, the sizes and how to
  prune; `capture-read.py` (`~/env_viam`) lists and exports the captured files.

## The tool and the cell in the planner

- Every config now carries a `cup` component (`rdk:builtin:fake` generic) whose
  frame is a child of `arm850` at the TCP, 200 mm along the tool, with a capsule
  geometry (radius 15 mm, length 200 mm) running back to the flange. The motion
  service plans with it, and `get_pose("cup", "world")` is the TCP.
- `ViamArm.world_state()` declares the two table tops (top face 15 mm below the
  real one, so a 10 mm pick is not a collision) and the 22 frame pipes as
  capsules from `cell.geometry`; every planned move passes it.
- Live obstacles (Area 5 step 6, `cell/obstacles.py`): with
  `ViamArm.live_obstacles = True` (off by default) every transit first fetches
  `live_camera`'s (cam1) point cloud through Viam, puts it in the world frame
  (the sim camera's `meta` pose, or `live_camera_world` from the calibration on
  hardware), drops the table, the pile square, the drop pads (`live_zones`),
  the arm base and a disc round the TCP, clusters the rest on a 20 mm grid and
  adds one axis-aligned box per cluster, widened by 20 mm, to the WorldState;
  the linear moves that follow reuse the boxes. `live_log` holds the cost of
  each refresh (`live_summary()` one line); a failed fetch keeps the previous
  boxes. `viam-motion-v3.py` is the check, `mirror-v2.py LIVE_OBSTACLES=1` the
  sorting run with it on.
