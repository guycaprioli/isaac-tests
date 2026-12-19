# Area 5: the Viam stack, steps 1 and 4 (2026-12-18)

PLAN-v2 Area 5 step 1 (the RealSense module from source, ahead of the cameras) and step 4
(the sim camera module as a RealSense stand-in). Machine: agent1, Ubuntu 26.04.1, glibc 2.43,
viam-server 1.0.0 (git 97e1c25f) from the x86_64 AppImage, Docker 29 without sudo. No sudo and
no host packages were used; everything the build needed lives in the container.

## Step 1: viam:camera:realsense built from source

### Source and toolchain
- Source: github.com/viam-modules/viam-camera-realsense, tag `0.23.0` (the latest; tags carry no
  `v`), cloned to `~/viam/src/viam-camera-realsense`. The release has no binary assets (checked
  with the GitHub API), so the registry download the cloud would do has no local equivalent;
  building was the only path.
- Toolchain of record: `ghcr.io/viamrobotics/cpp-sdk-conan-ubuntu:jammy` (Ubuntu 22.04.5,
  glibc 2.35, gcc 11.4, CMake 4.5.0, Conan 2.34.0, ninja), pulled with `docker pull`. Its baked
  default profile is gcc 11, libstdc++11, cppstd 20, Release, and it already has the `viamconan`
  remote (https://viam.jfrog.io/artifactory/api/conan/viamconan) plus conancenter, so the README's
  `conan profile detect` and `conan remote add` steps were not needed; `bin/build.sh` pins
  `compiler.cppstd=17` itself.
- The image's conan home was copied out once so the dependency cache survives container runs:
  `docker run --rm -v ~/viam/src/conan2-home:/out <image> bash -lc 'cp -a /root/.conan2/. /out/'`
  (100 KB of profiles and remotes; now 1.9 GB of packages after the build). Mounting it back at
  `/root/.conan2` keeps profiles, remotes and cache in one place.

### Build
```
docker run --rm --name rs-build \
  -v ~/viam/src/viam-camera-realsense:/src -v ~/viam/src/conan2-home:/root/.conan2 -w /src \
  ghcr.io/viamrobotics/cpp-sdk-conan-ubuntu:jammy bash -lc './bin/build.sh'
```
- `build.sh` exports the vendored librealsense recipe, runs `conan create` with
  `tools.system.package_manager:mode=install` (apt in the container fetched libudev-dev,
  libusb) and `--build=missing`, then `conan install --deployer-package` drops `module.tar.gz`
  into `/src`. Wall clock 2 min 34 s (12:51:31 to 12:54:05, 32 cores), exit 0. Log:
  `logs/realsense-build.log` (lines cut at 300 characters).
- Dependencies resolved (binary packages from the viam remote except the module itself):
  viam-cpp-sdk 0.45.0, librealsense 2.57.7 (Viam's fork of the conancenter recipe),
  libjpeg-turbo 2.1.5, libcurl 8.21.0, libzip 1.11.1, boost 1.90.0, grpc 1.83.1, protobuf 5.27.0,
  abseil 20250127.0, openssl 3.6.1, xtensor 0.26.0, libusb 1.0.26, libudev from the system.
- Output in `~/viam/modules/realsense/` (unpacked from `module.tar.gz`, 117 MB):
  `viam-camera-realsense` (338 MB, RelWithDebInfo, unstripped; a `strip` would cut it to tens of
  MB but was not done), `meta.json`, `99-realsense-libusb.rules`, `first_run.sh`,
  `install_udev_rules.sh`, and our `run.sh`.
- `module.tar.gz` in the source tree is owned by root (the container ran as root); the unpacked
  files are ours.

### Runs on the host: the glibc situation
- `ldd`: the binary links only libudev.so.1, libstdc++.so.6, libm, libgcc_s and libc; librealsense,
  the C++ SDK, gRPC, boost and the rest are static. Symbol versions needed: GLIBC_2.34 at most
  (host glibc 2.43) and GLIBCXX_3.4.30 (host libstdc++ newer). So a binary built against the
  jammy toolchain runs on 26.04 unchanged, and no bundled library or `LD_LIBRARY_PATH` is needed.
  `run.sh` is therefore one `exec` line.
- `./viam-camera-realsense` with no argument prints `Realsense C++ SDK version: 2.57.7`,
  `ERROR: insufficient arguments`, `usage: realsense /path/to/unix/socket` and exits 1.
- `./viam-camera-realsense /tmp/.../rs-test.sock` (the way viam-server starts it) logs
  `[serve] Starting Realsense module`, `Module listening on <socket>` and the two models it
  handles (`rdk:component:camera` `viam:camera:realsense`, `rdk:service:discovery`
  `viam:realsense:discovery`), then `Shutting down gracefully` on SIGTERM (exit 124 from
  `timeout 8`).

### Load test under viam-server on a second port
Config `viam/realsense-load-test-8081.json` (the realsense module and the three cameras from
`cell-local-real.json`, bind address 127.0.0.1:8081, no arm and no YOLO so nothing touched the
controller or the GPU); run while holding `~/.cell-locks/controller` for 42 s (13:11:04 to
13:11:46), the 8080 server left running on `cell-local-vision.json` throughout. Log:
`logs/realsense-load-8081.log`. The lines that matter:
```
WARN  rdk.modmanager.first_run  failed to parse meta.json, skipping first run  {"error":"local non-tarball: did not search for meta.json", ...}
INFO  rdk.modmanager.realsense  Starting module in working directory  {"module":"realsense","dir":"/home/guy/viam/modules/realsense"}
\_ Realsense C++ SDK version: 2.57.7
\_ [serve] Starting Realsense module
\_ Module listening on /tmp/viam-module-621773625/realsense-HTINY.sock
INFO  rdk.modmanager.realsense  Registering component API and model from module  {"API":"rdk:component:camera","model":"viam:camera:realsense"}
INFO  rdk.modmanager.realsense  Registering service API and model from module  {"API":"rdk:service:discovery","model":"viam:realsense:discovery"}
INFO  rdk.modmanager.realsense  Module successfully added  {"module":"realsense"}
INFO  Viam C++ SDK  module/realsense.hpp:1069  [validate] serial_number is empty, first available device will be used
INFO  cam1  module/realsense.hpp:239  [constructor] start for resource cam1 with serial number
INFO  cam1  module/realsense.hpp:246  [constructor] start for resource cam1 number of devices found: 0
INFO  cam1  module/realsense.hpp:1562  [assign_and_initialize_device] Number of connected devices: 0
ERROR cam1  module/realsense.hpp:256  [constructor] failed to start a device
ERROR rdk.resource_manager.rdk:component:camera/cam1  resource/graph_node.go:333  resource build error: rpc error: code = Internal desc = failed to start a device  {"resource":"rdk:component:camera/cam1","model":"viam:camera:realsense"}
```
- The same four lines for `cam2` and `wrist`. That is the expected no-device outcome: a resource
  build error per camera, not a module crash. The module process (pid 140992) was still alive at
  40 s, the log has no crash, restart or exit line, and viam-server kept retrying the three
  builds (16 `failed to start a device` lines in 40 s). Through the SDK `get_machine_status` on
  8081 lists cam1, cam2 and wrist in state 5 (unhealthy) with that error and no camera in
  `resource_names`.
- The `first_run` warning: for a local module viam-server does not run `first_run.sh`, which is
  the step that installs `99-realsense-libusb.rules` with sudo. On hardware day the owner runs
  `sudo ~/viam/modules/realsense/install_udev_rules.sh` once (or copies the rules file into
  `/etc/udev/rules.d/` and reloads udev); without it the cameras may enumerate with no access for
  a non-root viam-server.

### The committed config: `viam/cell-local-real.json`
`cell-local-vision.json` with the sim camera module removed, the realsense local module added
(`executable_path` `/home/guy/viam/modules/realsense/run.sh`) and three `viam:camera:realsense`
components: `cam1` and `cam2` at 1280 x 720, `wrist` at 640 x 480 (a D405 resolution), each with
`serial_number` "" (first unassigned camera; the module keeps a set of assigned serials so three
blank entries take three different cameras, but the serials should be filled in once they are
known from the module's startup log), `sensors` ["color", "depth"] and `align_color_depth` true,
so `depth[v, u]` and `color[v, u]` are the same point, which the mask-based geometry in
`cell/perception_vision.py` assumes. The arm, the cup frame and the two YOLO services are
unchanged; the services point at `cam1` and `wrist`.

## Step 4: the sim camera module as a drop-in for the real one

### What the real module puts on the wire (from its source at 0.23.0 and the C++ SDK 0.45.0)
- `get_images`: source `color` as `image/jpeg` (turbojpeg, quality 75, 4:2:0) and source `depth`
  as `image/vnd.viam.dep`, the SDK's `Camera::encode_depth_map`: the 8 bytes `DEPTHMAP`, width
  and height as big-endian uint64, then big-endian uint16 millimetres row-major (the module
  rescales the D405's 0.1 mm units to mm first). A source is returned only if it is in `sensors`
  and in `filter_source_names`.
- `get_point_cloud`: binary PCD `FIELDS x y z rgb`, `TYPE F F F U`, `SIZE 4 4 4 4`, metres,
  rgb packed 0xRRGGBB, in the colour sensor's frame.
- `get_properties`: colour intrinsics, identity extrinsics, `supports_pcd`.

### Changes to `viam/sim_camera/sim_camera.py`
- Colour is re-encoded from the exchange PNG to JPEG (PIL, quality 75, 4:2:0) and served as
  `image/jpeg`; `get_properties` lists JPEG, raw depth and PCD.
- A `sensors` attribute (list of `color` and/or `depth`, default both) with the real module's
  filter rule; `serial_number`, `width_px`, `height_px` and `align_color_depth` are accepted and
  ignored, so a RealSense stanza works on the sim with only the model changed.
- The point cloud carries `rgb` (packed from the colour image at the same pixel) in the real
  module's layout. `parse_pcd` in `viam-cam-v1.py` and `viam-vision-v1.py` now reads the header
  (FIELDS, SIZE, TYPE) instead of assuming three floats, so both layouts parse;
  `viam-cam-v1.py` takes `VIAM_ADDR` (default 127.0.0.1:8080). No other behaviour changed.

### Verification against Viam-side consumers (`viam-cam-v2.py`, log `logs/viam-cam-v2.log`)
Config `viam/sim-dropin-test-8081.json`: the worktree's sim module serving the existing exchange
frames (`max_age_s` 1e9, since the Isaac publisher was not running and the GPU was not claimed),
plus `cam1-depth` (same folder, `sensors` ["depth"]) and three `rdk:builtin:transform` cameras:
`depth-crop` and `color-crop` (crop 300..700 x 200..500) and `depth-id` (rotate 0 degrees).
Run under the controller lock on port 8081, four short rounds of 23 to 25 s each.
- Source names and mime types: `[('color', 'image/jpeg', 21177), ('depth', 'image/vnd.viam.dep',
  1843224)]` in 30 ms; `filter_source_names=['depth']` returns only `depth`.
- The Python SDK's own decoder, `ViamImage.bytes_to_depth_array()`, gives a 720 x 1280 array
  identical to our parser's (every value), in 40 ms of pure Python.
- viam-server's Go side, the transform camera: `depth-crop` decoded the raw depth as an
  `rimage.DepthMap` (the pipeline detects a depth stream from the decoded type), cropped it and
  served the result as JPEG, which is what RDK does with every transform output
  (`videoSource.Images` encodes `MimeTypeJPEG`); the Gray16 goes through Go's YCbCr encoder, so
  each pixel is `depth >> 8`: 100.0% of the 300 x 400 values equal, max difference 0.
  `color-crop` is a JPEG re-encode of our JPEG: max difference 4, 47% of values equal.
- The decisive check: `get_point_cloud` on `depth-id`. RDK's `rotate` is the one transform that
  keeps the source camera's intrinsics (it reads them from our `get_properties`), and its
  `NextPointCloud` decodes the source as a DepthMap and projects it with
  `depthadapter.ToPointCloud`. Result: `pointcloud/pcd`, `FIELDS x y z`, 921,600 points (one per
  pixel, 11.1 MB) in 409 ms, coordinates in metres; 100.0% of points reproject inside the image
  through our intrinsics and the z of every one equals the depth pixel in millimetres (max
  difference 0.0 mm). So the width and height, the byte order and the row order of our
  `image/vnd.viam.dep` framing are what viam-server itself reads, and the point cloud units
  (metres) match the real module's. A `crop` or `resize` transform carries no intrinsics and
  refuses `get_point_cloud` with "camera intrinsic parameters are not available", also with an
  `intrinsic_parameters` block on the transform (that block is not consulted by those two in
  viam-server 1.0.0).
- Our own point cloud: `FIELDS x y z rgb`, `TYPE F F F U`, 230,400 points (every second pixel),
  3.7 MB in 34 ms; z within 1 mm of the depth pixel for 100.0% of points, rgb within 8 of the
  JPEG colour for 99.1% (median difference 1, the JPEG loss).
- `viam-cam-v1.py` unchanged in behaviour on 8081 (`logs/viam-cam-v1-8081.log`): cam1 1280 x 720,
  colour 12 ms, colour plus depth 21 ms, 230,400-point cloud in 33 ms, table at z +0.6 mm (97% of
  points, sd 0.5); wrist table at +1.0 mm (sd 0.1), 84,539 phone points; the same numbers as in
  results/viam.md with PNG colour, so the JPEG re-encode costs nothing measurable at this size.
- `scripts/check.sh` (tests only): CHECK OK, Viam venv 6 passed.

## Hand-over
Step 1 is done: `viam:camera:realsense` 0.23.0 is built in Viam's jammy toolchain container and
runs on Ubuntu 26.04 as a plain host binary (only system libraries, GLIBC 2.34 needed against
2.43), lives in `~/viam/modules/realsense/` behind a one-line `run.sh`, loads under viam-server
1.0.0 as a local module, and with no camera attached each of `cam1`, `cam2` and `wrist` ends in
`resource build error: ... failed to start a device` while the module process stays up;
`viam/cell-local-real.json` is the hardware config (blank serials, 1280 x 720 overhead, 640 x 480
wrist, aligned depth). Step 4 is done: the sim module serves the real module's source names,
mime types and point-cloud layout, and the raw depth framing is verified against viam-server's
own decoder (a Go-projected point cloud equal to the depth image pixel for pixel), so on hardware
day the change is the module and the `dir` attributes, nothing in the consumers. Not done: the
udev rules (one sudo command on hardware day, above), the serial numbers, the D405's actual
resolution choice, and steps 2, 3, 5, 6 and 7 of Area 5. The next step starts at Area 5 step 2
when the D435s are mounted: copy `cell-local-real.json` to `~/viam/config/`, start viam-server
on it with the arm stanza removed, read the serials from the module's startup log, and run
`viam-cam-v2.py` and `viam-cam-v1.py` against it unchanged. To rebuild at a newer tag:
`git -C ~/viam/src/viam-camera-realsense fetch --tags && git checkout <tag>`, then the
`docker run` above (the conan cache in `~/viam/src/conan2-home` makes it a 1 to 3 minute build).

# Area 5 step 5: one-command cold start, hardening (2026-12-18)

Branch `area-5-hardening`. Files: `viam/run.sh`, `viam/stop.sh`, `viam/status.py`,
`viam/VERSIONS.md`, `viam/viam-server.service` (template), `viam/cell-local-real.json` (the
simulator env flag removed). Test log: the scratch log of this session, numbers copied below.

## What run.sh does, and what it refuses
- Config by name (`~/viam/config/<name>.json`, copied from the repo if missing; a note if the two
  differ) or by path. Valid-JSON check, bind address read from the config.
- Controller: only when the config has a `viam:ufactory:` model. `docker inspect` for the
  container state (`docker start` if stopped), then a TCP probe of 127.0.0.1:502 and :30002 from
  the host (the container publishes them); closed ports mean
  `docker exec -d uf_software /xarm_scripts/xarm_start.sh 6 12` and a wait of up to 40 s.
  Today the controller had been up since Dec 17 (54 CPU-minutes), so the start path was not
  exercised; the probe path was.
- Exchange: for each `isaac:camera:sim` the folder is created if missing and the age of
  `meta.json` printed against `max_age_s`, with a note that frames older than that make the
  camera answer stale-frame errors until `viam-cam-pub-v1.py` runs (that needs the GPU lock and
  is deliberately not started by run.sh).
- Stop-then-start: the pid file `~/viam/run/viam-server.pid` is trusted only if the pid is alive
  and its cmdline is a viam-server; the kill goes to the process group (the server is started
  with `setsid`, so the AppImage runtime, the inner binary and the module processes share one
  group). Anything else listening on the bind port makes run.sh exit 1 naming the pid; it never
  kills a process it did not start.
- Wait: `status.py` polls `get_machine_status` once a second until every component and service in
  the config is `ready`, prints the table, exits 2 with the names otherwise (server left up).

## Measured (under the controller lock, 13:48:57 to 13:49:19)
The viam-server started by hand this morning (pids 119290 and 119296, `cell-local-vision.json`,
up since 08:03) was stopped first with SIGTERM: all of it, modules included, gone in 7 s.
```
viam/run.sh cell-local          controller answers on 502 and 30002; arm850 and cup ready at 5.0 s;
                                exit 0, 5.8 s inside run.sh, 5.9 s wall
viam/run.sh cell-local-vision   stopped the first server (1 s), 6 resources ready at 6.0 s;
                                exit 0, 7.3 s inside run.sh, 7.4 s wall
```
Both under a minute by a wide margin; the floor is the arm's 5 s (the ufactory module waits
5 s after the servo-enable register the simulator never answers, then the patch carries on) and
the YOLO service's torch import (~1.5 s, overlapped). Process tree after the second start: the
inner viam-server (pid in the pid file), the AppImage wrapper, `sim_camera.py` (`~/env_viam`),
`viam-xarm`, `vision_yolo.py` (`~/env_gputest`), all in one process group. The stranger path was
probed with a plain Python socket listening on 8099 and a copy of `cell-local.json` bound to
8099: `something else already listens on 127.0.0.1:8099 (pid=168124); not started by this
script, so not killed`, exit 1, and the 8080 server was untouched (6/6 ready afterwards).

## Hardening decisions
- The patch stays compiled into `bin/viam-xarm` (v1.1.38 + `ufactory-module-sim.patch`), gated by
  `VIAM_XARM_TOLERATE_ENABLE_TIMEOUT` in the module's `env`. Set in `cell-local.json`,
  `cell-local-cameras.json`, `cell-local-vision.json`, `cell-local-capture.json`; removed from
  `cell-local-real.json` this step, so against the real 850 a silent 0x0B is an error, as it
  should be. One binary serves both.
- Versions pinned in `viam/VERSIONS.md`: viam-server 1.0.0 (git 97e1c25f, sha256 of the AppImage),
  ufactory v1.1.38 at 73551eac on rdk v1.12.0 built with Go 1.27.5, realsense 0.23.0 at 83000048
  (viam-cpp-sdk 0.45.0, librealsense 2.57.7) in the jammy toolchain image by digest, the
  controller image by digest, viam-sdk 0.86.1 in all three venvs, xarm-python-sdk 1.18.16, torch
  2.11.0+cu128, ultralytics 8.4.245; build commands for both modules and the venvs.
- The systemd user unit is a template only (`Type=forking`, `PIDFile=%h/viam/run/viam-server.pid`,
  `ExecStart=run.sh cell-local-vision`, `ExecStop=stop.sh`); installing it is three user-level
  commands in its header, and running it while logged out needs `loginctl enable-linger`, which
  is the owner's call. Nothing was installed.
- Not done, by design: run.sh does not take the controller lock itself (so one lock can span a
  run of many commands) and does not start the Isaac publisher (GPU lock, a long-running job).

# Area 5 step 3: local data capture (2026-12-18)

Files: `viam/cell-local-capture.json`, `viam/data-README.md`, `viam/capture-read.py`.
Two runs, each under both locks (GPU for the Isaac publisher, controller for viam-server),
started as one script so the locks were held only while the runs went on.

## Config
`cell-local-vision.json` plus a `data_manager` service (`rdk:builtin:builtin`, `capture_dir`
`/home/guy/viam/data`, `sync_disabled` true, `tags` ["sim"]) and `service_configs` on two
components: `GetImages` at 0.2 Hz on a camera and `JointPositions` at 1 Hz on `arm850`.
The data manager logs `datamanager can't sync as the robot is not cloud managed` once, then
`Sync Disabled`, and captures anyway. The camera collector had to be `GetImages`: the sim module
does not implement `GetImage`, which the `ReadImage` collector calls (the real RealSense module
does; a `get_image` on the sim module would be a small addition, not made here).

## Run 1: cam1 with colour and depth, 2 min (13:50:58 to 13:52:58)
```
run.sh cell-local-capture   7/7 ready at 6.0 s (14.3 s incl. stopping the previous server, 7 s of that)
publisher                   HEADLESS=1 RATE_HZ=5, first fresh frame 14 s after launch
window                      5 files / 3,728,991 B  ->  53 files / 48,491,905 B
                            + 48 files, 44,762,914 B in 120 s
  cam1/GetImages            26 captures (0.2 Hz exactly), 2 files each: JPEG 20,929 B avg,
                            DEPTHMAP 1,843,339 B avg (1280 x 720 uint16 + 24 B header + protobuf)
  arm850/JointPositions     one .prog file, 12,345 B at the end of the window; 16,694 B /
                            127 readings when closed as .capture at stop (131 B per reading)
per hour                    1.34 GB (depth 1.33 GB, colour 15 MB, joints 0.47 MB)
```
The JointPositions collector was initialised 5 s after the service (`datamanager failed to
lookup resource ... arm850` at the first reconfigure, then `collector initialized` once the arm
was built); the camera collector at once. `stop.sh` closed the `.prog` as `.capture` (7.6 s).

## Run 2: colour only, 1 min (13:54:39 to 13:55:39)
Depth at 1.84 MB a frame is 1.3 GB per hour, so the committed config captures from `cam1-color`,
a second `isaac:camera:sim` on cam1's exchange folder with `sensors: ["color"]` (the real
module has the same attribute, so the stanza carries over). 8/8 ready at 6.0 s.
```
window                      55 files / 48,517,454 B  ->  67 files / 48,780,886 B
                            + 12 files, 263,432 B in 60 s: 12 JPEG captures (0.2 Hz) of
                            about 21.1 kB plus 7.9 kB of joint readings
per hour                    15.8 MB (colour 15.2 MB, joints 0.47 MB); 0.38 GB a day, 2.7 GB a week
```
`capture-read.py` parses every file (length-delimited `DataCaptureMetadata` then `SensorData`):
the JPEGs open as 1280 x 720 RGB, the joint readings export as JSON lines with six values in
degrees at 1.0 s spacing. The folder was left as it was after the runs (67 files, 48.8 MB) as a
sample; `rm -rf ~/viam/data` clears it.

## Hand-over (steps 3 and 5)
Done: `viam/run.sh <config>` is the one-command cold start (container and ports checked, the 850
started inside the container if its ports are closed, exchange folders reported, the previous
run.sh server stopped by pid file and process group, never a stranger's, viam-server started
with its log under `~/viam/logs`, every resource waited for and tabled, non-zero exit naming
what is not ready); `cell-local` came up in 5.8 s and `cell-local-vision` in 7.3 s from a
stopped server, well under the minute asked for. `viam/stop.sh`, `viam/status.py`,
`viam/VERSIONS.md` (every version, tag, commit, digest and build command), a systemd user unit
template (not installed), the simulator patch flag removed from `cell-local-real.json` so it is
off against the real controller. Local capture works with no account:
`viam/cell-local-capture.json` writes colour JPEGs at 0.2 Hz and joint positions at 1 Hz into
`~/viam/data` at 15.8 MB per hour (1.34 GB per hour with depth), read back by
`viam/capture-read.py`; `viam/data-README.md` says where it goes and how to prune. Not done: a
`get_image` on the sim camera module (would let the `ReadImage` collector work as on the real
module), the wrist camera is not captured, nothing prunes automatically, and the systemd unit
has not been started (three user-level commands in its header when wanted). viam-server was left
running on `cell-local-vision.json` (pid in `~/viam/run/viam-server.pid`, started by run.sh, so
the next `viam/run.sh <config>` replaces it) and both locks are released. The next step in Area 5
is step 2 (the real D435s through `cell-local-real.json`) or step 6 (live obstacles).

# Area 5 steps 6 and 7: live obstacles from the overhead cloud; the station camera (2026-12-18)

Branch `worktree-agent-afd6eb0207126c0fd` (from `fix/wrist-cam-tilt` 1645ddc). Files: `cell/obstacles.py`,
`cell/arm_viam.py` (live obstacles, two connection fixes), `viam-cam-pub-v2.py`, `viam-motion-v3.py`,
`mirror-v2.py` (`LIVE_OBSTACLES=1`), `viam-cam-v1.py` (`CAMS=`), the four configs under `viam/`,
`tests/test_obstacles.py` (17) and one test in `tests/test_arm_viam.py`; suite 459 in the Isaac venv
(441 before), 20 passed and 4 skipped in `~/env_viam` (no scipy there). Logs named below are in the
repository root. Every live run held the GPU lock (the publisher and the mirror are both Isaac
processes) and the controller lock (viam-server restart, arm moves); the Area 4 agent held them
before and between the runs, so each run waited its turn.

## Step 7: the station camera as a fourth camera component

- `viam-cam-pub-v2.py` is `viam-cam-pub-v1.py` plus `STATION=1` (default): `cell.build.station` is
  built in the publisher's scene and its up-looking camera is rendered and published as the
  exchange folder `station` next to `cam1` and `wrist`; `BOX=x,y,sx,sy,sz` stands an undeclared box
  on the table (step 6). Three 1280 x 720 cameras cost 454 ms per round (2.3 Hz) while the mirror
  shared the GPU, against 144 ms for two cameras alone in viam.md; frames stayed under the 5 s
  `max_age_s`.
- `station` stanzas: `isaac:camera:sim` on `/home/guy/viam/exchange/station` in
  `cell-local-cameras.json`, `cell-local-vision.json`, `cell-local-capture.json`; in
  `cell-local-real.json` a `viam:camera:realsense` at 640 x 480, aligned depth, `serial_number` "".
  The owner's D405 (serial 261122272404) is either the station camera or the wrist camera: its
  serial goes into whichever stanza it is mounted as and the other D405 stanza stays blank (or is
  swapped for a USB camera module if a webcam is used there); `viam/README.md` says the same.
- `viam/run.sh cell-local-vision` with the new stanza (`logs/run-vision-station.log`): the exchange folder
  was created, 7/7 resources ready in 6.0 s (`station` among them), 6.8 s in all. A camera whose
  folder has no frames builds and answers stale-frame errors until the publisher runs, as cam1 and
  wrist do.
- `CAMS=cam1,wrist,station ~/env_viam/bin/python viam-cam-v1.py` (`logs/viam-cam-v1-station.log`):
  ```
  station  1280x720 f 674.4 px (87 deg, the D405 field); colour JPEG 6 ms; colour+depth 13 ms, depth 125..1702 mm;
           point cloud 84,354 pts (1.3 MB) in 18 ms; frame age 0.24 s; colour median 7 ms over 10 (133 per s)
           world check: no table points (camera at (-286, -165, 20) mm looking up); world z 147..1700 mm (5th..95th)
  cam1     unchanged: table 97% of points at z +0.6 mm (sd 0.5), 230,400-pt cloud in 43 ms
  wrist    unchanged: table at +1.0 mm (sd 0.1), 84,539 phone points
  ```
  The station's depth reads 125 mm (the box rim and lights near the lens) to 1702 mm (the frame
  and ceiling of the sim scene above the open top); with a phone held over the box the view is
  the underside, as in sort-brand-v2.

## Step 6: live obstacles for the planner

### What `cell/obstacles.py` does
1. The point cloud comes through Viam (`get_point_cloud` on `cam1`, the real module's PCD layout;
   `parse_pcd` reads the header so `x y z` and `x y z rgb` both parse) in the camera's OpenCV
   frame; `camera_to_world` puts it in the world frame through a USD camera-to-world matrix. In
   the sim the matrix is the sim module's `meta` command (`camera_world_usd_rowvector`); on
   hardware `ViamArm.live_camera_world` takes the overhead calibration's `T_world_usdcam`.
2. Keep points 6 to 350 mm above the table plane (the table reads +0.6 mm, sd 0.5, on the sim
   depth; the ceiling drops the arm's upper links and the frame, both declared already).
3. Drop points inside the exclusion zones: the pile square plus 50 mm (the pick descends into
   it), each drop pad plus 30 mm at its yaw (`ViamArm.live_zones`, the stacks grow there), a
   200 mm disc at the arm base and a 140 mm disc round the TCP (the cup, the wrist and a held
   phone, 80 mm from the TCP at most), read from `get_end_position` at refresh time.
4. Bin into 20 mm cells over |x|, |y| <= 1.30 m, keep cells with 2 or more points, join
   8-connected cells (scipy's labeller when importable, a plain numpy one otherwise; both give the
   same partition on random grids, tested), drop clusters under 12 points, and box each cluster
   from the table top to its highest point, widened 20 mm on every side. Largest first, 32 at most.
5. `ViamArm.refresh_live_obstacles()` runs the fetch on the SDK loop and the clustering in the
   caller's thread, keeps the boxes as Viam `RectangularPrism` geometries that `world_state()`
   appends to the declared tables and frame, and logs fetch, cluster and total milliseconds,
   point and box counts per refresh (`live_log`, `live_summary()`). `_move_coro` refreshes before
   every transit (a planned, non-linear move) when `live_obstacles` is on; the approach, descend,
   lift and retreat that follow reuse the boxes; a failed fetch keeps the previous boxes and
   records the error. `live_obstacles` is off by default.

### Two SDK findings on the way (both fixed in `ViamArm._connect`)
- The Viam Python SDK registers a subtype's client class when that subtype's package is imported
  (`Registry.register_api` in `viam/components/camera/__init__.py`, `viam/services/motion/__init__.py`),
  and `RobotClient` builds a client per resource only for subtypes registered at connect time,
  skipping the rest (`robot/client.py`, `_create_or_reset_client`). `ViamArm._connect` imported
  `viam.components.arm` before `at_address` but `viam.services.motion` after it, and the camera
  only inside `_fetch_cloud`. So in the first live pass every refresh failed with
  `ResourceNotFoundError ('camera', 'cam1')` in 5 ms (the fallback kept zero boxes and the sort
  went on, as designed), and, worse, `MotionClient.from_robot` had been failing the same way
  whenever the calling script had not imported the motion package itself: `viam-motion-v1/v2` do,
  `mirror-v2.py` does not, so `ViamArm._motion` was None in the mirror runs and every move,
  transits and "straight lines" alike, was the module's own `move_to_position`. The commits
  `2bba698` and `fc2b7fc` import both packages before the connect (`lookup_api` confirms
  registration flips from False to True on import); `last_error` now records why the motion
  service is missing when it is. The Area 4 mirror numbers on planned transits need a re-read in
  that light; the SDK mirror and the Viam module speed findings are unaffected.
- The first test box at (450, -300) was never in the cloud: cam1's footprint ends at y = -0.18 on
  the table (the pile is placed for that reason). The box test moved to (325, 500), north of the
  pile square; a box south of the seam needs `cam2` in the config (it is only in
  `cell-local-real.json`).

### The clustering on the live cloud, before the fix was in the loop
Against the running server with the publisher up (`STATION=1`, the box at (450, -300), the sort of
the first pass in progress): 230,400 points per cloud, 3 refreshes of 66, 55 and 51 ms (fetch 37
to 44, cluster 7 to 12), 0 over the 300 ms budget, 5 boxes each time: the under-view station
(250 x 200 x 200 mm at (-286, -165)) as three clusters, 262 x 151 x 221 at (-301, -119) with top
201 mm, 80 x 68 x 39 at (-287, -157) and 40 x 95 x 165 at (-162, -145) (its 6 mm walls and the
oblique view from cam1 at (0, 457, 1640) split it), and the two frame flange plates in view at
(+-1099, 1078), 98 x 69 x 33 mm with top 13 mm (12.7 mm plates; they are not among the declared
pipes, so the planner now knows them). The station is a real obstacle the drawing does not
declare, so finding it is right; a merge of overlapping boxes would tidy the three clusters into
one and is not done.

### Baseline pass (`logs/mirror-v2-live-baseline.log`, 18:41 to 18:44)
`HEADLESS=1 N_PHONES=8 LIVE_OBSTACLES=1 mirror-v2.py` with the publisher sharing the GPU, before
either fix: the one refresh failed (`('camera', 'cam1')`), transits were the module's servo moves,
and the result was 2 of 8, mean cycle 14.1 s, six failures with code 100 (wait timeout at 15 s)
or 1 on a transit; viam-server's log has `Linear speed exceeds limit in ServoJ mode (C60)` cleared
by the module nine times in those three minutes and `motion not ready will enable it` after each.
The mirror's worst lag was 15.0 deg (0.0 s backlog) with the sim at 0.91 real time next to the
publisher. This is the known C60 behaviour of servo-streamed 60 deg/s moves on the module's own
paths (results/area-4-motion.md), not the live obstacles, which added nothing to the WorldState
in that pass. The planned run with both fixes follows.

### The live-server check of the old connect order
With viam-server back up, the pre-fix `cell/arm_viam.py` (`git show fc2b7fc~1`) was loaded by path in
a fresh `~/env_viam` interpreter with nothing else imported and connected: `_motion = None`; the
fixed module in the same way: `MotionClient`. So every earlier `mirror-v2.py` run (results/viam.md
passes 1 to 5, results/area-4-motion.md's mirror runs) moved through the module's own
`move_to_position`, not the motion service; the 0.9 s per cycle attributed to planning in pass 5
and the "straight lines through the motion service" in pass 4 did not come from the planner.
`viam-motion-v1/v2.py` and `viam-speed-v1.py` import `MotionClient` themselves and are unaffected.

### The box test (`logs/viam-motion-v3.log`, 19:21, publisher `BOX=0.325,0.50,0.20,0.20,0.18 STATION=1`)
viam-server restarted on `cell-local-vision.json` by `viam/run.sh` (7/7 ready at 7.0 s, 15.3 s with
the stop of the previous server); fresh frames from all three cameras 10 s after the publisher
launch (the scene was warm from the previous run's shader cache).
```
declared cell                        24 obstacles (2 table tops, 22 pipes)
500 mm lateral at flange z 350, live OFF   planned and run in 1.81 s; over the box the flange's lowest z 359 mm,
                                            cup tip 159 mm against a box top of 180: THROUGH the box, 88 mm sideways
live refresh                          230,400 points -> 6 boxes in 78 ms (fetch 58, cluster 8)
  the box                             centre (324, 501), off by (-1, +1) mm; 239 x 240 x 201 mm against
                                      200 x 200 x 180 plus the 20 mm margin each side; top 181.0 mm against 180
  the rest                            the station as 3 clusters (top 201 mm), the two flange plates (top 13 mm)
WorldState                            30 geometries: 24 declared + 6 live
the same lateral, live ON             planned and run; over the box the flange's lowest z 387 mm, cup tip 187 mm,
                                      127 mm sideways: CLEAR (the planner lifted 28 mm and swung round the margin)
the line back under a linear constraint, live ON    refused (the straight line crosses the box), as in viam-motion-v2
refresh cost over 11                  total median 47 ms, max 78 (fetch median 34, cluster median 8); budget 300 ms, 0 over
ViamArm.set_position(linear=False)    one refresh before the transit on its own, as _move_coro is meant to
```
That is step 6's "done" line: an undeclared box in the sim is picked up by the cloud and the planner
routes the cup over it, at 47 ms per transit against the 0.3 s asked.

### The sorting loop with live obstacles and planned transits (`logs/mirror-v2-live.log`, 19:22 to 19:25)
`HEADLESS=1 N_PHONES=8 LIVE_OBSTACLES=1 TAG=v2-live mirror-v2.py`, 60 deg/s transits, the publisher on
the same GPU (sim at 0.87 real time), the box and the station in the publisher's scene. The first
run in which the mirror's transits really go through the planner.
```
live obstacles      22 refreshes, 0 failed, 0 over 300 ms; total median 50 ms, max 94 (fetch 36, cluster 10);
                    230,400 points and 6 boxes every time
picks               4 of 9 succeeded; mean cycle 15.7 s (12.3 to 18.5); 0 phones left in the pile; worst mirror lag 26.4 deg
failures            5: four transits returned code 1 (the move RPC failed in 0.2 to 1.8 s, the two retries in 0.2 s),
                    one transit timed out (code 100, 13.5 s); all on the pile-to-pad transit (move 4 of each pick)
viam-server log     6 x "cleared controller error: xArm: Linear speed exceeds limit in ServoJ mode (C60)" followed by
                    "motion not ready will enable it" (the module re-enabling after the fault); 23 planning requests
                    (findSeedsForFrame), none reported as failed; 5 subgoal attempts rejected by the planner's
                    self-collision constraint (2 x link_2 against cup_origin, 1 x link_base against cup_origin,
                    2 x link_2 against link_6), each plan still found
```
Two causes, neither the live boxes (the refreshes all succeeded and cost 50 ms):
1. C60. The planner's transit paths are executed by the module as servo-streamed joint moves at the
   joint speed asked (60 deg/s); on these paths the flange passes the controller's 1000 mm/s
   Cartesian limit and the controller faults, the move RPC fails (code 1), and the module re-enables
   motion, which makes the immediate retries fail in 0.2 s. Area 4 measured this at 80 deg/s on
   planned paths and saw 60 deg/s clean, but on the module's own paths (see above); the planner's
   paths are wider. The 40 deg/s run below is the test of planning in the loop with the limit respected.
2. The cup capsule against the arm's own links. 5 of the planner's subgoal attempts were rejected
   for self-collision between `cup_origin` (the capsule, r 15, l 200, centred 100 mm behind the cup
   frame, so it runs from the TCP exactly to the flange face) and `link_2` or `link_base`, and
   between `link_2` and `link_6`. These were intermediate rejections, not refused requests: the
   planner tried other seeds and every one of the 23 requests produced a plan. The capsule's flange
   end is coincident with `link_6`'s geometry, so any fold of the wrist that brings `link_2` near the
   flange reads as a violation. A code-only suggestion, not tried: shorten the capsule to 195 mm
   and move its centre to z -97.5 in the `cup` stanza (so it starts 5 mm below the flange face),
   or keep l 200 and move the `cup` frame 5 mm further along the tool with the TCP shift in
   `ViamArm.tool_length_mm` left at 200 (the planner's cup tip then sits 5 mm below the real one,
   a conservative error). Either leaves a 5 mm gap at the flange; whether that clears `link_2` at the
   folded poses needs a run.

### The same loop at 40 deg/s (`logs/mirror-v2-live40.log`, 19:27 to 19:29)
`HEADLESS=1 N_PHONES=8 LIVE_OBSTACLES=1 TRANSIT_DEG_S=40 TAG=v2-live40 mirror-v2.py`, the one extra run
agreed on: planned transits at the joint speed Area 4 found never trips C60, the same publisher scene
(box and station), the publisher on the same GPU (sim at 0.57 real time during the checks).
```
picks               8 of 8 succeeded; mean cycle 15.4 s (11.8 to 19.7), 234 phones/hour; 0 phones left in the pile;
                    worst mirror lag 0.2 deg (26.4 at 60 deg/s), backlog 0.0 s; 2.1 min of sorting
moves               every sorting move code 0 (the one code 1 in try 1's list is the pre-sort mirror check's straight
                    line to (-400, -550, 150), the known controller error there, cleared as always); planned transits
                    2.5 to 5.5 s each
live obstacles      17 refreshes, 0 failed, 0 over 300 ms; total median 48 ms, max 103 (fetch 35, cluster 9);
                    230,400 points and 6 boxes every time (the box, the station x3, the two flange plates)
viam-server log     0 C60 trips, 0 "motion not ready"; 18 planning requests, none failed; 1 subgoal attempt rejected
                    for self-collision (link_base against cup_origin), the plan still found
```
So planning in the loop works once the controller's Cartesian limit is respected: 8 of 8 with every
transit planned against the declared cell plus six live boxes, at 48 ms of refresh per transit. The
cost against the module's own moves is the cycle time: 15.4 s here against 13.2 to 14.1 s in the
earlier Viam-mirror runs (which, as above, were module moves at 40 to 60 deg/s), the planner's paths
being longer and the transit speed lower; the IK-oracle route of Area 4 (direct mode-0 joint moves
at 120 deg/s, 1.67 s a transit) bypasses the planner and so also the live boxes, and was not run
tonight by agreement.

## Hand-over (steps 6 and 7)
Done. Step 7: `station` is a camera component in every sim config (served by the sim module from the
third exchange folder that `viam-cam-pub-v2.py STATION=1` writes) and in `cell-local-real.json` as a
D405 at 640 x 480 with a blank serial; through Viam it answers colour in 6 ms, colour and depth in
13 ms and an 84k-point cloud in 18 ms, and viam-server comes up 7/7 with it. Step 6:
`cell/obstacles.py` plus `ViamArm.live_obstacles` turn cam1's point cloud into axis-aligned boxes
(table, pile, pads and the arm excluded; 20 mm grid and margin) and merge them into the planner's
WorldState before each transit at 47 to 50 ms median (max 103) against the 300 ms budget; an
undeclared 180 mm box is found within 1 mm and the planner that went through it with live obstacles
off clears it with them on (cup tip 187 mm against 159); a mirror-v2 sort with live obstacles and
planned transits is 8 of 8 at 40 deg/s (4 of 9 at 60 deg/s, where the controller's C60 limit faults
on the planner's wider paths). Found and fixed on the way: `ViamArm` never had a motion client
unless the calling script imported `viam.services.motion` itself (the SDK registers clients at
import), so the earlier Viam-mirror runs were module moves; both subtypes are now imported before
the connect. Not done: a merge of touching live boxes (the station comes out as three), `cam2` in
the sim configs (cam1 sees y >= -0.18 only, so the south half of the table has no live obstacles),
the cup-capsule 5 mm change (suggested above, untested), the real camera's `live_camera_world` from
the calibration, and a re-read of results/viam.md passes 4 and 5 in the light of the motion-client
finding. The next step is Area 5 step 2 when the D435s are mounted (the real module on
`cell-local-real.json`, the serials from its log, `live_camera_world` from calib-table-v1's
`T_world_usdcam`), and for the loop a choice between planned transits at 40 deg/s with live
obstacles and the oracle's direct joint moves at 120 deg/s without them. viam-server is up on
`cell-local-vision.json` (with `station`, pid in `~/viam/run/viam-server.pid`); both locks released;
no sudo used.
