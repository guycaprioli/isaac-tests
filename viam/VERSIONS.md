# Pinned versions of the local Viam stack (agent1, 2026-12-18)

Everything below runs as the user with no Viam account, no sudo and no host packages. Paths are
on agent1; the repo copies of the configs live next to this file and the running copies in
`~/viam/config/`.

| Piece | Version | Where | How it was obtained |
| --- | --- | --- | --- |
| viam-server | 1.0.0, git `97e1c25f771582507d273cd62f498729bcbbf8b3` | `~/viam/bin/viam-server.AppImage` (35.5 MB, sha256 `3ae0674e5d4acabcff1cfcca6dd94d844528585cfa6986d4c71e3c53dcc0b940`) | Viam's stable x86_64 AppImage download (`viam-server-stable-x86_64.AppImage` from the Viam install page; the exact URL used on 2026-12-18 was not recorded, the sha256 identifies the file); `chmod +x`. Started with `-config <file> -no-tls` by `viam/run.sh`. |
| ufactory arm module | tag `v1.1.38` (commit `73551eac2e919a6869bd0a0a632ab6e0843b4800`) plus `viam/ufactory-module-sim.patch` | source `~/viam/src/viam-ufactory-xarm`, binary `bin/viam-xarm` | github.com/viam-modules/viam-ufactory-xarm, Go module on `go.viam.com/rdk v1.12.0`. Build below. |
| Go toolchain for the module | go1.27.5 linux/amd64 | `~/viam/go/go` (GOPATH `~/viam/gopath`) | user-space tarball, no system Go. |
| RealSense camera module | tag `0.23.0` (commit `8300004804be71b92270c0f7c0ea715a49a80f82`) | source `~/viam/src/viam-camera-realsense`, binary `~/viam/modules/realsense/viam-camera-realsense` (338 MB, unstripped) | github.com/viam-modules/viam-camera-realsense; viam-cpp-sdk 0.45.0, librealsense 2.57.7. Build below. |
| RealSense build container | `ghcr.io/viamrobotics/cpp-sdk-conan-ubuntu:jammy` digest `sha256:0a4ae32ae659eb481afd576f2adce42b9eb3ddb32814e85e45f2a497beefe28d` (image created 2026-11-16) | Docker image; conan cache in `~/viam/src/conan2-home` | `docker pull`. |
| 850 controller simulator | `danielwang123321/uf-ubuntu-docker` digest `sha256:ad56ecec2ba7818b7221650b7f9d26d5cac3f75af7aeb545854a860bd35c125a` | container `uf_software` (ports 502, 30000-30003, 18333 on 127.0.0.1) | `docker exec -d uf_software /xarm_scripts/xarm_start.sh 6 12` starts the controller; `run.sh` does this when the ports do not answer. |
| Viam Python SDK, Viam venv | viam-sdk 0.86.1 (grpclib 0.4.9, protobuf 6.33.5, numpy 2.5.5, pillow 13.0.0), Python 3.12.13 | `~/env_viam` | runs `viam/sim_camera`, `viam/status.py`, the `viam-*.py` probes. |
| Viam Python SDK, PyTorch venv | viam-sdk 0.86.1, torch 2.11.0+cu128, ultralytics 8.4.245, opencv-python 5.1.0.95, numpy 2.5.5, pillow 13.0.0 | `~/env_gputest` | runs `viam/sim_vision`. |
| Viam Python SDK, Isaac venv | viam-sdk 0.86.1 inside Isaac Sim 6.2.0-rc.14 | `~/env_isaacsim` | runs `viam-cam-pub-v1.py` (the publisher) and the ViamArm-based scripts. |
| xArm Python SDK | xarm-python-sdk 1.18.16 | `~/env_viam` and `~/env_isaacsim` | the direct-to-controller path and the IK oracle; not part of the Viam stack. |

## The simulator patch

`viam/ufactory-module-sim.patch` is `git diff` of `arm/comm.go` at v1.1.38 (apply with
`git -C ~/viam/src/viam-ufactory-xarm apply <repo>/viam/ufactory-module-sim.patch`). It adds a
debug trace of every register sent and, only when the module's environment has
`VIAM_XARM_TOLERATE_ENABLE_TIMEOUT` set, treats a timeout on the servo-enable register 0x0B as
success (the Docker simulator never answers it; a real controller does). The compiled binary
therefore carries the patch, but the behaviour is off unless a config sets the variable:

| Config | `VIAM_XARM_TOLERATE_ENABLE_TIMEOUT` | Why |
| --- | --- | --- |
| `cell-local.json`, `cell-local-cameras.json`, `cell-local-vision.json`, `cell-local-capture.json` | set to `1` in the `ufactory` module's `env` | simulator configs |
| `cell-local-real.json` | not set | the hardware config; a real 850 answers 0x0B, and if it does not, that is an error worth seeing |
| `realsense-load-test-8081.json`, `sim-dropin-test-8081.json` | no arm module | |

When the module is rebuilt at a newer tag: `git fetch --tags && git checkout <tag>`, re-apply
the patch (it touches one function, `toggleServos`, and the import block, so a conflict is easy
to redo by hand), rebuild, and rename the patch file if the hunk changed
(`ufactory-module-sim-<tag>.patch`).

## Build commands

ufactory module (about 1 min with a warm module cache):
```
export PATH=$HOME/viam/go/go/bin:$PATH GOPATH=$HOME/viam/gopath
cd ~/viam/src/viam-ufactory-xarm
git checkout v1.1.38
git apply ~/code/isaac-tests/viam/ufactory-module-sim.patch
go build -o bin/viam-xarm .
```

RealSense module (2.5 min with the conan cache in `~/viam/src/conan2-home`; the first build also
fetches the binary packages from Viam's conan remote):
```
cd ~/viam/src/viam-camera-realsense && git checkout 0.23.0
docker run --rm -v ~/viam/src/viam-camera-realsense:/src -v ~/viam/src/conan2-home:/root/.conan2 \
  -w /src ghcr.io/viamrobotics/cpp-sdk-conan-ubuntu:jammy bash -lc './bin/build.sh'
mkdir -p ~/viam/modules/realsense && tar xzf module.tar.gz -C ~/viam/modules/realsense
```
`~/viam/modules/realsense/run.sh` is one `exec` line (the binary links only system libraries).

Viam venv (uv 0.13.17, Python 3.12.13 from uv):
```
~/.local/bin/uv venv ~/env_viam --python 3.12
~/.local/bin/uv pip install --python ~/env_viam/bin/python 'viam-sdk==0.86.1' 'xarm-python-sdk==1.18.16' numpy pillow
```
The PyTorch venv gets `viam-sdk==0.86.1` the same way on top of torch and ultralytics; the Isaac
venv gets it with `~/env_isaacsim/bin/python -m pip install 'viam-sdk==0.86.1'`.

## Upgrading

Change one row at a time and rerun `viam/run.sh cell-local-vision` plus `viam-cam-v2.py` and
`viam-vision-v1.py`; record the new numbers in `results/area-5-viam.md` and update this file.
viam-server has no auto-update here (no cloud); a new AppImage is a new file in `~/viam/bin/`.
