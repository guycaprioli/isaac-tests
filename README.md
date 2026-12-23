# isaac-tests

Isaac Sim tests for a vision-guided phone-sorting cell. The cell sorts used phones
from a pile into brand pads: a UFactory 850 arm with a suction tool, a RealSense D435
overview camera and a D405 wrist camera. The real arm is not delivered yet; the
simulation uses the 850 model (the Lite 6 was the first stand-in) and an
xArm-SDK-shaped interface, so the same sorting program can later drive the real arm
directly or through Viam. Everything here runs on one machine ("agent1"); machine
details and known issues are in CLAUDE.md.

**Where it stands and where to start: `docs/close-out-2026-12-23.md`.**

## Layout

| Path | What is in it |
|---|---|
| `cell/` | The library: arm backends (sim, fake, real, Viam), sorting loop, perception, calibration, scenarios, locks |
| `tests/` | pytest suites (CPU-only, run in CI) |
| `scripts/` | Helpers: `check.sh`, the lock wrappers (`with-gpu-lock.sh`, `with-camera-lock.sh`, `with-controller-lock.sh`), `scenarios.sh`, `demo-batch.sh`, `tidy-root.sh`; `scripts/README.md` lists the root scripts |
| `results/` | One write-up per area (`results/area-N-topic.md`); `RESULTS.md` is the index |
| `profiles/` | The cell profile for the real runner (`cell-v1.toml`, read by `cell/cell_profile.py`; issue #184) |
| `docs/` | Decisions, review guides, camera day and arm day procedures, the demo console |
| `demo/` | Demo recordings, their JSON and posters, the console icon |
| `cloud/` | Rented-GPU lanes (sync, queue, fetch) |
| `viam/` | Viam configs, the sim camera module, run scripts |
| `profiles/` | The cell profile's camera section (`cell/frames_real.py`, issue #135; #184 makes it the one cell profile) |
| `logs/`, `figures/` | Run logs and run JSON; screenshots and figures. Names are the script names |
| `assets/`, `attic/`, `runs/`, `data/` | Generated assets, superseded scripts, training runs, captures (some ignored by git) |
| `*.py` at the root | The experiment scripts (versioned, `name-v2.py`). They move into `experiments/` in a second pass |

## Run

- Isaac Sim 6.2: `source ~/env_isaacsim/bin/activate`; PyTorch: `~/env_gputest`; MuJoCo: `~/env_mujoco`.
  CLAUDE.md has the details and the Ubuntu 26.04 workarounds (`scripts/isaac-env.sh`).
- Run pattern: `python name.py 2>&1 | tee logs/name.log | grep -E "RESULT|Error|Traceback"`.
  Scripts print `RESULT ...` lines; `HEADLESS=1` runs without a window where supported.
- Before a merge: `scripts/check.sh` (tests), `--smoke` (adds the headless smoke scripts under the
  GPU lock), `--env` (versions, lock state, GPU memory). CI runs `pytest tests` on every push.
- Shared resources are claimed with lock directories in `~/.cell-locks`: the GPU for any Isaac run
  or training, the UFACTORY controller plus viam-server for anything that moves the arm, the
  RealSense camera for anything that opens it. Use `scripts/with-gpu-lock.sh <owner> <command>` (and
  the camera and controller twins); do not hand-roll the lock.
- Keep the root clear: `scripts/tidy-root.sh` moves stray logs and figures into `logs/` and
  `figures/`. Run it before a commit and after a merge.

## Where things are decided

- `PLAN.md`: the phases, decisions and open questions. `PLAN-v2.md`: the remaining work by area.
- `RESULTS.md` indexes `results/`, where every number names the script and log that produced it.
- Open work is in GitHub issues (guycaprioli/isaac-tests) and the "Isaac cell" project board;
  `docs/github-work-queue-2026-12-19.md` explains how the first issues were made.
- Working rules (branches per area, locks, results files, no sudo, ask before touching the dock
  or kernel settings): CLAUDE.md. The branch that carries all work is `fix/wrist-cam-tilt`; `main`
  follows it.
