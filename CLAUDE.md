# Isaac Sim tests on agent1

Scripted Isaac Sim tests for a vision-guided phone-sorting cell. The real arm
will be a UFactory 850 (not delivered yet). The Lite 6 model is the stand-in.
This file is a handoff from a planning chat that could not reach this machine.

## Machine
- Minisforum MS-S1 Max (Ryzen AI Max+ 395, about 124 GB RAM), Ubuntu 26.04.1,
  kernel 7.0.0-38, NVIDIA driver 615.71.09.
- RTX 5060 Ti 16 GB in a Minisforum DEG2 dock on USB4.
- Measured: the card's PCIe link runs at Gen2 x4 (5 GT/s x4; 1.5 GB/s
  host-to-GPU copy). The USB4 link reports 2 lanes at 40 Gb/s each way. Gen2 is
  deliberate: the owner's `nvidia-egpu-cap-and-load` service caps the dock
  bridge 94:00.0 at Gen2 before the driver loads (`/etc/default/egpu-cap`,
  TARGET_GEN=2) because Gen3 and Gen4 crashed the card; see
  ~/egpu-rebuild/README.md section 4 and results/area-9-machine.md step 2.
- Kernel command line includes: pcie_port_pm=off pcie_aspm.policy=performance
  amd_iommu=off pcie_ports=native pci=realloc thunderbolt.clx=0
- The dock needed a stability fix earlier. Notes are in
  ~/egpu-rebuild/README.md and in ~/.claude/projects/-home-guy/memory/
  (egpu-5060ti-usb4-reset-issue.md, agent1-egpu-rebuild-runbook.md).
  Read them before touching anything about the dock.

## Environments
- Isaac Sim 6.2.0-rc.14: `source ~/env_isaacsim/bin/activate` (uv venv, Python 3.12).
- PyTorch test environment: `~/env_gputest`.
- MuJoCo (CPU only, no GPU lock): `~/env_mujoco` with mujoco, numpy, pytest, usd-core and
  pillow (the last two so `cell.catalogue` imports); made with
  `~/.local/bin/uv venv ~/env_mujoco --python 3.12 && ~/.local/bin/uv pip install --python ~/env_mujoco/bin/python mujoco numpy pytest usd-core pillow`.
  Runs `mujoco-pile-v1.py` and `tests/test_mujoco_pile.py`.
- Run pattern: `python name.py 2>&1 | tee logs/name.log | grep -E "RESULT|Error|Traceback"`
- Where output lives: run logs and run JSON in `logs/`, screenshots and figures in
  `figures/` (names unchanged; `results/*.md` cite them as `logs/name.log` or bare).
  Several experiment scripts still write to the current directory or the script
  folder: run `scripts/tidy-root.sh` before a commit and after a merge, it moves
  strays into `logs/` and `figures/` (idempotent; `-n` lists). Inputs that scripts
  read back from the root stay there (`calib-v1-board.png`, `calib-v1-poses.json`,
  `tool-v2-*.json`). A second pass will move the experiment scripts themselves into
  `experiments/` after the force-sensor branch (`area-4-force-setdown`) merges
  (see the area-10 issue "move root experiment scripts into experiments/"). README.md
  has the layout.
- Scripts print `RESULT ...` lines. Scripts with a window wait until the window
  is closed. `two_cams-v2.py` onward accept `HEADLESS=1` to run with no window and
  exit; `two_cams-v4.py` also takes `PHONE=phone2` to pick the target phone.
- UI text scale: `--/app/window/dpiScaleOverride=2.0`

## Known issues
- Ubuntu 26.04 is not on Isaac Sim's supported list. It runs anyway.
- `libxml2.so.2` is missing on 26.04 (the system ships `libxml2.so.16`), so
  `omni.kit.asset_converter` (OBJ/FBX/glTF to USD, used by File > Import) and
  `omni.kit.tool.asset_importer` fail to load at every start. Built-in USD
  assets work, and the URDF importer works regardless (it has its own mesh
  path; `importer-v1.py` shows a URDF with an OBJ mesh importing with and
  without the fix). User-space fix, opt-in: `scripts/libxml2-compat-setup.sh`
  once (copies libxml2 2.9.14 and ICU 74 out of the mesa-2404 snap into
  `~/opt/libxml2-compat/lib`, no sudo), then
  `source scripts/isaac-env.sh` after activating the venv before an Isaac run.
  With it, both extensions load with no error and the converter turns an OBJ
  cube into USD (`importer-v1.py`, results/area-9-machine.md).
- The ROS 2 bridge does not start on 26.04. Not needed here.
- The CPU governor is powersave (amd-pstate-epp, EPP balance_performance). Cores
  still reach 5.15 GHz under load; see results/area-9-machine.md step 3 before
  asking for a change.

## Results so far
- lite6_smoke.py: 62.4 fps with a window (probably capped by the display).
- camera_load.py (headless, 1280x720 colour and depth per camera, copied to the
  CPU each frame): 1 camera 43.4 fps, 2: 27.7, 3: 20.3, 4: 16.0, 5: 13.2.
  About 270 MB of GPU memory per added camera. No Xid errors in dmesg afterwards.
- two_cams.py (v1): the overview camera at 1.6 m shows a phone about 85 px long.
  A bright spot hid the dark phone nearest the arm (suspected lamp reflection,
  not confirmed). The wrist camera saw the table but was tilted and upside down.
- two_cams-v2.py: `EVEN_LIGHT` swaps the scene lamp for soft light, which
  removed the bright spot. The wrist camera was aimed from the end link's start
  pose; the arm then settled under its joint drives and the camera ended up
  about 14 degrees off vertical.
- two_cams-v3.py: lets the arm settle, then levels the wrist camera from the
  renderer's camera pose. Wrist camera looks straight down (0.0 degrees off).
  Details in RESULTS.md.
- two_cams-v4.py: closed-loop Jacobian IK moves the arm so the wrist camera
  sits 0.25 m over a chosen phone, level within 0.1 deg. The Lite6 asset's
  joint drives are weak (about 6 deg/s on joint 4); see RESULTS.md.

## Next steps
The full plan is in PLAN.md (phases, decisions, open questions). Short form:
1. Done: two_cams-v3.py gives a level wrist view (see RESULTS.md).
2. Done: two_cams-v4.py parks the wrist camera over a chosen phone.
3. Phase 1 of PLAN.md: build the table and pipe frame from the build
   instructions, add the D435 and D405 cameras, swap in `uf850`, reach map.
4. Phase 2: sorting program behind an xArm-SDK-shaped interface, suction pick
   and drop zones. Phase 3: synthetic training images.

## Working rules
- Put a version number in new file names (name-v2.py). Commit to git after each
  working step.
- Keep results in RESULTS.md.
- Explain tradeoffs and ask before changing system settings, kernel parameters
  or anything about the dock. No sudo without asking.
- FMEA first (owner 2026-12-22, project review Q15): no new or changed loop
  behaviour without its row in docs/fmea-review-2026-12-20.md (failure mode,
  effect, detection, response) written before the code.
- Measure after (owner 2026-12-22, Q15; reworded the same day): every loop change
  reports failure counts by cause per 100 phones in (dropped in transit, left in
  the pile, unit-check false trips, unknown pad, wrong pad, gate closures), before
  and after, on the same tree, scenes and seeds. The counts decide whether a fix
  worked. Correct-pad placements / phones in is reported beside them with a
  binomial 95 % interval, pooled over at least 240 phones per scene, never read
  per run (one phone is 2.5 to 5 points on a single run), and is not a gate;
  `picks_ok` is not the yardstick. The cell's yardstick stays the interim pilot
  finish line in PLAN.md (224 of 240 a day, no 40-phone batch under 34).
- Sim work is for failure modes, not rates (owner 2026-12-22): a sim finding
  earns work only if it is a new failure mode (no FMEA row yet) or a mapped
  response that fails or breaks something else, not if it only moves a rate.
  Thresholds that depend on real depth, seal or phone surfaces stay named
  parameters with an FMEA row and are set from bench data, not tuned in the sim.
  More sim seeds only to check that a fix broke nothing else.

## Working in parallel (added 2026-12-18)

PLAN-v2.md splits the remaining work into areas. Several sessions or agents
may work at once; these rules keep them from colliding.
- One worktree branch per piece of work, named `area-N-topic`, cut from
  `fix/wrist-cam-tilt` (the branch that carries all the work; `main` is
  stale). Commit per step. Rebase onto `fix/wrist-cam-tilt` before asking
  for a merge; merge in area-number order.
- Results go in `results/area-N-topic.md` (one file per piece of work, created
  by it), never appended to RESULTS.md, which is the index. Numbers, not
  adjectives; the script and log that produced each number.
- Shared machine resources are claimed with a lock directory, because mkdir
  is atomic: the GPU (any Isaac Sim run, any training) with
  `mkdir ~/.cell-locks/gpu`, the UFACTORY Docker controller plus viam-server
  (anything that moves the arm, restarts viam-server or changes its config)
  with `mkdir ~/.cell-locks/controller`, and the RealSense camera (anything
  that opens it: capture-v1.py, a Viam camera test) with
  `mkdir ~/.cell-locks/camera`. Write a file `owner` inside with
  `<owner> <time> pid <pid>`. Queue fairly: first create a ticket
  `~/.cell-locks/<name>.queue/<epoch-ns>-<pid>-<owner>` and try the mkdir only
  when yours is the oldest live ticket (poll 2 s with jitter, `LOCK_POLL_S`; up
  to 2 h, `--wait-max`); a waiter removes a lock with no owner file for 60 s or
  whose owner pid is dead. Release with `rm -r` the moment the run ends,
  also on failure (use a trap), and never hold a lock while editing or
  thinking. Reading the controller (IK oracle, angle polls) needs no lock.
  `scripts/with-gpu-lock.sh`, `with-camera-lock.sh` and `with-controller-lock.sh`
  do all of this for a shell command, `cell/locks.py` for Python (`capture-v1.py`
  uses it); do not hand-roll the mkdir loop.
- At most three to four sessions at once: one GPU-heavy, one on the arm or
  Viam, one or two on code and planning. Keep each GPU run under an hour.
- `scripts/check.sh` before a merge: both test suites green; with `--smoke`
  it also runs the headless smoke scripts under the GPU lock.
- End every piece of work with a one-paragraph hand-over in its results file:
  what is done, the numbers, what is not, where the next step starts.

## Remote (added 2026-12-19)

- `origin` is the public GitHub repository (owner's choice, confirmed 2026-12-23: commit nothing private) `github.com/guycaprioli/isaac-tests`, pushed over SSH with the
  machine's `~/.ssh/id_ed25519_github` key. `main` on GitHub mirrors `fix/wrist-cam-tilt`, the branch that
  carries all the work; after every merge into `fix/wrist-cam-tilt`, push it and fast-forward `main`
  (`git push origin fix/wrist-cam-tilt fix/wrist-cam-tilt:main`). Area branches with unmerged work are pushed
  under their own names; internal `worktree-agent-*` branches are not, unless they hold unmerged results.
  Nothing under `demo/*.mp4`, `runs/`, `dataset-*` or the lane `state/` and `logs/` folders goes up (gitignored).
- GitHub Actions runs the CPU test suite (`.github/workflows/tests.yml`, `requirements-ci-v1.txt`) on every push to
  `main`, `fix/wrist-cam-tilt` and `area-*` and on every pull request; a red run blocks a merge the same way a red
  `scripts/check.sh` does. The GPU smoke scripts are not in CI. `gh` (GitHub CLI 2.108) is in `~/.local/bin`.
- The Hyperstack lane VM has a read-only deploy key and `origin` set, so it can `git fetch`/`checkout` a branch;
  `sync.sh` (rsync) is still the way to carry uncommitted work and the untracked `runs/` models there.

## Work queue (added 2026-12-19)

Every piece of work starts from a GitHub issue (guycaprioli/isaac-tests; the
list and conventions are in docs/github-work-queue-2026-12-19.md).
- Branch `issue-<n>-<topic>`, or the existing `area-N-topic` with the issue named
  in the PR. The PR closes the issue and carries a RESULT-style summary. CI must
  be green.
- Results files stay the evidence, PLAN.md the decisions, issues the state.
- Issues labelled `on-hold` are the owner's: nobody starts one until the owner releases it (#101 lists the held
  pre-hardware documents).
- Outside agents (Codex reads AGENTS.md, Gemini CLI reads GEMINI.md, both
  symlinks to this file) take only issues labelled `agent-ok` and never run
  anything that needs the GPU, the cameras or the arm; those run only on agent1
  under the lock scripts.
