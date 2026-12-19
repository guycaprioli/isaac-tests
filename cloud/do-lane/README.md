# DigitalOcean GPU lane (cloud/do-lane)

Scripts that let a DigitalOcean GPU Droplet run campaigns of headless scenario runs next to the
local RTX 5060 Ti. Written and checked on 2026-12-19 **without a DigitalOcean token**: nothing here
has created, resized or destroyed anything, and every step that needs the token was run only on its
dry-run path. No token is stored in the repo; doctl keeps it in `~/.config/doctl` (written by
`doctl auth init`) or reads `DIGITALOCEAN_ACCESS_TOKEN` from the owner's shell.

**Layout since 2026-12-19:** the vendor-neutral scripts (sync, bootstrap, run-queue, fetch, smoke, requirements, cloud-init) live in `cloud/lane-common/`; the files with those names here are thin wrappers, so every command below works unchanged. The Hyperstack lane is `cloud/hs-lane/`. `bootstrap.sh` also takes `--driver N` now (installs an NVIDIA driver >= N, one reboot); this lane does not use it.

Settings for every script are in `common.sh` and can be overridden from the environment
(`DO_SIZE`, `DO_REGION`, `DO_IMAGE`, `DO_NAME`, `DO_TAG`, `LANE_USER`, `REMOTE_REPO`, `HOST_TAG`).

## The pick

| | |
|---|---|
| Size | `gpu-4000adax1-20gb`: 1 x NVIDIA RTX 4000 Ada, 20 GB, 8 vCPU, 32 GiB RAM, 500 GiB NVMe boot disk |
| Price | **$0.76 per hour** on demand (about $18 per 24 h), docs pricing page, read 2026-12-19 |
| Region | `tor1` (Toronto) only: the availability page (verified 2026-12-17) lists L40S, RTX 4000 Ada and RTX 6000 Ada in TOR1 alone |
| Image | `gpu-h100x1-base`, the NVIDIA AI/ML-ready image; the docs say to use it for every single-GPU size, H100 or not |

Why this card: Isaac Sim renders with RT cores, so the candidates are the RTX-class cards
(RTX 4000 Ada, RTX 6000 Ada, L40S). H100/H200 have no RT cores, and AMD MI300X cannot run Isaac
Sim. The RTX 4000 Ada is the cheapest of the three and has 20 GB, more than the local 16 GB (high40
ran out of GPU memory here, `logs/scenario-high40-oom-100.log`). Its 8 vCPU and 32 GiB are the weak
side (agent1 has 32 threads and 124 GB, and the detector worker runs on the CPU by default,
`DETECTOR_DEVICE=cpu`). If the smoke run shows the CPU as the limit, the step up is
`gpu-l40sx1-48gb` or `gpu-6000adax1-48gb` at $1.57/h (64 GiB, 48 GB GPU memory), with
`DO_SIZE=...` on every script.

| GPU | slug | GPU mem | RAM | vCPU | $/h | for Isaac Sim |
|---|---|---|---|---|---|---|
| RTX 4000 Ada | gpu-4000adax1-20gb | 20 GB | 32 GiB | 8 | 0.76 | yes (the pick) |
| RTX 6000 Ada | gpu-6000adax1-48gb | 48 GB | 64 GiB | 8 | 1.57 | yes |
| L40S | gpu-l40sx1-48gb | 48 GB | 64 GiB | 8 | 1.57 | yes |
| H100 | gpu-h100x1-80gb | 80 GB | 240 GiB | 20 | 4.41 | no RT cores |
| H200 | gpu-h200x1-141gb | 141 GB | 240 GiB | 24 | 4.47 | no RT cores |
| MI300X | gpu-mi300x1-192gb | 192 GB | 240 GiB | 20 | 2.59 | AMD: does not run |

Sources: [pricing](https://docs.digitalocean.com/products/droplets/details/pricing/),
[sizes](https://docs.digitalocean.com/products/droplets/details/features/),
[GPU availability by region](https://docs.digitalocean.com/products/droplets/details/gpu-availability/),
[AI/ML-ready image](https://docs.digitalocean.com/products/droplets/getting-started/recommended-gpu-setup/).
`sizes.sh` prints the live version of this table once doctl is authenticated.

**The image is not what the brief assumed.** The docs describe `gpu-h100x1-base` as Ubuntu
**24.04** with the 580-series NVIDIA driver (`nvidia-driver-pinning-580`), `cuda-toolkit-13-1` and
`nvidia-container-toolkit-1.20.2-1`. They do **not** list Docker for it (Docker is listed only for
the separate inference-optimized image). So `bootstrap.sh --install-docker` installs `docker.io`
from apt if Docker is missing. The local machine runs driver 615.71.09. torch 2.11 cu130 needs a
CUDA 13.0 driver, which the 580 series is, but Isaac Sim 6.2 on driver 580 has not been tried.

## Steps in order

| # | Who | Command | Time | Money |
|---|---|---|---|---|
| 0 | owner | upload an SSH public key to the DO account (control panel, Settings, Security); agent1 has no `~/.ssh/*.pub` now | 2 min | 0 |
| 1 | anyone | `cloud/do-lane/install-doctl.sh --go` (doctl 2.19.0, sha256-checked, into ~/.local/bin, no sudo) | 1 min | 0 |
| 2 | owner | `doctl auth init` (it prompts for the token), or `export DIGITALOCEAN_ACCESS_TOKEN=...` in your own shell | 1 min | 0 |
| 3 | anyone | `cloud/do-lane/sizes.sh` (live sizes, price, image check) | seconds | 0 |
| 4 | owner | `cloud/do-lane/provision.sh --ssh-key "<key name>"` (dry run), then add `--go`; it shows the hourly price and asks you to type the size slug | 3-5 min to boot plus cloud-init | **billing starts: $0.76/h** |
| 4b | anyone, once the owner has set the cap | `cloud/do-lane/provision-poll-v1.sh --ssh-key agent1 --max-price 1.57 --go --then-bootstrap`: retries the on-demand create every 3 min (sizes in order RTX 4000 Ada, L40S, RTX 6000 Ada, each only if its live price is at or under the cap) until a region has capacity, then runs steps 5 to 7 by itself. On 2026-12-19 every RTX-class size was out of capacity in all four regions of the account (NYC2, ATL1, TOR1, AMS3); spot GPU droplets there are AMD only, so the lane is on-demand (owner, 2026-12-19). The SSH key `agent1` was added through the control panel. | up to 12 h of polling, free | **billing starts at the create** |
| 5 | anyone | `cloud/do-lane/sync.sh <ip>` | 1-3 min (about 293 MB the first time, then changes only) | transfer is inside the 10 TB allowance |
| 6 | owner decides | `cloud/do-lane/bootstrap.sh <ip> --accept-eula --install-docker` | estimate 20-40 min (the local venvs are 26 GB and 7 GB installed; then the first kit start) | about $0.25-0.50 |
| 7 | anyone | `cloud/do-lane/smoke.sh <ip>` (check.sh, check.sh --smoke, heap_covered seed 100 pre-scan) | estimate 30-45 min | about $0.40-0.60 |
| 8 | anyone | `SEEDS="100 101 102" cloud/do-lane/run-queue.sh <ip> heap_covered high40 ...` | about 10-25 min per run (the local runs) | $0.76/h |
| 9 | anyone | `cloud/do-lane/fetch.sh <ip>` | 1 min | 0 |
| 10 | owner | `cloud/do-lane/teardown.sh` (dry run), then `--go` | 1 min | **billing stops only now** |

The times in steps 6-8 are estimates from the local runs and the package sizes, not measurements on
the droplet. A day of the lane left up costs about $18; a forgotten week about $128.

**A powered-off droplet still bills at the full rate.** Only deleting it (`teardown.sh --go`)
stops the charge. Fetch first: the droplet's disk goes with it.

## What each script does

- `install-doctl.sh`: downloads the release tarball and the checksum file from GitHub, verifies
  sha256, installs `~/.local/bin/doctl`. Dry run without `--go`. Never touches the token.
- `sizes.sh`: live `doctl compute size list` (GPU slugs, $/h, regions), checks that the chosen size
  is offered in the chosen region and that the image slug resolves; without auth it prints the docs
  table above, marked NOT LIVE.
- `provision.sh --ssh-key <name> [--go]`: finds the key ID by name (`doctl compute ssh-key list`),
  warns if `isaac-lane` droplets already exist, prints the user-data and the full
  `doctl compute droplet create ... --tag-name isaac-lane --user-data-file ...` command. Only `--go`
  plus typing the slug creates. `cloud-init-v1.yaml` creates one user with the same name as here
  (so `/home/<user>/...` paths in the repo hold; passwordless sudo, root's DO SSH key copied) and
  installs uv 0.13.17 (the version that made the local venvs) into that home. Nothing else.
- `bootstrap.sh <host> [--accept-eula] [--install-docker] [--skip-warmup]`: copies
  `bootstrap-remote-v1.sh` and the two requirement files to `~/lane/` and runs it; log in
  `cloud/do-lane/logs/`. Idempotent, rerun after a failure. Run `sync.sh` first.
- `sync.sh <host> [-n]`: rsync over SSH (no git remote is created). Excludes
  (`rsync-excludes-v1.txt`): `.claude/`, `.git/worktrees/`, `dataset-*/`, `demo/frames*/`, `*.mp4`,
  `*.avi`, `runs/view-fusion-*/*.npz`, `runs/classify-v1/yolo/` (absolute symlinks into
  dataset folders), `*.log`, `logs/`, `figures/`, top-level `*.png`, caches. Keeps `.git` (rows record the commit),
  `assets/` (the phone stand-ins `cell/phones.py` loads from `assets/phones/`), `data/` and `runs/`.
  `runs/` is 124 MB without .npz (2026-12-19), under the 500 MB limit, so it all goes; the script
  re-checks and syncs only `runs/phone-detector-v2` and `runs/classify-v2` if it ever passes 500 MB.
  Local dry run: 5,526 files, 293 MB. The Isaac built-in assets (the 850, environment) come from
  NVIDIA's asset server on first use (`get_assets_root_path()`).
- `run-queue.sh <host> <scenario ...>` or `--cmd <command ...>`: starts a detached tmux session on
  the droplet running `scripts/scenarios.sh` (which takes the droplet's own GPU lock per run and
  sets `HEADLESS=1`), or any command under `scripts/with-gpu-lock.sh`. Passes through SEEDS,
  TIMEOUT, PRESCAN, N_PHONES and the other scenario knobs.
- `fetch.sh <host> [-n]`: rsync `--update` (a local file that is newer is never overwritten):
  `results/scenarios/*.json`, `logs/*.log` and `logs/*.json` (and any root `*.log` a droplet wrote before the tidy, which land in `logs/`), `demo/*.json`, `demo/*.mp4`, `runs/*.json`. The
  `results/*.md` tables are **not** merged, because both hosts append rows to the same files: the
  droplet's copies go to `cloud/do-lane/fetched/<host>/results/` (git-ignored) and the rows that are
  new there are printed for pasting into the local table.
- `teardown.sh [--go]`: lists and then deletes droplets tagged `isaac-lane`, reminds that a
  stopped droplet still bills, counts volumes (the lane makes none).
- `smoke.sh <host>`: `scripts/check.sh`, `scripts/check.sh --smoke`, then
  `SEEDS=100 PRESCAN=1 scripts/scenarios.sh heap_covered` in tmux, follows the log, prints the
  RESULT lines and the local heap_covered seed-100 rows of `results/area-11-edge-cases.md` and
  `results/area-3-view-fusion*.md` beside them.

## How the Isaac Sim install is reproduced

Found locally: `~/env_isaacsim` was made by `uv venv --python 3.12 --seed ~/env_isaacsim` (uv
0.13.17, `seed = true` in pyvenv.cfg), then `pip install "isaacsim[compatibility-check]"
--extra-index-url https://pypi.nvidia.com` (shell history; `INSTALLER` of the isaacsim dist-info is
`pip`). There is no pip config, uv config or lock file. The venv now holds isaacsim 6.2.0.0 and 23
`isaacsim-*` 6.2.0.0 packages (extscache, ros, rl, ... from later installs), torch 2.11.0+cu130
(PyPI's default build; `pip freeze` shows plain `torch==2.11.0`), numpy 2.3.1, warp 1.20.1,
xarm-python-sdk 1.18.16, pytest 9.2.0. `requirements-isaacsim-v1.txt` is that venv's `pip freeze`
(184 packages), installed with `--extra-index-url https://pypi.nvidia.com`, so the droplet gets the
same versions, not whatever resolves on the day.

The detector does not run in the Isaac venv: `cell/perception_detector.py` starts
`~/env_gputest/bin/python -m cell.detector_worker` (ultralytics 8.4.245, torch 2.11.0+cu128).
`requirements-gputest-v1.txt` is that venv's freeze minus `viam-sdk`, installed with
`--extra-index-url https://download.pytorch.org/whl/cu128`. The brand classifier runs in the Isaac
venv's torch. mujoco and the Viam venv are not installed.

`scripts/isaac-env.sh` is not used: `scripts/scenarios.sh` notes that its ICU 74 breaks the physx
and pxr plugins, and the libxml2 problem it works around is an Ubuntu 26.04 one.

**EULA.** Locally it was accepted at the interactive prompt, which wrote `yes` into
`~/env_isaacsim/lib/python3.12/site-packages/isaacsim/kit/EULA_ACCEPTED` (2026-12-17);
`isaacsim/kit/kit_app.py` also accepts `OMNI_KIT_ACCEPT_EULA=YES`. Accepting it on the droplet is
the owner's decision: `bootstrap.sh --accept-eula` writes the same marker file and sets the
variable for the warm-up. Without the flag bootstrap skips the warm-up and says so. License:
https://docs.omniverse.nvidia.com/platform/latest/common/NVIDIA_Omniverse_License_Agreement.html

**Warm-up.** One headless `SimulationApp` start plus 60 updates, under the droplet's GPU lock if the
repo is already synced, so the kit and shader caches (about 1 GB locally in `~/.local/share/ov` and
`~/.cache/ov`) are filled before the first real run.

## How the controller container is started

Locally (`logs/docker-controller.log`, `arm-docker-v1.py`, `results/control-stack.md`):
`docker run -dit --name uf_software -p 18333:18333 -p 502:502 -p 503:503 -p 504:504 -p 30000-30003:30000-30003 danielwang123321/uf-ubuntu-docker`
then `docker exec -d uf_software /xarm_scripts/xarm_start.sh 6 12` (xarm6 type 12, the 850's
controller, `xarm6-type12-controller`). The scenarios use it as the IK oracle at 127.0.0.1
(`SimArm.attach_ik_oracle`). The droplet gets the same image pinned to the digest of the local pull
(`sha256:ad56ecec...`), the same ports, but **published on 127.0.0.1 only**, because the droplet has
a public address and the controller has no authentication. Bootstrap waits up to 40 s for the
controller process and then connects once with `cell.arm_real.RealArm`. After a droplet reboot,
rerun bootstrap (it starts the container and the controller again and skips what is done).

## Comparability

The droplet is a different card (RTX 4000 Ada against RTX 5060 Ti), driver (580 against 615),
OS (Ubuntu 24.04 against 26.04), CPU count and PCIe path. Run-to-run variation is already large on
one host (heap_covered seed 100 gave 7 and 32 covered skips from the same code). So:
- Compare A/B **on one host**: both arms of a comparison on the droplet, or both here. Never an A
  from here against a B from there.
- Every droplet row names its host: `run-queue.sh` and `smoke.sh` add `HOST_TAG` (default
  `@do-tor1`) to `TAG`, which `scripts/scenarios.sh` and `scenario-v1.py` put into the scenario name
  of the row and into the log and JSON file names (for example
  `heap_covered@prescan@do-tor1`). `scripts/scenarios.sh` supports `TAG` already; nothing was
  added to it. One catch handled in `run-queue.sh`: an explicit TAG replaces the automatic
  `@prescan` tag that `scenario-v1.py` sets for `PRESCAN=1`, so the script keeps `@prescan` in front
  of the host suffix.

## What the owner has to do

1. Create the API token and run `doctl auth init` (or export `DIGITALOCEAN_ACCESS_TOKEN`) yourself.
2. Upload an SSH public key to the account (there is none in `~/.ssh` on agent1) and pass its name.
3. Approve the create: `provision.sh --go` and type the slug with the hourly price shown.
4. Decide on the Omniverse EULA for the droplet (`bootstrap.sh --accept-eula`).
5. Allow `--install-docker` (apt `docker.io` on the droplet, with the passwordless sudo cloud-init gives the lane user).
6. Delete the droplet when done (`teardown.sh --go`). Check the control panel if unsure.

## Not verified (needs the token or a droplet)

- The live price, the size's availability in tor1 today, and that `gpu-h100x1-base` resolves for
  `gpu-4000adax1-20gb` (docs only; `sizes.sh` checks all three once authenticated).
- What the image really contains: Ubuntu version, driver version, whether Docker is present.
- That Isaac Sim 6.2.0.0 runs on driver 580 / Ubuntu 24.04 on that card, and how fast.
- That every pinned wheel in `requirements-isaacsim-v1.txt` resolves from PyPI plus pypi.nvidia.com
  (for example `opencv-python-headless-noffmpeg==4.14.0.94rc3`); the freeze was not test-installed.
- That cloud-init's user, key copy and uv install work as written on that image.
- That `danielwang123321/uf-ubuntu-docker` still serves the pinned digest.
- bootstrap, sync, run-queue, fetch and smoke against a real host. They were checked with
  shellcheck (clean), `bash -n`, their dry-run and usage paths, a local `rsync -n` of the exclude
  list, and a stand-in `ssh`/`tmux` that showed the remote command lines unquote correctly.

## Hand-over

Done: the scripts above, shellcheck-clean, every dry-run path run on agent1 with no token present
(doctl not installed, `DIGITALOCEAN_ACCESS_TOKEN` not set). Numbers: pick
`gpu-4000adax1-20gb` $0.76/h in tor1, image `gpu-h100x1-base`, first sync 293 MB / 5,526 files,
runs/ 124 MB. Not done: anything that needs the token or a droplet (list above). The next step
starts at "Steps in order", row 0, with the owner.
