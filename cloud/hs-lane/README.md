# Hyperstack GPU lane (cloud/hs-lane)

Scripts that let a Hyperstack (NexGen Cloud) GPU VM run campaigns of headless scenario runs next to the
local RTX 5060 Ti. Written 2026-12-19 because DigitalOcean's RTX-class GPUs were out of capacity in every
region. **Written and checked without an API key and without a VM**: nothing here has created, hibernated or
deleted anything. Every script ran only its no-key dry-run path, plus a run of the API-calling paths against a
throw-away local mock server (parsing and flow only; no network, no money). No key lives in the repo.

## The pick (owner decisions, 2026-12-19)

| | |
|---|---|
| Billing | **on demand**, not spot |
| Flavor | `n3-RTX-A6000x1`: 1 x RTX A6000 48 GB, 28 vCPU, 58 GB RAM, 100 GB root NVMe, no ephemeral disk |
| Price | **$0.50 per hour** GPU (about $12 per 24 h) + public IP $0.00672/h, per minute. `stock.sh` prints your account's real rate |
| Step up | `n3-L40x1` (L40 48 GB) at about $1.00/h: `--flavor n3-L40x1` or `HS_FLAVOR=` |
| Region / environment | `CANADA-1` / `default-CANADA-1` |
| Image | `Ubuntu Server 24.04 LTS (Noble Numbat)` (plain: no driver to purge). Alternative `HS_IMAGE="Ubuntu Server 24.04 LTS R570 CUDA 12.8 with Docker"`: the bootstrap then purges the R570 driver. The R595/CUDA 13.2 image is restricted to the B300 flavor |
| SSH key | keypair `agent1` (already imported; public `~/.ssh/id_ed25519_do.pub`, private `~/.ssh/id_ed25519_do`, used by every script via `SSH_KEY`) |
| API key | **outside the repo**: `~/.config/hyperstack/api_key` (mode 600) or `HYPERSTACK_API_KEY`; sent to curl on stdin, never in argv, never printed |

RTX A6000 (Ampere, 48 GB) has RT cores, so Isaac Sim renders; 48 GB is three times the local 16 GB (high40
ran out of GPU memory locally). The driver is the catch: torch 2.11 cu130 needs NVIDIA driver >= 580 and the
images carry 570 or none, so the bootstrap installs one (below).

## Layout: what is shared with do-lane

The vendor-neutral parts were **moved to `cloud/lane-common/`** (git mv, history kept): `sync.sh`, `bootstrap.sh`,
`bootstrap-remote-v1.sh`, `run-queue.sh`, `fetch.sh`, `smoke.sh`, `requirements-*-v1.txt`,
`rsync-excludes-v1.txt`, `cloud-init-v1.yaml` and `lib.sh` (SSH options, `remote()`, `quote()`). Each lane keeps
a five-line wrapper with the old name (`do-lane/sync.sh`, `hs-lane/sync.sh`, ...) that sets `LANE_DIR` and runs the
shared script, so every old command line still works; the lane's `common.sh` supplies host, user, `HOST_TAG` and
default bootstrap arguments. Logs, `state/` and `fetched/` stay per lane (git-ignored).

hs-lane's own files: `common.sh` (settings), `hs-api.sh` (REST helpers), `stock.sh`, `provision.sh`,
`provision-poll-v1.sh`, `hibernate.sh`, `teardown.sh`, plus the wrappers.

## Owner steps (once)

1. Console (https://console.hyperstack.cloud): billing details, then **buy prepaid credit** (a day of the lane is about $12; $25 covers the first campaign with margin).
2. Console, API Keys: create a key. Store it in your own shell, not in a chat or the repo:
   `mkdir -p ~/.config/hyperstack && install -m 600 /dev/null ~/.config/hyperstack/api_key && cat > ~/.config/hyperstack/api_key` (paste, Ctrl-D). Or `export HYPERSTACK_API_KEY=...`.
3. Confirm the keypair `agent1` is in the account (it is) and decide the price cap you accept (`--max-price`, USD per hour for the GPU; the public IP is billed on top).
4. Accept the Omniverse EULA by passing `--accept-eula` to `bootstrap.sh` (the bootstrap never accepts it for you).

## Steps in order

| # | Who | Command | Time | Money |
|---|---|---|---|---|
| 0 | owner | the four steps above | 10 min | prepaid credit |
| 1 | anyone | `cloud/hs-lane/stock.sh` (live stock for A6000 and L40, your account's rate) | seconds | 0 |
| 2 | anyone | `cloud/hs-lane/provision.sh --max-price 0.50` (dry run: flavor, price, stock, existing VM) | seconds | 0 |
| 3 | owner decides | `cloud/hs-lane/provision.sh --max-price 0.50 --go` (one VM; waits for ACTIVE plus a floating IP; writes `state/vm-id`, `state/vm-ip`) | 2-5 min | **billing starts: $0.50/h + $0.0067/h** |
| 3b | anyone, once the cap is set | `cloud/hs-lane/provision-poll-v1.sh --max-price 0.50 --go --then-bootstrap`: retries every 3 min up to 12 h while the model is out of stock, then runs 4 to 6 by itself | up to 12 h polling, free | billing starts at the create |
| 4 | anyone | `cloud/hs-lane/sync.sh $(cat cloud/hs-lane/state/vm-ip)` | 1-3 min (about 293 MB first time) | 0 extra |
| 5 | owner decides | `cloud/hs-lane/bootstrap.sh <ip> --accept-eula` (defaults for this lane: `--driver 580 --install-docker`) | estimate 30-50 min: driver install and one reboot ~5-8 min, venvs ~20-30 min, first kit start | about $0.30-0.45 |
| 6 | anyone | `cloud/hs-lane/smoke.sh <ip>` | estimate 30-45 min | about $0.25-0.40 |
| 7 | anyone | `SEEDS="100 101" cloud/hs-lane/run-queue.sh <ip> heap_covered high40 ...` | 10-25 min per run (local figure) | $0.50/h |
| 8 | anyone | `cloud/hs-lane/fetch.sh <ip>` | 1 min | 0 |
| 9 | owner | `cloud/hs-lane/teardown.sh` (dry run), then `--go` **or** `cloud/hs-lane/hibernate.sh --go` | 1 min | **GPU billing stops now** |

Times for 5 to 7 are estimates from package sizes and the local runs, not measurements on this VM.

## The driver step (`bootstrap.sh --driver 580`, default for this lane)

On the VM, `bootstrap-remote-v1.sh --driver 580`: if `nvidia-smi` already reports a driver major >= 580 it does
nothing. Otherwise (Ubuntu 24.04 only) it purges preinstalled `nvidia-*`/`libnvidia-*`/`cuda-drivers*` packages
(the container toolkit is kept), installs NVIDIA's `cuda-keyring` for `ubuntu2404`, `apt update`, then
`build-essential dkms linux-headers-$(uname -r)` and `nvidia-open-580` (open kernel modules, userspace
`nvidia-driver-580-open`; override with `DRIVER_PKG=cuda-drivers-580`), writes `~/.lane-driver-rebooted`,
schedules ONE reboot and exits 75. `bootstrap.sh` sees 75, waits for SSH and reruns the remote script, which
verifies `nvidia-smi` >= 580 (and fails with a hint if not) before the venvs. `--no-driver` skips it. Package names
checked against NVIDIA's repo index
(https://developer.download.nvidia.com/compute/cuda/repos/ubuntu2404/x86_64/Packages.gz: `cuda-keyring`,
`nvidia-open-580`, `cuda-drivers-580`, `nvidia-driver-580-open`); guide:
https://docs.nvidia.com/datacenter/tesla/driver-installation-guide/ . The A6000 (Ampere) is supported by the open modules. Isaac Sim 6.2 on a 580 driver has not been tried
(the local machine runs 615).

## Billing rules (https://docs.hyperstack.cloud/docs/billing/states-and-billing , .../billing/pricebook)

- Per minute. On a GPU flavor only the GPUs are billed; vCPU, RAM and local disks are included. The public IP is billed on top.
- **ACTIVE bills. A STOPPED (SHUTOFF) VM still bills in full**: it holds its hardware. Never "just stop" it.
- **HIBERNATED** bills only the root disk saved to persistent storage ($0.000096774/GB/h, about $0.07/GB/month: 100 GB is about $0.23/day) and the public IP only if retained (`--retain-ip`, $0.00672/h). Without `--retain-ip` the IP is released and a different one is assigned on restore (`hibernate.sh --restore` rewrites `state/vm-ip`). HIBERNATING, RESTORING, CREATING, DELETING and ERROR are not billed. Ephemeral data is lost on hibernation (this flavor has none).
- **DELETED** stops everything and returns the IP to the pool (there is no separate floating IP to remove). Fetch results first.
- Hibernation depends on the flavor supporting it (https://docs.hyperstack.cloud/docs/hardware/flavor-labels); `hibernate.sh --go` reports the API's refusal if not.
- A forgotten day on the A6000 is about $12, a week about $84.

## What each script does

- `common.sh`: settings (every value overridable from the environment: `HS_REGION HS_ENV HS_FLAVOR HS_IMAGE HS_KEY HS_NAME HS_KEY_FILE SSH_KEY LANE_USER REMOTE_REPO HOST_TAG`).
- `hs-api.sh`: `hs_call` (curl, key on stdin), flavor/price/stock/VM lookups, create body, wait-for-ACTIVE. Field names cited in comments with their docs page.
- `stock.sh [--all] [--match re]`: stock (`GET /core/stocks`) and your rate (`GET /pricebook`) for `A6000|L40`, and the chosen flavor's total.
- `provision.sh --max-price N [--flavor F] [--go]`: dry run by default; refuses without `--max-price` when `--go`, refuses if a VM named `HS_NAME` exists, refuses if the pricebook rate of the GPU x count is over the cap, exits 3 on no capacity.
- `provision-poll-v1.sh --max-price N [--flavors "a b"] [--poll-s 180] [--max-hours 12] [--then-bootstrap] [--go]`: only a capacity refusal is retried; a credit, flavor or schema error stops it.
- `hibernate.sh [--retain-ip] [--restore] [--go]`, `teardown.sh [--go]`: dry run by default.
- `sync.sh bootstrap.sh run-queue.sh fetch.sh smoke.sh`: wrappers over `cloud/lane-common/` (same behavior as in do-lane; rows carry `@hs-canada-1`).

## Not verified (no key, no VM)

- Every call was exercised only against a local mock that follows the documented response shapes. The real
  response nesting of `/core/flavors`, `/core/virtual-machines` (list) and the stock model names (`RTX-A6000`? `L40`?) is read
  generically (name match, normalized), but unconfirmed. If `stock.sh` shows `?` for the model, the create is still attempted.
- `security_rules` with `port_range_min/max` is not in the documented request schema (they appear in responses). If the create is
  rejected for that, rerun with `HS_SSH_RULE=0`; `enable_port_randomization: false` is what keeps SSH on port 22.
- The capacity-refusal text is unknown: anything matching capacity/out of stock/not available/no host (or HTTP 429/502/503/504) is retried; anything else stops the poller.
- The cloud-init user (`guy`) copying the `ubuntu` user's key, and the 580 driver install on this exact image, are untested.
- Docs read: https://docs.hyperstack.cloud/llms.txt , .../api-reference/create-vms , get-vm , delete-vm , hibernate-vm (GET, not POST) , restore-vm-from-hibernation (GET), get-gpu-stock , get-pricebook , list-flavors , list-images .
- shellcheck is not installed here; only `bash -n` was run.

## Console deploy note (2026-12-19, first real VM)

The first VM (`isaac-lane-1`, id 1220991, A6000, CANADA-1, image "Ubuntu Server 24.04 LTS R570 CUDA 12.8 with Docker") was created from the
console, not the API, after the A6000 showed "Not Enough Stock" for about an hour. Two things learned:
- The console's **Cloud-init Script** box wrapped our `#cloud-config` YAML as a `bash-script` part, so cloud-init ran it as a shell script
  and failed (`cloud-init status`: error, `Runparts: 1 failures`); no `guy` user was made. Fix applied by hand over SSH as `ubuntu`
  (useradd, sudoers.d, authorized_keys, uv). When deploying from the console, pick the YAML mode of that box or paste a bash
  script; the API path (`provision.sh`) sends base64 `user_data` and should be unaffected (unverified).
- `/root/.ssh/authorized_keys` on the image carries a `command=` line that answers "Please login as the user ubuntu"; copy the key
  from `/home/ubuntu/.ssh/authorized_keys` only. `cloud/lane-common/cloud-init-v1.yaml` should be changed accordingly.
- The image's driver is 570.195.03 with Docker 29.1.3; the bootstrap's `--driver 580` step is what brings CUDA 13 support.
