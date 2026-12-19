#!/bin/bash
# Runs ON THE DROPLET (bootstrap.sh copies it to ~/lane/ and starts it). Idempotent: rerun it after a failure.
# Args: --accept-eula (owner's acceptance of the NVIDIA Omniverse License Agreement)
#       --install-docker (apt install docker.io if the image has no Docker)  --skip-warmup
#       --driver N   make sure the NVIDIA driver is >= N (Ubuntu 24.04, open kernel driver from NVIDIA's
#                    CUDA apt repo; purges an older preinstalled driver; reboots ONCE and exits 75, then
#                    bootstrap.sh waits for SSH and calls this again). No-op if the driver is already >= N.
#       --no-driver  skip the driver step (the default when --driver is not given)
# Env from bootstrap.sh: UF_IMAGE REMOTE_REPO.  Optional: DRIVER_PKG (default nvidia-open-<N>)
set -euo pipefail
eula=0; install_docker=0; warmup=1; driver_min=""
while [ $# -gt 0 ]; do
  case "$1" in
    --accept-eula) eula=1 ;; --install-docker) install_docker=1 ;; --skip-warmup) warmup=0 ;;
    --driver) driver_min="${2:?driver major version}"; shift ;; --no-driver) driver_min="" ;;
    *) echo "unknown argument $1" >&2; exit 2 ;;
  esac
  shift
done
L="$HOME/lane"; UV="$HOME/.local/bin/uv"
step() { echo "== $(date -Is) $*"; }

driver_major() { nvidia-smi --query-gpu=driver_version --format=csv,noheader 2>/dev/null | head -n1 | cut -d. -f1; }
if [ -n "$driver_min" ]; then
  step "NVIDIA driver >= $driver_min (torch 2.11 cu130 needs >= 580)"
  cur="$(driver_major || true)"
  if [ -n "$cur" ] && [ "$cur" -ge "$driver_min" ] 2>/dev/null; then
    echo "driver $cur.x already >= $driver_min: nothing to do"
  elif [ -f "$HOME/.lane-driver-rebooted" ]; then
    echo "driver is '${cur:-none}' after the reboot that followed the install: still below $driver_min; look at: dkms status; sudo journalctl -b -k | grep -i nvidia" >&2
    exit 1
  else
    . /etc/os-release
    [ "${ID:-}" = ubuntu ] && [ "${VERSION_ID:-}" = "24.04" ] || { echo "driver step is written for Ubuntu 24.04, this is ${PRETTY_NAME:-unknown}" >&2; exit 1; }
    export DEBIAN_FRONTEND=noninteractive
    pkg="${DRIVER_PKG:-nvidia-open-$driver_min}"
    # Preinstalled older driver (e.g. R570 on Hyperstack's CUDA image). The container toolkit is kept.
    old="$(dpkg-query -W -f='${db:Status-Abbrev} ${Package}\n' 2>/dev/null | awk '$1 ~ /^(ii|hi)/ {print $2}' \
           | grep -E '^(nvidia-|libnvidia-|xserver-xorg-video-nvidia|cuda-drivers)' | grep -vE 'container|^nvidia-docker' || true)"
    if [ -n "$old" ]; then echo "purging old driver packages: $(echo "$old" | tr '\n' ' ')"; sudo apt-get purge -y -q $old; sudo apt-get autoremove -y -q; fi
    # NVIDIA's CUDA apt repo for Ubuntu 24.04 (keyring package, then the driver metapackage). Names checked in
    # https://developer.download.nvidia.com/compute/cuda/repos/ubuntu2404/x86_64/Packages.gz : cuda-keyring,
    # nvidia-open-580 (open kernel modules + userspace; pulls nvidia-driver-580-open), cuda-drivers-580.
    # Install guide: https://docs.nvidia.com/datacenter/tesla/driver-installation-guide/
    kr=/tmp/cuda-keyring_1.1-1_all.deb
    curl -fsSL -o "$kr" https://developer.download.nvidia.com/compute/cuda/repos/ubuntu2404/x86_64/cuda-keyring_1.1-1_all.deb
    sudo dpkg -i "$kr"
    sudo apt-get update -q
    sudo apt-get install -y -q build-essential dkms "linux-headers-$(uname -r)"
    sudo apt-get install -y -q "$pkg"
    touch "$HOME/.lane-driver-rebooted"
    echo "installed $pkg; rebooting once (this script exits 75, bootstrap.sh reconnects and reruns)"
    nohup bash -c 'sleep 3; sudo systemctl reboot' >/dev/null 2>&1 &
    exit 75
  fi
fi

step "GPU and driver"
nvidia-smi --query-gpu=name,driver_version,memory.total --format=csv,noheader
if [ -n "$driver_min" ] && [ "$(driver_major)" -lt "$driver_min" ]; then echo "driver below $driver_min after the driver step" >&2; exit 1; fi
[ -x "$UV" ] || { echo "uv missing at $UV (cloud-init not finished? check ~/.lane-cloud-init-done)"; exit 1; }

step "Isaac venv ~/env_isaacsim (uv venv --seed, pip install like the local one)"
[ -x ~/env_isaacsim/bin/python ] || "$UV" venv ~/env_isaacsim --python 3.12 --seed
~/env_isaacsim/bin/python -m pip install --upgrade-strategy only-if-needed \
  -r "$L/requirements-isaacsim-v1.txt" --extra-index-url https://pypi.nvidia.com
~/env_isaacsim/bin/python -m pip list 2>/dev/null | grep -E "^isaacsim |^torch |^numpy "

step "detector venv ~/env_gputest (ultralytics; cell/perception_detector.py calls ~/env_gputest/bin/python)"
[ -x ~/env_gputest/bin/python ] || "$UV" venv ~/env_gputest --python 3.12 --seed
~/env_gputest/bin/python -m pip install -r "$L/requirements-gputest-v1.txt" \
  --extra-index-url https://download.pytorch.org/whl/cu128
~/env_gputest/bin/python -c "import ultralytics, torch; print('ultralytics', ultralytics.__version__, 'torch', torch.__version__, 'cuda', torch.cuda.is_available())"

step "Omniverse EULA"
kit_dir="$(~/env_isaacsim/bin/python -c 'import importlib.util, os; s = importlib.util.find_spec("isaacsim"); print(os.path.join(os.path.dirname(s.origin), "kit"))')"
if [ "$eula" -eq 1 ]; then
  echo yes > "$kit_dir/EULA_ACCEPTED"        # the same marker the interactive prompt wrote locally (isaacsim/kit/EULA_ACCEPTED)
  export OMNI_KIT_ACCEPT_EULA=YES
  echo "accepted by the owner's --accept-eula: $kit_dir/EULA_ACCEPTED"
elif [ -f "$kit_dir/EULA_ACCEPTED" ]; then
  echo "already accepted ($kit_dir/EULA_ACCEPTED)"
else
  echo "NOT accepted: rerun bootstrap.sh with --accept-eula after reading"
  echo "https://docs.omniverse.nvidia.com/platform/latest/common/NVIDIA_Omniverse_License_Agreement.html"
  warmup=0
fi

if [ "$warmup" -eq 1 ]; then
  step "warm-up: one headless SimulationApp start to fill the kit and shader caches (~/.local/share/ov, ~/.cache/ov)"
  warm=(timeout 2400 ~/env_isaacsim/bin/python -c "
import time; t = time.time()
from isaacsim import SimulationApp
app = SimulationApp({'headless': True})
for _ in range(60): app.update()
print(f'RESULT warm-up: SimulationApp up and 60 updates in {time.time() - t:.0f} s', flush=True)
app.close()")
  if [ -x "$REMOTE_REPO/scripts/with-gpu-lock.sh" ]; then
    "$REMOTE_REPO/scripts/with-gpu-lock.sh" lane-warmup "${warm[@]}" 2>&1 | tee "$L/warmup.log" | grep -E "RESULT|Error|Traceback" || true
  else
    "${warm[@]}" 2>&1 | tee "$L/warmup.log" | grep -E "RESULT|Error|Traceback" || true
  fi
fi

step "Docker and the UFACTORY controller simulator (uf_software, xarm6 type 12 = the 850)"
DOCKER=(docker)
if ! command -v docker >/dev/null 2>&1; then
  if [ "$install_docker" -eq 1 ]; then
    sudo apt-get update -q && sudo DEBIAN_FRONTEND=noninteractive apt-get install -y -q docker.io
    sudo usermod -aG docker "$USER"
  else
    echo "Docker is not installed on this image; rerun with --install-docker (apt docker.io) or skip the controller"; exit 1
  fi
fi
docker info >/dev/null 2>&1 || DOCKER=(sudo docker)  # group membership applies from the next login
if ! "${DOCKER[@]}" ps -a --format '{{.Names}}' | grep -x uf_software >/dev/null; then
  "${DOCKER[@]}" pull "$UF_IMAGE"
  # Same image and ports as the local container (docker-controller.log), but published on 127.0.0.1
  # only: the droplet has a public address and the controller has no authentication.
  "${DOCKER[@]}" run -dit --name uf_software \
    -p 127.0.0.1:18333:18333 -p 127.0.0.1:502:502 -p 127.0.0.1:503:503 -p 127.0.0.1:504:504 \
    -p 127.0.0.1:30000:30000 -p 127.0.0.1:30001:30001 -p 127.0.0.1:30002:30002 -p 127.0.0.1:30003:30003 \
    "$UF_IMAGE"
fi
"${DOCKER[@]}" start uf_software >/dev/null
if ! "${DOCKER[@]}" exec uf_software pgrep -f xarm6-type12-controller >/dev/null 2>&1; then
  "${DOCKER[@]}" exec -d uf_software /xarm_scripts/xarm_start.sh 6 12
  for _ in $(seq 40); do "${DOCKER[@]}" exec uf_software pgrep -f xarm6-type12-controller >/dev/null 2>&1 && break; sleep 1; done
fi
"${DOCKER[@]}" exec uf_software pgrep -af xarm6-type12-controller || { echo "controller did not start"; exit 1; }
if [ -f "$REMOTE_REPO/cell/arm_real.py" ]; then
  (cd "$REMOTE_REPO" && timeout 60 ~/env_isaacsim/bin/python -c "
from cell.arm_real import RealArm
a = RealArm('127.0.0.1', baud_checkset=False, check_joint_limit=False); a.connect()
print('RESULT controller: connected', a.connected, 'joints', a.get_servo_angle())") 2>&1 | grep RESULT || echo "controller SDK check failed (see above)"
fi
step "bootstrap done"
