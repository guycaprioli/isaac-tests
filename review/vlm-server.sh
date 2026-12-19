#!/usr/bin/env bash
# Local vision-LLM server for review-vlm-v1.py (issue #56). User level, no sudo, never the NVIDIA eGPU.
#
#   review/vlm-server.sh [7b|32b] [cpu|amd]      # foreground; Ctrl-C stops it
#   VLM_PORT=8791 VLM_THREADS=8 review/vlm-server.sh 32b amd
#
# cpu: the plain CPU build of llama.cpp (no GPU backend compiled in, so it cannot touch any GPU).
# amd: the Vulkan build restricted to the RADV driver (VK_DRIVER_FILES=radeon_icd.json), so the
#      NVIDIA Vulkan driver is never loaded and only the AMD iGPU (renderD128, PCI bd:00.0) is visible.
#      Needs read/write on /dev/dri/renderD128: user guy in group render. Right after
#      `sudo usermod -aG render guy` the current login does not have the group yet; this script
#      re-runs itself under `sg render` in that case.
# Runs at nice 10 with at most 8 threads, bound to 127.0.0.1:8791. Install notes: results/area-10-vlm-review.md.
set -euo pipefail
size="${1:-7b}"; dev="${2:-cpu}"
port="${VLM_PORT:-8791}"; threads="${VLM_THREADS:-8}"; ctx="${VLM_CTX:-4096}"
LL="$HOME/opt/llama.cpp-vulkan"
case "$size" in
  7b)  m="$HOME/opt/models/qwen2.5-vl-7b/Qwen2.5-VL-7B-Instruct-Q8_0.gguf";  mm="$HOME/opt/models/qwen2.5-vl-7b/mmproj-Qwen2.5-VL-7B-Instruct-f16.gguf";;
  32b) m="$HOME/opt/models/qwen2.5-vl-32b/Qwen2.5-VL-32B-Instruct-Q8_0.gguf"; mm="$HOME/opt/models/qwen2.5-vl-32b/mmproj-Qwen2.5-VL-32B-Instruct-f16.gguf";;
  *) echo "usage: $0 [7b|32b] [cpu|amd]" >&2; exit 2;;
esac
args=(-m "$m" --mmproj "$mm" --host 127.0.0.1 --port "$port" -t "$threads" -tb "$threads" -c "$ctx" --parallel 1 --no-webui)
case "$dev" in
  cpu)
    exec nice -n 10 "$LL/b13520-cpu/llama-b13520/llama-server" "${args[@]}";;
  amd)
    if ! [ -r /dev/dri/renderD128 ] || ! [ -w /dev/dri/renderD128 ]; then
      if getent group render | grep -qw "$USER" && [ -z "${VLM_SG:-}" ]; then
        exec sg render -c "VLM_SG=1 VLM_PORT=$port VLM_THREADS=$threads VLM_CTX=$ctx $(printf %q "$0") $size amd"
      fi
      echo "no access to /dev/dri/renderD128 (AMD iGPU): add $USER to group render (sudo usermod -aG render $USER)" >&2; exit 3
    fi
    export VK_DRIVER_FILES=/usr/share/vulkan/icd.d/radeon_icd.json VK_ICD_FILENAMES=/usr/share/vulkan/icd.d/radeon_icd.json
    exec nice -n 10 "$LL/b13520/llama-b13520/llama-server" "${args[@]}" -ngl 999 --device Vulkan0;;
  *) echo "usage: $0 [7b|32b] [cpu|amd]" >&2; exit 2;;
esac
