# Area 10: vision-LLM review of the recordings (pilot, issue #56), 2026-12-19

Branch `issue-56-vlm-review`. The question was whether a local vision LLM on the Strix Halo iGPU is worth running
over the sorting recordings. To find out, it was calibrated against the sim's own truth. Short answer: not on
these recordings. At the frame size and with the question set used here, Qwen2.5-VL 32B flags almost every pick
and the 7B misses most bad ones. **Recommendation: shelve it for sim review.** Keep the harness for real-cell video
and for the hosted-model comparison. Numbers below.

## What was built

- `review-vlm-v1.py <name>`: for `demo/phone-sort-<name>.json` + `.mp4` + `logs/demo-record-<name>.log` it grabs
  frames at each pick's grip, lift and set-down. A pick with no set-down gets its last frame; a dropped pick gets
  its end; a failed pick with no lift gets mid-descend and the end; a skipped pick gets one hover frame. Each frame
  goes to the model with the fixed question set (phone flat on the stack, any phone pressed or tilted, anything on
  or near the station camera, phone dropped or flung, arm near a camera or the frame, anything else odd in one
  sentence). The answer is strict JSON (yes/no/unsure per question plus a confidence), enforced by a JSON schema.
  Output is `logs/<name>[.<tag>].vlm.json`: per pick the frames used, answers, flags, confidence, a note and the
  seconds per frame, plus a `RESULT vlm review:` line.
  - Timing: the JSON's `pickN` mark is the video frame at which the log printed `RESULT pick N:` (the pick's
    end; see `demo-record-v1.py`). The `RESULT   phase ...` times are simulated seconds, and one simulated second
    is 20/24 video seconds (sim_fps/video_fps). Set-down ends at the mark; the lift ends one transit pad + station
    detour + set-down earlier; the grip is one lift earlier still.
  - The bottom caption bar is cropped off (top 88.5 % kept): it prints the pick's status and a "dropped N"
    counter, which would hand the model the answer. Frames are scaled to 960 px wide (about 950 prompt tokens
    with the questions).
  - `--score` adds the truth from the log. Bad: DROPPED, FAILED (landed about 60 mm off the zone centre, or code
    100), NOT ONE PHONE, and the known picks in `KNOWN_BAD` (high40 pick 55 pressed into the stack, drop_30
    pick 7 drop beside the station camera, drop_30 pick 8 code 100). Clean: OK. Skip: SKIPPED at the hover,
    scored apart. Reported: precision, recall, false-positive rate on clean picks, "right-reason" recall (the bad
    pick was flagged by a question that fits its kind, e.g. a drop by "dropped" or "near the station camera"),
    and clean-pick flags per question. `--score-only` re-scores a sidecar without the model.
  - `--backend llamacpp|openai|gemini|anthropic|gemini-cli|codex-cli`. Hosted API backends read
    `~/.config/<provider>/api_key` (warns if it is not mode 600; the key is never printed, logged or written).
    The subscription CLIs are checked before use: the flags must appear in `--help` (gemini 0.74.1:
    `-p`, `--approval-mode plan`, `@<file>`; codex 0.179.0: `exec -s read-only -o <file> --image=<file>`), and
    `codex login status` / `~/.gemini/oauth_creds.json` must show a login. CLI calls are 5 s apart. Missing key,
    tool or login: the row is skipped with a note. Same frames, same JSON, same scoring. The sidecar carries
    token counts and a cost (tokens x list price; Anthropic `claude-opus-5-5` $4/$20 per M tokens from the
    claude-api reference cached 2026-11-03; for OpenAI and Gemini pass `--price-in/--price-out`, since no
    verified price was on hand).
- `review/vlm-server.sh [7b|32b] [cpu|amd]`: user-level llama-server on 127.0.0.1:8791, `nice -n 10`, 8 threads,
  context 4096, one slot. `amd` runs the Vulkan build with `VK_DRIVER_FILES` set to `radeon_icd.json` only, so the
  NVIDIA Vulkan driver is never loaded. If the current login lacks the render group, it re-runs itself under
  `sg render`.
- `review/vlm-table-v1.py <tags...>`: the calibration table below, read back from the sidecars.
- Review page (`review/review-server-v1.py`): a "VLM notes" table under the pick buttons, with pick, log
  outcome, VLM flag, confidence and note. It reads `logs/<name>.vlm.json`, else the newest
  `logs/<name>.*.vlm.json`, and is labelled "a first opinion from a vision LLM, not truth". The running service
  serves the main checkout, so the column appears after the merge and
  `systemctl --user restart isaac-review.service`. With the sidecars from this branch the page would show the
  32B or 7B notes. Given the numbers below, consider not copying the sidecars into `logs/` under the untagged
  name.
- `tests/test_review_vlm.py` (5 tests, CPU only, synthetic log): parsing, frame timing, flags, truth, scoring
  and the page table.

## Runtime, model, device

- llama.cpp release b13520 (ggml-org GitHub release, 2026-12-19), sha256 checked against the release digest:
  `llama-b13520-bin-ubuntu-vulkan-x64.tar.gz` (29,362,028 B, c0b95ce6...) and the plain CPU build
  `llama-b13520-bin-ubuntu-x64.tar.gz` (24,790,983 B, 8aa82add...). Both unpacked under
  `~/opt/llama.cpp-vulkan/`. No sudo, nothing system-wide.
- Models from Hugging Face `ggml-org/Qwen2.5-VL-{7B,32B}-Instruct-GGUF`, sha256 checked against the LFS oids, in
  `~/opt/models/`:
  - `Qwen2.5-VL-7B-Instruct-Q8_0.gguf`: 8,098,523,680 B
  - `mmproj-Qwen2.5-VL-7B-Instruct-f16.gguf`: 1,354,162,912 B
  - `Qwen2.5-VL-32B-Instruct-Q8_0.gguf`: 34,820,883,328 B
  - `mmproj-Qwen2.5-VL-32B-Instruct-f16.gguf`: 1,378,753,408 B
- Device. At first user guy could not open `/dev/dri/renderD128`: it is root:render 0660, guy was in no render
  group, and the logind ACL sat with lightdm. So the first row ran on the CPU build, which has no GPU backend at
  all. The owner then added guy to `render`. Proof for the GPU rows:
  - Under `sg render` with `VK_DRIVER_FILES=radeon_icd.json`, `llama-server --list-devices` shows only
    `Vulkan0: AMD Radeon 8060S Graphics (RADV STRIX_HALO) (114688 MiB)`. Without the restriction the same binary
    listed only the RTX 5060 Ti, which is why the restriction is in the script.
  - AMD `mem_info_gtt_used` (card1, vendor 0x1002) went from 0.06 GB idle to 36.6 to 37.0 GB with the 32B
    loaded, plus 1.9 GB of the VRAM carve-out, and to 9.0 GB with the 7B.
  - `nvidia-smi --query-compute-apps` listed only the Isaac and gputest Python processes during every run, never
    llama-server. The NVIDIA total moved only with the Isaac night queue.
- Memory: free RAM stayed at 65 GB or more with the 32B up (`free -g`, available 74 then 65 GB), above the 40 GB
  floor for Isaac. The CPU 7B server's RSS was 10.3 GB. Same machine, same night: Isaac runs on the eGPU and the CPU
  load was 6 to 8.

## Calibration (`review/vlm-table-v1.py 32b-amd 7b-amd 7b-cpu`)

Five recordings: scn-drop_30 (drops and the code-100 pick), high40 (pick 55 pressed into the stack), scn-tight_stack
and the two clean piles heap20 and scatter20. One row per configuration; the counts are per pick. The bad picks
are DROPPED, FAILED, NOT ONE PHONE and KNOWN_BAD. The clean picks are OK; skipped picks are left out.

| config | recordings | frames | TP | FP | FN | TN | precision | recall | right-reason recall | FP rate, clean picks | FP rate, heap20+scatter20 | s/frame | min/recording | RAM |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| Qwen2.5-VL-32B Q8_0, AMD iGPU (Vulkan) | 5 | 323 | 20 | 64 | 2 | 3 | 0.24 | 0.91 | 9/18 | 0.96 | 0.90 | 14.81 | 16.14 | 37.0 GB GTT + 2.0 GB carve-out |
| Qwen2.5-VL-7B Q8_0, AMD iGPU (Vulkan) | 5 | 323 | 9 | 21 | 13 | 46 | 0.30 | 0.41 | 7/18 | 0.31 | 0.19 | 3.71 | 4.18 | 9.0 GB GTT |
| Qwen2.5-VL-7B Q8_0, CPU (8 threads, nice 10) | 1 (drop_30) | 36 | 1 | 0 | 5 | 7 | 1.00 | 0.17 | 1/5 | 0.00 | - | 22.62 | 13.65 (drop_30) | 10.3 GB RSS |
| OpenAI / Gemini / Anthropic API, gemini-cli, codex-cli | pending: no key file, CLIs not logged in | | | | | | | | | | | | | |

Per recording:

| config | recording | TP/FN | FP/TN | recall by kind | right-reason | clean-pick flags by question |
|---|---|---|---|---|---|---|
| 32B | scn-drop_30 | 4/2 | 7/0 | dropped 3/4, injected drop (pick 7) 1/1, code 100 (pick 8) 0/1 | 0/5 | pressed/tilted 3, arm near camera 7, not flat at set-down 4 |
| 32B | high40 | 7/0 | 17/0 | off-zone 5/5, could not reach 1/1, pick 55 pressed 1/1 | 6/6 | pressed/tilted 17, near station camera 6, arm near camera 15, not flat 11 |
| 32B | scn-tight_stack | 0/0 | 12/0 | - | - | pressed/tilted 8, arm near camera 11, not flat 2 |
| 32B | heap20 | 5/0 | 13/2 | off-zone 3/3, could not reach 2/2 | 2/3 | pressed/tilted 7, arm near camera 13, not flat 4, others 2 |
| 32B | scatter20 | 4/0 | 15/1 | off-zone 4/4 | 1/4 | pressed/tilted 13, arm near camera 14, not flat 7, near station camera 3 |
| 7B GPU | scn-drop_30 | 2/4 | 0/7 | dropped 1/4, injected drop 0/1, code 100 1/1 | 1/5 | - |
| 7B GPU | high40 | 7/0 | 15/2 | off-zone 5/5, could not reach 1/1, pick 55 1/1 | 6/6 | pressed/tilted 15, near station camera 12, dropped 15, arm 12 |
| 7B GPU | scn-tight_stack | 0/0 | 0/12 | - | - | - |
| 7B GPU | heap20 | 0/5 | 3/12 | off-zone 0/3, could not reach 0/2 | 0/3 | pressed/tilted 2, dropped 2, others 1 |
| 7B GPU | scatter20 | 0/4 | 3/13 | off-zone 0/4 | 0/4 | dropped 3, pressed/tilted 2, others 2 |

Reading it:
- The 32B "finds" 20 of 22 bad picks only because it flags 64 of 67 clean ones. It flagged the arm "near a
  camera or the frame" on almost every approach, and "pressed or tilted" on lift frames where the phone hangs
  tilted under the cup. It never answered "dropped or flung" on a drop_30 drop (right-reason 0/5). It did flag
  high40 pick 55 at set-down (pressed/tilted, not flat), but it said the same about 11 of 17 clean high40
  set-downs. Leaving the arm question out does not help: the no-arm-question variant (`score.no_arm_q` in each
  sidecar) still has a clean-pick FP rate of 0.57 on drop_30 and 1.0 on high40.
- The 7B is quieter but blind. It caught none of the 9 off-zone or could-not-reach failures on heap20 and
  scatter20, and only 1 of 5 drops on drop_30. On high40 (a tall, busy heap) it flags everything, the same way the
  32B does.
- tight_stack's one bad pick (pick 3, NOT ONE PHONE) has no `pick3` mark in the recording's JSON, because the
  recorder only marks OK/FAILED/SKIPPED/STOPPED/DROPPED lines, so it was not reviewed. That recording therefore
  measures false positives only.
- high40's clean picks may include phones pressed into a stack that the log does not record (area-4 counted
  3 of 32 pressed with the old set-down). A few high40 "FP" could be real, but not 17 of 17.
- CPU and GPU 7B gave the same answer on 178 of 180 question slots on drop_30 (same weights, temperature 0), so
  the CPU row differs from the 7B GPU row only in speed: 22.6 against 3.6 s per frame.
- Cost at these speeds (all local, 0 USD): every pick on every recording takes 16 min per recording (32B) or
  4 min (7B). Flagged-picks-only mode (frames only for picks the auditor flags, 3 frames per pick) costs about
  44 s per flagged pick on the 32B and 11 s on the 7B. It is cheap, but it would only confirm what the auditor
  already knows from the log, and these numbers show it cannot tell a bad pick from a clean one.

## Recommendation

**Shelve VLM review for the sim recordings.** In sim the log and the auditor already know every outcome
exactly. At this framing (corner showcase view, phones about 40 to 60 px long at 960 px wide) neither model sees the events
reliably, and the 32B's false-positive rate on clean picks (0.96) would bury the owner in noise. Do not wire it
into every recording or into flagged picks.

Revisit when real-cell video exists. There the VLM would be the only reviewer, and this harness and its scoring
carry over unchanged. Do it with a different input, not just a bigger model: crops around the pad and the
station camera, before/after pairs at set-down, or the D435 overhead frame instead of the showcase composite.
Re-measure on the drop_30 and high40 truth first. The hosted backends (API keys or the owner's logged-in
gemini/codex CLIs) can run on the same frames to show whether a frontier model reads these frames better before
any local tuning.

## How to run

```
review/vlm-server.sh 32b amd     # or: 7b amd, 7b cpu; foreground, Ctrl-C to stop; first load about 11 s (32B)
python3 review-vlm-v1.py scn-drop_30 --score --tag 32b-amd           # one recording, sidecar in logs/
python3 review/vlm-table-v1.py 32b-amd 7b-amd 7b-cpu                 # the table above
python3 review-vlm-v1.py heap20 --backend codex-cli --score --tag codex   # after `codex login`
python3 review-vlm-v1.py heap20 --backend gemini-cli --score --tag gemini # after signing in to `gemini` once
python3 review-vlm-v1.py heap20 --backend anthropic --score --tag opus    # with ~/.config/anthropic/api_key (mode 600) and `pip install anthropic`
```

Logs: `logs/review-vlm-v1-<name>-<tag>.log`, `logs/vlm-server-{32b-amd,7b-amd,7b-cpu}.log`; sidecars
`logs/<name>.<tag>.vlm.json`. The server was stopped after the runs; nothing is left running.

## Hand-over

Done: the harness (`review-vlm-v1.py`, six backends, caption crop, truth and scoring), the user-level server
script restricted to the AMD iGPU, the calibration table script, the review page's VLM notes column (live after
merge and a service restart), tests, and the calibration. The 32B Q8_0 ran on the AMD iGPU at 14.8 s per frame
(16 min per recording) with precision 0.24, recall 0.91 and a clean-pick FP rate of 0.96. The 7B ran at 3.7 s per
frame on the iGPU and 22.6 s on the CPU, with precision 0.30, recall 0.41 and FP rate 0.31. Neither is usable for
sim review, so the recommendation is to shelve it until real video. Not done: the hosted rows (no API key; the
gemini and codex CLIs are installed but not logged in), and a CPU-7B row beyond drop_30 (it would match the GPU
7B's answers, see above). The next step starts with a different visual input (pad and station crops, set-down
before/after pairs) re-scored on drop_30 and high40, or with the hosted CLIs on the same frames once the owner has
logged in.
