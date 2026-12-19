# Cloud lane: first real run on Hyperstack (2026-12-19)

Branch `fix/wrist-cam-tilt`. Scripts `cloud/hs-lane/` (shared core `cloud/lane-common/`), README there.
Logs: `logs/cloud-smoke-20261219-181856.log` (check.sh, check.sh --smoke, the first scenario start),
`logs/scenario-heap_covered@prescan@hs-canada-1-100.log` (the scenario, rerun after the fix below).

## The machine
Hyperstack VM `isaac-lane-1` (id 1220991), CANADA-1, flavor n3-RTX-A6000x1: RTX A6000 48 GB, 28 vCPU,
58 GB RAM, 100 GB NVMe, image "Ubuntu Server 24.04 LTS R570 CUDA 12.8 with Docker", on demand at
$0.50/h + $0.0067/h public IP. Created from the console at 18:03 UTC after the A6000 showed "Not Enough
Stock" for about an hour (DigitalOcean had no RTX-class capacity in any region that day; its spot GPUs are
AMD only). Bootstrap (`cloud/hs-lane/bootstrap.sh --accept-eula`, driver 580 step on by default) took
12 min: driver 570 purged, 580.196.11 installed with one reboot, Isaac venv (torch 2.11 cu130 on CUDA),
detector venv, EULA, warm-up 13 s, controller container. The bootstrap's "controller SDK check failed" was
a 30 s timeout while the container was still starting; the SDK connected a minute later (issue #34).

## Numbers

| Check | agent1 (5060 Ti 16 GB, eGPU Gen2 x4) | isaac-lane-1 (A6000 48 GB) |
|---|---|---|
| `pytest tests` (Isaac venv) | 653 passed in 30 s | 653 passed in 54 s |
| `check.sh --smoke` (vision-v1, sort-v4, dataset-v1) | pass | pass: 4 of 4 seen; 4 of 4 picks at 11.7 s; 2 layouts, 4 images |
| heap_covered seed 100, PRESCAN=1 | 20/21 picks, 528 s simulated, wall 9.8 min (`logs/scenario-heap_prescan-100.log`) | 21/25 picks, 6 skipped, 0 wrong pad, 659 s simulated, wall 13.8 min |
| simulated seconds per wall second | 0.90 | 0.80 |
| GPU during the scenario | 24 W of 180 W, 50 C, fans off (latency-bound) | 150 to 170 W of 300 W, 49 to 85 % |
| cost of the scenario | 0 | about $0.12 |

Outcome differences (21/25 with 3 approach failures and a clean-up re-sort of 2 strays, against 20/21
locally) are within the run-to-run spread seen on this seed (the non-pre-scan local row has "other 3"),
not a lane effect; a 3-seed A/B is issue #35.

## What it means
- One VM is a second queue slot at about 0.9 x the local pace per run, not a faster run. The A6000 works
  hard (150 W) where the local card idles at 24 W, so the local run is limited by the eGPU link and the
  serial step-render-read loop, and the cloud run by the slower A6000 shader clock and 8 vCPU-class
  per-thread speed (the test suite takes 1.8 x longer there). Per-run speed-ups come from the loop, not
  from the card.
- 48 GB of GPU memory removes the high40 out-of-memory ceiling (the leak of about 110 MiB per capture,
  issue #4, still applies; the ceiling is just four times further away).
- A day of the VM left up costs about $12; hibernated, cents. The owner chose to keep it running overnight
  on 2026-12-19 for campaign runs.

## The bug the first run found
`cell/detector_worker.py` speaks a length-prefixed protocol on its stdout; ultralytics logs to stdout, and on
a fresh machine its first import prints a one-time "Creating new Ultralytics Settings" line. The parent read
that line as a message length and both processes waited forever (`py-spy dump` showed both in
`_read_exact`). Fixed in commit b0c61aa: the worker moves fd 1 to stderr and keeps the protocol on a private
duplicate; regression test `test_worker_stdout_guard_keeps_protocol_clean`. Every new machine would have hit it.

## Hand-over
Done: the lane works end to end (provision from the console, bootstrap, sync, smoke, scenario, fetch by
scp). Not done: `provision.sh` through the API has not run (no API key yet; the console path was used),
`hibernate.sh`/`teardown.sh` are untested against the real API, `fetch.sh` after the root tidy. Next: route the
overnight queue (high40 and heap_covered, PRESCAN 0/1, seeds 101 to 103) to the VM with
`cloud/hs-lane/run-queue.sh`, fetch in the morning, and the 3-seed A/B of issue #35.
