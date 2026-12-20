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

## Overnight 2026-12-19/20

Window 19:07 UTC (first queue started) to 05:09 UTC (last set finished), 10.0 h on the A6000 VM `isaac-lane-1`;
at $0.51/h that is about $5.10 for the window (estimate: hours x rate; the credit balance could not be read from
here, and no Hyperstack API key exists). The VM is left running with an empty queue and keeps billing at $0.51/h
(about $12.2 per day) until the owner hibernates or deletes it. Nothing was hibernated or deleted.

| set | trees | runs | wall minutes (sum of the runs' simulated-loop wall) | elapsed | failures |
|---|---|---|---|---|---|
| queue 1: high40 and heap_covered, pre-scan on and off, seeds 101 to 103 (issue #35) | a39abbe | 12 | 186.3 | 19:07 to 22:20 (two tmux sessions) | none: 12 of 12 exit 0 |
| #36 edge-case rerun, 30 scenarios at seed 101 | 6ff0b5a (contains 44d1331) | 30 | 165.8 (1.1 to 23.1 per run) | 22:26 to 01:19 | none: 30 of 30 exit 0, no Traceback |
| force-guard A/B (issue #3), tight_stack and high40, 3 seeds | e32ccc4 (contains aa6f962) | 12 | 153.0 | 01:27 to 05:09 (interleaved with the next set) | none |
| drop recovery at DROP_RATE 0.1 (issue #22) | e32ccc4 | 6 | 77.5 | 01:27 to 05:09 | none |

The VM never hung: the watcher (10 minute poll, 20 minute log-idle threshold) never fired, so no `py-spy dump` was
taken. The Claude desktop app restarted at about 19:50 UTC and ended my first watcher; the two tmux queues on the VM
were unaffected and I re-armed it. No `RESULT camera rig: auto mode` line appeared in any cloud log. The queue 1 rows
ran on the tree the VM held at a39abbe (before the force-sensor and reject-area merges); rsync to the later trees waited
for the queue to drain so the A/B inside queue 1 stayed on one tree. The #36 rows are on 6ff0b5a and the force-guard and
drop sets on e32ccc4: the edge-case rerun and the A/B are on different trees. All 60 rows are in
`results/area-11-edge-cases.md` with the `@hs-canada-1` tag (`@prescan@hs-canada-1` for pre-scan on).

### Pre-scan on against off, seeds 101 to 103 (issue #35), same VM, same tree

high40 (40 phones, 1380 s wall budget; picks ok / attempts, left for the operator, wall min):

| seed | pre-scan on | pre-scan off |
|---|---|---|
| 101 | 33/35, op 7, 23.1 (cut short) | 41/41, op 2, 23.2 (cut short) |
| 102 | 34/37, op 7, 23.0 (cut short) | 42/45, op 1, 18.4 (finished) |
| 103 | 22/22, op 22, 23.4 (cut short) | 38/44, op 4, 17.2 (finished) |
| mean | 29.7 picks ok, op 12.0 | 40.3 picks ok, op 2.3 |

heap_covered (20 phones):

| seed | pre-scan on | pre-scan off |
|---|---|---|
| 101 | 20/22, op 1, 11.1 min | 20/21, op 1, 7.9 min |
| 102 | 20/22, op 1, 11.1 min | 20/22, op 1, 7.4 min |
| 103 | 19/19, op 3, 12.6 min | 20/21, op 2, 7.9 min |
| mean | op 1.7, 11.6 min | op 1.3, 7.7 min |

Reading: pre-scan on costs wall time per round (mean cycle 12.8 to 13.8 s against 12.7 to 12.8 s on high40; heap_covered
11.6 against 7.7 wall minutes, +51 percent) and on high40 all three pre-scan runs used the whole 1380 s budget with 7, 7
and 22 phones left, while the pre-scan-off runs sorted 41, 42 and 38 phones, two of three inside the budget. On
heap_covered (20 phones, finishes inside the budget) both variants sort all 19 or 20 phones with 1 to 3 left for the
operator, so pre-scan buys no extra sorted phones there and costs about four minutes. Against the seed-100 rows:
the cloud pre-scan heap_covered seed 100 run (21/25 picks, 13.8 wall min, first table above) sits at the same cost as
seeds 101 to 103 (11.1 to 12.6 min); local pre-scan-off seed 100 took 6.1 min (20/20). Picks under another phone while a
free one was there are in the rows (high40 pre-scan: 13/49, 7/50, 33/55; off: 40/86, 19/62, 16/60); the per-run numbers
are too noisy at three seeds to rank them. Caveat: high40 runs under the wall budget are cut short, so "picks ok" there
measures throughput within 23 minutes, not completion; a longer budget (`TIMEOUT=3300`, as the A/B used) would show
whether pre-scan on finishes. Issue #35 asked also for the triggered pre-scan mode and the force guard pairs:
the guard pairs are in `results/area-4-force-setdown.md` ("Second seed on the A6000"); the triggered pre-scan mode
(merged in 44d1331) was not run overnight.

### Hand-over (overnight)

Done: 60 cloud runs with no crash or hang, the pre-scan A/B at seeds 101 to 103, the #36 rerun, the force-guard A/B and
the drop-recovery set on the A6000, all rows in `results/area-11-edge-cases.md`. Not done: the triggered pre-scan arm
of #35, the longer-budget high40 pre-scan runs, the second item of #22 (scan hooks in `demo-record-v1.py`), a read of
the Hyperstack credit balance (needs the console or an API key). The VM is up with an empty queue. Next:
`SEEDS="101 102 103" PRESCAN=triggered TIMEOUT=3300 cloud/hs-lane/run-queue.sh 38.128.232.153 high40 heap_covered`
and the same with `PRESCAN=1`, then `cloud/hs-lane/fetch.sh 38.128.232.153`.
