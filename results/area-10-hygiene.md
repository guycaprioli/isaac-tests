# Area 10: software hygiene and the parallel-work protocol (2026-12-18)

Done in this session with three worktree agents, merged into
`fix/wrist-cam-tilt`.

- `scripts/README.md`: all 43 top-level scripts with what each showed and
  its headline number; 21 current, 13 superseded (moved to `attic/`, nothing
  deleted; `attic/README.md` says how to run them), 8 one-off probes kept
  in place. `mirror-v1.py` stays at the top level: it is the only runner of
  the SDK mirror, which remains the verification mode.
- `results/`: RESULTS.md split into seven files by area (phase-1-cell,
  phase-2-sorting, perception, calibration, phase-3-data, viam,
  control-stack); every original line present exactly once (checked by a
  sorted-line diff); RESULTS.md is the index and says each new piece of
  work writes its own `results/area-N-topic.md`.
- Tests: 136 -> 206 passing in the Isaac venv. New: `tests/test_geometry.py`
  (33: zones inside reach and outside the pile, cameras over the tables,
  frame out of reach, footprints within 2 percent), `tests/test_arm_mirror.py`
  (14, on the new `cell/replay.py` ReplayBuffer factored out of
  `MirrorArm._step` with a 300-sequence equivalence check against the old
  body), `tests/test_perception_vision.py` (23: pixel-world round trips to
  1e-8, plane fit within 0.1 deg, mask pose within 1 mm and 0.5 deg;
  `CameraModel.from_matrix` added for tests).
- CLAUDE.md "Working in parallel": branches `area-N-topic` from
  `fix/wrist-cam-tilt`, results per piece of work, the mkdir locks
  `~/.cell-locks/gpu` and `~/.cell-locks/controller`, three to four
  sessions at once, `scripts/check.sh` before a merge, a hand-over
  paragraph per piece of work.
- `scripts/check.sh`: both test suites, and with `--smoke` the headless
  smoke scripts under the GPU lock. Green at the time of writing.

A finding from the replay refactor worth keeping: the mirror never replays
at simulation pace in the live loop. The sample that anchors the replay
clock is consumed in the same step, so in practice the Isaac model follows
the controller's latest reported angles in wall time, rate-limited to
MAX_STEP_DEG per frame; the interpolation and backlog paths are unreachable
while the controller is polled every frame. That is why max_backlog_s
always read 0. With the sim running at 1.2 times real time this tracking
is correct and the sorting results stand; a true sim-pace replay would be a
one-character change (`<` for `<=` in the pop loop) that would slow
catch-up whenever Isaac ran slower than real time. Left as is, documented
in the test file.

Hand-over: Area 10 steps 1 to 5 are done. Not done: nothing from the
plan; the attic scripts are not re-verified to run from their new place
(calib-v2 needs calib-v1's board and poses copied beside it). Next piece of
work starts from a clean `scripts/check.sh` on `fix/wrist-cam-tilt`.

## Demo recording and console (2026-12-18)

`demo-record-v1.py` (log `logs/demo-record-v1.log`, run from the main checkout under the GPU
lock at 20:02) recorded the sort-brand-v2 loop on a 10-phone catalogue pile with the
station on and `runs/classify-v2` at threshold 0.95, from a 1920 x 1080 showcase camera
at eye (1.0, -1.2, 1.3) m, target (0, 0, 0.1), HFOV 70, with the overhead and wrist views
as insets in the top corners and a caption bar.

```
sort        8 of 10 picks OK, 1 skipped at the hover (covered), 9 placed, 0 unknown, 0 on the wrong pad,
            3 station detours (4.6 s mean); cycle 12.3 s, 294 phones/hour (simulated time)
recording   2514 frames, 0 duplicates, 1 empty read, over 125.8 simulated s in 6.7 min wall
            (real-time factor 0.31), render products always on
video       demo/phone-sort-full.mp4: 104.8 s at 24 fps (1.20 x simulated time), 15.1 MB, ffmpeg libx264
poster      demo/poster.jpg from frame 201 (the first station visit), 111 kB
numbers     demo/phone-sort-full.json (read by the console's "Latest numbers" panel)
```

The first full run at 19:29 (from the demo agent's worktree) captured 0 of 2565 frames: the
pulsed render products (on for 2 of every 3 steps) read back empty every time although the
single-frame preview with the same camera worked. The recorder now keeps the products on by
default and falls back to that from pulse mode after eight empty reads (commit 9f0698e).

Station look (2026-12-18, recorded from the worktree under the GPU lock): `station(stage, style="slr")` in
`cell/build.py` (the demo's style; the default `style="box"` is unchanged for every benchmark, test and
config) replaces the four walls with an SLR camera lying on its back, lens up, centred on the station:
a 0.20 x 0.13 x 0.04 m rounded graphite body (the camera is built full size and halved about the station) with a leatherette band, a grip at the -x end, a pentaprism
hump with a hot shoe on the -y side, a mode dial and shutter button, and a lens barrel of outer radius
0.07 m (cavity 0.055 m, a hollow mesh, matte black) reaching z = 0.155 m, with zoom and focus rings,
a red line, a bezel and a lit strip. `station_indicator(stage, st, on)` lights the strip and a red record
LED on the body top; `demo-record-v1.py` switches it on when the station view is called and off 0.8
simulated s later. Nothing collides. The camera prim, the lamps, the floor patch and STATION_CAMERA_Z are
unchanged; the surround the station camera sees is now the round cavity, so the station reads are only
checked by the recording's own RESULT lines. `G.STATION_ENVELOPE` is the slr style's outer size. A third
480 x 270 inset, "standing view, south side" (eye 1.75 m south of the table), sits bottom-left.
Checks: `demo/station-closeup.png`, `demo/station-showcase-check.png`, and `demo/station-visit-frame.png`
(the video at 9.2 s: flash window, lens strip and red LED lit during the first station visit). A pop-up flash
head on the hump has a diffuser window that is part of the indicator, and a small light that glows on the
table after the frame. Lamps in the slr style sit in the lens cavity (two 0.02 x 0.04 m, 2.0 x the box
intensity); station frame brightness, box vs slr, iPhone X at the hover: whole frame -44 % (dark round
surround instead of the room beyond the rim), phone centre +1.4 % (back) and -8.4 % (screen).

Run with the slr station and three insets (`logs/demo-record-v1.log`): 2516 frames, 0 duplicates, 1 empty read,
125.9 simulated s in 7.4 min wall (real-time factor 0.28); video 104.8 s, 15.6 MB; poster from frame 201.
Sort: 8 of 9 picks succeeded, 9 placed, 0 unknown, 0 on the wrong pad, cycle 12.3 s, 294 phones/hour. The
station reads came back: 3 detours (3.5, 3.5, 6.8 s), brands read at the station motorola 1.00,
apple 1.00 and motorola 1.00, all correct.

### The 20-phone heap and the station dwell (2026-12-18, `logs/demo-record-v1.log`, `PILE=each N_PHONES=20 MAX_PICKS=60 SEED=7`)

Station timing: `indicated_view` now holds the arm still 0.6 simulated s over the camera (caption "holding
still for the underside picture"), fires the flash (indicator on, the table glow stays off), takes the station
frame 0.25 s later, keeps the indicator lit 0.5 s more while the arm still holds, then switches it off and
returns. All of it is stepped through `sim._step`, so the recorder captures the dwell (1.35 s, about 32 video
frames per visit). Checked on a 6-phone run: arm stationary at sim 9.5 to 10.2 s, "flash" caption at 10.5 s,
carrying away at 11.3 s.

The pile is one of each of the 20 catalogue models in shuffled order (`PILE=each`), the 0.36 m patch, drops
12 mm apart in height, 3 s to settle: a heap with overlaps and tilts (`demo/heap-early.png`).

```
sort        19 of 46 picks OK, 26 skipped at the hover (covered), 20 placed, 1 unknown, 0 on the wrong pad,
            10 station detours (5.1 s mean); cycle 13.4 s, 268 phones/hour (simulated time)
station     brands read at the station: apple 3, motorola 2, other 2, google 1, samsung 1, unknown 1
recording   6923 frames, 0 duplicates, 1 empty read, over 346.2 simulated s in 21.2 min wall (real-time factor 0.27)
video       demo/phone-sort-full.mp4: 288.5 s at 24 fps, 44.6 MB, ffmpeg libx264; highlight 29.1 s (first three picks)
```

How the loop chose among the heap: 46 looks (each `try` re-captures the overhead view and takes the highest free,
flattest phone), 26 of the 46 picks ended as a covered skip at the hover,
19 wrist re-hovers (the wrist saw the phone had moved from the overhead estimate and re-aimed). The first run
stopped after one pick: the overhead offered a single uncovered phone, it was skipped as covered at the hover and
held, and the loop ended with 19 phones standing (`stop: ... 1 held as covered`). The fix in `cell/sorting.py`:
when every free phone is held or out of tries, try the highest covered phone (8 times in this run, logged as
"free phones all held"). With it all 20 phones were placed; 19 sorted to a pad by brand and 1 went to the unknown
bin. Pads stacked to 4 phones (`demo/heap-late.png`, `demo/heap-station.png` shows the flash lit). The highlight
step now takes the third pick mark that exists (skipped picks leave none); this run's highlight was cut by hand
from the same rule with ffmpeg. Piles for the overnight batch (`PILE=high|scattered|dumped`, N above 20 cycles
the models, MAX_PICKS defaults to 3 x N_PHONES) are in docs/demo.md; previews `demo/preview-high.png`,
`preview-scattered.png`, `preview-dumped.png`.

Player: `demo-play-v1.py` under `~/env_viam/bin/python` (tkinter and PIL; the text is
rendered with PIL because uv's Tk has no Xft; ffmpeg pipe decoder), 23.5 fps measured on
DISPLAY=:0 over 70,000 frames with 0 errors. Launcher `~/Desktop/Phone Sorting Console.desktop`
runs `scripts/demo.sh` from the main checkout (installed with `scripts/demo.sh
--install-launcher`); the console rescans `demo/` every 10 s, so a new recording appears in
its clip list by itself. Details in `docs/demo.md`.

## Re-check of the Area 10 done-state (2026-12-19, branch `claude/area-10-hygiene-9aa748`)

A session started from the 2026-12-18 brief after the work was already merged, so it checked the
five done-when points against the tip of `fix/wrist-cam-tilt` (11e9b7d) instead of redoing them.
`scripts/check.sh`: 690 passed in the Isaac venv (29 s), 9 in the Viam venv, CHECK OK; the three
Area 10 test files alone 135 passed. All 85 root and attic scripts byte-compile. CLAUDE.md carries
every protocol item of the brief (branches, locks with owner file and 2 h wait, release on failure,
results per area, rebase and merge order, hand-over paragraph); the brief's "poll every 30 s" is
implemented as the fair ticket queue of `scripts/lock-lib.sh` (2 s jittered polls), which meets the
same rule. Drift found and fixed here: 33 root scripts added since the inventory had no row in
`scripts/README.md` (now 85 rows: 57 current, 15 superseded of which 13 in `attic/` and 2 still at
the top level, 13 one-off; every number copied from the results file the row names, none run), and
RESULTS.md did not index `results/area-11-edge-cases.md`, `area-cloud-lane.md`,
`audit-2026-12-18.md`, `demo-batch-2026-12-18.md` or the record folders (`scenarios/`, `baseline/`,
`view-fusion*/`, `logs/`, `area-6-hardware/`); it does now. Nothing moved, nothing run on the GPU,
controller or camera. Hand-over: the open Area 10 items are issues #47 (pass 2 of the root tidy,
moving the experiment scripts into `experiments/`, which waits for the `area-4-force-setdown` merge)
and #48 (references pass 1 left on purpose); this branch holds only the two inventory refreshes and
is ready to rebase and merge in area order.
