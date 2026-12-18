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

`demo-record-v1.py` (log `demo-record-v1.log`, run from the main checkout under the GPU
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

Station look (2026-12-18, pending re-record): `station(indicator=True)` in `cell/build.py` dresses the
under-view box as an upward-looking camera, outside only: a graphite lens-hood cylinder (r 0.172 m)
round the box with three grip rings, a bright bevel ring at the rim, on a 0.38 x 0.36 x 0.035 m
camera-body slab (open over the box footprint) with a shutter button; `station_indicator(stage, st, on)`
lights a warm rim strip and a red record dot (emissive only, no light object), which
`demo-record-v1.py` switches on when the station view is called and off 0.8 simulated s later. Station
frame, plain vs housing with the indicator on (`station-diff-v1.py`, 6 frames): mean absolute pixel
difference 0.47/255 against 0.17/255 for plain vs plain rebuilt (render noise). A third 480 x 270 inset,
"standing view, south side", sits bottom-left. Checks: `demo/station-closeup.png`, `demo/station-showcase-check.png`.

Player: `demo-play-v1.py` under `~/env_viam/bin/python` (tkinter and PIL; the text is
rendered with PIL because uv's Tk has no Xft; ffmpeg pipe decoder), 23.5 fps measured on
DISPLAY=:0 over 70,000 frames with 0 errors. Launcher `~/Desktop/Phone Sorting Console.desktop`
runs `scripts/demo.sh` from the main checkout (installed with `scripts/demo.sh
--install-launcher`); the console rescans `demo/` every 10 s, so a new recording appears in
its clip list by itself. Details in `docs/demo.md`.
