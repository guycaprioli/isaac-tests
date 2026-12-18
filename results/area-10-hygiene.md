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
