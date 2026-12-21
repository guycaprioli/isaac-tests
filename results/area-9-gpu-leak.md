# Area 9: the GPU memory leak in long sorting runs (issue #4)

Branch `issue-4-gpu-leak`, cut from `fix/wrist-cam-tilt`; carries the diagnosis from
`area-9-gpu-memory-leak-wip` (the stopped agent's worktree, cherry-picked; its last
uncommitted batch committed there first as `403b75f`). All numbers are this process's GPU
memory from `nvidia-smi` (`cell.memwatch`, one `RESULT memory:` line per pick with
`MEMWATCH=1`), RTX 5060 Ti 16 GB (16311 MiB), Isaac Sim 6.2.0-rc.14.

## The symptom

`logs/scenario-high40-oom-100.log` (high40 seed 100, detector perception): `VkResult:
ERROR_OUT_OF_DEVICE_MEMORY` at 713 s, 70 pick lines in. `logs/scenario-high40-oom2-100.log`:
the same at 12.8 min. The cloud A6000 (48 GB) guarded high40 run also hit out-of-memory after
34 set-downs (`logs/scenario-high40@ft_guard-100.log`).

## Growth per capture, before (pause mode, the old default)

Net growth = memory at the last pick minus memory at pick 1, over the captures in between
(heap_covered seed 100, `logs/mem-*.log`; script `scenario-v1.py`):

```
run (log)                         change tried                                   MiB/capture  MiB/min
mem-heap_covered-before           none (PRESCAN=0, 33 picks, 2295 -> 7251 MiB)       30          507
mem-heap_covered-attrib           per-call attribution                               28          499
mem-exp-clfcpu                    classifier on the CPU                              34          747
mem-exp-tick                      one tiny render product always on                  33          637
mem-exp-evict1                    upload-buffer eviction                             36          776
mem-exp-gc0                       renderer GC, no defer                              36          819
mem-exp-defer                     gc defer_release_ms=600000                         34          670
mem-exp-noslice                   rtx maxPercentageToSliceChunk=0                    32          496
mem-exp-warm30                    30 warm-up frames                                  24          374
mem-exp-gc                        gc.collect() after each capture                    32          587
mem-exp-recreate                  render products made and destroyed per capture     46         1009
mem-exp-running                   render products left running                        3 (flat)    20
```

The 110 MiB per capture in the issue is the gross figure of the attribution run
(`rig.capture +16656 MiB in 151 calls`); arm moves give back 60 to 100 MiB each
(`sim.move_joint_space_to_pose_mm -7557 MiB in 72 calls`), so the net is about 30 MiB per capture,
130 to 170 MiB per pick, 0.5 to 1 GB a minute. torch (allocated 52 MiB), live tensors (122),
Python objects and the stage's render products (4) stay flat: the growth is the renderer's.

## Mechanism (partly found)

- Per-capture trace (`logs/mem-exp-trace.log`, `MEMWATCH_TRACE=1`): memory rises in the first
  two or three frames after a paused render product is resumed (`before 2163 ... step2 2296`) and
  the floor steps up in 64 MiB units, the RTX resource manager's `gpuMemoryChunkSize`; part of it
  comes back while paused, never all.
- Toggling alone does not leak: `memleak-probe-v1.py` (three cameras, 200 pause/resume cycles):
  +432 MiB once, then flat. `memleak-probe-v2.py` with 20 phones, a moving wrist, moved phones:
  +221 to +237 MiB once, then flat over 40 to 60 moves. So the growth needs something in the
  sorting scene or loop that the probes do not have; the scene probe that would separate the two
  (`MEM_PROBE_MOVES` in `scenario-v1.py`) is written but has not been run.
- Running render products never pause, never resume, and stay flat
  (`logs/mem-exp-running.log` 2515 -> 2607 MiB over 35 captures; probe: +0 MiB over 60 moves),
  at about 2.5 to 3 times the wall time (probe 404 s against 137 s for the same 60 moves).

## The workaround adopted: CameraRig mode "auto" (now the default)

`cell.build.CameraRig` pauses its render products between captures (fast) until this process
holds half the card (`cell.memwatch.RunningSwitch`: `CAMERA_RIG_RUNNING_ABOVE_MIB`, or
`CAMERA_RIG_RUNNING_FRACTION` of the card, default 0.5), then leaves them running for the rest of
the run, where memory is flat. It prints one `RESULT camera rig: auto mode ...` line when it
switches. `CAMERA_RIG_MODE=pause` gives the old behaviour, `running` the always-flat one. When
`nvidia-smi` cannot be read, auto keeps pausing. Short runs never reach the threshold and are
unchanged. `scenario-v1.py`'s memory watch is now opt-in (`MEMWATCH=1`).

Proof: `SCENARIO=high40 SEED=100 HEADLESS=1 MEMWATCH=1 TAG=@memauto WALL_BUDGET_S=2820`
under `scripts/with-gpu-lock.sh` (`logs/scenario-high40@memauto-100.log`,
`results/scenarios/high40@memauto-100.json`):

```
phase                       picks   captures   wall s     GPU (this pid)          MiB/capture
pause (pick 1 -> 33)         33     8 -> 173   19 -> 544  2395 -> 7990 MiB          34
switch (capture 175)                                       8216 >= 8156 MiB; +574 MiB as all four render products start
running (pick 34 -> 58)      25    179 -> 324  595 -> 1664 8790 -> 8790 MiB           0
```

The run finished: 40 of 42 picks, wrong_pad 0, drops 0, cycle 12.3 s, wall 28.2 min, no
out-of-memory, card peak 9106 MiB of 16311. Against the OOM run: that died at 713 s; this one
held 8790 MiB flat from 595 s to 1664 s. Cost: after the switch a pick line took about 43 s of
wall time against 16 s before (2.7 times); a whole high40 run went from about 15 min (when it
did not crash, `logs/scenario-high40-100.log`) to 28 min.

## Workaround versus fix

This is a workaround: the renderer still keeps memory per resume while paused; auto only stops
pausing once that cost matters. A fix would find what in the sorting scene makes resumes grow
(the probes do not) and remove it, or a renderer setting that returns the chunks; none of the
renderer settings tried (GC without defer, a long defer, no chunk slicing, upload eviction) did.
Restarting Isaac every N picks would also work but needs the scene state carried across the
restart; not built.

## Hand-over

Done: the memory watch (`cell/memwatch.py`, opt-in), the diagnosis logs (`logs/mem-*.log`,
`logs/memleak-*.log`), the probes (`memleak-probe-v1.py`, `memleak-probe-v2.py`), the experiment
knobs in `CameraRig` (`CAMERA_RIG_MODE` pause|running|auto|tick|recreate, `CAMERA_RIG_WARMUP`,
`CAMERA_RIG_GC`) and in `scenario-v1.py` (`CARB_SETTINGS`, `KIT_ARGS`, `MEMWATCH_ATTRIB`,
`MEMWATCH_TRACE`, `MEM_PROBE_MOVES`), and the auto mode as default, proven by a high40 run that
finished at 28.2 min with memory flat after the switch. Not done: the root cause. Next step: run
the scene probe (`MEM_PROBE_MOVES=60 SCENARIO=heap_covered MEMWATCH=1`, about 4 min on the GPU):
flat means a loop action (station indicator material and light changes, gripper attach, the
cleanup) drives the growth, rising means the scene's content does; then bisect. A higher
threshold (`CAMERA_RIG_RUNNING_FRACTION=0.7`) would keep the fast phase longer on the 16 GB
card; 0.5 was chosen to leave room for a second process.

## Scene probe run (issue #67, 2026-12-20)

Command (tree `d7107f9`, branch `issue-67-leak-probe`, worktree run under the GPU lock):

```
scripts/with-gpu-lock.sh --wait-max 7200 issue-67 env MEM_PROBE_MOVES=60 SCENARIO=heap_covered \
  MEMWATCH=1 HEADLESS=1 ~/env_isaacsim/bin/python scenario-v1.py 2>&1 | tee logs/scenario-heap_covered@leak-probe.log
```

What it does: builds the heap_covered scene (20 phones, 580 prims, 4 render products, pause mode:
`CAMERA_RIG_MODE` default auto, the 50 % threshold never reached), then 60 times moves the wrist
between two poses (`sim.move_joint_space_to_pose_mm`) and captures one camera alternately
(overview `cam1`, `wrist`) through `rig.capture`, so each move is one pause-to-resume cycle. No picks,
no station capture (`MEM_PROBE_STATION` unset: `cap_station 0`), no gripper attach, no phone moved.
`RESULT memory:` is this pid's `nvidia-smi` GPU memory every 5 moves. Wall time 55 s after scene setup.

| move | captures | GPU this pid (MiB) | card (MiB) | step (MiB) |
|-----:|---------:|-------------------:|-----------:|-----------:|
| start | 2 | 2082 | 2398 | |
| 5 | 7 | 2130 | 2446 | +48 |
| 10 | 12 | 2130 | 2446 | 0 |
| 15 | 17 | 2130 | 2446 | 0 |
| 20 | 22 | 2130 | 2446 | 0 |
| 25 | 27 | 2130 | 2446 | 0 |
| 30 | 32 | 2130 | 2446 | 0 |
| 35 | 37 | 2130 | 2446 | 0 |
| 40 | 42 | 2130 | 2446 | 0 |
| 45 | 47 | 2130 | 2446 | 0 |
| 50 | 52 | 2130 | 2446 | 0 |
| 55 | 57 | 2130 | 2446 | 0 |
| 60 | 62 | 2130 | 2446 | 0 |

Other columns flat: torch alloc 52 MiB, reserved 142 MiB, cuda tensors 122, render products 4, prims 580,
Python objects 714544 -> 715626 (+1082, noise), rss 8671 -> 8733 MiB (+62, all in the first 15 moves).

Reading: growth over moves 5 to 60 is 0 MiB in 55 captures (0 MiB/capture), against 30 MiB/capture in a
real sorting run. The one-off +48 MiB (about the 64 MiB chunk step) is the known first-resume cost
(`memleak-probe-v1/v2`: +221 to +432 MiB once, then flat). So the scene's content (20 phones, the lighting,
render products, the full-scene camera views) does not drive the growth, and neither does resuming a paused
product while the wrist moves. The probe cannot say which loop action does, since it exercises none of them.

## Hand-over (scene probe)

Done: the scene probe ran once, 60 moves, 62 captures; flat after +48 MiB (table above, log
`logs/scenario-heap_covered@leak-probe.log`). Known now: the leak is not in pause/resume plus arm motion
plus the heap_covered scene. It must come from something `sort_pile` does between captures that the probe
skips: phones moving (attach, set-down, drop in zones, so changed prim transforms or physics bodies seen by
the renderer), station indicator material and light changes, the station-view capture, the perception
classifier's input, or the cleanup. Not known: which one. One caveat: the probe moves phones never, and
`memleak-probe-v2` moved phones but not the gripper-attach path. Next step: bisect by adding the loop
actions to the probe one at a time, 60 moves each (about 1 min of run, 4 min with scene start): first
`MEM_PROBE_STATION=1` (the knob already exists, captures the station view every 5 moves; check the code
actually fires, it guards on `station_view.__self__`), then a probe step that attaches and releases a phone
with the gripper and drops it in a zone, then station indicator material and light changes. The first
action whose run rises 20 to 30 MiB per capture is the culprit; then look at what it changes on the stage
(`memleak-probe-v2`'s moved-phones result suggests plain transform changes are not enough).
