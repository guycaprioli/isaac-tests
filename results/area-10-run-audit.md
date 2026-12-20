# Area 10: post-run auditor (issue #52, 2026-12-19/20)

Branch `issue-52-run-audit` (from `fix/wrist-cam-tilt` at 4e8fab1). Owner question of 2026-12-19: nothing reviews a
run after it ends (pick 55 of the high40 recording was found by watching the replay); are error logs, force-sensor
events or collisions reviewed at the end? And, later the same evening: can the force on the object being picked up
and moved be monitored? Answer: yes, now, behind `AUDIT=1` (default off until it has run on the baseline).

## What was built

- `cell/run_audit.py` (pure Python and numpy): `AuditSettings` (every threshold), `audit_run(state, records,
  settings) -> AuditReport` with 18 checks, `RESULT audit:` block (one line per check: TRIP/ok/no data, count over the
  threshold, worst value and its pick, picks), JSON sidecar, `open_issues(report, dry_run=...)` (one GitHub issue per
  flagged run, label `run-audit`, title `run-audit: <run>`, deduplicated by that title over open and closed issues),
  `records_from_log` (the subset an old log carries), `save_records` / `load_records` (re-audit a sim run without the
  GPU).
- `cell/audit_sim.py` `AuditRecorder`: passive, steers nothing. Three hooks: `SimArm.step_hook` (new, 3 lines in
  `cell/arm_sim.py`: one attribute test per physics step when unset) reads the six-axis F/T model every step (sensor
  switched on, never zeroed or read by the loop, so the guards stay off when they are off), the held phone's pose
  during the carry and the released phone's pose for 0.5 s after the cup opens; `SortSettings.guard_hook` (chained in
  front of the scenario's own) snapshots oriented boxes of the phones within 0.25 m of the pad at the set-down plan,
  the stop and the release; the loop's log function gives pick numbers, phase ends, set-down faults and ceiling lines.
  `cell/sorting.py` is not touched.
- Wiring: `AUDIT=1` in `scenario-v1.py` and `demo-record-v1.py` prints the block, writes
  `logs/<run>.audit.json` and `logs/<run>.audit-records.json`, and with `AUDIT_ISSUES=1` files the issue (otherwise a
  dry-run line). The scenario writes a checkpoint audit when the clean-up pass starts, so a run that dies later keeps
  the pile's audit. `scripts/scenario-row.py` adds an `audit` column (`ok` or `N flags: check(count) ...`) for audited
  runs, starting a table with that column the first time. `run-audit-v1.py` audits finished logs or saved records
  (`--sidecar`, `--marks demo/phone-sort-<name>.json`, `--issues`, `--dry-run`). `scripts/audit-runs-v1.sh` runs the
  calibration (FT=1 CUP_CONTACT=1, old and guarded set-down, AUDIT=1, under the GPU lock).
- Tests: `tests/test_run_audit.py`, 16 tests (box overlap, spike filter, a clean run, a pressed phone, press depth
  without force, a toppled stack, a flung phone, the owner force checks with controller faults, sidecar and frame
  times, issue creation, dedupe, dry run, log parsing, the records round trip, the recorder on a fake sim). Full CPU
  suite with them: 687 passed, 23 skipped.

## The checks and their thresholds

| check | what it measures (sim) | threshold | real arm |
|---|---|---|---|
| phone_penetration | oriented-box overlap (separating axes) of the held phone with any phone near the pad, at the stop and after the release | 3 mm | no (camera height map only) |
| table_penetration | lowest corner of any of those phones under the table top | 2 mm | no |
| press_depth | held phone's true lowest point below the pad's true top at the stop (carry measured at the plan), counted only with a set-down force of 15 N or more | 3 mm | no |
| release_offset | released phone's rest centre from the release point | 60 mm (pad 220 x 130: 65 mm is its short edge) | camera after the release |
| neighbour_shift | how far the set-down moved a phone already on the pad | 15 mm | camera |
| final_shift | a placed phone's move between its release and the end of the run (re-picked phones skipped) | 25 mm | camera |
| topple | per pad: the loop's OK placements minus phones on the footprint at the end, plus pad phones tilted over 30 deg | any | camera |
| setdown_force / descend_force | peak tool-axis force over the phase, against the level the phase started at (median of the previous phase's last three samples), held for at least 2 steps | 40 N | flange F/T |
| transit_force | the same for transits, lift and the release-and-retreat | 80 N | flange F/T |
| pick_press (owner a) | peak tool-axis force from the hover to where the descent stops on the phone (the grasp after it is `grip_attach_n`, reported, not judged) | 10 N (owner's start) | flange F/T |
| grip_load (owner b) | flange F/T minus the empty-cup reading at the hover, while the phone is 10 mm or more over where it was gripped: coaxial (tool axis) and shear (the other two) as a fraction of the cup's 40 N / 20 N; cross-check `grip_accel_load_n` = phone mass x |acceleration + g| from the phone's pose | 0.8 of capacity | F/T minus tool and phone weight; no gripper force signal |
| release_impact (owner c) | peak tool-axis force in the 0.5 s after the cup opens | 30 N | flange F/T |
| touchdown_speed (owner c) | the released phone's fastest downward speed in that window (60 Hz poses) | 800 mm/s (a 33 mm free fall) | no (camera too slow) |
| link_ceiling | `cell/link_watch.py` CeilingCheck events and `RESULT ceiling: transit` lines | any | planner side |
| controller_error | a stopped pick, its error code, any hard code in the pick's codes | any | SDK error codes |
| timeout | soft codes 100 / 41 left in a pick's codes | any | SDK |
| setdown_fault | `RESULT   set-down fault` lines | any | SDK + pose |

Why the F/T reading is the grip load: the Isaac surface gripper has no force read-out (only its limits and status;
`gripper_view.py`), so the load is the flange joint's reaction minus the empty-cup reading. It includes the tool's
own inertia (a 0.25 kg cup at transit accelerations, about 1 N) and any contact the cup or the phone makes, which is
why the window opens only once the phone is clear of the pile and closes at the set-down plan (or when the phone is
back near its pick height: a unit set back into the pile). The mass x acceleration cross-check read 1.4 to 3.0 N on
every clean carry (a 0.175 kg phone's weight is 1.7 N).

What the real arm can measure (UF850 with the UFACTORY F/T sensor, docs/force-sensor-2026-12-19.md): (a) pick press,
(c) release impact and every phase peak, from the flange F/T after zeroing at the hover, the same signal as the sim's;
(b) grip load only as the F/T reading minus the tool and phone weight (tool mass from the tool spec, phone mass from
the catalogue), with the same contact contamination; the xArm vacuum gripper gives a pressure OK bit, no analog
value, so there is no direct cup force on the real cell. Touchdown speed and every geometric check (penetration,
shifts, topples) need the cameras: the overhead before and after each set-down, at the frame rate it has.

## Calibration

Known-bad references (old 4 mm clearance path) and clean ones (guarded set-down), all seed 100.

From the existing logs (log mode: only press depth, release offset, set-down and descent peaks, faults; no geometry,
no owner force checks; the set-down peak is unfiltered there):

| log | audit |
|---|---|
| scenario-tight_stack@ft_old-100.log | FLAGGED picks 4, 6: press_depth 36.6 and 52.8 mm, setdown_force 503 and 931 N, release_offset 357 mm (pick 6, the flung phone) |
| scenario-high40@ft_old-100.log | FLAGGED pick 39 press_depth 7.9 mm at 39 N, pick 20 setdown_force 81.8 N |
| scenario-tight_stack@ft_guard-100.log | FLAGGED pick 4 setdown_force 629 N (the guard's early contact at the unknown pad) |
| scenario-high40@ft_guard-100.log | CLEAN (77 picks) |
| demo-record-high40.log | FLAGGED pick 48: set-down fault (tcp 11 mm under the target) and its wait timeout (code 100) |

The sim runs (`scripts/audit-runs-v1.sh`, logs `logs/scenario-<name>@audit_<old|guard>-100.log`, sidecars
`.audit.json`, raw records `.audit-records.json`). Perception is not deterministic between runs, so the same seed
does not repeat the same picks; the 503 N press of pick 4 did repeat in tight_stack old (473 N filtered, 36.6 mm),
the 931 N fling of pick 6 did not.

tight_stack, old path (final code):

```
RESULT audit: scenario-tight_stack@audit_old-100: FLAGGED press_depth, setdown_force, grip_load; 21 picks audited, 2 flagged [4, 14]; source sim
RESULT audit:   phone_penetration: ok, 0 over 3 mm, worst 0.1 mm (pick 20), n 24
RESULT audit:   table_penetration: ok, 0 over 2 mm, worst 0.0 mm (pick 20), n 24
RESULT audit:   press_depth: TRIP, 1 over 3 mm, worst 36.6 mm (pick 4), n 12, picks 4
RESULT audit:   release_offset: ok, 0 over 60 mm, worst 46.4 mm (pick 4), n 12
RESULT audit:   neighbour_shift: ok, 0 over 15 mm, worst 0.5 mm (pick 20), n 6
RESULT audit:   final_shift: ok, 0 over 25 mm, worst 0.5 mm (pick 16), n 12
RESULT audit:   topple: ok, 0 over 0 phones, worst 0.0 phones (pick 9), n 6
RESULT audit:   setdown_force: TRIP, 1 over 40 N, worst 473.4 N (pick 4), n 12, picks 4
RESULT audit:   descend_force: ok, 0 over 40 N, worst 10.1 N (pick 8), n 13
RESULT audit:   transit_force: ok, 0 over 80 N, worst 39.8 N (pick 14), n 65
RESULT audit:   pick_press: ok, 0 over 10 N, worst 10.0 N (pick 8), n 13
RESULT audit:   grip_load: TRIP, 1 over 0.8 frac, worst 1.0 frac (pick 14), n 13, picks 14
RESULT audit:   release_impact: ok, 0 over 30 N, worst 0.8 N (pick 4), n 13
RESULT audit:   touchdown_speed: ok, 0 over 800 mm/s, worst 635.2 mm/s (pick 9), n 12
RESULT audit:   link_ceiling: ok, 0 over 0 crossings, worst - crossings, n 21
RESULT audit:   controller_error: ok, 0 over 0 picks, worst - picks, n 21
RESULT audit:   timeout: ok, 0 over 0 picks, worst - picks, n 21
RESULT audit:   setdown_fault: ok, 0 over 0 picks, worst - picks, n 21
```

Pick 4 is the known-bad press (phone hanging 51 mm under the TCP against an estimated 10.6, driven into the unknown
pad). Pick 14's grip load (38 N coaxial) is a false attribution, fixed after this run: pick 13 was a "NOT ONE PHONE"
unit set back in the pile, its pick line did not match the parser, so its carry (including the unit pushed back down
into the pile) landed on pick 14; the parser now takes every pick line and the grip window drops samples near the
pick height.

tight_stack, guarded (final code):

```
RESULT audit: scenario-tight_stack@audit_guard-100: FLAGGED press_depth, setdown_force, transit_force; 18 picks audited, 1 flagged [4]; source sim
RESULT audit:   phone_penetration: ok, 0 over 3 mm, worst 0.1 mm (pick 18), n 24
RESULT audit:   table_penetration: ok, 0 over 2 mm, worst 1.4 mm (pick 4), n 24
RESULT audit:   press_depth: TRIP, 1 over 3 mm, worst 11.8 mm (pick 4), n 12, picks 4
RESULT audit:   release_offset: ok, 0 over 60 mm, worst 31.4 mm (pick 4), n 12
RESULT audit:   neighbour_shift: ok, 0 over 15 mm, worst 0.6 mm (pick 16), n 6
RESULT audit:   final_shift: ok, 0 over 25 mm, worst 0.6 mm (pick 12), n 12
RESULT audit:   topple: ok, 0 over 0 phones, worst 0.0 phones (pick 9), n 6
RESULT audit:   setdown_force: TRIP, 1 over 40 N, worst 346.8 N (pick 4), n 12, picks 4
RESULT audit:   descend_force: ok, 0 over 40 N, worst 8.9 N (pick 8), n 12
RESULT audit:   transit_force: TRIP, 1 over 80 N, worst 349.6 N (pick 4), n 60, picks 4
RESULT audit:   pick_press: ok, 0 over 10 N, worst 8.8 N (pick 8), n 12
RESULT audit:   grip_load: ok, 0 over 0.8 frac, worst 0.1 frac (pick 18), n 12
RESULT audit:   release_impact: ok, 0 over 30 N, worst 5.6 N (pick 4), n 12
RESULT audit:   touchdown_speed: ok, 0 over 800 mm/s, worst 708.3 mm/s (pick 11), n 12
RESULT audit:   link_ceiling: ok, 0 over 0 crossings, worst - crossings, n 18
RESULT audit:   controller_error: ok, 0 over 0 picks, worst - picks, n 18
RESULT audit:   timeout: ok, 0 over 0 picks, worst - picks, n 18
RESULT audit:   setdown_fault: ok, 0 over 0 picks, worst - picks, n 18
```

The one flag is real and new information: pick 4's early contact at the unknown pad (the guard tripped 18 mm above
the planned height at 626 N, area-4 called it a single-step spike) held at least 347 N for two or more physics steps
in the set-down and 350 N into the release and retreat (the cup still on the phone while the vacuum let go). The
first guarded run (before the last fixes, `.r1.log`) had the same pick 4 and a second one, pick 6, at 322 N that
flung its phone 172 mm and left the unknown pad one phone short (topple). The guarded path is not clean at the
unknown pad in tight_stack: a phone hanging 40 to 50 mm under the cup reaches the pad before the guarded descent
starts.

high40, old path (code before the last two fixes: the unit-trip parser and the grip window near the pick height;
16.4 min, 38 of 40 phones placed):

```
RESULT audit: scenario-high40@audit_old-100: FLAGGED phone_penetration, press_depth, final_shift, topple, setdown_force, transit_force, pick_press, grip_load, release_impact; 73 picks audited, 21 flagged [6, 8, 12, 16, 20, 32, 35, 50, 52, 54, 55, 59, 61, 63, 65, 67, 68, 69, 71, 72]; source sim
RESULT audit:   phone_penetration: TRIP, 10 over 3 mm, worst 18.7 mm (pick 63), n 76, picks 50,54,63,65,69,71
RESULT audit:   table_penetration: ok, 0 over 2 mm, worst 0.4 mm (pick 67), n 76
RESULT audit:   press_depth: TRIP, 8 over 3 mm, worst 53.6 mm (pick 16), n 38, picks 16,50,54,59,65,67,68,69
RESULT audit:   release_offset: ok, 0 over 60 mm, worst 53.8 mm (pick 50), n 38
RESULT audit:   neighbour_shift: ok, 0 over 15 mm, worst 7.8 mm (pick 65), n 32
RESULT audit:   final_shift: TRIP, 1 over 25 mm, worst 27.4 mm (pick 55), n 35, picks 55
RESULT audit:   topple: TRIP, 3 over 0 phones, worst 2.0 phones (pick 68), n 6, picks 68,73,72
RESULT audit:   setdown_force: TRIP, 10 over 40 N, worst 338.5 N (pick 16), n 38, picks 12,16,32,50,52,54,59,65,67,68
RESULT audit:   descend_force: ok, 0 over 40 N, worst 14.2 N (pick 8), n 38
RESULT audit:   transit_force: TRIP, 3 over 80 N, worst 157.5 N (pick 20), n 218, picks 20,32,67
RESULT audit:   pick_press: TRIP, 4 over 10 N, worst 14.0 N (pick 8), n 38, picks 6,8,35,61
RESULT audit:   grip_load: TRIP, 1 over 0.8 frac, worst 3.9 frac (pick 20), n 38, picks 20
RESULT audit:   release_impact: TRIP, 1 over 30 N, worst 48.9 N (pick 67), n 38, picks 67
RESULT audit:   touchdown_speed: ok, 0 over 800 mm/s, worst 547.9 mm/s (pick 3), n 38
RESULT audit:   link_ceiling: ok, 0 over 0 crossings, worst - crossings, n 73
RESULT audit:   controller_error: ok, 0 over 0 picks, worst - picks, n 73
RESULT audit:   timeout: ok, 0 over 0 picks, worst - picks, n 73
RESULT audit:   setdown_fault: ok, 0 over 0 picks, worst - picks, n 73
```

This is the behaviour the owner saw at pick 55 of the high40 recording, measured: ten set-downs over 40 N (up to
338 N, pick 16 into the unknown pad with the held phone's low point 53.6 mm under the stack top), held phones
pressed 9.5 and 8.7 mm into the stack at the stop (picks 50, 54) and phones overlapping by 9 to 19 mm after the
release (picks 63, 65, 69, 71: the stack settling into itself under the solver), three pads short at the end
(motorola two, other and unknown one each: topple). Pick 55 of this run moved 27 mm after its release (final_shift;
a different run from the recording, the pick number is a coincidence). Pick 20's 155 N grip load and 158 N pile-transit
peak are not explained: both read 155 to 158 N while the phone's mass x acceleration read 2 N, which points at the
reference reading (a loaded sample at the hover) rather than a load on the phone; counted as a suspected false
positive until a trace is saved (the raw records of this run predate `.audit-records.json`); picks 6, 8, 35, 61 pressed
10.5 to 14 N at the pick: over the owner's 10 N, the old path's normal pick. Pick 67's 49 N release impact is the cup
still pressed on the stack (104 N set-down) when the vacuum let go.

high40, guarded (final code). The GPU ran out of memory at 12.1 min (the card shared with other sessions; issue
#4's leak), the renderer returned empty frames and the loop raised `IndexError`; the scenario caught it and the audit
still ran: 64 picks audited, 17 phones placed, 23 left in the pile. The first attempt at 00:09 died the same way in
the clean-up pass at 16.9 min with a crash that took the process down before the audit (78 picks; its log was
overwritten by the rerun), which is why the scenario now writes a checkpoint audit when the clean-up starts.

```
RESULT audit: scenario-high40@audit_guard-100: FLAGGED transit_force; 64 picks audited, 1 flagged [33]; source sim
RESULT audit:   phone_penetration: ok, 0 over 3 mm, worst 0.3 mm (pick 30), n 34
RESULT audit:   table_penetration: ok, 0 over 2 mm, worst 0.0 mm (pick 30), n 34
RESULT audit:   press_depth: ok, 0 over 3 mm, worst 0.0 mm (pick 1), n 17
RESULT audit:   release_offset: ok, 0 over 60 mm, worst 13.1 mm (pick 53), n 17
RESULT audit:   neighbour_shift: ok, 0 over 15 mm, worst 0.8 mm (pick 18), n 11
RESULT audit:   final_shift: ok, 0 over 25 mm, worst 14.9 mm (pick 29), n 17
RESULT audit:   topple: ok, 0 over 0 phones, worst 0.0 phones (pick 18), n 6
RESULT audit:   setdown_force: ok, 0 over 40 N, worst 2.7 N (pick 6), n 17
RESULT audit:   descend_force: ok, 0 over 40 N, worst 9.2 N (pick 5), n 18
RESULT audit:   transit_force: TRIP, 1 over 80 N, worst 94.7 N (pick 33), n 163, picks 33
RESULT audit:   pick_press: ok, 0 over 10 N, worst 9.1 N (pick 5), n 18
RESULT audit:   grip_load: ok, 0 over 0.8 frac, worst 0.2 frac (pick 18), n 18
RESULT audit:   release_impact: ok, 0 over 30 N, worst 4.1 N (pick 33), n 18
RESULT audit:   touchdown_speed: ok, 0 over 800 mm/s, worst 744.0 mm/s (pick 5), n 17
RESULT audit:   link_ceiling: ok, 0 over 0 crossings, worst - crossings, n 64
RESULT audit:   controller_error: ok, 0 over 0 picks, worst - picks, n 64
RESULT audit:   timeout: ok, 0 over 0 picks, worst - picks, n 64
RESULT audit:   setdown_fault: ok, 0 over 0 picks, worst - picks, n 64
```

Quiet on every set-down (worst 2.7 N, no press, no penetration over 0.3 mm, offsets up to 13 mm). The one flag,
pick 33, is not a pad set-down: a two-phone unit ("the coplanar neighbour came up with it") set back into the pile,
where the guard stopped 17 mm early at 14.4 N and the release and retreat then read 94.7 N for two or more steps.
Not confirmed either way without a trace; listed as worth a look rather than a false positive (`setdown_force` does
not see pile set-backs, so this is the only check that would).

## False positives found and fixed during calibration

- A one-step solver spike counted as a press: every force check uses the level held for 2 steps.
- The force of a set-down's release and retreat landed on the next pick's first transit (picks 5 and 7 of the
  first guarded run, 350 and 248 N on skipped picks): the pick line now closes a `retreat` phase for its own pick.
- Pick press included the grasp (18 to 24 N on guarded picks whose guard peak was 5 N): the press ends where the
  descent stops; the grasp's own load is `grip_attach_n`, reported only.
- Grip load included the cup still pressing on the pile at the start of the lift (113 N on pick 5 of the first old
  run): the window opens 10 mm over the grip height.
- Press depth from the carry measured at the plan read 8.5 mm on a guarded set-down that tripped at 9.8 N (the phone
  rode up in the cup): counted only with 15 N or more.
- Release offset at 40 mm caught three guarded set-downs of 43 to 48 mm with 0.4 to 10 N: limit 60 mm.
- Touchdown at 600 mm/s caught clean set-downs (old path up to 635, guarded up to 708 mm/s: phones hanging under the
  cup are let go a few centimetres up): limit 800 mm/s.
- A topple went to the last pick routed to the pad, a skipped one: now the last phone placed there.

Remaining borderline: pick_press at the owner's 10 N sits at the top of the clean range (old path worst 10.0 N, guarded
8.8 to 8.9 N; the first high40 old run had four picks at 10.5 to 14 N); log-mode set-down peaks are unfiltered (the
guarded tight_stack log's 629 N flag is the same event as above, so not a false positive, but a log cannot tell a
spike from a press).

## Sidecar format (for the review page)

`logs/<run>.audit.json`, `"format": "run-audit-v1"`; `<run>` is `scenario-<name><tag>-<seed>` or `phone-sort-<tag>`
(the recording's JSON name).

```
{"run", "format", "source": "sim" | "sim-partial" | "log", "log", "clean": bool, "column": "ok" | "N flags: ...",
 "checks": {name: {"tripped", "count", "threshold", "unit", "worst", "worst_pick", "picks", "measured", "detail": [str]}},
 "picks": [{"pick", "flags": [check names], "values": {name: number}, "pad", "held", "status", "fault", "sim_t",
            "frame_s": [start s, end s] (recordings: from the marks), "log_lines": [str]}],
 "pads": {pad: {"counted", "on_pad", "on_edge": [phone]}}, "settings": AuditSettings}
```

A flags column per recording is `column`; per-pick markers are the picks with non-empty `flags`, seeked with
`frame_s`. The review page (`review/review-server-v1.py`) does not read it yet.

## Cost

No measurable wall-time cost: tight_stack 4.7 min old / 4.1 guarded with the recorder against 4.9 / 4.6 without
(`@ft_*` logs); high40 old 16.4 min against 15.2 with 3 fewer picks audited than picked. Off (`AUDIT` unset) the
only change on the step path is one `is not None` test.

## Hand-over

Done: the auditor, the recorder, `AUDIT=1` on the scenario and the demo recording, the audit column, issue filing
with dedupe (dry run by default; `AUDIT_ISSUES=1` files), tests, calibration on tight_stack old and guarded and
high40 old and guarded, all known-bad events of the reference logs flagged, the guarded high40 log clean and the guarded high40 sim run quiet on every set-down.
No issue was filed: every calibration run used the dry run (the would-be issues are 2.7 to 6.5 kB bodies titled
`run-audit: scenario-<name>@audit_<variant>-100`); the dedupe query (`gh issue list --label run-audit --state all
--search '"<run>" in:title'`) was run read-only against the repository and answers `[]`, and creation and dedupe are
covered by the tests with a fake `gh`. The guarded path is not quiet in tight_stack: the unknown-pad hang (a phone
40 to 50 mm under the cup meeting the pad before the guarded descent starts) is flagged every time, a true positive.
Not done: `AUDIT=1` default on (wait for a quiet baseline on two or three more scenarios); the review page reading
the sidecar (format above); a demo recording with `AUDIT=1` (wired, not run); the optional vision pass over flagged
frames (issue #56 piloted a vision-LLM review on whole recordings and shelved it for sim, results/area-10-vlm-review.md; the
sidecar's `frame_s` would narrow it to flagged picks); the real-arm side (the same checks from the flange F/T and the overhead before/after frames). The high40 old
run flagged 21 of 73 picks with phones pressed up to 18.7 mm into each other: that is the owner's pick-55 behaviour
measured, and the place to start is the old path's carry estimate (`press_depth` up to 53.6 mm with 338 N).
Next step: run `scripts/audit-runs-v1.sh` on the 21 scenarios' baseline with AUDIT=1 and set the default once the
guarded path is quiet outside the unknown-pad hang.
