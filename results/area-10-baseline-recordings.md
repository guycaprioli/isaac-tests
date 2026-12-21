# Baseline recordings on the post-#21 tree (issue #90, 2026-12-20)

Six scenes re-recorded with `demo-record-v1.py` (`HEADLESS=1 AUDIT=1 SEED=100 TAG=base-<scene>`) on the local RTX 5060 Ti
under the GPU lock, one after another from 02:37 to 07:45 UTC (`logs/baseline-rerecord.log`, per-scene logs
`logs/demo-record-base-<scene>.log`, audit sidecars `logs/phone-sort-base-<scene>.audit.json`). Video at 24 fps,
1.2 x simulated time; the mp4 files stay out of git (`demo/phone-sort-base-<scene>.mp4`, highlight reels
`demo/phone-sort-highlight-base-<scene>.mp4`); the JSON records, posters and logs are committed. The owner's decision
(2026-12-20): recordings made before surface alignment (#21) are archived on the review page, these six replace them.

The chain ran while #71, #72 and #73 were being merged into the main checkout, so the scenes are not all on one tree.
Each record's `commit` field is the tree when the recording started (set by hand after the run; the chain script had
290c4cd hard-coded, see `commit_note`). All six have the 18-pad reject layout with cap 8 and surface-aligned picks.

| scene | tree | start UTC | picks (incl. clean-up) | good | placed | rejected | operator | drops | video s | mp4 MB |
|---|---|---|---|---|---|---|---|---|---|---|
| high40 | 290c4cd | 02:37 | 101 | 35 | 34 of 40 | 2 (refused units) | 7 | see log | 1368 | 243 |
| clutter | 2d2bf84 | 05:45 | 21 | 13 | 9 of 10 | 5 (2 units, 3 non-phones) | 0 | 0 | 339 | 55 |
| stuck_pair | ecc1c26 | 06:12 | 6 | 6 | 4 of 8 | 4 (refused units) | 0 | 0 | 113 | 17 |
| on_edge | 2bdc797 | 06:31 | 16 | 11 | 11 of 12 | 0 | 1 (not seen) | 0 | 292 | 46 |
| drop_30 | 2bdc797 | 06:53 | 14 | 8 | 8 of 10 | 0 | 2 | injected | 245 | 38 |
| tight_stack | e06d5a7 | 07:22 | 17 | 12 | 10 of 12 | 4 (refused units) | 0 | 0 | 304 | 48 |

"Good" counts picks that ended OK; "placed" is the accounting line's truth. high40 took 3 h 8 min of wall time for
23 min of video: the video capture slows the sim about eight-fold at 40 phones, which is why the chain held the GPU past
the one-hour rule (the owner asked for the re-record overnight). The high40, clutter and tight_stack accounting lines
report "OVER by" 1 to 3 (items counted twice, known from issue #52's auditor work); stuck_pair, on_edge and drop_30
reconcile. stuck_pair produced no highlight reel (six picks, nothing flagged).

## Hand-over

Done: six baseline recordings with audit sidecars, tree-tagged, ready for the review page's Current section (the page
splits Current from Archived on the `commit` tag; the review session owns that). Not done: the chain script should read
the tree with `git rev-parse --short HEAD` at the start of each scene instead of a fixed tag; a re-record on one tree
(a0e1050 or later) once the review fixes settle, so the six scenes compare on equal code; the "OVER by" double counts
are #52's follow-up. Next step: the page shows these six as Current, the 13 older recordings as Archived.

## One-tree re-record (2026-12-20)

The re-record wanted in the hand-over above. Six scenes ran back to back on one tree, `62a1eda`, with
`demo-record-v1.py` (`HEADLESS=1 AUDIT=1 SEED=100 TAG=base2-<scene>`) under the GPU lock, from 14:01 to 20:09 UTC (6 h 8 min)
(`logs/baseline-onetree.log`, marker `demo/baseline-onetree-done`). The tree is the `commit` field of each record
(`62a1eda`, `commit_note` "one-tree baseline on 62a1eda (issues #8, #90)"); the log itself carries no tree line. Records:
`demo/phone-sort-base2-<scene>.json` and `demo/phone-sort-highlight-base2-<scene>.json`, posters
`demo/poster-base2-<scene>.jpg`, audit sidecars `logs/phone-sort-base2-<scene>.audit.json`. The mp4 files stay out of
git. Layout `reject-18pads-cap8`, classifier `runs/classify-v2` at threshold 0.95, seed 100, video 24 fps.

Record time is the JSON file time (end of each scene): high40 17:02, clutter 18:00, stuck_pair 18:13, on_edge 19:01,
drop_30 19:44, tight_stack 20:09. Start times are in the table below.

| scene | tree | start UTC | picks (incl. clean-up) | good | placed | rejected | operator | drops | video s | mp4 MB |
|---|---|---|---|---|---|---|---|---|---|---|
| high40 | 62a1eda | 14:01 | 105 | 30 | 23 of 40 | 0 (lone phone in reject 5) | 19 | 0 | 1339 | 244 |
| high40 repeat (`base2b`, #153) | 62a1eda | 00:59 (21 Dec) | 84 | 21 | 19 of 40 | 0 (lone phone in reject 2) | 23 | 0 | 1049 | 187 |
| clutter | 62a1eda | 17:27 | 33 | 12 | 8 of 10 | 4 (lone phone in reject 2) | 4 | 0 | 444 | 73 |
| stuck_pair | 62a1eda | 18:05 | 6 | 6 | 4 of 8 | 4 | 0 | 0 | 113 | 17 |
| on_edge | 62a1eda | 18:37 | 17 | 11 | 11 of 12 | 0 | 1 | 0 | 304 | 48 |
| drop_30 | 62a1eda | 19:25 | 17 | 8 | 8 of 10 | 0 (lone phone in reject 2) | 2 | 0 | 256 | 40 |
| tight_stack | 62a1eda | 19:44 | 21 | 12 | 10 of 12 | 0 (lone phone in reject 2) | 2 | 0 | 330 | 52 |

Columns as in the table above; "good" is `picks_ok`, "placed" is the record's `placed` over `n_phones`, "rejected",
"operator" and "drops" are from the `RESULT scenario:` line, video s is `duration_s`, mp4 MB is `size_mb`. Wall time per
scene (`wall_min`): high40 179.5, clutter 32.8, stuck_pair 8.4, on_edge 23.1, drop_30 19.0, tight_stack 24.0; real-time
factor 0.15 for high40, 0.27 to 0.28 for the other five. Cycle time (`cycle_s`): 14.6, 14.0, 13.7, 15.0, 13.1, 14.3 s.
The start column is the Isaac Sim start time of each scene's run in the log (first `[Error] omni.ext` line, which is the
libxml2 import message; start plus `wall_min` matches each JSON's file time to the minute). The log's own `=== HH:MM <scene>`
headers are earlier for scenes after the first (17:02, 18:00, 18:13, 19:01, 19:44): they mark the previous scene's end, and the
gap before the next start is encode and audit time, not run time.
stuck_pair has no highlight reel (`highlight` is null); the other five do.

Audit (`RESULT audit:` lines, sidecars in `logs/`): all six scenes FLAGGED, none clean.

| scene | picks audited | flagged picks | checks tripped |
|---|---|---|---|
| high40 | 105 | 15 | phone_penetration (10 over 3 mm, worst 38.3 mm), press_depth, neighbour_shift, final_shift (worst 704.1 mm), topple, setdown_force (worst 149.2 N), transit_force, timeout (pick 62) |
| clutter | 33 | 5 | phone_penetration, press_depth, neighbour_shift, topple, setdown_force, transit_force |
| stuck_pair | 6 | 4 | phone_penetration, press_depth, neighbour_shift, setdown_force, transit_force |
| on_edge | 17 | 5 | phone_penetration, setdown_force |
| drop_30 | 17 | 8 | phone_penetration, setdown_force, transit_force, controller_error (5 picks: 6, 7, 11, 12, 16) |
| tight_stack | 21 | 5 | phone_penetration, press_depth, setdown_force |

Across the six scenes: release_impact, touchdown_speed, link_ceiling and setdown_fault are ok in all six; controller_error
trips only in drop_30 and timeout only in high40 (pick 62); table_penetration, release_offset, descend_force, pick_press and
grip_load are ok everywhere they were run. `scripts/tidy-root.sh -n`: root is tidy, nothing to move. The log holds no
Python traceback from the run itself: the only `Traceback` lines are the two known `omni.kit.asset_converter` /
`asset_importer` import errors at each Isaac start (the libxml2 issue in CLAUDE.md).

## Hand-over (one-tree re-record)

Done: six scenes recorded on one tree (`62a1eda`), with posters, highlight reels (five of six) and audit sidecars; these
replace the chained `base-*` recordings (tree 290c4cd to e06d5a7) as the baseline, so the six compare on equal code. What
differs from the earlier rows: high40 placed 23 of 40 (earlier 34), 30 good picks (35), 19 operator items (7) and a
timeout at pick 62; clutter placed 8 of 10 (9); on_edge is unchanged at 11 of 12; drop_30 placed 8 of 10 with 17 picks (14) and
`drops` reads 0 on the scenario line though the audit trips controller_error five times; tight_stack placed 10 of 12 with
no rejects (earlier 4 refused units). Not done: the audit flags (penetration, set-down force, neighbour shift, final shift)
are recorded, not analysed or filed; the "OVER by" double count was not checked in this log; the review page still has to
swap these in as Current (the review session owns that); the drop_30 `drops 0` against an injected 30 percent drop rate is
unexplained. Next step: the review page reads the `base2` records; the audit flags go to the issue behind each check.

## high40 placement check on 62a1eda, scenario runner (issue #153, 2026-12-21, A6000)

The one-tree re-record placed 23 of 40 with 30 good picks and 19 operator items, where the chained recording on 290c4cd placed 34 with 35 good and 7 operator items (the brief for this check said 13; the table above says 7). This check runs `high40` seed 100 twice on the same tree, `62a1eda`, with the scenario runner (`scenario-v1.py` through `cloud/hs-lane/run-queue.sh`, Hyperstack A6000, `TIMEOUT=3300`, runner defaults: classifier `runs/classify-v2`, no video, no `AUDIT=1`, no pre-scan), 23:46 to 00:22 UTC. Both runs exited 0, no Traceback, not cut short, no stop reason.

| run | tree | placed (accounting) | rejected | good picks (picks_ok/tried) | operator | wall min | log |
|---|---|---|---|---|---|---|---|
| re-record, demo-record-v1.py (f15c35f) | 62a1eda | 23 | 0 (lone phone in reject 5) | 30 | 19 | 179.5 | `logs/baseline-onetree.log` |
| chained recording | 290c4cd | 34 | 2 | 35 | 7 | n/a | see the table above |
| check1, scenario runner (#153) | 62a1eda | 32 | 10 | 37 of 45 | 12 | 17.1 | `logs/scenario-high40@check1@t62a1eda-3300@hs-canada-1-100.log` |
| check2, scenario runner (#153) | 62a1eda | 33 | 2 | 34 of 41 | 9 | 18.8 | `logs/scenario-high40@check2@t62a1eda-3300@hs-canada-1-100.log` |

Reading (two runs; "placed" is the accounting line, which also says "OVER by 9" and "OVER by 2", so some phones are counted twice):
- On the same tree the scenario runner places 32 and 33 of 40, 37 and 34 good picks, 12 and 9 operator items: placed and good picks are close to the chained recording (34/35, operator 7) and well above the re-record (23/30, operator 19); operator items sit between the two. The two runner runs differ by 1 placed, 3 good picks and 3 operator items, so run-to-run spread on one tree is small against the 9-to-10 placed gap to the re-record.
- The recorder on 290c4cd (same `demo-record-v1.py`, same cap-8 layout) placed 34, so the recorder as such does not explain 23: the outlier is the recorder on 62a1eda. Against the runner on the same tree it differs in video at 24 fps, `AUDIT=1`, 179.5 min wall (105 picks, real-time factor 0.15, a timeout at pick 62 in the audit) against 17 to 19 min, and a single run; whether that is the tree interacting with the recorder or the recorder's own run-to-run spread is not separated by two runner runs.
- Not done: a second `demo-record-v1.py` high40 on 62a1eda (to see the recorder's own spread), and a runner run with `AUDIT=1`; one recorder run is not a spread.

### Recorder repeat on 62a1eda (2026-12-21, issue #153)

`demo-record-v1.py` run again on tree `62a1eda` (detached worktree, `runs/` symlinked), `scripts/with-gpu-lock.sh issue-153 env HEADLESS=1 AUDIT=1 SEED=100 TAG=base2b-high40 SCENARIO=high40`, local card, 00:59 to 03:06 UTC; exit 0, no Traceback beyond the two libxml2 import messages at start. Records `demo/phone-sort-base2b-high40.json`, `demo/phone-sort-highlight-base2b-high40.json`, `demo/poster-base2b-high40.jpg`, `logs/phone-sort-base2b-high40.audit.json`, `logs/phone-sort-base2b-high40.audit-records.json`, `logs/demo-record-base2b-high40.log`. The record carries no `commit` field (null); the tree is the worktree HEAD. Recording: 25187 frames over 1259.4 simulated s in 126.3 min wall, real-time factor 0.17; cycle_s 14.7; picks_ok 21/24, skipped 60, unknown 2, grip failures 2, other 1, clean-up found 26 strays, re-sorted 1.

RESULT audit: phone-sort-base2b-high40: FLAGGED phone_penetration (2 over 3 mm, worst 7.8 mm), press_depth (1, worst 6.1 mm), setdown_force (2 over 40 N, worst 55.3 N), transit_force (1 over 80 N, worst 86.1 N), timeout (2, picks 40 and 48); 84 picks audited, 6 flagged [16, 25, 40, 43, 48, 76]. neighbour_shift, final_shift, topple: ok (first run on this tree: 15 flagged of 105, final_shift worst 704.1 mm).

| run | tree | placed | good picks | operator | wall min |
|---|---|---|---|---|---|
| recorder, first run | 62a1eda | 23 | 30 | 19 | 179.5 |
| recorder, repeat (this run) | 62a1eda | 19 | 21 | 23 | 126.6 |
| recorder | 290c4cd | 34 | 35 | 7 | n/a |
| scenario runner, two runs | 62a1eda | 32, 33 | 37, 34 | 12, 9 | 17.1, 18.8 |

Reading for #153: the repeat placed 19 of 40, against 23 (first recorder run on this tree), 34 (recorder on 290c4cd) and 32 and 33 (runner on this tree). The two recorder runs on 62a1eda differ by 4 placed, 9 good picks and 4 operator items, and both sit 9 to 15 placed below the runner on the same tree and the recorder on 290c4cd, so recorder run-to-run spread on this tree (4 placed) is smaller than the gap to the runner (9 to 14 placed). The recorder path on 62a1eda (24 fps video, `AUDIT=1`, pre-scan on, real-time factor 0.15 to 0.17) therefore gives 19 and 23, while the runner on the same tree gives 32 and 33; spread alone does not explain the 23, and what in the recorder path (or its interaction with this tree) causes it is not separated by this run.


### Pre-scan separation on 62a1eda (2026-12-21, issue #153)

Confound: the recorder forces the every-round wrist pre-scan on (`PRESCAN` defaults to "1"); the two earlier runner checks had it off (the high40 scenario sets none). Both runs below on tree `62a1eda` (detached worktree, `runs/` symlinked), local 5060 Ti, `scripts/with-gpu-lock.sh --wait-max 7200 issue-153-prescan env ...`, no lock wait. `scenario-v1.py` does not read `TIMEOUT`; its stop is `WALL_BUDGET_S` (default 1380), so run 1 used `WALL_BUDGET_S=14400` and no shell `timeout`; no budget stop tripped. Run 2 (the recorder) has no time limit.

Run 1, runner, pre-scan on (03:12 to about 04:01 UTC, 49.3 min wall):
`HEADLESS=1 SCENARIO=high40 SEED=100 PRESCAN=1 WALL_BUDGET_S=14400 TAG=@prescan@check3@t62a1eda-local python scenario-v1.py`
(log `logs/scenario-high40@prescan@check3@t62a1eda-local-100.log`, row and frames `results/scenarios/high40@prescan@check3@t62a1eda-local-100*`). `RESULT prescan: on, 3 wrist poses 350 mm over the mound top before each round`; 71 pre-scan rounds, 213 poses flown, 0 failed.
`RESULT scenario: high40 seed 100: picks_ok 30/39, skipped 49, unknown 2, rejected 0, wrong_pad 0, drops 1, strays 1, operator_items 14, cycle_s 13.8, wall_min 49.3, failures: other 9; skipped (covered) 1; skipped (not seen) 1; strays 1; left 6; lone phone in reject 5; loop reports 14 operator item(s); clean-up found 22 strays, re-sorted 4; picks under another phone 36 of 70 while a free one was there; covered skips 33 of 88 hovers, fallback rounds 0`
`RESULT accounting: placed 25 + rejected 10 + operator 14 + unaccounted 0 = N 40; OVER by 9: more items than phones, some counted twice` (the same OVER-by-9 line appears in run 2).

Run 2, recorder, pre-scan off (04:03 to 06:03 UTC, 118.7 min wall, exit 0, no Traceback, no `RESULT prescan` line in the log):
`HEADLESS=1 AUDIT=1 SEED=100 TAG=base2c-high40 SCENARIO=high40 PRESCAN=0 python demo-record-v1.py`
(log `logs/demo-record-base2c-high40.log`, `demo/phone-sort-base2c-high40.json`, `logs/phone-sort-base2c-high40.audit*.json`; the mp4 files are not committed).
`RESULT scenario: high40 seed 100: picks_ok 28/30, skipped 71, unknown 3, rejected 0, wrong_pad 0, drops 0, strays 0, operator_items 18, cycle_s 15.0, wall_min 118.7`; accounting placed 25 + rejected 6 + operator 18. Video 797.3 s, 19135 frames, 139.6 MB, real-time factor 0.13. `RESULT audit: FLAGGED` phone_penetration (5 over 3 mm, worst 7.2 mm), press_depth (1, 20.1 mm), neighbour_shift (1, 113.3 mm), final_shift (2, 113.3 mm), topple (1), setdown_force (2 over 40 N, worst 1449.9 N, pick 55), timeout (1, pick 64); 101 picks audited, 7 flagged [12, 15, 32, 55, 56, 64, 65].

| run | tree | pre-scan | placed | good picks | operator | wall min |
|---|---|---|---|---|---|---|
| recorder, first run | 62a1eda | on | 23 | 30 | 19 | 179.5 |
| recorder, repeat | 62a1eda | on | 19 | 21 | 23 | 126.6 |
| runner check 1 and 2 (A6000) | 62a1eda | off | 32, 33 | 37, 34 | 12, 9 | 17.1, 18.8 |
| runner, run 1 (local card) | 62a1eda | on | 25 | 30 | 14 | 49.3 |
| recorder, run 2 (local card) | 62a1eda | off | 25 | 28 | 18 | 118.7 |

Reading: with the pre-scan on, the runner places 25 (30 good, 14 operator), inside the recorder's 19 to 23 plus a spread of about 4, and 7 to 8 below the runner with it off (32, 33). With the pre-scan off, the recorder places 25 (28 good, 18 operator), 2 to 6 above its pre-scan-on runs. So the every-round pre-scan accounts for most of the gap (about 7 placed on the runner, 2 to 6 on the recorder) and the recorder path itself is not the main cause. What remains: runner off 32, 33 against recorder off 25 is 7 to 8 placed from one run each, and the runner checks ran on the A6000 while these two ran on the 5060 Ti; one seed and one run per cell cannot separate card, path and noise.
