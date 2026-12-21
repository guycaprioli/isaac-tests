# Morning report, 2026-12-21 (overnight 23:25 to 05:35 UTC, plus the owner's early Q&A 03:50 to 05:30)

## Merged into fix/wrist-cam-tilt (main mirrors it), CI green on every push
- #151 D455 depth-noise profile (51603fd), #99 pads-full stop, code -915 (92e56eb), #100 ceiling refusal layers 1 and 2,
  code -920 (1b63eb5). #99 and #100 each passed `scripts/check.sh --smoke` on the local card first (Isaac suite 1041 of
  1066, vision-v1 4/4, sort-v4 4/4 at 11.7 s cycle).
- Results commits by the sessions: set A rows (c958d5a), the #153 rows (f8699b0, 0ddece6, d7107f9), set C rows (c5b2cc9).

## Numbers
| check | result | where |
|---|---|---|
| set A: three pre-scan arms on one tree (62a1eda), seeds 101-103, A6000 | high40 picks ok: off 85/109, triggered 101/141, every-round 94/129; heap_covered 53/66, 42/53, 53/70. Seeds 101 and 102 level; the whole high40 gap is seed 103 where off collapsed to 17/25 (88 hover skips) and both pre-scan arms reached 33. Triggered costs +13 % wall on high40, every-round +37 % | results/area-11-edge-cases.md `@off@t62a1eda-3300` |
| set A against the 19 Dec tree (a39abbe), pre-scan off | high40 85/109 and 46 operator items on 62a1eda against 121/130 and 7; heap_covered 53/66 against 60/65. Three seeds: a flag, not a measurement | issue #158 |
| set C: 31-run suite on the merged tree (1b63eb5), A6000, 01:45-05:05 UTC | no regression: 333 good picks over the 30 common scenarios (332 on 94e06a7, 338 on the 19-20 Dec suite), operator items 120 vs 121; no -915 or -920 stop in any run. pads_full placed all 24 on three pads, so the 25th-phone refusal was never exercised. Persistent drops against 19-20 Dec unchanged: reach_edge 7 to 5, dumped_spill 36 to 32, glare_hard 10 to 8, sixty 29 to 26 (budget-limited) | results/area-11-edge-cases.md "Suite on 1b63eb5" |
| #153 recorder repeat, high40 seed 100 on 62a1eda, local card, 00:59-03:06 UTC | placed 19 of 40 (first run 23); good 21, operator 23, 126.6 min; audit FLAGGED 6 of 84 picks. Recorder spread 4 placed; gap to the runner (32, 33) 9 to 14 | PR #159 |
| #153 confound found | the recorder forces the every-round pre-scan ON; both runner checks ran with it OFF. The clean test (runner, same tree and seed, pre-scan on) is running locally since 04:03 UTC | issue #153 comment |
| #67 GPU memory probe | flat: 2082 to 2130 MiB once, then 0 MiB per capture over 60 moves / 62 captures; the leak is in a loop action the probe skips | PR #154, results/area-9-gpu-leak.md |
| #23 blended approach and fast lift (measures, no default change) | blended+lift 21/28, 11.3 s, 7 transit drops; control 23/27, 13.2 s, 3 drops; lift-fast alone 15/20, layout 2 stopped by a ceiling refusal (-920 at 1246 mm) | PR #155, results/area-4-motion.md |

## Running now (05:35 UTC)
- A6000 (isaac-lane-1): set D, TOPNESS 0 vs 1 A/B, 12 runs, started 05:06 UTC, about 2.5 h; then the #158 bisect
  (high40 off seed 103 over the 14 merges a39abbe..62a1eda, about 3 h); set E (D455 scenarios) only on the 1.2 m
  geometry once PR #156 carries it, else skipped. Hibernate after the queue if `~/.config/hyperstack/api_key` exists;
  it did not at 05:20 UTC, so the VM is up and billing (0.51 USD/h) until the owner places the key or hibernates in
  the console.
- Local card: `scenario-v1.py` high40 seed 100 on 62a1eda with `PRESCAN=1` (the #153 separation run), lock held since
  04:03 UTC; the recorder with `PRESCAN=0` follows if it finishes before 12:00 UTC. Rows go onto PR #159.
- Code sessions (CPU, own worktrees): #142 fiducials in the sim (tags, detection, drift flag; 1.2 m sizing), #158
  per-pick log diff of the seed 101 and 103 logs, #152 adding the 1.2 m height to PR #156.
- The review-page session still shows "needs input": a prompt only the owner can answer.

## Decisions the owner took in the 03:50 to 05:30 UTC Q&A (one question at a time)
1. Hyperstack: the owner places the API key at `~/.config/hyperstack/api_key` (mode 600); the lane then hibernates
   itself after every queue.
2. Ceiling: first 1.25 m (cameras at 1.64 m out of the tool's reach), then **withdrawn an hour later** by decision 9:
   with the cameras at 1.2 m the software ceiling stays **1.12 m** (the code's current value; the derivation becomes
   the D455 housings, not the quad). Issue #157.
3. A refused transit (-920) stops the run for the operator; no re-plan, no skip (#157, closes the #66 recovery question).
4. Order the D455 pair now (both overhead cameras).
5. The ICD (PR #102), cell-decisions and camera-day are reviewed **as written** (D435-era); the D455 and height changes
   go into a v2 after the owner's comments.
6. FMEA decision 7: the upstream process removes cables and powers phones off. #112 narrows to a wrist cable-straggler
   check and a lit-screen training class.
7. Fiducials (#142): sim first, now. Session running.
8. Bench day: after the frame, in two weeks (about 5 January 2027), one combined day; "next week" of 19 Dec superseded.
9. **Overhead cameras: two D455 at 1.2 m** (issue #162; supersedes the 1.64 m pair of 20 Dec). Reasons: about 2.1x
   finer depth than at 1.64 m (model 3.5 mm vs 6.1 mm; a baseline-scaled model, not a D455 measurement), each camera
   still covers its half of the 0.80 m pick disc (2.28 x 1.33 m footprint), 0.52 m near limit clears a 12 in pile.
   Consequences: ceiling 1.12 m (above), frame camera pipes at 1.2 m, light bars 0.1 m under the housings (check
   shadowing and the diffuser), tag sizing 0.56 px/mm, the scenario suite re-run at 1.2 m, ICD v2 rows.
10. Tall piles: prepare for pick heights up to 12 in (0.305 m) and derive hover, refine, pre-scan, carry and swing-back
    heights from the measured pile top (issue #161; FMEA row first). URDF kinematics: a 12 in pile's pre-scan pose puts
    the arm's highest point at 0.98 m, 140 mm under the 1.12 m ceiling; the far edge of the pile patch is out of reach
    tool-down at that height.
11. #158: per-pick log diff now (CPU session), bisect on the lane after set D.

Reach figures used in the Q&A (results/phase-1-cell.md, area-4-arm-ceiling.md): pickable 0.15 to 0.80 m radius; cup tip
1.118 m sideways; tool-up tip 1.25 to 1.30 m; routine sorting keeps every link under 0.903 m.

## Issues filed
- Overnight: #152 D455 in the cell model, #153 recorder 23 vs runner 34 on 62a1eda, #157 ceiling refusal stops a bench
  layout, #158 pre-scan-off regression flag between trees.
- This morning: #161 tall piles, #162 two D455 at 1.2 m. Decisions recorded on #112, #142, #152, #157, #158, #161.

## Waiting on the owner
- Review and merge: docs PRs #102 (ICD v1), #141 (FMEA review), #148 (ufactory_vision comparison); results PRs #154
  (#67 probe), #155 (#23 bench), #156 (D455 cell; gaining the 1.2 m height), #159 (#153 repeat). All CI green.
- Place the Hyperstack key (or hibernate isaac-lane-1 in the console after set D and the bisect).
- The pre-scan default: set A says not shown to help on 62a1eda (seed 103 aside); the #153 separation run decides
  whether the recorder's 19 to 23 is the pre-scan; and at 1.2 m the overhead noise halves, so the A/B should be re-run
  at 1.2 m (#162) before the default changes. Nothing changed.
- The review-page session's prompt.

## Next
- When the #153 separation run reports: the #153 reading, then the recorder with the pre-scan off if time allows.
- When set D reports: the TOPNESS reading; then the #158 bisect result and the log-diff ranking against it.
- PR #156 with the 1.2 m height, then the suite at 1.2 m (set E or local) so every table names the height.
- #162 frame items for the build instructions (pipes at 1.2 m, lighting) before the frame is built.
