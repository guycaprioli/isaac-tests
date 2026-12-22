# Morning report, 2026-12-22

Written by the coordinating session (Opus 5.5) after the cloud lane reported set F block 3 at about 00:35 UTC. Every number
names its results file and logs. **Correct** means the phone ended on the pad of its true brand. It is computed from each
run's `RESULT pads:` line as placed on a pad, minus those on a wrong pad, minus those on the unknown pad. That is the
project review's method; it reproduces its 89 of 120 for high40 and 48 of 60 for heap_covered on 69778c2. `picks_ok` is
given only for continuity: it counts re-picks and reject-area set-downs.

## 1. Headline

- **The sim misses the interim finish line by about 20 points, and the drop is a regression, not noise.**
  - Over 9 repeats on one tree (20c46bd), high40 puts **266 of 360 phones on the correct pad (73.9 %, 95 % CI 69.1 to
    78.2)** and heap_covered **146 of 180 (81.1 %, 74.8 to 86.2)**.
  - On a39abbe (2026-12-19) the same scenes gave 112 of 120 (93.3 %, 87.4 to 96.6) and 57 of 60 (95.0 %, 86.3 to 98.3).
  - The intervals do not overlap, so this confirms the owner's call of 2026-12-22 that #158 is a regression.
  - The finish line asks for 93.3 % (224 of 240 a day).
- **The run-to-run spread on one tree is small.**
  - Three repeats of a seed differ by 3 to 4 picks ok on high40 and 1 to 3 on heap_covered.
  - In correct phones per seed: high40 101: 27-29, 102: 29-35, 103: 26-31; heap_covered 101: 14-18, 102: 15, 103: 15-19.
  - The 15-pick swing seen across trees in the #158 bisect did not reproduce on 20c46bd.
- **Viam is retired, code kept** (owner, overnight). viam-server was stopped under the controller lock; see section 5.

## 2. Overnight runs

### 2.1 Run-to-run spread on 20c46bd

- Pre-scan off, D455 pair at 1.2 m, `TIMEOUT=3300`.
- Section "Run-to-run spread" (two parts) at the end of `results/area-11-edge-cases.md`.
- Logs: `logs/scenario-high40@spread-r{1,2,3}@t20c46bd-3300@hs-canada-1-{101,102,103}.log` (A6000, 20:58 to 00:24 UTC)
  and `logs/scenario-heap_covered@spread-r{1,2,3}@t20c46bd-3300-{101,102,103}.log` (local card, 19:39 to 20:11 UTC).
- 18 of 18 runs exited 0, with no Traceback and no stop reason.

Correct on pad / phones, per repeat (wrong pad, unknown):

| scene, seed | r1 | r2 | r3 | picks ok r1 / r2 / r3 | operator items r1 / r2 / r3 |
|---|---|---|---|---|---|
| high40 101 | 29/40 (1, 1) | 28/40 (3, 2) | 27/40 (3, 0) | 33 / 31 / 30 | 10 / 9 / 10 |
| high40 102 | 34/40 (0, 2) | 29/40 (1, 0) | 35/40 (0, 1) | 36 / 35 / 39 | 6 / 10 / 5 |
| high40 103 | 27/40 (2, 3) | 31/40 (0, 3) | 26/40 (1, 4) | 34 / 37 / 36 | 11 / 9 / 13 |
| **high40, 9 runs** | | | **266/360 = 73.9 %** (wrong 11, unknown 16) | | |
| heap_covered 101 | 14/20 (0, 2) | 16/20 (1, 0) | 18/20 (0, 0) | 20 / 19 / 19 | 6 / 3 / 2 |
| heap_covered 102 | 15/20 (1, 0) | 15/20 (1, 2) | 15/20 (1, 0) | 19 / 19 / 16 | 4 / 4 / 4 |
| heap_covered 103 | 19/20 (0, 1) | 15/20 (0, 0) | 19/20 (0, 1) | 20 / 21 / 20 | 1 / 5 / 1 |
| **heap_covered, 9 runs** | | | **146/180 = 81.1 %** (wrong 5, unknown 6) | | |

What this means against the finish line:
- **Wrong pad.** 16 of 540 phones (3.0 %) went to a wrong pad, against an allowance of 2 in 240 (0.8 %). Every high40
  batch here is under the per-batch floor of 34 of 40 except seed 102 r1 and r3.
- **Spread used as a yardstick.** On this tree a gap of 5 picks on one seed, or 15 over three seeds, is inside the
  spread. Three repeats give a lower bound on the spread, not its size.

### 2.2 The 31-scenario suite with the D455 pair at 1.2 m, on 69778c2

Set F block 1, section "Suite at D455 1.2 m" in `results/area-11-edge-cases.md`.
- Good picks over 29 scenarios: 309 with the D455 pair at 1.2 m against 307 with the D435s at 1.64 m (1b63eb5). Operator
  items: 86 against 81. No regression from the camera change.
- The `sixty` and `sixty_cap8` runs now end on their own: 58 of 75 picks in 32.8 min, and 54 of 70. That comes from the
  larger wall budget (3180 s against 1380 s), not from the cameras.
- Down by 2 or more good picks on one seed: clutter (13 to 7), pads_full (24 to 21), drop_30 (7 to 5), on_edge (13 to 11).
  Up by 2 or more: glare_hard, extreme_yaw, noise_x2, suction_leak. With one seed each, this is a list to repeat, not a
  finding.
- The only stop is controller_error, which is injected on purpose. No -915 or -920 stop.

### 2.3 Pre-scan A/B with the D455 pair at 1.2 m, on 69778c2

Set F block 2, section "Pre-scan A/B at D455 1.2 m", seeds 101 to 103.

| arm | high40 picks ok, operator items, wall | heap_covered picks ok, operator items, wall |
|---|---|---|
| off | 103/136, 28, 61.2 min | 57/66, 12, 26.5 min |
| triggered | 108/148, 34, 83.5 min (+36 %) | 52/66, 12, 35.2 min (+33 %) |
| every round | 106/144, 25, 101.5 min (+66 %) | 48/65, 13, 46.1 min (+74 %) |

- None of the pick gaps is larger than the spread. The extra wall time is real.
- Owner decision 2026-12-21: pre-scan off by default, triggered as the opt-in (PLAN.md; #35 closed).

## 3. The project review's top ten (PR #182, docs/project-review-2026-12-21.md, summary)

1. **[B] No document defined "repeatable over a day".** Now defined by the interim finish line: 6 batches of 40 a
   shift, at least 224 of 240 correct, repeated on a second day (adopted 2026-12-22).
2. **[B] The sim misses the finish line.** Section 1 above adds 9 repeats that confirm it.
3. **[B] Two measured losses explain the drop.**
   - Unit-check false trips put 60 of 618 phones in the reject area; only 3 were real.
   - Direct-carry drops: 23 of 27 in the #158 runs went to the inner pads at 0.46 m.
   - #158 is now treated as a regression.
4. **[B] The Phase 2 plan stops at the first real pick and the single acceptance lots.** Nothing takes the cell to
   several batches a shift.
5. **[B] A real run writes no record.** Now a gate before the first real pick (Q6): #140, #137.
6. **[B] The wrist look at the hover is the likely first stop of a real batch.** The D405 is passive stereo but is
   modelled as active. Now a bench-day step (Q10): #185.
7. **[B] The "14 s" cycle is simulated arm motion for a successful pick only.** It takes 24 to 29 sim s per correct
   phone, with no compute latency included.
8. **[B] The Viam arm module clears controller faults on every read.** Viam is now retired and viam-server stopped.
9. **[B] There is no model lifecycle.**
   - No real image exists yet.
   - Models carry no identity.
   - Threshold defaults disagree.
10. **[W] The operations side of a day's running has no plan or FMEA row.** Now issue #187 (Q15).
    - Missing: host failure, configuration control, consumables, damage.
    - 71 environment switches.

## 4. Decisions of 2026-12-21 (full list in PLAN.md and memory)

- **Cameras and frame.**
  - Two D455s at 1.2 m (#162); the software ceiling stays at 1.12 m.
  - Frame v4 lowered (docs/frame-build-v4-2026-12-21.md).
  - Lower ring stays at 0.627 m, guarded by the +-1050 mm TCP boundary.
  - The D455 pair is to be ordered by the owner.
- **Stops.** After a ceiling refusal (-920), stop for the operator.
- **Upstream (FMEA decision 7).** Upstream removes cables and powers phones off.
- **Fiducials.** Sim first; all tags kept and masked out of the detector input (#171).
- **Bench day** about 5 Jan 2027, on the built frame.
- **Tall piles** up to 12 in, with the 0.10 m step kept (PR #170).
- **Tool.** Suction stays the tool; the G2 gripper is a fallback for a lone phone only; the BIO gripper is dropped
  (#167 closed).
- **Tool stack.** PR #169 merged with the legacy default kept; flipping it is open in #168.
- **Pre-scan** off by default, triggered as the opt-in.
- **Orchestration** moved to Opus on 2026-12-22 00:05 UTC.

## 5. Decisions of 2026-12-22 (project review questions, answered 00:05 to 00:25 UTC; PLAN.md rows)

| Q | Answer | Record |
|---|---|---|
| 1 | Interim pilot finish line adopted; #101 stays on hold | PLAN.md |
| 2 | A batch is a loose pile of 40 mixed phones, pads emptied between batches | PLAN.md |
| 3 | Restore the sim's correct-pad rate to 93 % or more before more sim campaigns; #158 is a regression | PLAN.md, #158 |
| 4 | Frames come from pyrealsense2, with the xArm SDK and our own recorder | PLAN.md |
| 5 | Answered "only with a patched arm module", then replaced the same night: **Viam retired, code kept**; viam-server never runs on the cell PC; arm-day step G dropped | PLAN.md; #18, #84, #85, #183 closed as not planned |
| 6 | Records gate the first real pick; #140 and #137 move to P1 | PLAN.md, #140, #137 |
| 7 | Phone identity is a `<batch>-<seq>` id plus the pick's frames | PLAN.md, #140 |
| 8 | agent1 hosts the cell, detector on the CPU, no GPU job while the cell runs | PLAN.md |
| 9 | One cell profile file for the real runner; environment switches refused | PLAN.md, #184 |
| 10 | D405 dark-glass step on bench day, with pass marks | PLAN.md, #185 |
| 11 | Pass bands written before bench day | PLAN.md, #186 |
| 12 | Phones are scrap: no cosmetic limit, safety only | PLAN.md |
| 13 | Keep every pilot frame indefinitely | PLAN.md, #140 |
| 14 | Order spares now (DP-30 cups, plugs, USB-C cables, a spare D405) | PLAN.md |
| 15 | FMEA-first and measure-after rules in CLAUDE.md; FMEA operations rows | CLAUDE.md, #187 |
| 16 | No pause on review documents, no weekly page | PLAN.md |
| 17 | VLM offline only, after scoring on real crops | PLAN.md |

## 6. Open questions and waiting items

- **#158 regression session.** Approved by the owner but not started: the app refused a start from this coordinator
  while the owner was on Remote Control. The brief is in the shared notes folder (`issue-158-correct-rate-brief.md`).
  Section 1 above is its "before" number.
- **The gap Viam leaves.**
  - The real frame source (#135, #110, #111, #147).
  - The per-pick recorder (#140, #137).
  - A live status and camera view on the review page.
  - The review's estimate is about 7 to 9 engineer-days in all, most of it needed with or without Viam (section 6).
- **Cloud lane.** isaac-lane-1 is up with nothing queued and bills $0.51/h. The key file `~/.config/hyperstack/api_key`
  is still missing, so only the owner can hibernate it, in the console. Estimated spend since 2026-12-20 morning is about
  $25 (49 h; an estimate from hours, the balance is unreadable).
- **Second copy of pilot frames** and access to screen crops (left open by Q13).
- **#168.** Flip the tool-stack default (owner); caliper the F/T sensor; seed sweep for the -913 rate.
- **PRs #179 and #182.** Both docs only and green; merging is the owner's call. #179 proposes filing two bugs (the hover
  gate and direct-carry drops); both are inside the #158 brief.
- **Phase 2 plan part d.** It holds 29 owner questions (docs/phase-2-plan-2026-12-21.md); the review names the overlaps.
  Q2 there is now answered by review Q4.
- **Owner side.** Revise the frame v3 .docx from docs/frame-build-v4-2026-12-21.md; place the D455 and spares orders.

## 7. Resources at 00:40 UTC

| resource | running | queued | planned next |
|---|---|---|---|
| Cloud A6000 (isaac-lane-1) | nothing (block 3 ended 00:24) | nothing | nothing; billing until hibernated |
| Local 5060 Ti | nothing, 0 MiB used | no tickets | the #158 session's before/after runs, once it is started |
| Controller and viam-server | viam-server stopped; no arm delivered | nothing | nothing until bench or arm day |
| Camera | nothing | nothing | bench day, about 5 Jan 2027 |
