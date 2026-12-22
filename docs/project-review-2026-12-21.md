# Project review: the phone-sorting cell judged as a working pilot, 2026-12-21

> Correction 2026-12-22: "the gripper hides 82 to 97 % of the wrist patch" and "overlaps the D405 by 5 to 7 mm" are wrong (results/area-3-plate-correction.md); the wrist camera is now a D435.

Written on branch `project-review` from `fix/wrist-cam-tilt` at 10b06b4, at the coordinating session's request, framed
by the owner on 2026-12-21 (evening):
- Judge the project as a **working pilot cell**, not a sim programme and not a production line.
- Hold it to the finish line **"repeatable over a day"**:
  - several real batches across a shift;
  - a placed rate of about 95 %;
  - a cycle time near the sim's 14 s;
  - operator items counted and under a limit.
- In scope beyond the plan:
  - data and records;
  - the training and development workflow after the pilot;
  - Viam against our own stack.
- The team that keeps the cell running is one to three engineers.

**Documents only.** No code changed. Nothing on GitHub was edited, closed or relabelled. Nothing ran on the GPU, the
cameras or the arm. The #101 documents stay the owner's: section 1 *proposes* acceptance numbers, it does not write the
requirements or acceptance plan.

**Method.** Six read-only subagents (Opus), one per area, each with a narrow brief:
1. acceptance numbers from the sim records;
2. sim-to-real;
3. data and records;
4. training workflow;
5. Viam against our own stack;
6. operations gaps and how the work is run.

Every finding kept here was checked against the tree by the author. Checking changed two of the subagents' statements:
- The "passive camera is worse on dark glass" comment in `cell/depth_noise.py:28` was written about the OAK-D LR, not
  the D405; finding 3.1 quotes it that way.
- The unit check predates the 19 December reference tree, so finding 1.3 does not blame the check itself, only what has
  changed around it (the reject area routing, the trip rate), and says that this is not bisected.

The placed-rate figures were recomputed from `results/scenarios/*.json` with a fresh script (it reads `summary.placed`,
`unknown`, `wrong_pad` per run). The sample sizes were recomputed with an exact binomial.

**How to read.**
- Findings are numbered by section (1.1, 1.2, ...).
- Each carries a severity:
  - **[B]** blocks the finish line;
  - **[W]** weakens it;
  - **[H]** housekeeping.
- "Correct" means a phone on its own brand's pad. Unknown-pad, wrong-pad and reject-area phones are counted separately.
  This differs from the scorer's `placed`, which counts any pad except the reject area, unknown and wrong pads included
  (`cell/scenarios.py:965`).
- Times marked "sim" are simulated seconds.

**Counts.** 76 findings:
| Severity | Findings |
|---|---|
| [B] blocks the finish line | 28 |
| [W] weakens it | 37 |
| [H] housekeeping | 11 |

There are also 17 owner questions (section 9).

---------------------------------------------------------------------------------------------------------------------------

## Summary: the ten findings that matter most

1. **[B] No document defines "repeatable over a day".**
   - Every acceptance test in the tree is one lot: arm-day I.3 asks for picks of 90 % or more on 20 to 24 phones, and
     I.4 is the held-out lot. It counts picks, not placements.
   - The 95 % placed rate, a shift test, an operator-item limit and a damage limit appear nowhere.
   - Section 1 proposes them: 6 batches of 40 in a shift, at least 224 of 240 correct, repeated on a second day (1.1).
2. **[B] The sim does not meet the finish line today, and no document says so.**
   - On the current D455 tree (69778c2), high40 puts **89 of 120** phones on the correct pad (74.2 %) and heap_covered 48
     of 60 (80 %).
   - On a39abbe (2026-12-19) the same scenes gave 112 of 120 (93.3 %) and 57 of 60 (95 %).
   - The plan and results files quote `picks_ok` (103/136), which counts re-picks and reject-area set-downs and hides the
     drop (1.2, 2.2).
3. **[B] Two measured losses explain most of that drop; run-to-run variance does not.**
   - 60 of 618 phones (9.7 %) ended alone in the reject area after unit-check trips; only 3 were real welded units.
   - 74 transit drops in 608 phones; in the #158 runs, 23 of 27 direct-carry drops went to the new inner pads at 0.46 m.
   - The run-to-run spread on 40 phones is binomial (sd 2.8). #158 was closed as variance, and that reading does not hold
     (1.3).
4. **[B] The Phase 2 plan ends where the finish line starts.**
   - It sequences 42 items up to the first real pick and the single acceptance lots.
   - Nothing takes the cell from arm-day I.4 to several batches in a shift: no records gate, no restart state as a gate,
     no shift test, no drift check (2.1).
5. **[B] A real run writes no record.**
   - There is no per-phone record, no images, no phone identity and no input count, so a pilot cannot prove its own
     placed rate or trace a damaged phone.
   - Evidence: ICD LOG-09, "no JSON writer"; `cell/sorting.py:2590` skips the reconciliation unless `expected_phones` is
     set, and nothing sets it on a real run (4.1 to 4.4).
6. **[B] The wrist look at the hover is the most likely first stop of a real batch.**
   - The real vacuum gripper hides 82 to 97 % of the refine patch. The plan covers that, as Q11.
   - What the plan does not cover: the D405 is a passive stereo camera, yet it is modelled with the active cameras' 0.5 %
     random holes (`cell/depth_noise.py:34`). No bench or arm step measures it on dark glass (2.3, 3.1).
7. **[B] The "14 s" cycle is simulated arm motion for a successful pick only.**
   - Per correctly placed phone the sim spends 24 to 29 sim seconds.
   - No detector, classifier, capture or vacuum latency is in either number, yet arm-day I.3 compares the real arm
     against "12 to 14 s" (1.4, 3.3).
8. **[B] The Viam arm module clears controller faults on every read.**
   - `checkReadyState` sends ClearError when the error bit is set, also from `JointPositions`
     (`~/viam/src/viam-ufactory-xarm/arm/comm.go:318-339`, `:1238`). The capture config polls joints at 1 Hz.
   - A viam-server with that module on the Docker controller has run on agent1 since 2026-12-20 15:07 with no lock held.
   - Recommendation: our own stack (pyrealsense2 + xArm SDK + our own recorder), Viam frozen as an evaluated option (6.1
     to 6.4).
9. **[B] There is no model lifecycle.**
   - No real phone image exists.
   - The loop saves no frames, and models carry no identity: `phone-detector-v2` names its training data in a deleted
     worktree.
   - Threshold defaults disagree: `cell/brand.py:33` and `cell/sorting.py:124` use classify-v1 at 0.826, while
     `scenario-v1.py:60` defaults to classify-v2.
   - No gate decides when a model goes live (5.1 to 5.4).
10. **[W] The operations side of a day's running is in no plan or FMEA row.**
    - Missing: host and eGPU failure, configuration control, consumables, pad emptying, phone damage.
    - There are 71 environment switches in `cell/*.py` and `scenario-v1.py`. `DEFAULT_STACK = "legacy"`
      (`cell/tools.py:270`) is not the real tool stack.
    - The FMEA's vacuum rows A5 and L7 describe a compressor and a hose; the chosen gripper has its own pump (7.1, 7.9,
      8.5).

---------------------------------------------------------------------------------------------------------------------------

## 1. Proposed acceptance criterion for the pilot

### 1.0 The proposal

Interim numbers for planning, until the owner releases the #101 requirements and acceptance documents.

| Item | Proposed number | Derived from |
|---|---|---|
| **Batch** | One loose pile of 40 mixed phones, the pads empty at the start. It ends when the loop reports the pile done after its clean-up, or at a stop the operator cannot clear in 5 min. | high40 is the sim's 40-phone dense pile (`cell/scenarios.py:809-844`). Capacity is 24 per brand (decision 30). 20 to 24 is the single-brand lot of arm-day I.3. A 40-phone mixed pile stays under 24 for any brand under 60 % of the stream. |
| **Day (shift test)** | 6 batches, 240 phones, in one 8 h shift, on the same commit and cell profile, with no recalibration and no software restart. Repeated on a second day. | Time: 796 to 916 sim s of loop time per high40 batch (lane block E); with compute, pad emptying and loading, 35 to 45 min a batch is a realistic slot, so 6 batches use about half the shift and leave room for start-of-shift checks. Size: see placed rate. |
| **Placed rate (correct pad)** | Target 95 %. Pass at **224 or more of 240** correct in a day (93.3 %), on each of the two days. | Exact binomial: a cell that is really at 90 % passes this 4.8 % of the time; a cell at 95 % passes 90 % of the time. Telling 95 % from 90 % needs 179 phones at 80 % power (pass at 168), or 239 at 90 %. One 40-phone batch has a 95 % confidence half-width of 6.8 points at p = 0.95, so no single batch can show the rate. |
| **Per-batch floor** | No batch under 34 of 40. | A 95 % cell has an 8 % chance that one of six batches falls to 34 or below. |
| **Unknown bin** | 15 % or less of phones in the day. Counted as handled, not as correct. | Cell-decisions 23 recommends 15 % (open, phase-2 Q27). The sim: unknown 45 of 618 (7.3 %) on 69778c2. |
| **Wrong pad** | 2 or fewer of 240 (0.8 %), and zero in the held-out lot (arm-day I.4). | The owner's 99 % preference (PLAN.md, 2026-12-20). The sim: 7 of 618 (1.1 %) on 69778c2, so **the sim fails this today**. |
| **Operator items** | 2 or fewer per batch on average (12 or fewer per day); none of the six batches over 5. | Consistent with 95 %: a cell at 5 % items has an 8 % chance of one batch over 5. The sim: 158 of 618 (25.6 %) on 69778c2; 1 to 4 per batch on a39abbe. |
| **Interventions** | 1 or fewer unplanned stop per batch, 3 or fewer per day. Each cleared in 5 min or less, with the pad counts kept. | The ICD: a restart today keeps no state (OPR-15); pause and acknowledge do not exist (OPR-14, OPR-16). |
| **Cycle time** | Median wall time per successful pick 15 s or less at the speeds of the day. Batch run time 25 min or less for 40 phones (96 or more phones per running hour). | The sim: ok-pick cycle mean 13.34 s, sd 2.15, p50 13.6, p95 17.2 (n = 563, 69778c2). Direct picks 11.73 s, with the station detour 14.73 s. Per correct phone 24 to 29 sim s. Real compute adds detection (25 to 47 ms per frame on the CPU, results/area-3-perception.md:199), the wrist split (126 ms a look) and real vacuum delays. |
| **Drops and damage** | No phone off the table. Drops in transit 1 % or fewer of carries. No new crack or chip on a daily sample of 20 phones inspected against intake photos. Set-down force under the limit the owner sets once the F/T sensor is read (see 7.3). | The sim: 74 transit drops in 608 phones (12 per 100) on 69778c2, 25 of 128 carries on high40. The worst set-down forces in recorder runs were 149.2 N, 55.3 N and 1449.9 N (results/area-10-baseline-recordings.md). There is no real damage figure. |
| **Start of shift** | Vacuum self-test (free air and sealed) passes. The fiducial check is within the drift tolerance (3 mm, `cell/fiducials.py`) on both overhead cameras. The F/T zero is plausible. The cell profile hash and model hashes are written to the batch manifest. | #105, #106, #124, #137 |
| **Records** | Every phone of the day has a record. Phones in = correct + unknown + wrong + reject + operator items, with a difference of 0 per batch. | Section 4 |

### Findings

1.1 **[B] No document defines a day-level criterion, and the single-lot tests measure the wrong thing.**
- Arm-day I.3 (docs/arm-day.md:332-339): "picks at or above 90 percent (the sim's benchmark: 23 of 24 at RealSense
  noise)". It is a pick count on one lot.
- Its benchmark is the sim's 24-phone sort bench on the D435 noise model, run before the 18-pad layout of decision 30 ("24 of 25
  attempts, all 24 phones on the right pads (3 in the unknown bin, 0 wrong)", results/area-4-motion.md:240-241). That is
  neither the 18-pad layout nor the D455.
- I.4 checks one held-out lot.
- Phase-2 plan c5 (:533) leaves the pass marks to #101, which is on hold.
- The outside reviewer's one-batch milestone was rejected on 2026-12-20 (#78, closed). The owner's new framing asks for
  more than that milestone did, so the planning gap is wider than it was then.

1.2 **[B] The sim's own placed rate is far from 95 % on the current tree, and the documents report a different metric.**

Recomputed from `results/scenarios/*.json` (D455 at 1.2 m, 69778c2, pre-scan off):

| Scene | Seed | Correct | Unknown | Wrong | Alone in reject | Operator items |
|---|---|---|---|---|---|---|
| high40 | 101 | 27/40 | 2 | 3 | 5 | 10 |
| high40 | 102 | 34/40 | 0 | 0 | 6 | 6 |
| high40 | 103 | 28/40 | 3 | 0 | 3 | 12 |
| heap_covered | 101-103 | 14, 17 and 17 of 20 | | | | |

- Totals: high40 89 of 120 (74.2 %); heap_covered 48 of 60 (80 %).
- On a39abbe/6ff0b5a (one pad per brand, no reject area, no cap): high40 38, 39 and 35 of 40 (112/120, 93.3 %);
  heap_covered 20, 19 and 18 of 20 (57/60, 95 %).
- All 36 runs on 69778c2: 448 of 618 correct (72.5 %).
- The phase-2 plan's a2 row quotes "high40 103/136 picks ok" for this same block (docs/phase-2-plan-2026-12-21.md:117).
  `picks_ok` counts every ok row, clean-up re-picks and reject-area set-downs included, so it can exceed the phone count
  (`cell/scenarios.py:953`; backs_up 12/15 picks ok with 10 phones).
- The correct-placement rate appears in no document.

1.3 **[B] The drop since a39abbe is structural and measurable, not variance.**

Unit-check trips:
- On 69778c2, 60 of 618 phones (9.7 %) ended alone in the reject area as operator items.
- The loop's own reasons include "not one phone (the coplanar neighbour came up with it)" 9 times, and faces of 193 x
  122 mm or 16.3 mm thick (impossible for a phone) on loose single phones.
- Only 3 rejected units were real welded pairs or stacks.
- The unit check itself (`cell/unit_check.py`, 2a095ae) is older than a39abbe. What changed is the routing to the reject
  area (decision 29), and possibly the trip rate. This is not bisected.

Transit drops:
- 74 transit drops in 608 phones.
- In #158's runs, all 27 drops were on direct carries (0 of 75 station-detour carries, 27 of 90 direct ones).
- 23 of the 27 went to motorola-1, google-1 and other-1, the inner-arc pads at 0.46 m that the 18-pad layout of decision
  30 introduced (results/area-11-regression-158.md:144-147).
- This was found and not followed up (phase-2 plan a3 G3 b).

Why variance does not explain it:
- Nine high40 runs on 69778c2 give a spread in correct phones of sd 2.8 of 40, which is binomial at p = 0.72.
- The #158 same-seed repeat (32, 23, 17 picks ok) is 25, 16 and 18 correct: about twice binomial, not "about 15".
- A fall of 23 correct in 120 is several standard deviations either way.

**Disagreement:** the phase-2 plan c4 item 2 ("the #158 bisect: stopped ... closed as variance") and PR #179's
close-done on #158. The bisect was rightly stopped as a method, but the question it asked is answered by the two causes
above.

1.4 **[W] The 14 s is a sim-time ok-pick cycle, not a throughput figure.**
- `cycle_s` is the mean over ok rows only (`cell/scenarios.py:978`). It is measured in `arm.sim_time`
  (`cell/sorting.py:460-464`).
- Excluded: the overhead frame and the ranking between picks, all detector and classifier compute, skipped and failed
  attempts (18 % and 11 % of sim time on 69778c2), and the clean-up.
- Per correctly placed phone the sim spends 24.1 s (nominal set) to 28.7 s (high40).
- The criterion therefore states both a per-pick cycle and a per-batch run time.

1.5 **[W] The sample a real acceptance needs is a day, not a lot.**
- 179 phones distinguish 95 % from 90 % at 80 % power; 239 at 90 %.
- With the about 2x binomial variance #158 showed on one seed (a cluster factor of 1.5 to 2), that becomes 270 to 480
  phones: hence two days of 240.
- A single 20 to 24-phone lot (I.3) cannot show 90 %, let alone 95 %.

1.6 **[W] What the project cannot measure yet.**
- An input count on the real path: OPR-09 depends "on a count the real cell does not have", and `expected_phones` is None
  by default (`cell/sorting.py:256`).
- Real seal and drop rates (3.2).
- Phone damage (7.3).
- Classifier accuracy on real phones (5.3).
- Wall-clock cycle per phase (3.3).
- Drift over a shift (7.6, 7.7).
- Operator times for loading and emptying.

Each of these needs a measuring step before a day test can be scored.

---------------------------------------------------------------------------------------------------------------------------

## 2. The Phase 2 plan against that criterion

What it sequences right:
- **The dependency order.** Tool record (#168, #133) → read-back (#103, #107) → frame contract (#135, #110) → calibration
  (#136, #15) → real runner (G1) → rehearsal against the Docker controller.
- **Window N for CPU work that needs no hardware.**
- **The raised P1s:** #171 tags in view, #18 detector on real frames, #12 D455 noise, #119 hold watch.
- **Stopping sim work that cannot change a decision** (c4).
- **Its own verification.** Its blind review was verified finding by finding (docs/phase-2-plan-review-2026-12-21.md: 19
  confirmed, 1 in part). That discipline is the project's strength.

What it misses, mistimes, or rests on:

2.1 **[B] The plan's scope ends before the finish line.**
- "Phase 2" is defined as "today to the first real picks and the acceptance lots" (docs/phase-2-plan-2026-12-21.md:43-46).
- After the first pick, c3 lists 15 capability gaps in unblock order. None of them is a milestone with a number.
- Not sequenced anywhere: the first full 40-phone batch, a multi-batch day, the restart and pad-emptying procedure as a
  gate, the records needed to score a day, and drift checks during a shift.
- Proposal: add milestones M2, "first batch" (one 40-phone pile scored from records), and M3, "shift test" (section 1.0),
  each with its gate list (2.4).

2.2 **[B] The plan builds on a sim baseline it misreads, so the largest measured losses are absent or "not a gate".**
- The a2 table quotes picks ok (1.2).
- The unit-check false trips (1.3) appear nowhere in the plan.
- The direct-carry drops and the hover bug (G3 a, b) are "not a gate", pending Q8 to file them.
- These are the only causes measured for the cell placing 74 to 80 % instead of 93 to 95 % on dense piles. A real arm
  cannot do better than the loop logic it runs.
- **The first job of window N should be to bring the sim back to 93 % or better correct on high40 and heap_covered at the
  D455 tree**:
  - fix or re-route the false unit-check trips;
  - find why direct carries to the inner pads drop;
  - fix the hover bug;
  - judge each by correct over N on the same tree with at least three seeds.

2.3 **[B] The first thing likely to stop a real batch that the plan does not cover: the wrist depth on dark glass through
the shaded patch.**
- The plan covers the gripper hiding 82 to 97 % of the refine patch (Q11, c2 item 35).
- It does not cover the other half: the D405 has no projector. Its model gets 0.5 % random holes, the same kind as the
  active cameras (`cell/depth_noise.py:34`). The repository's own note says a passive camera "would be worse on dark glass
  and is not modelled" (`:28`, written for the OAK-D LR).
- The refine accepts a patch with 50 valid pixels (`cell/perception_vision.py:439`). With 3 to 18 % of the patch visible
  and dark glass holed, two outcomes are possible:
  - it fails (a "nothing seen" twice exhausts `max_misses` 2, `cell/sorting.py:116`, and the phone is left);
  - it measures the rim or a neighbour (a wrong height for the descent).
- No step measures it. Camera-day says "the D405 only matters if it can be held" (docs/camera-day.md:31); arm-day E and F
  only mount and calibrate it.
- Proposal: a bench-day step with the D405 on a stand at 0.25 m over dark glossy, black-back and matte phones, measuring
  the valid fraction and the height and tilt error, with pass marks. If it fails, Q11 (b) or (c) is decided before arm day,
  not on it.

2.4 **[W] Forty-two gates before the first pick merge three different readiness levels.**

Several P1 raises matter for unattended batches, not for 20 supervised picks with a person at the e-stop:
- #126, re-image before retry;
- #114 remainder, heights over stacks;
- #119, hold watch;
- parts of #124.

Gating them before the first pick delays the first real seal, held-bit, depth and F/T data. Those are what retire the
largest unknowns (3.2, 3.6).

Proposal: three gate lists.

| Milestone | What it needs |
|---|---|
| M1, supervised first picks | Safety items 32 to 34; the tool record and read-back, items 2, 3, 35; the frame contract and calibration, items 7, 8, 27 to 29; move deadlines, item 5; the real runner, item 20; the record writer (2.5) |
| M2, first 40-phone batch | M1 plus hold watch, re-image, carry heights, the self-test, restart state |
| M3, shift test | M2 plus the pause protocol, drift checks, the cell profile and the records reconciliation |

The FMEA-first rule applies unchanged to each item.

2.5 **[B] Records are sequenced too late.**
- #140, the real-path run record, "rides along, not a gate" (c2 item 20). #137, model identity, is P2.
- The first real picks are the first real data the project will ever have. Without a writer they exist as console text
  only.
- Proposal: #140 and #137 to P1 for M1, with the per-phone record of section 4.

2.6 **[W] Sequenced too early: retraining before any real frame exists.**
- Window N item 10 retrains with the tags rendered at the 87 deg framing, from synthetic data only.
- The owner's decision (train with the tags in view) stands. But the retrain's evaluation should wait for #18's real
  frames on bench day; otherwise the gate is sim mAP again (5.3).
- Order: render and train in window N, gate on real frames in window B, deploy only after the gate.

2.7 **[W] The sequence rests on numbers no step measures with a pass mark.**

| Number | Where it is used | Measuring step and pass mark |
|---|---|---|
| D455 depth model, 3.5 mm at 1.2 m | layout, pile heights | Camera-day 5b writes σ "next to the model" with no go or no-go (docs/camera-day.md:236-246); post-processing (#147) is not in camera-day |
| Seal limits, 4.8 / 10.4 deg | tilt defer and the tilted pick | Bench B, not in docs/arm-day.md |
| Held-bit timing | release read | Arm-day E states a 3 s timeout (docs/arm-day.md:212); the code uses 1.5 s (`cell/sorting.py:100`) |
| F/T trip, 3 N | guarded descent | The sim shows 2 to 3 N from deceleration alone (results/area-4-force-setdown.md); no moving noise-floor step |
| Cycle time, 12 to 14 s | throughput | Sim motion only (1.4) |
| Detector at the D455 framing | detection | Camera-day 10 scores it with no pass mark |

Each needs a pass band written before the day it is measured.

2.8 **[W] Twenty-nine owner questions, one of them already answered and not marked.**
- Q1 (the lower ring) was answered on 2026-12-21 evening (4f6a322, "lower ring kept at 0.627 m with the measured tool
  stack"). Part d does not say so.
- Other open asks: FMEA section 4 (11), ICD section 5 (7), PR #179 (51 yes or no actions), cell-decisions 19, 20, 23 and
  28.
- One register is needed (8.4).

2.9 **[W] Plan Q2 (the frame path) is framed as three equal options; the evidence favours (c).**
- Every real capture so far uses pyrealsense2 directly (`capture-v1.py`, `camera-check-v1.py`, `calib-table-v1.py`).
- The Viam module lacks colour exposure and post-processing (6.3).
- Section 6 recommends (c).

2.10 **[H] Counts have drifted.**
- 108 open issues today against the plan's 110.
- PR #179, on which the plan's verdicts rest, is still unmerged.
- The P1 count differs between documents: PR #179 has 20, the plan 33. No issue carries a priority label.

---------------------------------------------------------------------------------------------------------------------------

## 3. Sim-to-real: what carries, and what the bench and arm days must measure

| Model | What the sim assumes (evidence) | Carries? | What must be measured | Step with a pass mark? |
|---|---|---|---|---|
| Overhead D455 depth | σ = 0.5 mm + 0.0021 z² (3.5 mm at 1.2 m), scaled from the D435 by baseline; holes only at edges (50 %) and 1 % random; no surface-dependent holes; no post-processing (`cell/depth_noise.py:24-33`) | Shape yes; coefficient unmeasured; dark-glass holes no | σ at 1.2 and 0.9 m; hole fraction inside dark glossy and black-back faces; post-processing | Partial: camera-day 5b with no band; holes under 3 % on the bare table only (5.6) |
| Wrist D405 depth | 0.3 mm + 0.002 z², 0.5 % random holes (`depth_noise.py:34`); passive stereo | No, on dark glass | Valid fraction and height and tilt error at 0.25 m on three surface classes | **None** (2.3) |
| Pile top | 99th percentile of valid pixels, 20 % and 200 points minimum (`cell/pile_top.py:32-37`); high40 read 0.106 m against a 0.129 m true top (results/area-4-pile-heights.md) | Method yes; thresholds untested | The estimator on a real pile of measured height, dark phones on top | **None** (5b's 0.305 m board gives σ only) |
| Arm timing | Trapezoids at commanded speed; drives stiffened, joint 1's friction of 9.6 zeroed (`cell/arm_sim.py:1043-1050`); cycle in sim time | Profile roughly; total no | Wall-clock cycle per phase at the mode used | Partial: I.3's "12 to 14 s" is a sim figure, I.5 has no number |
| Vacuum and cup | A surface-gripper joint at 40 N axial / 20 N shear; the seal is one seeded draw at grip, cos² between 4.8 and 10.4 deg, then full strength whatever the tilt (`cell/arm_sim.py:1251-1262`); held bit instant; the loop reads the sim's gripped object, not the bit (`cell/sorting.py:607-613`) | No | Pull-off against tilt 0 to 20 deg per surface; held-bit threshold against pull-off; on and off delays; release | Partial: bench B is c2 item 37 but not in arm-day.md; arm-day E's held-bit line has no number |
| Pile physics | Rigid boxes, friction 0.5/0.4, restitution 0.05; Isaac and MuJoCo disagree on settle tilt (median 0.3 against 3.4 deg, #16); drops injected | Rates no | Real tilt distribution and stacked share; real drop rate | **None** (#16 is not in camera-day; step 9's dumps are not analysed for tilt) |
| F/T guarded descent | No noise, crosstalk or drift; 200 Hz; stop in one physics step; trip at 3 N; 2 to 3 N from deceleration in the sim's own instrument | Logic yes; thresholds no | Noise floor while moving at 25 mm/s with the tool; false-trip rate; `set_state(4)` latency | Partial: c2 item 38; **arm-day.md has no F/T zero or noise step** |
| Detector | YOLO on invented textures at the D435's 69.4 deg framing; mAP50 0.92 on sim | Unknown | mAP50 and merged-box rate on real D455 frames with the tags | Partial: camera-day 10 with no pass mark |
| Lighting | Lit cover, 0 % saturated, tabletop 183 ± 9 at the v3 heights | Physics yes, numbers for v3 | Tabletop mean and std, saturation on glossy phones, drift over the shift | Tabletop yes (140 to 200, std under 20); glossy no limit; drift absent |

3.1 **[B] The wrist depth model is wrong for dark glass, and nothing measures it before the arm.**
- Detail in 2.3.
- Decision 4 makes the wrist the source of height, tilt, the covered check and the split ("no wrist camera means no
  millimetre height, no tilt, no covered check and no brand view at the hover").

3.2 **[B] The suction model cannot predict grip or drop rates.**
- The seal is decided once at grip, then holds at full strength. A weak seal that lets go during the carry (FMEA F2) cannot
  happen in the sim.
- The loop's grip state in the sim comes from the sim's truth, not the held bit (`cell/sorting.py:612-613`).
- Bench B (#13) is in the phase-2 plan (item 37) but not in docs/arm-day.md.
- Arm-day E cites a 3 s held-bit timeout; the code uses 1.5 s (`suction_timeout_s`, `cell/sorting.py:100`).
- The phase-2 plan c6 notes the gripper arrives only with the 850. If it can be run from a bench supply (#13's body
  suggests so), bench B should run the day the gripper is unboxed, before the arm is mounted.

3.3 **[B] The real cycle time is unknown, and arm-day I.3 compares it with a sim figure.**
- Sim time leaves out:
  - detector time: 35 ms per frame on the D455 seed-100 run, 778 ms on the first-frame run, results/area-3-d455-cell.md:139,
    :153;
  - the wrist split, 126 ms a look (results/area-3-perception.md);
  - capture and the frame-age gate;
  - real vacuum delays;
  - guarded descents (off in every sim cycle).
- I.3 credits its figures to "the simulator's controller", but the scripts that produced them build SimArm only (phase-2
  a3 G1).
- Proposal:
  - I.3 logs wall time per phase from the record (section 4);
  - bench day measures detector and frame latency on the cell host with the D455 frames;
  - the cycle criterion stays a wall-clock number (1.0).

3.4 **[W] The overhead depth step has no pass band, and the pile-top thresholds have never met real depth.**
- Camera-day 5b records σ; #147 (post-processing) changes the holes and is not in camera-day.
- Proposal:
  - a pass band (σ at 1.2 m within ±30 % of 3.5 mm, else the layout and #161 heights are re-derived);
  - a real-pile step running `pile_top_from_depth` against a measured top.

3.5 **[W] Pile physics rates do not carry, and the real tilt distribution sets the seal limits' effect.**
- 20.9 % of carried picks are at 10 deg or more in the sim (#16 body).
- The direct-carry drop rate climbs with pick tilt: 1 of 9 under 5 deg, 4 of 42 at 5 to 10 deg, 6 of 38 at 10 to 15 deg
  (results/area-11-regression-158.md:147-149).
- The D455's 3.5 mm per pixel can measure the tilt of real dumped phones from camera-day step 9's photos with no extra
  hardware. Fold #16 into step 9.

3.6 **[W] The F/T trip threshold has no measured noise floor while moving.**
- The trip is 3 N (`cell/sorting.py:288`); the sim sees 2 to 3 N from deceleration (results/area-4-force-setdown.md).
- FMEA section 3 measures M4/P10 at rest and under a known load only.
- Add the noise and false-trip rate at the descent speed with the real tool, before the guards go on.

3.7 **[W] The arm model's drives are tuned, not identified.**
- Joint friction is zeroed and drives stiffened to make moves settle (`cell/arm_sim.py:1043-1050`). The asset's drives were
  weak (about 6 deg/s on joint 4, CLAUDE.md).
- Speed mode is unresolved: reduced mode caps the TCP at 200 mm/s (arm-day D), arm-day I.2 runs transits at 250 mm/s, and
  I.3 does not say which mode its 12 to 14 s applies to.
- The real 850's timing per phase is the arm-day number that replaces the sim's.

3.8 **[W] The sim's default tool is not the cell's tool.**
- `DEFAULT_STACK = "legacy"` (`cell/tools.py:270`). Scenario runs use `cup30` on a 200 mm stalk.
- The cell is the vacuum gripper (126.5 mm) on the 64.6 mm F/T and plate stack (results/area-3-tool-stack.md).
- Every placed-rate figure in section 1 is for the wrong tool. This is phase-2 Q12; the answer should be (a) once the -913
  seed sweep is done.

3.9 **[H] Settle waits run only on sim backends.**
- `scan_settle_s`, `station_pause_s` and `drop_locate_settle_s` wait only on arms with `run()`, not RealArm
  (`cell/sorting.py:2675`, `:1885`, `:2149`).
- FMEA B16 cites the first two as its handling. Only `settle_release` is filed (#130).

---------------------------------------------------------------------------------------------------------------------------

## 4. Data and records

**Logged today, per pick.** `PickResult` (`cell/sorting.py:26-89`), in memory only:
- path or box index, ok, `cycle_s`, command codes;
- brand, confidence, the views used, the station detour;
- drop, reject and tilt fields, the three-state grip;
- refused, fault, stop reason.

It has no wall-clock time, no image reference, no detector score, no model version, no vacuum or F/T value, and no phone
identity.

**Per run.**
- `SortResults` (`:506-537`): drops, set-downs, operator items as free text, the accounting line, reservations, stop reason
  and code.
- RESULT lines on stdout. `log=print` puts no timestamp on them.

**In the sim.**
- `scenario-v1.py` writes `results/scenarios/<scn>-<seed>.json`, with git sha, per-pick records with sim truth, and before
  and after cam1 PNGs. That is 64 MB for 374 JSON files, committed.
- The recorder writes mp4 and JSON. `cell/run_audit.py` rebuilds per-pick records from log text by regex.
- The review page (`review/review-server-v1.py`) serves `demo/`, `figures/` and `logs/` over plain HTTP on the tailnet,
  with no login.

**On the real path.**
- `real-v1.py` prints RESULT lines.
- `capture-v1.py` writes colour, depth and `meta.json` (serial, intrinsics, host time, lot) under `data/real/`, 7.5 MB so
  far.
- Viam data capture (`viam/cell-local-capture.json`) takes cam1 colour at 0.2 Hz and joints at 1 Hz on a timer, not tied
  to picks. It has no wrist, station, vacuum or F/T capture, no pruning and no backup (viam/data-README.md).

**What a pilot needs.**

| Level | Contents |
|---|---|
| Per phone | `<batch>-<seq>` id; references to the overhead, wrist and station frames; detector box and score; brand and confidence, each with the model hash; tool and pad; planned and actual destination and stack index; UTC time per phase; held-bit, vacuum and F/T readings at pick and set-down; outcome code; operator action |
| Per batch | Batch and lot id; operator; input count entered at the start; commit, cell profile, model and calibration hashes; camera and arm serials and firmware; start and end; stop reasons with codes; pauses and restarts; structured operator items; closing reconciliation |
| Across the record | Pad and slot → pick → frames → force trace; a retention rule, a storage place, a backup and access control |

4.1 **[B] A real run writes no record.**
- ICD LOG-09 (docs/icd-cell-v2.md:395): "no JSON writer"; #140 is open, P2.
- A crash or stop loses everything except whatever stdout was tee'd.

4.2 **[B] No individual phone can be traced.**
- `path` is a per-frame box index on the real path. `PhoneLedger` matches phones by position within one run
  (`cell/sorting.py:670-694`).
- No serial, IMEI or label is read or assigned anywhere in the code or the docs.
- A damaged phone or a customer dispute cannot be traced to its pick.
- For a powered-off recycling stream, IMEI is not readable. A `<batch>-<seq>` id plus the pick's frames is the
  practical minimum. A printed label at intake is the owner's call (Q7).

4.3 **[B] No images are kept per pick.**
- The pick, set-down and station frames are never saved. Viam's timer capture is cam1 only.
- Without them neither a dispute nor a retraining set (5.1) is possible.

4.4 **[B] The count reconciliation is off by default and does not close where it runs.**
- `_accounting` returns at once when `expected_phones` is None (`cell/sorting.py:2590`), the default (`:256`).
- Where it runs, the recorder logs "OVER by" 1 to 3 (results/area-10-baseline-recordings.md:26).
- A refused unit counts as at least two phones (`cell/sorting.py:2564`).
- #81 found 63 successful picks over 59 distinct phones.
- The real path has no input count at all (OPR-09).
- The criterion's records line (1.0) needs an operator-entered count per batch and a reconciliation that closes.

4.5 **[W] No model, configuration or calibration identity in any record.**
- Scenario JSON carries the classifier folder name and the git sha, but not the detector, and no hashes
  (`scenario-v1.py:1160-1162`).
- `runs/` is untracked (#137).

4.6 **[W] No wall-clock timestamps.**
- Phase lines are relative durations (`cell/sorting.py:1144-1146`), and RESULT lines have no time prefix.
- Real logs could not be lined up with camera frames or a controller fault log.

4.7 **[W] No grip or force evidence on the real path.**
- F/T peaks exist only in the sim auditor (`cell/audit_sim.py` reads the stage). The guarded descent prints an outcome
  line only.
- A damage claim needs the set-down force per phone.

4.8 **[W] Operator items are free text with no kind, code or acknowledgement.**
- ICD OPR-10 and OPR-16.
- No operator, lot or batch fields exist.

4.9 **[W] Retention, backup and privacy are undefined.**
- The words do not appear in the docs.
- `data/real` and `~/viam/data` sit on one disk with no backup.
- The brand classifier has a "screen" class, so phones are imaged face up and a lit screen may show personal content.
- The review page that would serve those images has no login.

4.10 **[H] Downstream tools parse log text and break when lines change.**
- `records_from_log`, the review regex (#139), the interrupted-run scorer (#77).
- The recorder's commit was set by hand (#90).
- One structured record (4.1) retires them.

**Storage estimate.**

Assumptions:
- Real-scene compression: D455 colour JPEG 350 kB, depth PNG 1.0 MB; D405 JPEG 100 kB, depth 0.3 MB; station JPEG
  400 kB.
- 1.5 attempts per phone (high40: 45 tries for 40 phones).

| Kept per attempt | Per attempt | Per 40-phone batch | Per month (4 batches a day, 22 days) |
|---|---|---|---|
| Colour only | 2 x 350 + 100 + 400 kB, plus about 3 kB of JSON: about 1.2 MB | 72 MB | 6.3 GB |
| With depth | about 3.5 MB | 210 MB | 18.5 GB |
| All lossless PNG | about 8.5 MB | 510 MB | 45 GB |

- A year is 75 to 540 GB, which agent1's free disk holds. A single disk is not a backup.
- Continuous Viam depth capture measured 1.34 GB/h, about 32 GB a day. Per-pick capture is about ten times cheaper.
- Proposed default:
  - colour for every attempt, kept 90 days;
  - depth and full frames only for flagged or disputed picks, kept a year;
  - screen-face crops access-limited;
  - a nightly copy to a second disk.

---------------------------------------------------------------------------------------------------------------------------

## 5. Ongoing training and development workflow

**What exists.**
- **Synthetic sets (gitignored, all 2026-12-18):**
  - `dataset-train20` (600 images, 4113 instances);
  - `dataset-val20` (80 images, 537 instances: a held-out *sim* set of the same 20 drawn models, rendered at the D435
    framing, cam1 z 1.634 m, fx 924);
  - three station sets of 1000 images.
- **The writer:** `dataset-v1.py` records no seed, sha, camera or data hash in its output.
- **Training scripts:** root `detector-v1.py` and `detector-v2.py` (22 lines, ultralytics defaults), `classify-v1.py` and
  `classify-v2.py` (seed 0, sources recorded).
- **Models in `runs/`** (untracked, 319 MB): `phone-detector-v2` (5.57 MB), classify-v1 and classify-v2 (44.8 MB each).
- **Labelling:** `cell/labelling.py` and `label-v1.py` with LabelMe (docs/labelling.md), tested on fake lots only.
- **Real phone images:** none. `data/real/` holds camera checks and one "room" smoke lot.
- **Per-pick outcomes:** `PickResult` holds them, with no frame reference (DET-04).

5.1 **[B] No path from the running cell into a dataset.**
- The loop saves no frames or crops and links none to an outcome (4.3).
- A pilot therefore cannot harvest the cases that matter:
  - low-confidence brand calls;
  - unknown-bin phones;
  - unit-check trips;
  - drops;
  - detector misses.
- Needed: a capture-on-decision hook writing per-pick crops (overhead, wrist, station), the decision, the confidence and
  the outcome to a dated folder, with a selection rule.

5.2 **[B] No model identity or provenance.**
- `runs/phone-detector-v2/args.yaml` names its data as `.claude/worktrees/agent-a73023dbd5b65aca1/...`, a worktree that no
  longer exists. `runs/classify-v2/brand-calibration.json` names `agent-a45bafbefbda21425/dataset-*20`.
- Nobody can rebuild the deployed detector and show it is the same file.
- A `models.json` manifest (name, sha256, dataset hash, metrics, status) checked at start-up and written into every record
  is the minimum (#137).

5.3 **[B] There is no evaluation gate, and the threshold sources disagree.**
- Classify-v1 at 0.826 is the default in `cell/brand.py:33-34` and `SortSettings.station_threshold`
  (`cell/sorting.py:124`).
- `scenario-v1.py:60` defaults to `runs/classify-v2`, whose calibration is sim-only ("1.000 confident accuracy",
  results/area-1-brands.md:354-355).
- `sort-bench-v1.py` is the documented loop-level rerun "after any classifier change", run by hand and gating nothing.
- A gate needs:
  - a held-out real set split by device (#82);
  - per-brand accuracy and unknown rate on it;
  - threshold refit on real crops;
  - the sort-bench check;
  - a comparison with the live model;
  - a go or no-go written into the manifest.

5.4 **[B] The deployed detector does not fit the cell being built.**
- It was trained at 1.64 m with the D435's 69 deg framing; the cell is the D455 at 1.2 m and 87 deg
  (results/area-3-d455-cell.md, hand-over).
- It reads the 23 tags as phones (results/area-6-fiducials.md section 6).
- The Viam vision service runs a different detector (`detector-v1`, 8 stand-in classes; ICD DET-08).
- Four retrains are queued: #171, the D455 framing, #32 wrist frames, #31 masks. None has a gate to pass (5.3).

5.5 **[W] The labelling path has latent bugs and no label QA.**
- `classify-v2.py:85-86` turns `screen_visible: None` into "back" (known, results/area-2-data.md:216-218).
- The `unlabelled` category has `brand: None` (`cell/labelling.py:44-45`), so `CLASSES.index(None)` would raise on a mixed
  lot. Inferred from the code, not run.
- Lot labels are weak labels. There is no named labeller and no second check.

5.6 **[W] No deployment or rollback mechanism.**
- Models are path strings in code defaults inside an untracked folder copied by rsync without a check
  (`cloud/lane-common/sync.sh`).
- Classify-v1 once overwrote the good detector with a 1-epoch model (results/area-1-brands.md:101-107). The bad file still
  sits in `runs/classify-v1/phone-detector/weights/`.

5.7 **[W] The brand model is closed-set on 20 drawn stand-ins (four per brand).**
- A real intake has hundreds of models, so the "other" and open-set behaviour is unmeasured.
- The unknown rate per brand on real phones is the business number, and the gate's main metric.

5.8 **[W] Learning from grasp outcomes is undesigned, but the raw material is logged.**
- `PickResult` holds tilt, grip, drop, unit trip and jaw verdict per attempt.
- For a team of one to three, "learning" should mean logging the features and outcome per grasp on the real cell, plus a
  fortnightly offline review that retunes a handful of thresholds (the tilt limit, the clearance margin, the re-image
  count), each change with its FMEA row and a before/after.
- A learned grasp policy is not proportionate at this scale. #68 is a planner, not learning; capability 24 stays later.

5.9 **[H] Training is a set of one-off root scripts.**
- They use environment variables, absolute paths and a separate venv, with no config file.
- Training is small: 6.7 to 6.8 min for the detector on the 5060 Ti (results/area-1-brands.md:61).
- Keep it local under the GPU lock and drop the cloud lane from the training plan. The lane's `sync.sh` excludes
  `/dataset-*/`.

5.10 **[H] `runs/` needs pruning and a manifest.**
- The stale 1-epoch detector, `detector-v1` once #85 picks one detector, and 195 MB of view-fusion npz files that are not
  models.

**VLM use: offline review only, never in the loop.**
- **What it was for.** The project ran Qwen2.5-VL 7B and 32B through llama.cpp on the AMD iGPU (`review/vlm-server.sh`,
  `review-vlm-v1.py`) to review sim recordings (#56, closed).
- **Measured** (results/area-10-vlm-review.md:91-95, shelved at :139-151):

| Model | Time per frame | Quality |
|---|---|---|
| 7B on the iGPU | 3.71 s | recall 0.41 |
| 32B | 14.8 s | precision 0.24, false-positive rate on clean picks 0.96 |

- **Not in the loop, because:**
  - seconds of latency against a 13 s cycle;
  - no calibrated threshold;
  - 37 GB of the shared host's memory for the 32B;
  - a runtime the team would have to keep, with no measured gain over the detector and classifier.
- **Where it may earn a place offline,** only after it is scored against labelled real crops with the same harness:
  - triaging captured hard cases;
  - as a second opinion in label QA that flags lot-label disagreements for a person.

**Workflow a team of one to three can own:**
1. capture on decision (5.1);
2. one model manifest with hashes, checked at start-up (5.2);
3. one gate script (5.3);
4. a fortnightly label session of about 200 hard crops by one named person with a 10 % second check;
5. retrain locally, gate, deploy by manifest pointer, roll back by the previous pointer.

Segmentation (#31), several detectors and a VLM stack go beyond that budget until the base loop holds the criterion.

---------------------------------------------------------------------------------------------------------------------------

## 6. Viam or our own stack

**What the loop uses Viam for today: nothing on the loop's path.**
- **Motion.** Nothing in `cell/` selects `ViamArm`. Only `mirror-v2.py` and the `viam-*.py` probes construct one (ICD
  3.3).
- **Cameras.** The real frame source does not exist (ICD CAM-16), and every real capture so far is pyrealsense2 directly
  (`capture-v1.py`, `camera-check-v1.py`, `calib-table-v1.py`). Only `viam-realsense-v1.py` reads frames through Viam.
- **Vision.** A separate, stale detector (DET-08), with the second-frame bug (#84).
- **Data.** A timer capture that nothing downstream reads. None of the 67 files in `~/viam/data` is newer than
  2026-12-19.
- **Remote access.** None. There is no account (decision 16), the server binds to localhost with `-no-tls` and no auth.
  Remote access today is our own review page on the tailnet.

**What was built around it.**
- About 4,300 lines are Viam-specific: `cell/arm_viam.py` 633, `cell/arm_mirror_viam.py` 223, `viam/` 733 lines of code
  and 1,127 of JSON, root `viam-*.py` 1,473, `mirror-v2.py` 135, a test file 125.
- About 3.6 % of `cell/`'s 23,964 lines are Viam-specific. Everything else sits behind `cell/arm.py` and is path-neutral.
- Two modules are built from source:
  - the arm module v1.1.38 with Go, carrying an uncommitted patch in a dirty clone;
  - the RealSense module 0.23.0 in Viam's jammy conan container, whose cache is now 4.6 GB.
- viam-server 1.0.0 as an AppImage.

6.1 **[B] The Viam arm module clears controller faults on every read.**
- `checkReadyState` sends ClearError when the error bit is set (`~/viam/src/viam-ufactory-xarm/arm/comm.go:318-339`).
- `JointPositions` calls it first (`:1238`), and the module's own comment says read-only callers clear errors too
  (`:335-336`).
- The capture config's 1 Hz `JointPositions` collector (`viam/cell-local-capture.json:59`), or any status poll, would
  clear a real fault within a second. That defeats the "error left standing" policy (ICD ARM-13) even while the SDK drives
  the arm.
- docs/arm-day.md section G plans `viam/run.sh cell-local-real` with the arm stanza on the real controller.
- The module also set controller state the SDK path trusts, the TCP offset and load (results/area-6-hardware.md).
- **Observed today, not changed:** a viam-server on `cell-local-vision` has been running since 2026-12-20 15:07 (pids
  1674353 and 1674360), with the arm module attached to the Docker controller and two YOLO models on `"device": "0"`.
  `~/.cell-locks` holds no lock. CLAUDE.md requires the controller lock for anything that restarts viam-server or changes
  its config, and the GPU lock for GPU use.

6.2 **[B] The decided camera path is not the one in use, and #135 waits on it.**
- PLAN.md (Control path) says Viam "keeps cameras, vision and data". Every real capture uses pyrealsense2.
- Phase-2 Q2 leaves it open.
- It must be decided before bench day, because the frame contract (#135, #110) and the bench-day latency measurement (c2
  item 28) depend on it.

6.3 **[W] The Viam RealSense module cannot do what the open camera issues need.**
- It exposes depth exposure, gain and preset only (`~/viam/src/viam-camera-realsense/README.md`).
- It has no colour exposure or gain (#111) and no decimation, spatial, temporal or hole-filling filters (#147).
- Closing that is a C++ fork rebuilt in the conan container at every tag. pyrealsense2 has all of it in Python.

6.4 **[W] "A one-line backend change" overstates Viam for motion.**
- The claim is docs/sdk-vs-viam.md:75. Against it, ViamArm has:
  - no joint-space transit (ARM-02);
  - no arrival record (ARM-07);
  - a no-op `set_state`, so `stop_verified` cannot work (ARM-11);
  - no joint-path ceiling check (ARM-19);
  - module-owned recovery (VMO-07).
- Viam for motion would be a port plus a fork of the module's recovery code.

6.5 **[W] Two detectors.**
- The vision service loads `detector-v1`, the loop `phone-detector-v2`.
- The outside review asked for one authoritative inference path (docs/review-2026-12-19/viam-deployment-review.md, V2).
- Retiring the vision service is the cheapest fix, and it frees GPU memory held outside the lock.

6.6 **[W] The data manager does not meet the loop's data needs.**
- It captures on a timer, not at the moment of a look. It cannot attach a pick id, detections or model hashes.
- It writes Viam protobuf files.
- A per-pick recorder is needed under either option, so Viam data adds a second store, not a capability.

6.7 **[H] Version skew and pinning.**
- pyrealsense2 2.59.2 in `~/env_viam` is unpinned and absent from viam/VERSIONS.md. The module bundles librealsense 2.57.7,
  so two librealsense versions open the same cameras.
- The module links `go.viam.com/rdk v1.12.0` against a 1.0.0 server.
- The conan cache size in results/area-5-viam.md (1.9 GB) is stale (4.6 GB).

**The options for a team of one to three.**

| Option | What the team owns | Cost before arm day | What it buys |
|---|---|---|---|
| **A1** Viam for cameras and data, SDK for motion (today's decision) | viam-server, two from-source modules (Go toolchain plus a 4.6 GB conan cache), about 10 JSON configs, three venvs with viam-sdk, the sim drop-in module, **plus** its own recorder (6.6) and a C++ fork for colour exposure and filters (6.3) | About 8 to 11 engineer-days: #85 profile 1; a Viam frames adapter for #135 2; retire the vision service 0.5; the C++ fork 3 to 4; a rule and test that no arm stanza runs on the cell PC 0.5; the recorder 2 to 3 | Nothing the loop uses today |
| **A2** Viam for everything | A1 plus porting the ViamArm gaps (6.4), forking or disabling the module's self-recovery, getting past the 60 deg/s servo cap | A1 plus about 10 to 15 days, and arm-day measurements that do not exist | The motion planner (transits are joint-space by owner decision) and fleet tools (rejected, decision 16) |
| **B** Our own stack: pyrealsense2 + xArm SDK + our own recorder + Tailscale | One Python `RealSenseFrames` beside `RigFrames` (serial binding, alignment, capture time, fixed colour and depth exposure, filters, stale-frame refusal); the recorder (frames, detections, hashes, run JSON in the existing `data/real` layout); the review page | About 7 to 9 engineer-days: frames module 3 to 4 (it closes #135, #110, #111 and #147 together); recorder and pruning 2 to 3; a live status and camera page on the review server 1 to 2; freeze `viam/` 0.5 | One language and one toolchain. Data, models and retraining in our own files. Removes the only component that clears arm faults |

**Recommendation: B.**
- Most of its cost is work A1 needs anyway (the frame contract, the recorder).
- It removes the component that silently clears arm faults.
- It keeps data, models and retraining in our own code, which is the control the owner's framing values.
- Keep `ViamArm` and `cell/obstacles.py` in CI as a dormant planner option. Mark `viam/` an archived evaluation. Revisit
  only if #121 or #173 shows a transit must plan around an obstacle, and then compare Viam's planner with others rather than
  adopt it by default.
- **Migration cost the other way.** If the team later wants Viam back, the Viam-specific code stays in the repository and
  the arm interface is unchanged. The cost would be about the A1 column again, minus the recorder.

**Disagreements with earlier documents.**
- docs/sdk-vs-viam.md:62-64 ("Viam already earns its place on the camera side ... stays running") and the outside review's
  "keep the local Viam server as the camera interface" (viam-deployment-review.md, Recommendation) rest on demo runs.
  Nothing on the loop's path reads a Viam frame today.
- Decision 16's own reversal line ("nothing in the loop depends on it") supports B.

**Decide before arm day.**
- Q4: the frame path.
- Q5: whether viam-server may run on the cell PC during real runs. Recommended: not with an arm stanza, ever.
- Whether arm-day section G (mirror mode through Viam on the real arm) is dropped. Recommended: yes.

---------------------------------------------------------------------------------------------------------------------------

## 7. Topics not written down that bear on the finish line

| Topic | Where covered | Gap | Severity |
|---|---|---|---|
| Vacuum supply | Decision 14 (the xArm Vacuum Gripper); results/area-8-tools.md:251 (its pump and pressure bit driven by `set_vacuum_gripper`) | The FMEA's A5 ("Compressor off, hose kinked, generator fault") and L7 ("Compressor, hose") describe hardware the cell does not have. FMEA decision 2 / phase-2 Q16 offers a normally closed valve or a reservoir, which may not be options on a closed electric unit. Its power-loss behaviour is fixed by the product and must be measured | 7.1 [W] |
| Vacuum wear | `suction_leak` sim scenario; phase-2 c5 "Cup life ... none" | Nothing on the pump's filter (recycled phones are dusty), cup lip wear, leaks at the four plugged ports, pump duty over a shift, or an inspection interval. The self-test #105 is P2 | 7.2 [B] |
| Phone damage | Decision 8 ("safe from 20 mm, MuJoCo"); FMEA J1 (81.8 N press; 10 mm planned drop) | No limit for press force or drop height. Nothing on glass-on-glass scratching in stacks of 8. No statement of whether cosmetic damage matters (refurbishment grading or scrap) | 7.3 [B] |
| ESD | none | Not mentioned: no grounding of frame or pads, no cup material choice. Probably irrelevant for powered-off scrap; it should be stated | 7.4 [H] |
| The operator's view of a stop | ICD OPR-01 to 17: pause "does not exist" (OPR-14), acknowledge "does not exist" (OPR-16), restart "no state" (OPR-15) | Today the operator reads console text, clears the error in Studio and re-runs the script. No screen, no stack light, no written clearing procedure. #122 on hold; Q7, Q23, Q24 open | 7.5 [B] |
| Batch intake and output | Decision 7 (a loose pile); decision 30 (8 per pad, 24 per brand) | No batch size written anywhere. Who loads, how and how often is not written. Every pad fills at 144 phones, about 34 min at 14 s a phone. One brand at 40 % of the stream fills its 24 in about 60 phones. Each emptying needs a pause that does not exist (N4, #122) | 7.8 [B] |
| Spares | phase-2 c5 ("none") | No list: cups and plugs, a spare D405 and D455, USB-C cables, the F/T cable, a host image. Any single failure stops the cell for its lead time | 7.10 [W] |
| Calibration drift over a day | FMEA A7, D7, M3; camera-day 2b; #106 | The fiducial check is designed but not tested on hardware. Its in-shift recheck interval and the start-of-shift tolerance are unset (camera-day: "belongs to #142") | 7.6 [W] |
| Thermal and lighting drift | FMEA section 3 ("an hour of warm-up"; "a grey reference patch across an hour") | No warm-up procedure for the D455s or the arm before the first batch. The room is not described (windows, daylight). No light-level check during the shift | 7.7 [W] |
| Host and network failure | Arm on a second NIC (arm-day B); cameras on the PC's own ports (camera-day 3); ICD ARM-21/22 (no heartbeat, no reconnect) | No FMEA row for a host crash. ~/egpu-rebuild/README.md records the card's faults as a "data fabric sync flood (instant reboot, no logs)", contained only by the Gen2 cap. The real loop does not need the eGPU (detector 25 to 47 ms per frame on the CPU), but the code takes CUDA when present (`cell/brand.py:209`, `cell/detector_worker.py:73`) | 7.9 [B] |
| Power loss and UPS | FMEA L6 (the phone falling, Q16) | No UPS for host or controller; no restart procedure after power returns (it depends on OPR-15) | 7.11 [W] |
| Software deployment and configuration | ICD LOG-09; #140, #137 | 71 distinct environment switches in `cell/*.py` and `scenario-v1.py`, 62 in `scenario-v1.py` alone (grep of `os.environ` reads). `DEFAULT_STACK = "legacy"` while the cell is `stand` (a 64.6 mm height difference). No pinned commit or tag for the real path; 24 worktrees on the machine | 7.12 [B] |
| Operator safety | FMEA L3; decision 1 (Q18); #122 on hold | People at the table while it runs is unanswered. It gates pile loading and pad emptying mid-shift, so it bears on several batches a shift | 7.13 [B] |
| Upstream and downstream | Upstream strips cables (decision 32); downstream: nothing | Who takes full pads away, and where to | 7.14 [W] |

Notes on the rows:

7.1 **[W] The vacuum rows are written for the wrong hardware.** Correct A5 and L7 to the electric pump. Reframe Q16 as
"measure the gripper's behaviour on e-stop and power loss on arm day, then decide".

7.2 **[B] Nothing keeps the seal good across a shift.**
- A dusty filter or a worn lip lowers the margin gradually.
- The only detector would be a rising failure rate, and the loop does not track it (4.1).
- Needed:
  - the start-of-shift self-test (#105) raised for M3;
  - a per-batch grip-failure count with an alarm level;
  - a cup inspection interval.

7.3 **[B] The criterion needs a damage definition, and only the owner can say what damage costs.** If phones are
refurbished, a scratch is a loss; if they are shredded, only safety matters. That decides:
- the planned release drop (10 mm);
- the stack cap of 8 (glass on glass);
- the set-down force limit;
- whether the F/T guard is a safety backstop or a quality control.

7.5 **[B] Several batches per shift means several stops per shift.**
- Each today loses pad counts and needs a script re-run.
- Q7 (interim interface), Q23 and Q24 should be answered for M2, not left until after the first pick.

7.6 **[W] Write the drift tolerance and interval before bench day.** For example, at the start of shift and after every
batch, refuse at 10 mm, warn at 3 mm (`cell/fiducials.py` already has both numbers), so the fiducial repeatability
measurement (FMEA section 3) has something to pass.

7.7 **[W] Warm-up and light drift are unmeasured over a shift.** Add both to the bench-day list: the D455 depth offset
over the first 30 min, and the grey patch over the bench day.

7.8 **[B] Pad capacity, not the arm, sets the batch structure.**
- At 6 batches of 40, the operator empties pads at least every batch.
- That is a planned stop per batch that needs the pause protocol (#122) and the restart state (Q24).

7.9 **[B] The cell's real-time loop should not share a failure domain with the eGPU.**
- Rule for the shift test: the detector and classifier forced to the CPU, and no Isaac, training or VLM job on agent1
  while the cell runs; or a separate cell host.
- Isaac Sim campaigns and the live cell on one machine also compete for the GPU lock.

7.10 **[W] Order the consumable spares now.** Cups, plugs and cables have lead times, and a pilot day with one cup has no
margin.

7.11 **[W] A power cut ends the day.** Without a UPS and a restart procedure, a power cut mid-shift ends the day test.

7.12 **[B] The real path needs one cell profile.**
- A single file (tool stack, TCP, thresholds, model hashes, camera serials, pad layout) as the only source for the real
  runner, with environment switches refused there.
- Its hash goes into every batch manifest.
- Forgetting `STACK=stand` today is a 64.6 mm height error.

7.13 **[B] Q18 (people in the cell) decides whether pads can be emptied without stopping the arm.** It should be
answered for M2.

7.14 **[W] Full pads need a destination.** A pilot day produces about 240 sorted phones that someone must move.

---------------------------------------------------------------------------------------------------------------------------

## 8. How the work is run

8.1 **[B] The headline metric is wrong in several documents, and nobody noticed the loop falling 19 points.**
- `picks_ok` and the loop's own accounting ("places 32 and 33", results/area-10-baseline-recordings.md:107-108; truth
  there: 28 and 31 correct) are quoted where the correct-placement rate belongs. Places quoting them:
  - phase-2 plan a2;
  - results/area-11-edge-cases.md set E;
  - results/area-8-grippers-v3.md ("cup placed 78 of 102": 73 correct; "cup30 30/40": 29 correct).
- results/area-4-pile-heights.md's "on a pad (truth)" counts the reject area. On tall_pile20 it hides a gain of 7 correct;
  on high40 it hides a loss of 3.
- Rule proposed: every results row leads with **correct / N** from the scorer's truth, then unknown, wrong pad, reject and
  operator items, and the tree.

8.2 **[W] Variance discipline cuts both ways.**
- The spread on 40 phones is binomial (sd 2.8). Three seeds of 40 resolve differences of roughly 10 correct in 120, not
  5.
- Directional readings are still written from smaller gaps. For example, TOPNESS stays the default
  (`cell/perception.py:128`) after the old order won on every seed (results/area-11-edge-cases.md:160-163).
- Comparisons cross trees (1b63eb5 against 62a1eda; 69778c2 against 1b63eb5).
- The opposite error is worse: a real 19-point regression was closed as variance (1.3).
- Proposed:
  - a binomial confidence interval on correct / N beside every comparison;
  - same tree only;
  - an issue for the sim's own non-determinism, which has none.

8.3 **[W] Review volume has outrun measurement.**
- Since 2026-12-19 there are about twelve review or plan documents, about 4,700 lines: the plan review, the external review
  and hand-off, the FMEA, ICD v1 and v2, the capability review, the phase-2 plan and its review, two morning reports and the
  open-issue review.
- Several review the previous review.
- In the same three days the sim's correct-placement rate on dense piles fell from 93 to 74 % and no document reported it.
- Proposed:
  - no new review documents until PR #179 merges and the owner has answered the register (8.4);
  - a weekly one-page status with correct / N on high40 and heap_covered at the current tree as its first line.

8.4 **[W] Owner questions have no single register.**
- 29 in the phase-2 plan part d (Q1 answered, not marked), 11 in FMEA section 4, 7 in the ICD, 51 actions in PR #179, 4
  open cell-decisions, and 17 here.
- Proposed: phase-2 part d becomes the only register. This review's questions are merged into it rather than kept apart,
  and the other documents point to it.

8.5 **[W] The FMEA-first rule is not in CLAUDE.md, and the FMEA lacks the operations rows.**
- `grep -i fmea CLAUDE.md` is empty. Outside agents read CLAUDE.md through AGENTS.md and GEMINI.md, so they never see the
  rule.
- The map has rows for each loop stage but none for:
  - host, OS, eGPU or network loss;
  - configuration or version mismatch beyond the TCP;
  - consumable wear;
  - phone damage.
- A5 and L7 describe a compressor (7.1).

8.6 **[W] New loop behaviour lands without a placed-rate before/after.** The reject-area routing and the 18-pad layout
each changed what happens to a phone. Neither has a recorded before/after on correct / N with the same tree and seeds, and
together they cost about 19 points (1.3). The FMEA-first rule needs a measurement-after rule beside it.

8.7 **[H] Priorities live only in documents.**
- No label carries a priority.
- The P1 count is 20 in PR #179 and 33 in the plan.
- Only 8 issues carry `needs-owner`, while PR #179 lists nine more waiting on the owner.
- A `P1` label set by the plan would make the queue readable.

8.8 **[H] Done and duplicate items stay open.**
- Nine issues are proposed for close or merge: #22, #27, #29, #48, #54, #79, #90, #157, #158. All are still open.
- There are 24 worktrees and 8 local branches not merged into `fix/wrist-cam-tilt`. #7 is open.

8.9 **[H] Hand-off text is stale where outside agents read first.**
- CLAUDE.md "Next steps" still says "add the D435 and D405 cameras, swap in `uf850`".
- PLAN.md "Decisions needed from you" still asks D435 resolution and vacuum or fingers.
- PLAN.md's bench-day row is stale (cell-decisions 32 says so).

8.10 **[H] Machine hygiene.** A viam-server from 2026-12-20 is still running against the Docker controller with GPU
models loaded and no lock held (6.1). Long-lived processes outside the lock scripts should be listed in the morning report
and stopped by their owner.

What the owner should change, in one list:
1. Adopt section 1's numbers as the interim finish line.
2. Make correct / N the headline of every results row.
3. Put the sim's placed rate back above 93 % on dense piles before more campaigns.
4. Raise records (#140, #137) to the first gate.
5. Decide the frame path (pyrealsense2) and retire Viam from the cell PC.
6. Write the FMEA rule and its measurement-after twin into CLAUDE.md, with the operations rows.
7. Keep one register of owner questions.
8. Pause new review documents until the register is answered.

---------------------------------------------------------------------------------------------------------------------------

## 9. Questions for the owner, in the order they unblock work

Each question gives its options; the recommended answer is marked. They are meant to be merged into the phase-2 plan part
d (8.4). Where one overlaps a part d question, that is named.

1. **Adopt section 1.0's numbers as the interim pilot finish line**, without releasing #101?
   - (a) Yes, as interim. **Recommended.**
   - (b) Yes, with numbers the owner changes.
   - (c) No, wait for #101.
2. **What is a batch?**
   - (a) A loose pile of 40 mixed phones, pads emptied between batches. **Recommended.**
   - (b) A single-brand lot of 20 to 24 (arm-day I.3).
   - (c) A continuous feed with replenishment while running (needs Q18 (c)).
3. **Before more sim campaigns, restore the sim's correct-placement rate on high40 and heap_covered at the D455 tree to 93
   % or more, and reopen #158 as a regression?** The work: the unit-check false trips into the reject area, the direct-carry
   drops to the inner pads, the hover bug (phase-2 Q8).
   - (a) Yes, the first job of window N. **Recommended.**
   - (b) Accept today's rate.
   - (c) After the first real pick.
4. **Which path feeds the real loop its frames?** (phase-2 Q2)
   - (c) pyrealsense2 in the loop, Viam only as an archived option. **Recommended.**
   - (a) Viam frames.
   - (b) Viam frames and detections.
5. **May viam-server run on the cell PC during real runs?**
   - (a) Never with an arm stanza: retire the vision service and drop arm-day G's real mirror. **Recommended.**
   - (b) Only with the arm module patched not to clear errors.
   - (c) As today.
6. **Make records a first-pick gate?**
   - (a) Yes: #140 and #137 to P1, with the section 4 per-phone record, the batch manifest and an operator-entered count.
     **Recommended.**
   - (b) After the first pick, as the plan has it.
7. **Phone identity for the pilot?**
   - (a) `<batch>-<seq>` id plus the pick's frames. **Recommended.**
   - (b) A printed label or barcode per phone at intake.
   - (c) None.
8. **Cell host during a shift?**
   - (a) agent1 with the detector and classifier on the CPU and no GPU job while the cell runs. **Recommended** for the
     pilot.
   - (b) A separate cell host now.
   - (c) As today.
9. **One cell profile file as the only configuration source for the real runner, environment switches refused there?**
   - (a) Yes. **Recommended.**
   - (b) No.
10. **A bench-day step for the D405 on dark glossy, black-back and matte phones at 0.25 m, with pass marks** (valid
    fraction, height and tilt error), before arm day? It feeds phase-2 Q11.
    - (a) Yes. **Recommended.**
    - (b) Measure it on arm day.
11. **Pass bands for the bench-day measurements, written before bench day** (D455 σ within ±30 % of the model; detector
    mAP50 on real frames; holes inside phone faces)?
    - (a) Yes. **Recommended.**
    - (b) Record and judge after.
12. **Does cosmetic damage matter?**
    - (a) Yes (refurbishment): define a scratch and press limit, inspect 20 a day. **Recommended** until told otherwise.
    - (b) No (scrap): safety only.
13. **Retention of pilot images?**
    - (a) Colour per attempt 90 days, depth only for flagged picks for a year, screen crops access-limited, a nightly second
      copy. **Recommended.**
    - (b) Keep everything.
    - (c) Keep nothing beyond the run record.
14. **Order the consumable spares now** (DP-30 cups, plugs, USB-C cables, a spare D405)?
    - (a) Yes. **Recommended.**
    - (b) After arm day.
15. **Write into CLAUDE.md** the FMEA-first rule, a measurement-after rule (correct / N before and after, same tree,
    binomial interval), and the operations rows to add to the FMEA (host, configuration, consumables, damage; A5 and L7
    corrected)?
    - (a) Yes. **Recommended.**
    - (b) The FMEA rule only.
16. **Pause new review documents until PR #179 merges and the register is answered**, with a weekly one-page status led by
    correct / N?
    - (a) Yes. **Recommended.**
    - (b) No.
17. **VLM in the pilot?**
    - (a) Offline triage and label QA only, after scoring on real crops. **Recommended.**
    - (b) In the loop.
    - (c) Not at all.

---------------------------------------------------------------------------------------------------------------------------

## Hand-over

**Done.** A review of the whole project against the owner's "repeatable over a day" framing:
- a proposed acceptance criterion: 6 batches of 40 in a shift, at least 224 of 240 correct, 2 days, 12 or fewer operator
  items a day, 2 or fewer wrong pads, 15 % or less unknown, 15 s median cycle wall time, 25 min a batch;
- 76 findings: 28 [B], 37 [W], 11 [H];
- the Viam recommendation: our own stack;
- 17 owner questions.

**Numbers.**
- The sim's correct-placement rate on the current D455 tree: high40 89 of 120 (74.2 %), heap_covered 48 of 60 (80 %), all
  36 runs 448 of 618 (72.5 %).
- On a39abbe: 112 of 120 and 57 of 60.
- Run-to-run spread is binomial (sd 2.8 of 40).
- Telling 95 % from 90 % needs 179 to 239 phones.

**Not done.**
- No code was changed and no bisect was run.
- The unit-check trip rate before and after the reject area and the inner-pad drop cause are hypotheses from the records,
  not measured.
- Storage sizes are estimates with stated compression assumptions.
- Engineer-day costs in section 6 are estimates.

**Where the next step starts.** Owner question 1 (the criterion), then question 3: the sim placed-rate restoration. That is
CPU and GPU work in window N, judged by correct / N at the D455 tree.

## Sources

PLAN.md, PLAN-v2.md, docs/cell-decisions.md, docs/phase-2-plan-2026-12-21.md and its review, docs/fmea-review-2026-12-20.md,
docs/loop-capability-review-2026-12-21.md, docs/open-issues-review-2026-12-21.md (branch `open-issues-review`, PR #179,
unmerged), docs/icd-cell-v2.md, docs/arm-day.md, docs/camera-day.md, docs/frame-build-v4-2026-12-21.md, docs/sdk-vs-viam.md,
docs/review-2026-12-19/ (read only), RESULTS.md and results files cited inline, `results/scenarios/*.json` (recomputed), the
code cited inline, `~/viam/src` (read only), `runs/` and `data/real/` in the main checkout (listed, not changed), the open
issues (108, `gh issue list`, read only).
