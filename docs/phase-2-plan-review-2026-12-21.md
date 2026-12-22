# Blind critical review of the Phase 2 plan, and the verdict on each finding, 2026-12-21

> Correction 2026-12-22: "the gripper hides 82 to 97 % of the wrist patch" and "overlaps the D405 by 5 to 7 mm" are wrong (results/area-3-plate-correction.md); the wrist camera is now a D435.

The plan: docs/phase-2-plan-2026-12-21.md. The review ran on v1 (b8ec2d4, rebased as 4662c06). v2 folds in the confirmed
findings; its change log lists what changed.

## How the review was run

One reviewer (a subagent, Opus) got a fresh brief: the plan file, the repository, the same source list the plan names
(PLAN.md, PLAN-v2.md, cell-decisions, the FMEA with section R and section 4, the capability review, ICD v2, frame v4, camera-day,
arm-day, the morning report, RESULTS.md and the results files of 2026-12-19 to 21, the code, the Viam configs, CLAUDE.md, the
unmerged PR #179 file, the #168 and #167 results files, the open issues). It got none of the planner's reasoning or conclusions.
It was asked to find what the plan gets wrong, misses, sequences badly or cannot justify, with evidence per finding, ranked by
consequence, and to say what it checked and found correct. It worked read-only (82 tool calls, about 12 minutes); it edited
nothing, touched nothing on GitHub beyond reading, and ran nothing on the GPU, the cameras or the arm.

Each finding was then checked against the tree by the planner before anything was changed. **Verdicts: 19 confirmed, 1 confirmed
in part (18), 0 rejected; the 8 nits confirmed.** Two facts the review raised were new to the plan and changed it most: the
vacuum gripper hides 82 to 97 % of the wrist refine patch (finding 2), and PR #169 merged while the plan was being written
(finding 9).

## Verdicts

| # | Sev. | Finding (short) | Checked against | Verdict | What changed in v2 |
|---|---|---|---|---|---|
| 1 | major | Tags go on the table on frame day; nothing in c2 stops the detector reading them as phones; no c2 check of the detector on a real D455 frame | results/area-6-fiducials.md section 6 ("the unmasked sim detector (`phone-detector-v2`) reads them as phones"; 9 of 9 picks and 27 skipped against 13 and 8); PR #179 #171 row ("would hurt real runs from the first day the tags are on the table"); results/area-3-d455-cell.md hand-over (detector not retrained at 87 deg) | confirmed | #171 and #18 raised to P1; c2 items 10 and 30; a3 items 12 and 13 |
| 2 | major | The real vacuum gripper hides the wrist refine patch; the plan never says so | results/area-3-tool-stack.md (merged): "The vacuum gripper's body also hides most of the refiner's patch at the hover on both stacks (82 to 97 %): the wrist view through a vacuum5 is close to useless for the refine step. That is for #167 and the owner"; hand-over repeats it; #101 body: the error budget "Says whether the wrist camera is required"; cell-decisions 4 reversal | confirmed | a2, a1 cap. 5, box 4, the architecture's three facts, c5 slot, c6 risk, Q11, c2 item 35 |
| 3 | major | FMEA section 1's "before the first real pick" list applied unevenly (#119 raised, item 13 #126 and the G4 carry height, item 11 #24 not) | docs/fmea-review-2026-12-20.md section 1 items 11 and 13 | confirmed | #126 and the #114 remainder raised to P1 (c2 items 13, 14); conditional c2 item 18 for #24 if Q22 is (a) |
| 4 | major | Open owner decisions that gate the bench day or the first pick are missing: ICD decisions 2, 4, 5; cell-decisions 20, 19, 28, 23 | docs/icd-cell-v2.md section 5 (seven questions, "None of the seven questions above was answered"); cell-decisions 19, 20, 23, 28 ("Still open") | confirmed | Q4, Q5, Q6, Q7, Q14, Q20, Q27 added; ICD decision 5 moved from c5 into part d (c5 keeps only the HMI document's slot) |
| 5 | major | The lower ring decision is not raised before the frame is cut, although the tool stack changes its premise | results/area-3-tool-stack.md lower-ring rows (bare tool 17 mm clear centred, with the stack 48 mm past by the kinematic bound; "the reduced-mode TCP boundary is now the only thing keeping a jogged or mis-planned tool off the lower ring... For the owner (ICD ARM-18)"); its hand-over (clearance-v2: 34 mm inside centred, 16 mm past 50 mm off centre); frame v4 section 6 | confirmed | Q1 added; a1 cap. 10 carries the stack numbers; c2 item 22 |
| 6 | major | Window A leaves out arm-day steps before the first pick: I.1, the e-stop chain (J), the Ctrl-C stop (D), the hold-watch latency (FMEA section 3 M1, G1); J4 and B15 also not placed | docs/arm-day.md D, I.1, J; FMEA section 3 rows | confirmed | c2 items 32, 39, 42 added; J4 into item 37; B15 into item 27 |
| 7 | major | Q15 overstates set E ("best of any arm") and folds the TOPNESS default into a pre-scan question | results/area-11-edge-cases.md: TOPNESS=0 on 1b63eb5 105/136; set E reading "so this is not shown to be a camera effect" | confirmed | Q25 restated with the caveat and the 105/136 figure; Q26 (TOPNESS) added; box 5 cites both |
| 8 | major | c6's fallback for late D455s (run on the D405 and a spare D435) contradicts decision 32 | docs/cell-decisions.md decision 32 reversal ("the D435s are out of the plan, so the old fallback ... no longer applies") | confirmed | c6 says the D455 items slip; only #147 has an interim |
| 9 | minor | The plan is on a stale base: PR #169 merged at 16:01 UTC; what #168 still needs is not stated | `gh pr view 169`: MERGED 2026-12-21T16:01:50Z, 67fb79c; results/area-3-tool-stack.md hand-over (caliper height, -913 seed sweep, P11b) | confirmed | rebased onto 67fb79c; c2 item 1, a2, a3 item 8, Q12 rewritten |
| 10 | minor | #124's row points at "Q4" for the guards; the guards are the approach-speed question | the v1 question list | confirmed | now Q13 |
| 11 | minor | Part d preamble leaves FMEA decision 2 out of its list and cites "the brief" as a source | PR #179 section 1 item 7 | confirmed | preamble lists all eleven, cites PR #179 |
| 12 | minor | Stage changes against PR #179 not declared (#107, #110, #119); "when" codes disagree with c2 (#106, #85) | PR #179 section 5; the v1 c2 windows | confirmed | stage changes declared in a3 and a4; #106 F, #85 N; counts restated (17 issues) |
| 13 | minor | c2 contains P2 items (#106, #140, #149) | the plan's own P1 definition; camera-day 2b feeds #15's acceptance | confirmed | #106's survey half split out as P1 (item 23); #140 and #149 named "not a gate" |
| 14 | minor | Q4 (file the gaps) gates c2 work but is not in the gating list; its option (c) contradicts item 16 | CLAUDE.md "Work queue" (every piece of work starts from an issue) | confirmed | now Q9, in window N's list; option (c) says the items wait |
| 15 | minor | Purchases asked too late (answers only "before item 35") | lead times; the questions' own text | confirmed | c2 says Q16, Q17, Q18 (c), Q19 and Q20 are answered in window N |
| 16 | minor | Q6 misstates #146 (drops the 50 mm/s figure, the 20 mm and the set-down) | `gh issue view 146` body | confirmed | Q13 carries #146's own figures and options |
| 17 | minor | Q12 claims ICD decision 3 but offers only FMEA 8's options | docs/icd-cell-v2.md section 5 item 3 | confirmed | Q24 added with ICD 3's options; Q23 is FMEA 8 alone |
| 18 | minor | FMEA-row markings inconsistent: #138 has no row; the hover fix not marked; item 16 says "each behaviour has its row"; #130 marked two ways | docs/fmea-review-2026-12-20.md | **in part**: row **M8** ("Detector worker dies or times out", status open #81) does cover #138, so that part is wrong; the other three hold | c3 line 2 cites M8; the hover fix "row checked before the fix"; item 20 says it adds no behaviour; item 15 and item 36 cite F2, P4 consistently with the J row to find |
| 19 | minor | #101 scope: four of ten documents named; no slots for the commissioning and acceptance plan or the sim-to-real correlation plan; c4 item 4 makes the correlation plan's call | `gh issue view 101` body (ten documents) | confirmed | header lists all ten; c5 has a slot for each; c4 item 4 now only stops GPU time and leaves the evidence question to the held plan |
| 20 | minor | Cap. 8 called "absent (R2)" while R2's handling reads "partial" | FMEA section R, R2; the capability review ("unmapped (R2)") | confirmed | a1 says "unmapped before 2026-12-21; FMEA R2 handling partial" |
| n1 | nit | G2 misquotes arm-day E ("on the flange axis") | docs/arm-day.md E: "60 mm off the tool axis along the flange's x" | confirmed | quoted |
| n2 | nit | The working rule is a proposal, not in CLAUDE.md | `grep -i fmea CLAUDE.md` is empty | confirmed | conventions say so |
| n3 | nit | c3 line 8 assumes the real tool stack for #8's freeze | PR #179's #8 rewrite (cup30) | confirmed | conditional on Q12 |
| n4 | nit | c2 item 17 needs the GPU; item 11 cannot exercise the vacuum bit on the Docker controller | docs/arm-day.md E ("the simulator always answered -1") | confirmed | items 21 and 12 say so |
| n5 | nit | c6 claims a sizing that is not given | the v1 text | confirmed | removed |
| n6 | nit | c4 item 10 misquotes the guard decision | PLAN.md: "off until the bench day, turned on for the real arm once the F/T sensor is zeroed there" | confirmed | quoted from PLAN.md |
| n7 | nit | The udev step needs sudo, the owner's OK | CLAUDE.md working rules; cell-decisions 25 | confirmed | c2 item 24 needs "owner (the sudo step)" |
| n8 | nit | #122 waits on FMEA 8 as well as FMEA 1 | PR #179 #122 row | confirmed | c3 line 4 |

Also corrected in v2 while checking, not raised by the review: the Q1 premise now quotes decision 31 from the repository instead
of a note outside it; the FMEA row for c2 item 30 is B3 to B5 (detection), not D9 (the wrist detector); the cell-decisions 4
quote in part (b) is now verbatim.

## The review as returned

The reviewer's report follows unchanged, except that the headings were levelled to fit this file.

### Findings

#### Major

**1. The tags go on the table at frame day, but nothing in c2 stops the detector reading them as phones.**
- Plan: c2 item 19 ("The 23 tags printed at 100 %, stuck and surveyed…", window F). #171 is P2 / N and is not in c2. Box 4 lists "#171" only as a gap.
- Evidence:
  - results/area-6-fiducials.md:236-243. The owner's decision is "keep all 23 tags, mask them, train with tags in view". The sim mask "does not make the loop with the tags in view equal to the control" (9 of 9 picks and 27 skipped, against 13 and 8). "The unmasked sim detector (`phone-detector-v2`) reads them as phones." A box-level mask "needs an FMEA row first".
  - PR #179, #171 row: "would hurt real runs from the first day the tags are on the table".
  - Related gap: the detector has not been retrained at the 87° D455 framing (results/area-3-d455-cell.md:195). How the 1280x800 colour frame reaches it is open (cell-decisions 20). No c2 item checks the detector on a real D455 frame (#18 is P2).
- Correction:
  - Raise the #171 mask half to P1, with its FMEA row first, or make the retrain at 87° a P1.
  - Add a window B item: the detector run on real D455 frames with the tags in view (#18), before item 35.

**2. The real vacuum gripper hides the wrist camera's refine patch, and the plan never says so.**
- Plan: the a2 tool-stack row (line 102) and c2 item 1 mention only the 5 to 7 mm D405 fit.
- Evidence:
  - `git show origin/issue-168-tool-stack:results/area-3-tool-stack.md` lines 112-113: "The vacuum gripper's body also hides most of the refiner's patch at the hover on both stacks (82 to 97 %): the wrist view through a vacuum5 is close to useless for the refine step. That is for #167 and the owner." The table at lines 153-156 shows vacuum5 on the stand at 81.7 % of the patch covered.
  - cell-decisions 4: the wrist is what gives height, tilt and the covered check.
  - arm-day I.2 expects the wrist handlers to fire on the first picks.
  - #101's error budget is the held document that "says whether the wrist camera is required".
- Correction:
  - Add this to a2 and c6.
  - Add an owner question (D405 mount or orientation, or which perception the first picks rely on with the real tool).
  - Name the #101 error-budget slot in c5.

**3. FMEA section 1's "before the first real pick" list is applied unevenly.**
- Plan: a3 item 6 raises #119 to P1 because "FMEA section 1 item 6 lists it before the first real pick".
- Evidence:
  - The same list (docs/fmea-review-2026-12-20.md:52-92) also has item 13 (lines 87-92: the blind in-pick retry, #126, and carry height over stacks plus the hang, G4, which is the #114 remainder). Both stay P2 and are not in c2.
  - It also has item 11 (lines 79-86: pad reality, #24). That appears only as Q14, with no conditional c2 slot. Q5 does get one (item 14, #118).
- Correction: either raise #126 and the #114 G4 remainder to P1 and put them in window N, or state why they are exempt. Add "14b: if Q14 is (a), #24 and the D455 branch of `cell/pad_height.py`".

**4. Open owner decisions that gate the bench day or the first pick are missing from part d.**
- Plan: part d (18 questions). In c5, "The operator interface for the first runs | HMI specification | ICD decision 5 (interim only)". c2 item 24 says "decision 20 (still open)".
- Evidence:
  - ICD v2 section 5 (docs/icd-cell-v2.md:459-473) lists three questions the plan never asks:
    - Decision 2, the station camera: "CAM-13..15 are undefined until it is chosen". It gates arm-day H and I.3.
    - Decision 4, how the guard reads the F/T sensor (polling port 502, a reader thread on port 30000, or the controller's own F/T collision detection). It gates c2 items 13 and 33.
    - Decision 5, the operator interface for bench week and the first runs. The ICD says "this is only the interim interface", explicitly not the #101 HMI document, so filing it as a #101 slot is wrong.
  - cell-decisions.md:236 (decision 20): "The owner says: the mode, how many USB controllers the PC has free, and how the 1280 x 800 frame is handled". This is needed at the bench day.
  - arm-day "Who and what the owner must provide" asks for PLAN-v2 questions 2 (unknown-bin size, cell-decisions 23) and 3 (frame rate) before the acceptance tests.
  - Also open and needed before the frame and bench days: decision 19 (table finish, line 219) and decision 28 (cover sheet, line 331).
- Correction: add these questions, and move ICD decision 5 from c5 into part d.

**5. A frame-day decision that cannot be undone after cutting is not raised.**
- Plan: Q2 is the only question placed before frame day. a1 cap 10 cites area-7-frame-v4's "tip 18 mm inside the lower ring rail".
- Evidence:
  - area-3-tool-stack.md (the "lower ring rail" rows near line 85 and lines 123-126): with the F/T sensor and plate the cup tip goes 48 mm past the rail with the arm centred, and the vacuum gripper on the stand 24 mm past at 50 mm off centre. "The reduced-mode TCP boundary is now the only thing keeping a jogged or mis-planned tool off the lower ring… For the owner (ICD ARM-18)."
  - docs/frame-build-v4-2026-12-21.md section 6 lists raising the lower ring (17 in drop, 54 mm clear) as "not chosen; the TCP boundary covers it". That was decided before the tool-stack numbers existed.
- Correction: update a1 with the stand numbers. Ask the owner before the frame is cut whether the lower-ring position stands.

**6. Window A leaves out arm-day steps that come before the first pick.**
- Plan: window A (items 27-35) is defined as "before arm-day I.2". Box 16 itself lists "e-stop chain tested" as something the real cell needs.
- Evidence, from docs/arm-day.md:
  - I.1 (reach and slow moves to every pad, the station hover and park) is the first acceptance test, before I.2.
  - J, line 376: "the e-stop chain tested".
  - D, line 189: "A software stop in every script that moves the arm: Ctrl-C handler calling emergency_stop()".
  - FMEA section 3 also has arm-day measurements c2 does not include: M1/G1 (hold-watch latency on the real arm; item 11 is only the CPU wiring), J4 (release behaviour) and B15 (depth-to-colour alignment).
- Correction: add I.1, the e-stop chain test, the Ctrl-C stop check and the M1/G1 latency measurement to window A; put J4 with bench B (item 32).

**7. Q15 overstates set E and mixes in the TOPNESS question.**
- Plan, Q15: "set E… gave high40 103/136, the best of any arm".
- Evidence:
  - results/area-11-edge-cases.md:150: TOPNESS=0 on 1b63eb5, same budget, gave 105/136. Line 734: a39abbe pre-scan off gave 121/130 (at 1380 s).
  - Line 891: the set E gap is seed 103, "so this is not shown to be a camera effect". The "most picks ok of any arm" sentence there compares only against the pre-scan arms run on a different tree.
  - Box 5 (line 307) cites "owner Q15" for the TOPNESS default ("cost 14 picks ok"), but Q15 asks only about the pre-scan. PR #179 rescopes #35 to "the pre-scan and TOPNESS arms". No question asks about the TOPNESS default.
- Correction: restate Q15 with the caveat and the 105/136 figure, and add a TOPNESS default question.

**8. The c6 fallback for late D455s contradicts decision 32.**
- Plan, c6: "Items 21 to 26 then run on the D405 and a spare D435… (#147's note; decision 32's reversal paragraph…)".
- Evidence: docs/cell-decisions.md:409-410 says "the D435s are out of the plan, so the old fallback of checking the range-squared half with them no longer applies". Only #147's PR #179 row has a D435 interim, and that is for post-processing only.
- Correction: say that items 21, 23, 24 (D455 half), 25 and 26 slip with the D455 delivery, and only #147 can run in the interim.

#### Minor

**9. The plan is written on a stale base.**
- PR #169 merged at 2026-12-21 16:01 UTC (`gh pr view 169`: MERGED; origin/fix/wrist-cam-tilt is now 67fb79c, and it also carries ICD change-log 12).
- The plan still calls it "draft PR #169" (lines 29, 102), "Merge the tool stack" (c2 item 1, "Needs: gpu (its before/after runs)"; those runs are done), and Q16 says "after PR #169 merges".
- What #168 still needs (area-3-tool-stack hand-over, about line 296): the F/T height by caliper, a seed sweep for the -913 rate before anyone flips the default, and the owner's call on the drafted FMEA row P11b. Q16 mentions none of these.
- Rebase onto fix/wrist-cam-tilt, as CLAUDE.md requires.

**10. Wrong cross-reference.** The a4 #124 row says "Falls back to P2 if the owner keeps the guards off… (decision list Q4)". Q4 is about filing the gaps; the guards are Q6(c).

**11. The part d preamble.**
- It lists FMEA decisions "5, 6, 9 and 11" as the ones not among the unanswered five. It leaves out 2, which is then asked as Q7.
- "The brief" is not a source. The source is PR #179 section 1 item 7 ("1, 3, 4, 8 and 10 are still unanswered; only 7 is answered").

**12. Stage changes against PR #179 that are not declared, and "when" codes that disagree with c2.**
- Stage changes: #107 arm→N, #110 bench→N, #119 arm→N. The count says "two stage or reading" and covers only #68 and #66.
- a4 "when" against the c2 window: #106 is B in a4 but item 19 is F; #85 is B but item 9 is N.

**13. c2 contains P2 items.** Items 19 (#106), 16 (#140) and 20 (#149) are listed as "must be true before the first real pick", which contradicts the plan's own P1 definition. #106's survey half feeds item 25's tag cross-check (camera-day 2b), so split it out as P1. Otherwise mark these items as not gates.

**14. Q4 gates c2 work but is not in the gating list.**
- CLAUDE.md "Work queue": every piece of work starts from a GitHub issue. Q4 is missing from the "answered before item 35" list, yet G1 and G2 (items 15-16) need issues to start.
- Q4(c), "runner written when arm day is dated", contradicts item 16 being a must-have.
- Items 17, 27 and 34 are also marked "no issue".

**15. Purchases are asked too late.** Q7(c), Q8(c), Q10(c) and Q11(b) are purchases, but the c2 note only requires answers "before item 35". With lead times they need answers in window N.

**16. Q6 misstates #146.** The issue asks whether the last `blend_slow_mm` (20 mm) of both the pick descent and the set-down should run at 50 mm/s (UFACTORY's speed) or less, against 80 mm/s with compliance and reduced mode, at a cost of about 0.15 s per descent. Q6(b), "a lower speed the owner names", drops the concrete figure and the set-down.

**17. Q12 does not offer ICD decision 3's options.** Q12 claims to include ICD decision 3, but its options are FMEA 8's. ICD 3's options (a state file confirmed at start; cam2 re-measuring the pads at start) are missing.

**18. FMEA-row markings are inconsistent.**
- c3 line 2 adds #138 (a worker timeout, which is new stop behaviour) with no row cited and no "needs its FMEA row first"; the FMEA has no row on the worker.
- Q3(a)'s hover fix changes how the descent gate behaves, and no row is noted.
- c2 item 16 says "each behaviour has its row above", but items 4, 5, 6, 12 and 13 are marked as lacking rows.
- Item 12 says #130 "needs its FMEA row first", while item 31 cites F2 and P4 for the same issue.

**19. #101 scope.**
- Line 5 names 4 of the 10 held documents.
- c5 has no slot for the "commissioning and acceptance plan" or the "sim-to-real correlation plan" (#101 body).
- c4 item 4 ("a number from the old geometry is not evidence for the cell") makes exactly the call the held correlation plan exists to make ("when a sim result stops counting as evidence").
- Correction: reference those slots instead.

**20. Cap 8 is called "absent (R2)".** FMEA R2's handling column reads "partial: cup face centre and tilt (#21), seam shift; jaws one grasp", and box 6 lists that cup logic.

#### Nits
- G2 says "the D405 at 60 mm on the flange axis". arm-day E says "60 mm off the tool axis along the flange's x".
- The working rule is cited as "fmea-review section 5". That section is a proposal, and CLAUDE.md does not contain the rule (grep is empty).
- c3 line 8 ("freeze… real tool stack") assumes Q16(a); PR #179's rewrite of #8 says cup30. Mark it conditional.
- c2 item 17's Needs should include gpu (rehearsing F and I needs Isaac frames). Item 11 cannot exercise the vacuum bit on the Docker controller, which always answers -1.
- c6 says "Window N is sized to finish before the frame", but no sizing is given.
- c4 item 10: the owner said the guards stay off "until the bench day", not "off in the sim".
- c2 item 21 needs the udev sudo step (camera-day step 4, cell-decisions 25), which requires the owner's OK under CLAUDE.md. "owner" is not flagged.
- c3 line 4: #122 also waits on FMEA decision 8 (Q12), not only Q10.

### Checked and correct
- **All counts:** 110 issues, matching the live `gh issue list`. Verdicts 59/36/4/4/1/6, P1 28 / P2 47 / P3 35, the 20 P1s of PR #179 plus 8 raised, 12 disagreements, 4 gaps, 35 c2 items, 15 c3 lines, 10 c4 lines, 18 questions.
- **The a4 table against PR #179 section 5, cell by cell:** every capability, verdict, target and #179 priority matches. The bold P1s in a1 equal the P1 set in a4. Every P1 issue appears in c2.
- **a2 numbers against the sources:** set E, TOPNESS, set A and the #158 bisect (edge-cases); 27 drops with 23 to the three inner pads (regression-158); pile-heights 1.072 m and 48 mm; fiducials 0.3 to 0.8 mm and 10.6 mm; frame-v4 1.079/1.097 m and 204/6; #23 21/28 against 23/27; #167 30/40, 1/40, 4/40, 38 %/33 %, 4 of 12 descent-gate closures; tool stack 61.6 / 126.5 / 64.6 / 51.5 / 83.9 mm, 18.6 / 50.1 mm and 5 to 7 mm.
- **Code citations:** real-v1.py:151-153, perception_detector.py:722 `RigFrames`, sorting.py:994/1256/1309, `slow` (80, 1000), `TCP_LIMITS_850_MM`, -918/-920, fiducials 3/10 mm and `plate_mask`, `PadHeightEstimator` with the 2 mm fallback, the Viam configs (D435 serials, blank wrist serial, detector-v1) against `phone-detector-v2`.
- **The G1 and G2 claims hold:** sort-v5 and scenario-v1 build SimArm only; the mirror scripts use GroundTruthPerception; arm-day E, I.1 and I.3 are stale as stated.
- **FMEA section 4 decisions 1, 2, 3, 4, 6, 8 and 10 map correctly** to Q10, Q7, Q5, Q8, Q14, Q12 and Q18 with matching options. ICD decisions 1, 6 and 7 map to Q8, Q11 and Q9.
- The c2 dependency order within windows N, F and B is sound, and nothing in window B needs the arm or the gripper.
- The plan writes no #101 document and changes only one file (git show --stat).

(The question and item numbers in the review are v1's. In v2 the questions are renumbered Q1 to Q29 and the c2 items 1 to 42.)
