# Plan review, 2026-12-19

A critical review of PLAN.md and PLAN-v2.md against what is built and measured. This
file proposes; the owner decides. Sources: PLAN.md, PLAN-v2.md, RESULTS.md, every
`results/*.md`, `docs/*.md`, the cloud READMEs, 380 commits since 2026-12-17 (43 on
12-17, 236 on 12-18, 100 on 12-19), and the seven live worktrees.

## Summary in five lines

1. None of PLAN-v2's five "next session" steps happened. All five were camera steps. The cameras are on agent1 and none of them has seen a phone yet.
2. Three owner decisions from today exist only in an unmerged worktree: the reject area, three pads per brand, and stack cap 8. They are not in PLAN.md.
3. The quad at 1.2 m breaks the frame's 1.50 m camera rule. The arm's tool tip reaches 1.414 m. The ceiling check that should gate the decision sits uncommitted in `area-3-quad-low`.
4. The 5060 Ti draws 25 to 27 W of its 180 W at 66 to 78 % "utilisation" and a 1492 MHz SM clock (sampled 18:20 today, with a scenario running). Local runs are bound by latency, not by GPU compute. The case for the 5090 in area-9 rests on the utilisation counter, which overstates the load.
5. The sim's optimistic assumptions have none of their inputs measured: depth noise, cup seal, and settling physics. Two of those three can be measured this week without the arm or the frame.

---

## 1. Status by area

Key: **done** = measured in sim, with the file and headline number. **wip** = branch, and what is missing. **not started**.

| Area | Status | Evidence / what is missing |
|---|---|---|
| 1 Brands | done in sim: steps 1 to 4 and 6. Step 5 (real crops) not started | `area-1-brands.md`: classify-v2 is 1.000 confident on held-out sim backs and gives a brand to 0 of 140 screens. Loop 5 x 10: 48/50 picks, 0 wrong pads, 13.7 s. The station takes unknowns from 4/9 to 0/9 |
| 2 Data | tools done; real data not started | Noise model in the writer; station views at 6100 img/h; `label-v1.py` with IoU 0.85 mean against sim truth. `realism-v1` and the 300 real images are not done |
| 3 Perception | done: steps 1 to 3 and 5. wip: triggered pre-scan, quad-low | `area-3-perception.md`: 10/10 at RealSense noise, 23/24 bench. View fusion v1/v2 and pad-height merged. `area-3-prescan-adaptive`: 3 commits, results file still says `RUNS_PLACEHOLDER`, runs queued. `area-3-quad-low`: 99 lines plus `cell/link_watch.py`, **uncommitted** |
| 4 Motion | done: steps 1 to 4, set-down fault, drop recovery. wip: force set-down, tilt pick | Speed sweep 112/112. Blended approach takes the cycle from 12.1 to 10.1 s. Set-down 32/32 after the fix. Force: 7 commits, with the guarded-vs-old runs on the GPU now. Tilt: 3 commits (tilt stats, pose model, reach map), with no loop change yet |
| 5 Viam | done: steps 1, 3 to 7. Step 2 partial | Planned loop 8/8 at 40 deg/s, 4/9 at 60 (C60). Real D435 frames come through Viam in 16 ms. The detector has not been run on a real frame |
| 6 Hardware | scripts done; **stage 1 not run** | `calib-table-v1` sim 0.99 / 1.39 mm. Three cameras sit on a boom over the floor, one reporting a 44 deg tilt. There is no `results/area-6-cameras.md` |
| 7 Cell | layout done; frame as built not started | `area-7-layout.md`: pile under cam1, pads under cam2, 8/8 at 11.9 s. The 18-pad layout is unmerged |
| 8 Tools | done in sim | `area-8-tools.md`: DP-30 single cup 24/24 at 11.8 to 12.0 s; G2 24/25; Bio 24/24. Seal margin is 12x on pull. No real-tool number |
| 9 Machine | done; one leak open | libxml2 fixed in user space, PCIe Gen2 explained. The GPU leak (110 MiB per capture) is diagnosed in an unmerged worktree, not fixed. `check-isaac-v1` is not done |
| 10 Hygiene | done | Results split, `check.sh`, FIFO locks. 48 merged branches; 6 unmerged |
| 11 Edge cases | done for one campaign; follow-ons unmerged | 21 scenarios, 58 runs, 279 wall-min, 12 fixes. Reject/18-pad/drop-watch: 11 commits plus uncommitted logs in `worktree-agent-a21ddf6...` |
| Cloud lane | scripts done; first VM live; no result | DO lane: dry-run only, $0. HS lane: an A6000 at $0.50/h, up since about 18:03. Bootstrap ended "controller SDK check failed"; smoke is running |

PLAN-v2's "first steps for the next session" (level cameras, print the board, live
table calibration, textures, first real pile frames): **0 of 5 done.** The session ran
the overnight sim campaign, view fusion, pad height and two cloud lanes instead.

PLAN-v2's four-week outline: the week 1 to 3 sim items are done in three days. The
week 4 "pre-hardware baseline" has not run; the code keeps moving under it.

---

## 2. What changed since 2026-12-18, and on what evidence

Strength: **strong** = several seeds or a direct measurement. **medium** = one scenario
family, or a model with stated limits. **weak** = one run, or rests on an unmeasured model.

| Decision (12-19) | Driving measurement | Strength | Caveat |
|---|---|---|---|
| Quad of D435s at 1.2 m | view-fusion-v2, 6 scenes: P@5 0.62 at 1.64 m becomes 0.85; table coverage 0.999; 0.0 mm merge spread | medium | Pixel-independent noise model. No calibration error. **Not checked against the arm envelope or the 1.50 m frame rule** |
| OAK-D Pro if OAK is used | docs/camera-options; noise profile = the D435 model scaled by baseline | weak | No OAK has been measured. The file itself says to measure one before relying on it |
| Triggered wrist pre-scan | Every-round pre-scan: high40 placed 37 → 39, covered skips 30 → 19; 7.5 s a round | weak | One seed per scenario. Run-to-run spread is 7 vs 32 covered skips from the same code |
| Cloud GPU lane | high40 ran out of GPU memory locally; "card 75 % busy" | weak | The out-of-memory is a leak (110 MiB per capture), not a capacity limit. The card draws 25 W |
| Camera stack heights + F/T backstop + 10 mm drop | high40 replay: phones pressed into stacks. pad-height-v1: top p99 8.2 mm at 1.64 m; 10 mm gap met the stack early 0 of 3588 times (dead reckoning 1.67 %) | medium | Sim noise model, rigid phones. The F/T sensor is out of stock (list $3,500, 600 g, 0.4 N, 200 Hz) |
| Last-item nudge for on-edge phones | on_edge: 11/11 sorted, 1 left for the operator | weak, low stakes | Rule only; not built |
| Tilt-aware pick, tool angled to the face | high30 replay (iPhone 6 at 19 deg dropped 71 mm off the pad). tilt-stats-v1: carried picks ≥ 10 deg fail or drop 18/48 (37.5 %) against 25/182 (13.7 %) below; ≥ 10 deg is 20.9 % of carried picks | medium on the symptom, weak on the cause | The sim cup seals at up to 40 deg coaxial tilt. So these failures come from carry and set-down, not the seal. The real cup's limit is the missing input |
| Transits joint-space; SDK first, Viam for cameras | docs/sdk-vs-viam.md; speed sweep 112/112 | strong for sim | Both are re-measured on the real controller anyway |
| Reject area, 3 pads per brand, cap 8 (**unmerged**) | sixty: cap 12 toppled stacks (9 strays, 19 operator items); cap 8, one pad: 23 to the operator | medium | One seed each. Topple physics on rigid boxes |

---

## 3. Critical review

### 3.1 Drift from the goal

- The goal is a working cell. The cameras arrived on 12-18. Since then 100 commits have landed and none of them touched a real phone.
- The plan said "real photos before arm bring-up". The work since then has been sim features: drop watch, 18 pads, triggered pre-scan, two cloud vendors.
- PLAN-v2 put real crops (area 1 step 5) as "the number that decides whether the sim data earned its keep". It has not started.
- Decisions are now taken on sim evidence that the first real frame could overturn: the quad, OAK, pre-scan thresholds, pad-height gaps.

### 3.2 Built but unvalidated (sim only, untested on any real input)

| Item | What would validate it |
|---|---|
| Depth noise model, sigma = 0.5 mm + 0.004 z² plus a synthetic ripple | 30 frames of a flat board and real phones from the boom D435s |
| Brand classifier (sim backs 1.000) | One presorted lot, 12 arrangements |
| Pre-scan trigger thresholds (8, 15, 10 mm) | Derived from the synthetic ripple; re-derive from real frame pairs |
| Pad-height release gap (10 / 15 mm) | Real stacks under a D435 |
| Cup seal, tools table 24/24 | DP-30 on real backs, bumps, cases, at tilt |
| F/T guarded stop (sim stops within 0.3 mm) | Real stop latency; real 200 Hz noise; the sensor is not bought |
| Cycle times: 6.9 s sim-only, 11.9 to 13.7 s mirror | Real 850 |
| Calibration (0.4 mm sim) | The live table calibration, which is ready to run |

### 3.3 Where the sim is known to be optimistic

| Assumption | Sim | Reality risk |
|---|---|---|
| Depth noise | Per-pixel independent plus one ripple term; datasheet-shaped | Dark glass gives holes and flying pixels. Correlated noise blunts the quad's gain. View-fusion-v2 itself says the 87 vs 69 deg question is unsettled for this reason |
| Cup seal | Seals at up to 40 deg coaxial tilt; 40 N / 20 N placeholders | Owner: the 850's cup is small, with little flex. Camera bumps, cases, cracks |
| Pile physics | Loop pile tilt median 0.3 deg, p90 10.4, max 25. Rigid boxes | MuJoCo median 3.4, p90 11.3, max 52. Real phones have cases and cables |
| Arm | Isaac drives with friction 0 and effort 1000; Docker controller with idealised execution | Stop latency, payload limits, C60 on a loaded arm |
| Perception truth | Hang and wrong-phone checks read the stage in places | They need the wrist or the station on hardware |
| GPU throughput | "75 % busy" taken as saturation | 25 to 27 W of 180 W, SM 1492 MHz. The runs are latency-bound, so a second job may scale almost linearly. Unmeasured |

### 3.4 Over-engineered for a cell that does not exist

- Drop handling now has injection, a carry check, a serpentine clean-up, a per-step hold watch, a drop locator and predicted-spot scanning. The real drop rate is unknown; the sim injects 1 in 10.
- The triggered pre-scan has seven thresholds, each tuned to a noise model nobody has measured.
- There are two cloud vendors (DO, HS), plus shared scripts and a capacity poller. The lane has produced no result yet.
- The demo station is dressed as an SLR camera with a pop-up flash (5 commits). This carries no engineering information.
- The 18-pad layout and its fill-in-order accounting are built before the table finish, the pad material or the frame exist.
- Viam live obstacles and the planner speed caps were measured on the Docker simulator. The file itself says they are to be re-measured on the real controller.
- 659 tests is good hygiene. It also raises the cost of every merge while five branches wait.

### 3.5 Under-invested

| Measurement | Needs | Revalues |
|---|---|---|
| Real D435 noise: sigma(z), correlation length, holes on dark glass, at 1.2 and 1.5 m | The boom (already up), a board, 10 phones. **No frame, no arm** | View fusion, quad, pad height, pre-scan thresholds, OAK choice |
| Real DP-30 seal vs tilt (0 to 30 deg) and surface | The vacuum gripper on a bench supply (if it can run off the arm) | Tilt-pick policy, tools table, the 40 deg sim limit |
| Brand classifier on real crops | One presorted lot under the boom | All of area 1 and area 2 |
| Real pile tilt distribution | A dump of 20 phones under the D405 | Tilt share (20.9 % ≥ 10 deg in sim), covered skips |
| 850 stop latency, guarded descent | The arm | F/T backstop. At 150 mm/s every 10 ms costs 1.5 mm; the 2-sample trip at 200 Hz is 10 ms before any controller latency |

### 3.6 Work at risk of being lost

| Worktree | Holds | Risk |
|---|---|---|
| `worktree-agent-a21ddf6...` | Reject area, 3 pads per brand, cap 8, drop watch: 11 commits, 635 tests. The owner's decision rows exist only in its PLAN.md | Its uncommitted edits to `cell/locks.py` and `with-*-lock.sh` predate main's FIFO locks (conflict) |
| `worktree-agent-a8d35d4...` | Leak diagnosis: about 110 MiB per capture, 64 MiB allocator steps; `cell.memwatch`. Workaround found: render products left running stay flat at 2.6 GB, at 2.5x the wall time | 5 commits plus uncommitted experiment edits |
| `area-3-quad-low` | `cell/link_watch.py`, a ceiling check on transits | **Nothing committed** |
| `area-3-prescan-adaptive` | Triggered pre-scan, 25 tests | Results file is placeholders; runs queued |
| `worktree-agent-abd5816...` | 1 commit, a merge only | Low |

### 3.7 Cost

- GPU time is not logged per run. Known figures:
  - area-11: 58 runs, 279 wall-min (4.6 h);
  - view-fusion-v2: 3.7 min of hold for 24 cameras on 6 scenes;
  - station data: 3 x 10 min.
  - Estimate for 12-17 to 12-19: 15 to 25 GPU-hours.
- Cloud dollars:
  - DO: $0.
  - HS: about $0.50/h since 18:03 (a few dollars by tonight). The README suggests $25 prepaid.
  - Findings from the cloud so far: 0.
- Per finding:
  - view-fusion-v2 changed the camera decision for 4 GPU-min. Best value so far.
  - The campaign produced 12 fixes in 4.6 h, about 23 GPU-min per fix.
  - The single-seed A/B runs produced no conclusion at any cost.
- The scarce resources are owner attention and merge capacity, not GPU or dollars.

### 3.8 The three findings that most changed decisions

1. **Set-down fault = a tilted phone's low corner, not the wrist singularity.** It went from 2/32 failing to 32/32. This led to the sag-aware carry height and, via the high30/high40 replays, to tilt-aware picking and the contact policy.
2. **Camera height beats camera count** (view-fusion-v2). A quad at 1.64 m adds no detail (P@5 0.59). Lowering to 1.2 m gives 0.85. This drove the quad decision.
3. **Stacks topple at cap 12** (sixty: 9 strays, 19 operator items). This drove cap 8 and three pads per brand, both still unmerged.

Runner-up: the under-view station took unknowns from 4/9 to 0/9 at 1.6 s per phone.

### 3.9 The three runs that taught least

1. **Single-seed pick-order A/B** (TOPNESS 0/1, heap_covered, high40). The same code gave 7 and 32 covered skips. No conclusion, and the queue time was spent.
2. **Modelled OAK-D Pro sets.** The profile is the D435 model scaled by baseline, so the result restates the assumption.
3. **Viam 60 deg/s cap and direct mode on the Docker simulator.** Its 5 s servo-enable timeout and C60 behaviour are simulator-specific, and the file says all of it is to be re-measured on the real controller.

---

## 4. Proposed plan update (PLAN-v3 outline, two weeks)

The hinge is the **first bench day**: the cameras already on agent1, a table or board,
real phones, and the vacuum gripper if it can be powered without the arm. It does not
need the frame or the arm. Target: within 5 days.

Key: **[D]** = owner decision needed. **[—]** = none. "After X" = dependency.

### 4.1 Days 1 to 2: close out and merge (no new features)

| # | Item | Recommendation | Mark |
|---|---|---|---|
| 1 | `area-3-quad-low` | Commit now as WIP. Run the ceiling check over one high40 sort. It gates the quad | [—] |
| 2 | Reject / 18 pads / cap 8 (`a21ddf6`) | **Salvage-merge.** First copy its three decision rows into PLAN.md (owner confirms). Drop its uncommitted lock-script edits; main's FIFO locks win. Rebase, run tests, merge | [D] confirm the decisions |
| 3 | `area-4-force-setdown` | **Merge** when tonight's 4 runs land, with guarded defaults **off**. Turn them on only if high40 contacts fall over 3 seeds | [—] after the runs |
| 4 | GPU leak (`a8d35d4`) | **Salvage** `cell.memwatch` (opt-in) and the diagnosis. Drop the experiment edits. Adopt a workaround: restart Isaac every N picks, or keep render products running at 2.5x wall | [—] |
| 5 | `area-3-prescan-adaptive` | Finish the queued runs at **3 seeds**. Merge if triggered places ≥ every-round with less scan time. Otherwise keep the code off by default and merge anyway; it is tested | [—] after #4 (long runs die at about 13 min) |
| 6 | `area-4-tilt-pick` | Keep the study. **Do not** wire it into the loop before the real cup limit is measured (bench day item B) | [—] after #3 and bench day |
| 7 | Old branches | Delete the 48 merged worktree branches; remove `abd5816` | [—] |

### 4.2 Before the bench day

- Write `docs/bench-day.md`: items A to E below, each with the exact command (most scripts exist: `capture-v1.py`, `camera-check-v1.py`, `calib-table-v1.py`). [—]
- A noise-fit script: real frames go in; out come sigma(z), correlation length and hole rate per material, written as a `cell/depth_noise.py` profile `D435_MEASURED`. [—]
- One 2-job concurrency test on the local GPU (two scenario runs at once; throughput and power). If it gives ≥ 1.6x, make the GPU lock two-slot. [D] lock-rule change
- Freeze the pre-hardware baseline (PLAN-v2 week 4) on the merged tree: bench 5 x 10, high40 and heap_covered at 3 seeds. This is the "before" for every real-data revaluation. [—] after 4.1

### 4.3 Bench day: what to measure, in order of how much it revalues the sim

| Order | Measurement | Revalues |
|---|---|---|
| A | D435 noise on a flat board and on 10 phones (dark glass, cases) at about 1.2 and 1.5 m: 30 frames each | Quad decision, view fusion, pad height, pre-scan thresholds, OAK |
| B | DP-30 seal against tilt (0, 10, 15, 20, 25, 30 deg) and surface (glass back, camera bump, case, cracked), pull-off by hand scale | Tilt-pick policy; whether the face-normal approach is needed at all |
| C | One presorted lot (one brand, 12 arrangements), through `label-v1.py` and classify-v2 | Area 1 confident accuracy; the station's value |
| D | Table-frame calibration live with the A4/A3 board | Calibration claims (2 mm, 0.2 deg) |
| E | Dump 20 phones; D405 tilt and stack statistics | Tilt share, covered-skip rates, the MuJoCo-vs-Isaac settling gap |

### 4.4 After the bench day (week 2)

- Re-run the frozen baseline with `D435_MEASURED` and the measured seal limit. Report each headline number before and after. [—]
- Settle camera height: quad at 1.2 m only if the ceiling check passes **and** the measured noise keeps P@5 ≥ 0.8. Otherwise use 1.64 m and the wrist pre-scan. [D]
- Fine-tune the classifier on real crops if C falls below 0.95. [—]
- Then, and only then: wire tilt-pick and the nudge into the loop. [—] after B

### 4.5 Stop doing

- New loop features on sim-only evidence until A and B are in.
- Single-seed before/after claims: 3 seeds or don't run.
- Demo dressing.
- A second cloud vendor: keep HS; park DO.
- Comparisons of modelled hardware (OAK, cameras not owned) until one unit is measured.
- Viam speed and planner work on the Docker simulator.

### 4.6 What the cloud lane should run

- First, fix the bootstrap's "controller SDK check failed". The sim-only loop uses the controller as its IK oracle.
- Then the 3-seed repeats only, A/B pairs on the same host:
  - pick order TOPNESS 0/1;
  - pre-scan off / every-round / triggered;
  - force guard on/off.
- Run them with the leak workaround (4.1 #4).
- Hibernate between campaigns.
- If the local 2-job test scales, the lane is optional. [D] budget cap

---

## 5. Questions for the owner (ordered by what they unblock)

1. Can you give half a day this week to a bench session with the boom cameras, a board and 10 to 20 real phones? (yes / day)
2. Is the xArm Vacuum Gripper on hand, and can it be powered and switched off the arm (24 V bench supply)? (yes / no)
3. Do the reject area, three pads per brand and stack cap 8 stand? They are only in an unmerged branch. (yes / changes)
4. Camera height: lower to 1.2 m only if the ceiling check and the measured noise both pass, else stay at 1.64 m? (yes / other)
5. Is the UFACTORY F/T sensor ordered? It is out of stock, list $3,500, 600 g. If not, the backstop is the controller's current-based collision detection. (ordered / not)
6. May the GPU lock become two-slot if a measured 2-job test gives ≥ 1.6x throughput? (yes / no)
7. When do the tables and frame arrive? (date)

---

## 6. Appendix: decisions and their evidence

Evidence: **measured** = from real hardware. **modelled** = from sim or a model.
**assumed** = no measurement behind it.

| Date | Decision | Evidence |
|---|---|---|
| 12-17 | Purposes: frame check, software, synthetic images | assumed (owner goal) |
| 12-17 | One UFactory 850, centred on the seam | assumed (purchase) |
| 12-17 | Two D435 overhead, one D405 wrist | measured in part: cameras on hand, intrinsics fx 910.7 vs 924 assumed |
| 12-17 | Tool ≤ 200 mm, sim to help choose | modelled (tool-v1, tool-v2) |
| 12-17 | Phones loose, mixed, touching | assumed |
| 12-17 | Destinations are tabletop drop zones | assumed |
| 12-17 | xArm SDK interface in sim and real | modelled (Docker controller, real firmware) |
| 12-17 | Docker controller as motion authority | modelled |
| 12-18 | Recycling stream, 20 historic models | assumed (catalogue from spec sheets) |
| 12-18 | Cameras and frame first, arm months later | assumed (delivery order); cameras measured on hand |
| 12-18 | Brand plus unknown bin | modelled (classify-v2, sim crops only) |
| 12-18 | Vacuum gripper, one DP-30 cup | modelled (24/24 sim); seal limits are placeholders |
| 12-18 | Viam local, no account | measured on the machine (module built, live D435 frames) |
| 12-18 | Lit white cover lighting | modelled (light-v3, path traced) |
| 12-18 | Under-view station | modelled (unknown 4/9 → 0/9) |
| 12-18 | Set-down fix (sag-aware carry) | modelled (32/32) |
| 12-18 | Viam speed cap 60 deg/s | modelled (Docker sim; C60 at about 1000 mm/s) |
| 12-18 | Drops: policy, injection, re-sorting, clean-up scan | modelled (drop rate 1 in 10 assumed) |
| 12-18 | Layout: pile under cam1, pads under cam2 | modelled (8/8 at 11.9 s) |
| 12-19 | Joint-space transits | modelled (speed sweep) |
| 12-19 | SDK drives the arm first, Viam for cameras | modelled (sdk-vs-viam.md) |
| 12-19 | Side cameras deferred; wrist pre-scan in | modelled (6 scenes) |
| 12-19 | Extra D435s and a 5090 used on measured need | measured utilisation, misread: 25 W of 180 W |
| 12-19 | Quad of D435s at 1.2 m | modelled (independent-pixel noise); ceiling unchecked |
| 12-19 | OAK-D Pro if OAK | modelled from a scaled D435 profile |
| 12-19 | Triggered pre-scan | modelled (one seed; thresholds from a synthetic ripple) |
| 12-19 | Cloud GPU lane (DO, then HS) | assumed need (out-of-memory was a leak) |
| 12-19 | Stack heights from cameras, F/T backstop, 10 mm drop | modelled (pad-height 0/3588); sensor not bought |
| 12-19 | Last-item nudge for on-edge phones | assumed |
| 12-19 | Tilt-aware pick, tool toward the face | modelled symptom (37.5 % vs 13.7 %); seal limit assumed |
| 12-19 | Reject area; 3 pads per brand; cap 8 (unmerged) | modelled (sixty, one seed each) |

Not one decision rests on a measurement of the real cell's physics: the cup, the depth
on phones, the pile, or the arm. The camera intrinsics are the only real-hardware input
used so far.
