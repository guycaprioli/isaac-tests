# Project plan: sim of the phone-sorting cell

Written 2026-12-17 from the camera frame build instructions (v3, braced) and
the answers below. The sim is worked through step by step, mostly unattended:
every step is a versioned script that prints `RESULT` lines, saves images,
gets an entry in RESULTS.md and a git commit. Questions that come up go in
the "Decisions needed" list at the end, not into guesses.

### External code review (2026-12-19)
An offline critical review of main at 14ce60e (docs/external-review-2026-12-19.md, uploaded by the owner) found that the
loop decides whether a pick succeeded only after sending its next physical command. Seven findings, all spot-checked and
confirmed, are issues #70 to #76; the pre-scan benchmark scoring audit is #77. Its holds, adopted until the fixes land:
no scripted first motion on the real arm until #70; no automated physical sorting until #71, #73, #74 and #75; the
force guards stay off until #72. The pre-scan conclusion (default off, triggered over every-round) stands; its numbers are
regenerated from structured records under #77. Simulation work continues.
The same reviewer's hand-off edition (docs/external-review-2026-12-19-handoff.md, with PDF/DOCX and eight verification
files under docs/review-2026-12-19/) adds a task register; it is taken as independent feedback (owner, 2026-12-20), not
as a plan: its management decisions (one-batch milestone, 97 % route objective with Other as a route, provisional 15 %
review allowance, defer production integration) are a question to the owner (#78); its remaining work packages are
#79 (layout and capacity profile), #80 (scorer truth separate from deployable inputs), #81 (batch result and inventory),
#82 (station policy on real devices); B1 (#70) started 2026-12-20 00:10 UTC as the first change. Owner, 2026-12-20 00:50 UTC: the one-batch milestone is NOT adopted (phases 1 to 3 stand);
the accuracy objective (99 % preference vs the reviewer's 97 % with Other as a route) is decided after the bench day;
the remaining review fixes (#71-#75) start after #21 merges, one writer in the sorting loop at a time. The single-brand acceptance lot is 24 phones per brand (three pads of eight); overflow is a separate challenge (#79). Repository size stays as is (frames committed at full resolution). All of its verification
files reproduce on this tree (docs/review-2026-12-19/verification/OUTPUTS.md).
Progress 2026-12-20 (morning): #70, #71, #72, #73 and #74 are merged (ecc1c26, 2bdc797, e06d5a7 and earlier); every one
of the review's 26 verification cases passes on e06d5a7; the force guards remain off by default (the agents' default from the force-setdown work; the owner confirmed it on
2026-12-20 14:10 UTC: off until the bench day, turned on for the real arm once the F/T sensor is zeroed there). Still open from the review: #75 (capacity after reclassification, the last software hold before automated
sorting), #76 (site review, gates the first real motion), #77 (benchmark scoring), #79 to #82 (hand-off register).
08:20 UTC: #75 merged too (one capacity check, reservations before the lift, 15 mm re-look bound), so every software
hold from the review is lifted; what still gates the real arm is the site review (#76) and the bench day.

Pre-hardware engineering documents (owner, 2026-12-20 16:30 UTC): a failure-mode review (FMEA-style, docs/fmea-review-2026-12-20.md,
branch fmea-review) and an interface control document (docs/icd-cell-v1.md, branch icd-cell) are being written before the bench
day; the other ten documents an integrator would write (requirements, part study, cycle-time and error budgets, risk assessment
to ISO 12100/10218/TS 15066, HMI spec, acceptance plan, sim-to-real correlation plan, vision study, maintenance) are on hold in
issue #101 until the owner releases one.

### Phase 2 plan (2026-12-21)
The plan from the simulated loop to the first real picks is docs/phase-2-plan-2026-12-21.md (owner's question of 2026-12-21;
"Phase 2" there means the step to the real cell, since the sim-side Phase 2 below is done): the 110 open issues on the
25-capability checklist with PR #179's verdicts, the target architecture box by box, 42 items that must be true before the
first real pick sequenced against frame day, bench day (about 5 January 2027) and arm day, the capability gaps in unblock
order, the sim work stopped or demoted, and 29 owner decisions in the order they unblock work. Its blind critical review and
the verdict on each finding are in docs/phase-2-plan-review-2026-12-21.md. It proposes; it decides nothing: every decision
in this file stands until the owner answers a question there. The #101 documents stay on hold.

## Decisions so far (2026-12-17)

| Topic | Decision |
|---|---|
| Purpose, in order | 1. check the frame design, 2. develop the sorting software, 3. synthetic training images |
| Arm | One UFactory 850, centred on the seam, within 50 mm of the frame centre |
| Timeline | Frame and arm within about a month; sim usable in two to three weeks |
| Cameras | Two RealSense D455 overhead on the camera pipes, lens at 1.2 m (owner, 2026-12-21, issue #162; 1.64 m on 2026-12-20; the D435s stand in until the pair arrives, ordered 2026-12-21); one D405 on the wrist |
| Tool | Not decided; 200 mm or shorter. The sim should help choose |
| Lighting | Even light for development, four LED bars on the lower ring switchable in for realism |
| Phones arrive | Loose on the table, mixed: face up or down, may touch or overlap |
| Sort by | Phone model or brand |
| Destinations | Drop zones on the tabletop, no containers |
| Control | xArm Python SDK on the real arm; the sim presents the same interface so one program runs on both |
| Vision | Nothing exists yet; start with stand-in phones |
| Controller in development | UFACTORY's Docker controller simulator is the motion authority; the sorting program uses the real SDK against it and Isaac mirrors its joints for physics, suction and cameras. Viam is evaluated later as a separate step (decided 2026-12-17 evening) |
| Unattended | May install into the Isaac venv, download NVIDIA assets, try a no-sudo libxml2 fix, run long GPU jobs. Still no sudo, nothing about the dock or kernel, commit after each working step |

## Decisions added 2026-12-18 (from the owner, in the order asked)

| Topic | Decision |
|---|---|
| What gets sorted | A recycling stream: any brand and type. Start the catalogue with 20 different historic models. |
| Hardware order | RealSense cameras and the frame first; the 850 arm months later. Real photos, overhead calibration on the frame and the detector on real images come before arm bring-up. |
| Sort key | Brand plus an unknown bin: a zone per major brand (Apple, Samsung, Google, Motorola, other) and unknown. The classifier is brand recognition with a confidence threshold, not model identity. The model-based zones in `cell/geometry.py` become brand zones. |
| Tool | All three UFACTORY end effectors were bought and measured in the sim (results/area-8-tools.md): default is the xArm Vacuum Gripper with one DP-30 cup in the centre port and the four outer ports plugged (the five-cup pad overhangs every catalogue phone and loses its corner cups), 24 of 24 at 11.8 s; the Gripper G2 24 of 25 at 12.7 s for phones under 78 mm when suction fails on cases or cracked backs; the Bio Gripper with reversed fingers 24 of 24 at 13.1 s for the gentlest grip. Real-arm table when it arrives. |
| Viam | Stays local with no account; registry modules (RealSense next) are compiled from source like the arm module. |
| Lighting | Bars aimed up at a white diffusing cover (the sim's canopy light), not the lower-ring bars as drawn. |
| Under-view station | A small box with an upward camera and its own light, on the table within reach; a picked phone is carried over it for one underside frame only when the brand confidence is low. Adds the back view for the half of the phones that lie face up. (Owner's idea, 2026-12-18.) In the sim it sits at azimuth 210 deg, 0.33 m from the base, the one sector the carries do not sweep; it emptied the unknown bin on the test pile at 1.6 s per phone. |
| Set-down fault | Found and fixed 2026-12-18 (results/area-4-motion.md): never the wrist singularity; a phone gripped tilted met the stack with its low corner before the carry height allowed, the drives wound up and the seal gave. The carry height now adds the held phone's sag, a per-pad place yaw keeps the wrist clear, and the wrist family never flips along a line: 32 of 32 and 24 of 24 with no set-down fault. |
| Viam speed cap | Measured 2026-12-18: the controller's servo-mode Cartesian limit trips at about 1000 to 1200 mm/s, which the loop's transits reach above 60 deg/s; cap set at 60 (11.9 s per cycle through Viam). The module's direct mode 0 moves never trip and run 120 deg/s, to be re-measured on the real controller where the simulator's 5 s servo-enable timeout does not apply. |
| Drops: policy (2026-12-18) | A phone lost during the carry is logged and sorting continues with the next pick (PickResult.dropped, "dropped in transit"); the pad stack is not counted. After the pile is finished the arm does a clean-up pass; anything it cannot reach or see is reported to the operator ("operator: N phone(s) to collect by hand"). |
| Drops: simulation (2026-12-18) | Drops are injected in the sim at about 1 in 10 carries (`SimArm.drop_rate`, env `DROP_RATE`): a joint-space carry while the cup holds a phone, released at a uniformly random fraction of the move. Truth is logged for the record only; the loop never reads it. |
| Drops: re-sorting (2026-12-18) | A dropped phone that lands on a pad or a stack is re-sorted in the clean-up like any other: a detection within 60 mm of a recorded set-down is a sorted phone unless the wrist sees it higher than the stack the loop knows of. |
| Drops: clean-up scan (2026-12-18) | The scan is done with the arm's wrist camera flying a serpentine over the work area (pile patch skipped, pads and station surroundings included), plus whatever the overhead camera sees; detections within 40 mm are one phone (cell/cleanup.py, results/area-4-drop-recovery.md). |
| Cell layout | Pick area under cam1, drop area under cam2, the two footprints overlapping a little in the middle of the table (owner, 2026-12-18). Pile 0.36 m directly under cam1 at (0, 0.457); six brand pads on the south half at 0.65 m, 200 to 340 degrees (`pad_layout()`), under cam2; station at (0, -0.33). Supersedes the sim's earlier pile at (0.52, 0.15) and western arc. layout-v1.png, results/area-7-layout.md. |
| Transits | Joint-space moves with no via point or planner shaping (owner, 2026-12-19): the swing between pile and pads is accepted; the Viam planned path stays an option, not the default. |
| Control path (superseded 2026-12-22 by "Viam retired") | The vendor SDK drives the arm for the first real runs, Viam keeps cameras, vision and data (owner, 2026-12-19, per docs/sdk-vs-viam.md); production path decided after two arm-day measurements. |
| Side cameras | Decide after more scenes (owner, 2026-12-19): the one-scene view-fusion study (results/area-3-view-fusion.md) with six scenes (seeds 11 to 16) says: two obliques are not reliably better than the down view alone, THREE (NE and NW uprights at 1.2 m, north rail middle at 1.4 m) give coverage while the arm is over the pile and a first pick free 0.92 of the time parked, a fourth on the south pipe adds nothing; no D435 set settles topness, the wrist pre-scan does. The wrist pre-scan goes into the loop regardless (SortSettings.prescan). |
| Inventory | Additional RealSense D435 cameras and an RTX 5090 with a second eGPU dock are already in inventory (owner, 2026-12-19); each takes time to set up, so they are used when a measured need appears: the obliques after the view-fusion seeds, the 5090 when the GPU is shown saturated or real-image training starts (measured 2026-12-19: a scenario job keeps the 5060 Ti about 75 percent busy at 4 to 7 GB, results/area-9-machine.md, so it is justified now; the dock bring-up is its own session). The dock must be brought up the way ~/egpu-rebuild/README.md describes (Gen2 cap first, its own USB4 domain), never alongside the existing one without reading that first. |
| Touch finds the pick height (2026-12-22) | **The pick height comes from touch, not from the camera: the camera says where to go down and roughly how high the phone is, contact says where the face is** (owner, 2026-12-22, independent review recommendation 5). With the F/T sensor: the guarded descent goes slowly from above the estimate to below it and stops on contact; reaching the lower limit without contact means no phone there, so no grip. Fallback, only if the F/T sensor cannot be fitted in the stack: suction on, creep down, stop when the held bit comes on; in that case only, this replaces "No unguarded descents". Reason: on the one real D405 frame of a glossy black phone-sized object (2026-12-18, 0.48 m, 45 deg tilt) two readings of its height differ by about 7.5 mm and the depth scatter is 8.4 mm. Not built: today the guarded pick ends 2 mm above the camera's height and counts that as arrived with or without contact (`cell/sorting.py` `grip_z_mm`, `cell/guarded.py` `_run`), so a height read too high ends in the air (FMEA E2). To set as named parameters from bench data: how far above and below the estimate the slow part runs, the contact force, the speed. FMEA rows E1 and E2 (and a new row for the fallback) before the code. |
| Wrist camera: D435 (2026-12-22) | **A RealSense D435 on UFACTORY's own camera plate is the wrist camera; no bracket is designed, and the spare D405 and the station D405 are not ordered for now** (owner, 2026-12-22, independent review recommendation 3; replaces the wrist D405 of decision 4). Reasons, from the drawings: the plate has the D435's own hole pair (M3, 45 mm apart, 67.5 mm from the centre), the body clears the gripper's top disc by 17.5 mm, and it sees the whole 44 mm pick spot from 150 and 200 mm cup height with one centre cup. Cost: the arm looks from about 20 cm instead of 15 (the D435 needs 28 cm lens distance at full resolution, 19.5 cm at 848 x 480; the lens is about 30 cm away at 200 mm cup height). Can be overturned by the real-phone comparison of D435 and D405 at 20 to 30 cm (recommendation 1). Not changed yet: the sim's wrist camera, the hover height and the wrist entry in `profiles/`. |
| One-phone program first (2026-12-22) | **The next build is a small program that picks ONE phone on the real arm, slowly, with a person at the stop button and a record of each try; it does not wait for the Phase 2 plan's 42-item gate list** (owner, 2026-12-22, independent review recommendation 4; #189 in two steps, the batch of 40 later). Its gates are these twelve: (1) arm bolted down, stop button tested, two named people; (2) tool length and weight set in the controller and read back; (3) speed cap and work boundary set in the controller; (4) software floor (#200); (5) Ctrl-C stops the arm, no automatic fault clearing; (6) a time limit on every move (#129); (7) frames from one camera (#195); (8) that camera's position relative to the arm; (9) the phone's position from the detector or a person's click; (10) touch-down by force, or by seal ("Touch finds the pick height"); (11) suction switched by hand and its holding signal seen to change; (12) a record per try (#194). The other items of the list belong to the later steps: 20 phones spread out, 10 overlapping, 40 in a pile. |
| Cups: one in the centre first (2026-12-22) | **The first picks use one DP-30 cup in the centre port, the other four ports plugged. If held phones swing, try three cups in a line (centre and two opposite corners) with the tool turned 34 degrees** (owner, 2026-12-22, independent review recommendation 6; agrees with decision 14). The three-cup line is 95 mm long and 31 mm wide by the drawings and fits along any catalogue phone; seal and swing are not measured. No planning around all five cups. |
| Simulator campaigns stop (2026-12-22) | **No more simulator campaigns and no new sorting behaviour until the first real pick, once #158's current runs finish** (owner, 2026-12-22, independent review recommendation 7). #158's last arm is UNIT_SET_BACK_FIRST=1 on 39f4774; its planned BUDGET_ATTEMPTS_ONLY arm does not run. The seed sweep before the sim's default tool changes is dropped; the pick-order comparison had already finished and is decided from its data. Still allowed: one simulator check that a merge broke nothing. |
| Sim work is for failure modes, not rates (2026-12-22) | **Sim testing is for finding failure modes and checking that their mapped responses work. Past that, tuning to raise a sim score fits the simulator, not the cell. Loop changes are judged on failure counts by cause, not on a correct-pad percentage** (owner, 2026-12-22, 15:30 to 15:40 UTC; amends "Sim correct-placement rate first": the 93 % figure is no longer a gate). Reason (owner): in trials this small one dropped phone kills the ratio. One phone is 5 points on a heap_covered run of 20 and 2.5 points on a high40 run of 40, and the same code (e277e97, lane seeds 104-109, PRESCAN=0, TIMEOUT=3300) gave 20 to 34 of 40 and 6 to 17 of 20 per run, 163/240 and 82/120 pooled (logs `scenario-{high40,heap_covered}@c158-before@te277e97-3300@hs-10{4..9}.log`). Rules: (1) a sim finding earns work only if it is a new failure mode (no FMEA row yet) or a mapped response that fails or breaks something else; a finding that only moves a rate does not. (2) Every loop change reports failure counts by cause per 100 phones in, before and after on the same tree, scenes and seeds: dropped in transit, left in the pile, unit-check false trips to the reject area, on the unknown pad, on a wrong pad, descent-gate closures. Correct / N is reported beside them, pooled over at least 240 phones per scene, never read per run, and does not gate. (3) Thresholds that depend on real depth, seal or phone surfaces stay named parameters with an FMEA row and are set from bench data (bench day about 5 Jan 2027; #12, #13), not tuned in the sim. (4) More sim seeds are run only to check that a fix broke nothing else. Applied to #158 (coordinator's reading of the session's FMEA rows S1 to S5 on its branch, code not read): S2 half-turn gate (#192), S3 carries across the station box (#191) and S5 pick budget spent on skips are structural and get fixed, S5 behind its switch until the owner decides the default; S1 unit-check face and S4 loose double lifts and thickness wait for bench data; #158 lands these, stops adding run arms and reports the cause counts once. The interim pilot finish line is not changed by this decision. |
| Oversize objects (2026-12-22) | **Oversize objects (tablets, phone-plus-case bundles, anything the unit check trips on) go to the reject area**, the same routing as a unit-check trip; no separate pad, no layout change (owner, 2026-12-22, Phase 2 plan Q29 option a, FMEA decision 10, #113). Note: the #158 work is reducing false unit-check trips, so the reject area should hold real oversize or welded items, not phones. |
| Grasp planner order (2026-12-22) | **The grasp planner (#68) comes after the first real pick, and its suction parts first (#116, #117, #57) on the scene model (#172)**; the jaw and hand parts wait (owner, 2026-12-22, Phase 2 plan Q28 option a). Consistent with decision 14 (suction is the tool) and the gripper study (#167: G2 only as a lone-phone fallback). |
| Pick order default (2026-12-22; no further runs, see "Simulator campaigns stop") | *The TOPNESS=0 arm finished on 2026-12-22 (39f4774, seeds 101 to 103), so the owner decides from it.* **Topness stays the default for now; the #158 session adds a TOPNESS=0 arm to its after-runs on the same tree and seeds, measured as correct / N with a binomial interval, and the owner decides from that** (owner, 2026-12-22, Phase 2 plan Q26 option c). Evidence so far in picks ok only: on 1b63eb5, three seeds, high40 old order 105/136 with 20 operator items against topness 91/128 with 41; heap_covered 54/63 against 59/69 (results/area-11-edge-cases.md, TOPNESS section). |
| Restart state (2026-12-22) | **The loop writes pad counts, uncertain pads and the last stop to a state file, and the operator confirms it at start** (owner, 2026-12-22, Phase 2 plan Q24 option b, ICD decision 3, OPR-15). Kept next to the batch record (#140); a restart within the same batch continues its `<batch>-<seq>` numbering. Re-measuring pad heights at start (#24) can be added later as a check. |
| Resume with a phone on the cup (2026-12-22) | **After a software stop or fault with a phone on the cup, the operator removes the phone and presses resume; the loop confirms an empty cup (held bit off), retreats, releases the pad reservation and continues the batch** (owner, 2026-12-22, Phase 2 plan Q23 option a, FMEA decision 8, #104 part 2). The removed phone is counted as an operator item in the batch record (#140). An e-stop or power loss drops the phone instead (Phase 2 Q16). Needs a resume command, which does not exist yet (OPR-14, OPR-16); the read-only cell page (#188) does not provide it. |
| Pad stack height for the first lots (2026-12-22) | **The first real lots set down on count times thickness with the force guard on; the measured stack top from the overhead D455s (#24, the D455 branch of `cell/pad_height.py`) follows after the first real picks** (owner, 2026-12-22, Phase 2 plan Q22 option b, FMEA decision 6). The guarded set-down (required before the first pick, Phase 2 Q13) is what absorbs the thickness error of a stack. |
| E-stop on arm day (2026-12-22) | **The owner stands at the e-stop on arm day; a second person runs the steps at the PC** (owner, 2026-12-22, Phase 2 plan Q21 option a, cell-decisions 27). Needed before arm-day section C (first powered motion); the second person is not named yet. |
| Station camera (2026-12-22; order on hold, see "Wrist camera: D435") | *Order on hold.* **A RealSense D405 at the under-view station**, read through the same pyrealsense2 frames module (#135) as the overhead D455s and the wrist D405; colour only is used (owner, 2026-12-22, Phase 2 plan Q20 option a, ICD decision 2). One SDK across all cameras, as in the D455 choice of 2026-12-20. A purchase: a third D405 beside the wrist camera and the spare ordered under review Q14. Defines ICD rows CAM-13 to CAM-15 (serial in the cell profile, #184); arm-day section H mounts it (#190). #82 still decides whether the station is used at all on real phones. |
| Safety inputs wired (2026-12-22) | **The control box e-stop only**; the loop reads error -9 or state 4 and reports it as an e-stop stop reason; no protective-stop input and no stack light for the pilot (owner, 2026-12-22, Phase 2 plan Q19 option a, ICD decision 6). Consistent with nobody at the table while running (Phase 2 Q18). |
| People at the table (2026-12-22) | **Nobody at the table while the cell runs; the operator pauses the cell before reaching in** (owner, 2026-12-22, Phase 2 plan Q18 option a, FMEA decision 1, #122). No light curtain or scanner. Needs a pause that leaves the arm parked clear and holds state (OPR-14, OPR-16 do not exist yet; see Phase 2 Q23 and Q24); loading and pad emptying happen between batches with the cell paused or stopped. The read-only cell page (#188) shows run state; it has no pause control. |
| Grip confirmation (2026-12-22) | **The gripper's held bit alone confirms a grip, with the carry acceleration capped to what bench B shows the weakest passing seal survives; no vacuum transducer purchase** (owner, 2026-12-22, Phase 2 plan Q17 option a, FMEA decision 4, ICD decision 1). Bench B (#13, DP-30 seal against tilt and surface) must report the cap as a number; it goes into the cell profile (#184). The side camera after the lift (#89, clamp position reserved under Phase 2 Q3) stays a later option. |
| Phone on the cup at a stop or power loss (2026-12-22) | **Accept that a held phone drops at an e-stop or power loss; every loaded carry stays over the table so it lands on the table; no valve or reservoir purchase** (owner, 2026-12-22, Phase 2 plan Q16 option b, FMEA decision 2, rows L5 and L6). Reasons: phones are scrap (Q12); pads, pile and reject area are all on the table; the UFACTORY vacuum gripper manual v2.5.2 (~/vendor-cad/ufactory/) does not state its unpowered behaviour. Bench day cuts power once with a phone held to record what the gripper does. Follow-ups: the software stop in `cell/arm.py:emergency_stop` assumes the vacuum holds (FMEA L5), so the stop and resume policy (#104) must expect a phone on the table under the stop point; the carry paths are checked to stay over the table outline (FMEA rows L5/L6 to update). |
| Software z floor per region (2026-12-22) | **Add a software z floor per region (pile, pads, station, reject) before arm day; a move below it is refused with its own stop code, like the ceiling refusal (-920)** (owner, 2026-12-22, Phase 2 plan Q15 option a, FMEA decision 3; #118 becomes P1, Phase 2 c2 item 17). A layer under the force guard and the controller boundary (z from -50 mm, arm-day D). Floors are set from the measured surfaces, pad stack tops and the tool length in the cell profile (#184); FMEA row first. |
| F/T reading on the real arm (2026-12-22) | **A reader thread on the controller's report port 30000 (200 Hz with the F/T sensor, firmware 2.7.101 or later) feeds the force guard, with the controller's own F/T collision detection (`set_ft_collision_detection`, 5 to 200 N) set underneath as a backstop** (owner, 2026-12-22, Phase 2 plan Q14, ICD decision 4). Replaces polling `get_ft_sensor_data` over port 502 on the real path. Staleness by sample counter (#124); the achieved rate and the backstop threshold measured on arm day (#134). Phase 2 c2 item 16. |
| No unguarded descents (2026-12-22) | **No real pick descent or set-down runs with the force guard off: the F/T sensor is zeroed with a plausibility check and the guards are on before the first real pick** (owner, 2026-12-22, Phase 2 plan Q13 option c; #146). So #124 (F/T staleness by sample counter, zero at start) and #134 (F/T interface on the real arm) become gates before the first pick (Phase 2 c2 item 38). The 80 mm/s last-20 mm speed (`SortSettings.slow`) stays with the guard on; arm-day stop latency (#38) still to measure. Lands in arm-day section D (#190) and the cell profile (#184). |
| Sim default tool (2026-12-22; its seed sweep is dropped, see "Simulator campaigns stop") | *On hold until after the first real pick.* **The sim's default tool becomes the real stack (`STACK=stand`, the vacuum gripper) once the #158 fix has its after-numbers, and after a seed sweep for the -913 rate** (owner, 2026-12-22, Phase 2 plan Q12 option a; #168, FMEA row P11b). Until then `DEFAULT_STACK = "legacy"` (`cell/tools.py:270`) stays so the #158 before/after comparison is on one tool. After the flip every sim number is on the cell's tool; the real runner takes its tool from the cell profile (#184) regardless. |
| Wrist view with the vacuum gripper (superseded 2026-12-22 by "Wrist camera: D435") | *Superseded the same day; its evidence is wrong: a script misread the plate drawing and the gripper was modelled as a box (independent review recommendation 8, corrected in results/area-3-plate-correction.md).* **Measure the real wrist view on arm day before choosing; the first real picks wait for that measurement** (owner, 2026-12-22, Phase 2 plan Q11 option a; the coordinator recommended a new D405 bracket). Evidence: the vacuum gripper hides 82 to 97 % of the D405 refine patch in the sim, and the D405 stand as drawn clashes with the gripper body by 5 to 7 mm (results/area-3-tool-stack.md), so the stand must still clear the body to mount at all on arm day. The bench-day D405 dark-glass step (#185) runs before. If the arm-day view fails, the options are a bracket the body cannot shade, or overhead-only first picks with their FMEA rows. |
| Tool stack order (2026-12-22) | **Flange, F/T sensor, plate, vacuum gripper**, as #168 models it: TCP 191.1 mm on the vacuum gripper (264.6 mm with the cup), the controller holding the full per-tool TCP offset and payload and the read-back refusing a wrong one (owner, 2026-12-22, Phase 2 plan Q10 option a, ICD decision 7; results/area-3-tool-stack.md). The force guard is available from the first pick. The F/T height is still to be measured with calipers (#168). |
| Real-cell runner and arm-day refresh filed (2026-12-22) | Phase 2 gaps G1 and G2 get issues (owner, 2026-12-22, Phase 2 plan Q9 option a): the real-cell runner that runs one 40-phone batch on RealArm with the real frames, recorder and cell profile (#189), and the docs/arm-day.md refresh for the real tool stack, 18 pads, the runner in I.3 and Viam removed (#190). |
| D455 stream mode (2026-12-22) | **1280 x 720 depth aligned to colour at 30 fps**, colour cropped from the sensor's 1280 x 800 to the detector's 1280 x 720 (owner, 2026-12-22, Phase 2 plan Q6 option b, decision 20 in docs/cell-decisions.md; the plan recommended 15 fps). Condition stated with the option: each D455 on its own USB 3 controller; bench day checks the controllers and the sustained rate with both cameras streaming. If they share one, the fallback is 15 fps until the owner says otherwise (coordinator's reading, to confirm). Sets the frame contract (#135) and bench-day item 27. |
| Frame cover (2026-12-22) | **Rigid matte white panels (corrugated plastic or foam board) laid on the top ring and camera pipes, cut around the pipes; no tensioning** (owner, 2026-12-22, Phase 2 plan Q5, decision 28 in docs/cell-decisions.md). The sim assumed a flat matte white sheet at about 0.9 albedo (light-v3; v4 heights table mean 204, std 6, against 183 and 9 on v3); the panels' albedo is not measured: camera-day section 5 measures the real exposure, and a re-run of light-v3 on a measured albedo only if it differs much. Panel seams and the cut-outs at the pipes may show as faint bands on the cover. Bar brackets still open. |
| Table finish (2026-12-22) | **Flat (matte) mid-grey paint straight on the maple top, the seam between the tables taped** (owner, 2026-12-22, Phase 2 plan Q4, decision 19 in docs/cell-decisions.md; the coordinator recommended a painted hardboard overlay). Flat, not satin or gloss: light-v1's glossy table streaked every image, matte did not (cell-decisions 19). The detector already trains on tables of which a quarter are grey finishes (`dataset-v1.py`). Consequences: wear from phones and the cup shows bare maple, which the detector has not seen, so worn patches are touched up with the same paint and a worn-table finish may need adding to the writer; the taped seam stays visible. Paint colour and sheen to be recorded (name and code) so the sim finish can match. |
| Side-camera bracket reserved (2026-12-22) | **Reserve one clamp position for a side colour camera at the lift point on frame v4** (owner, 2026-12-22, Phase 2 plan Q3 option a; #149). A position on the frame drawing only; no camera bought and no loop work until #89 (camera check after the lift). Reason: frame v4 has nothing at cup height (PR #179); reserving now avoids a retrofit on the built frame. The frame v3 .docx revision from docs/frame-build-v4-2026-12-21.md should carry it. |
| Viam retired (2026-12-22) | **Viam is retired from the project, code kept**: viam-server no longer runs on agent1 (stopped by the coordinator on the owner's word, 2026-12-22, under the controller lock; it had run since 2026-12-20 15:07 on `cell-local-vision.json` with an unpatched `arm850` stanza, no lock, and 287 MiB of GPU memory outside the GPU lock); **viam-server never runs on the cell PC** (replaces the patched-only answer to review Q5); `viam/` and the root `viam-*.py` are an archived evaluation; arm-day section G (mirror mode through Viam on the real arm) is dropped; #18, #84, #85 and #183 closed as not planned. `ViamArm` and `cell/obstacles.py` stay in the repository and in CI as a dormant motion-planner option, revisited only if #121 or #173 shows a transit must plan around an obstacle, and then compared with other planners. Reasons (docs/project-review-2026-12-21.md section 6): nothing on the loop's path uses Viam; the arm module clears controller faults on every joint read; its RealSense module lacks colour exposure and the depth filters (#111, #147); our own stack (pyrealsense2 + xArm SDK + own recorder, Q4) costs about 7 to 9 engineer-days against 8 to 11 for keeping Viam for cameras and data. Supersedes the Control path row of 2026-12-19. |
| VLM in the pilot (2026-12-22) | **Offline only: triage and label QA on saved pilot frames, and only after it is scored on real crops; never in the loop** (owner, 2026-12-22, project review Q17 option a; section 5). The frames it would read are kept indefinitely (Q13). |
| Review documents and status page (2026-12-22) | **No pause on review documents and no weekly status page**: reviews continue as the owner asks for them (owner, 2026-12-22, project review Q16 option b; the review recommended pausing until PR #179 merges, with a weekly one-page status led by correct / N). Results still lead with correct / N under the measure-after rule (Q15). |
| Working rules from the review (2026-12-22) | **Three rules adopted** (owner, 2026-12-22, project review Q15 option a): (1) FMEA row before any new or changed loop behaviour and (2) measure after every loop change, correct / phones in before and after on the same tree, scenes and seeds with a binomial 95 % interval, both written into CLAUDE.md (Working rules); (3) FMEA operations rows (host and eGPU, configuration, consumables, pad emptying, phone safety, records) and rows A5 and L7 corrected for the gripper's own pump, issue #187. |
| Consumable spares (2026-12-22; the spare D405 on hold, see "Wrist camera: D435") | *Cups, plugs and cables stand; the spare D405 is on hold.* **Order the spares now, before bench day (~5 Jan 2027)**: DP-30 suction cups, plugs, USB-C cables, a spare D405 (owner, 2026-12-22, project review Q14 option a; section 7). The owner places the order (as for the D455 pair). Quantities not set in the review; consumables need an FMEA operations row (Q15). |
| Pilot image retention (2026-12-22) | **Keep every colour and depth frame of the pilot indefinitely** (owner, 2026-12-22, project review Q13 option b; the review recommended 90 days colour, flagged depth a year, screen crops access-limited, a nightly second copy). The frames are the per-phone record (Q7) and the first real training images (review finding 9). Not decided and still open: a second copy (none exists today; agent1 has 1.5 TB free on /home, 2026-12-22) and access to screen crops of lit phones. Size estimate, not measured: a few MB of colour plus depth per pick, so on the order of 1 GB per 240-phone day; to be measured on the first real batch. |
| Cosmetic damage (2026-12-22) | **Phones are scrap: cosmetic damage does not matter; safety only** (owner, 2026-12-22, project review Q12 option b; the review recommended a, refurbishment). The interim finish line's damage item drops the daily inspection of 20 phones against intake photos and the cosmetic scratch and press limit; it keeps no phone off the table and transit drops at most 1 % of carries (a drop still costs a placement). A set-down force limit, if any, is set for the cell's sake (cup, pads, sensor), not the phone's, once the F/T sensor is read. Worst sim set-down forces so far 149.2 N, 55.3 N and 1449.9 N (results/area-10-baseline-recordings.md). The intake photos are no longer needed for damage; the per-pick frames (Q7) stay. |
| Bench-day pass bands first (2026-12-22) | **Every bench-day measurement gets its pass band and the consequence of a fail written into docs/camera-day.md before bench day** (owner, 2026-12-22, project review Q11 option a; issue #186), at least: D455 depth sigma at 1.2 m within +-30 % of the model (3.5 mm, baseline-scaled, results/area-3-view-fusion-v2.md); the detector's mAP50 on real frames; holes inside phone faces; the D405 dark-glass marks (#185). A band is not moved after the data is seen without a written reason. |
| D405 dark-glass bench step (2026-12-22) | **Bench day (~5 Jan 2027) gets a step for the D405 at 0.25 m on dark glossy, black-back and matte phones, with pass marks (valid-pixel fraction inside the phone face, height error, tilt error) written before bench day** (owner, 2026-12-22, project review Q10 option a; issue #185). Reason: the D405 is passive stereo but the sim gives it the active cameras' 0.5 % random holes (`cell/depth_noise.py:34`), and the wrist look at the hover is the most likely first stop of a real batch (review finding 6, sections 2.3 and 3.1). A fail changes the hover look before arm day. Feeds Phase 2 Q11. |
| One cell profile for the real runner (2026-12-22) | **The real runner reads one versioned cell profile file as its only configuration source and refuses to start with any environment switch set; the profile hash goes into the batch manifest** (owner, 2026-12-22, project review Q9 option a; issue #184). Reason: 71 environment switches in `cell/*.py` and `scenario-v1.py`, and the code default tool stack (`DEFAULT_STACK = "legacy"`, `cell/tools.py:270`) is not the real one (docs/project-review-2026-12-21.md 7.9, 8.5). The sim keeps its switches; default choices for the real cell (tool stack #168 and others) are made in the profile on the owner's word. |
| Cell host during a pilot shift (2026-12-22) | **agent1 runs the cell, detector and classifier on the CPU; no GPU job (Isaac, training, lane sync) while the cell runs** (owner, 2026-12-22, project review Q8 option a). Reasons: detection 25 to 47 ms per frame on the CPU (results/area-3-perception.md:199), inside the cycle budget; the eGPU on USB4 is capped at Gen2 after Gen3/Gen4 crashes (CLAUDE.md, ~/egpu-rebuild/README.md), so a GPU fault must not be able to stop a batch. A real run takes the GPU lock (`~/.cell-locks/gpu`) for its whole duration so no other session starts a GPU job; a separate cell host is revisited after the pilot. Host failure and recovery need FMEA operations rows (review finding 10, Q15). |
| Phone identity in the pilot (2026-12-22) | **Each pick gets a `<batch>-<seq>` id and its frames are saved with the per-phone record**; no label or barcode at intake (owner, 2026-12-22, project review Q7 option a; docs/project-review-2026-12-21.md section 4). The id is what traces a damaged or wrong-pad phone back to its pick, and the saved frames are also the first real training images (review finding 9: no real phone image exists). Part of the #140 record work (P1, first-pick gate). Retention of those frames is review Q13. |
| Records gate the first real pick (2026-12-22) | **No real pick until a real run writes its records**: #140 (run record on the real path) and #137 (model identity and one brand-threshold source) move to P1 in the Phase 2 plan, with the per-phone record and batch manifest of docs/project-review-2026-12-21.md section 4 and an operator-entered input count, so phones in = correct + unknown + wrong + reject + operator items reconciles to zero per batch (owner, 2026-12-22, project review Q6 option a). Today a real run leaves only stdout RESULT lines (ICD LOG-09, "no JSON writer"), and `cell/sorting.py:2590` skips the reconciliation unless `expected_phones` is set, which nothing sets on a real run. |
| viam-server during real runs (2026-12-22, superseded the same day by "Viam retired") | **Allowed only with the UFACTORY arm module patched so it no longer clears controller errors** (owner, 2026-12-22, project review Q5 option b; the review recommended a, never with an arm stanza). The unpatched module sends ClearError whenever the error bit is set, also from `JointPositions` (`~/viam/src/viam-ufactory-xarm/arm/comm.go:318-339`, `:1238`). The viam-server running on agent1 since 2026-12-20 15:07 (`~/viam/config/cell-local-vision.json`) carries an `arm850` stanza (`viam:ufactory:xArm850`) with the unpatched module and holds no controller lock, so it must be patched or have the arm stanza removed before any real run, and it holds the controller lock whenever it talks to an arm. Frames still come from pyrealsense2 (Q4); Viam stays the archived option. Needs an issue for the patch and a check that refuses a real run with an unpatched module loaded. |
| Frames path for the real loop (2026-12-22) | **pyrealsense2 in the loop, with the xArm SDK and our own recorder; Viam kept only as an archived, evaluated option** (owner, 2026-12-22, project review Q4 option c = phase-2 plan Q2). Reasons (docs/project-review-2026-12-21.md section 6): the Viam arm module sends ClearError whenever the error bit is set, also from `JointPositions` (`~/viam/src/viam-ufactory-xarm/arm/comm.go:318-339`, `:1238`), and the capture config polls joints at 1 Hz, so a fault would be cleared without the loop seeing it; the Viam vision service can return image, detections and 3D labels from different frames (#84); two detector names disagree between the Viam config and the sorter (#85). Viam issues #18, #84, #85 lose their path to the real loop; whether to close or keep them as the archived option is a later owner call. |
| Sim correct-placement rate first (2026-12-22; the 93 % gate amended the same day by "Sim work is for failure modes, not rates") | **Before more sim campaigns, bring the sim's correct-pad rate on high40 and heap_covered at the D455 1.2 m tree back to 93 % or more; #158 is treated as a regression, not variance** (owner, 2026-12-22, project review Q3 option a). Today on 69778c2: high40 89 of 120 correct (74.2 %), heap_covered 48 of 60 (80 %); on a39abbe (2026-12-19) 112 of 120 and 57 of 60 (docs/project-review-2026-12-21.md 1.2-1.3). Measured causes to fix: unit-check false trips putting 60 of 618 phones alone in the reject area (3 real welded units); direct-carry transit drops (23 of 27 in the #158 runs to the inner pads at 0.46 m); the hover gate closing on a refused unit-check half turn (`hover_move`, PR #179; 4 of the cup's 12 failed picks on high40 seed 100). Measure correct / N before and after on the same tree with a binomial interval; the run-to-run spread study (results/area-11-edge-cases.md, last section) is the noise floor. Each loop change needs its FMEA row first. Supersedes the coordinator's variance reading of #158 (2026-12-21). |
| Batch definition (2026-12-22) | A **batch is one loose pile of 40 mixed phones**, the pads emptied before it starts; it ends when the loop reports the pile done after its clean-up, or at a stop the operator cannot clear in 5 min (owner, 2026-12-22, project review Q2 option a, docs/project-review-2026-12-21.md sections 1.0 and 9). Reasons: high40 is the sim's 40-phone dense pile (`cell/scenarios.py:809-844`); a 40-phone mixed pile stays under the 24-per-brand pad capacity (decision 30) for any brand under 60 % of the stream; the single-brand 20 to 24 lot of arm-day I.3 stays a lot size for that step only, not the pilot batch. Continuous feed (option c) not chosen. The shift test is 6 such batches. |
| Pilot finish line, interim (2026-12-22) | Owner adopts the project review's numbers (docs/project-review-2026-12-21.md section 1, PR #182) as the **interim acceptance criterion**, #101 still on hold: 6 batches of 40 loose mixed phones in one shift, repeated on a second day; at least 224 of 240 on the correct pad (93.3 %), no batch under 34 of 40; unknown bin at most 15 %, wrong pad at most 2, operator items at most 12 per day, transit drops at most 1 %; median successful pick at most 15 s wall, a batch at most 25 min; the count reconciles to zero per batch. Judged as a working pilot cell. The current sim tree places 89 of 120 (high40) and 48 of 60 (heap_covered) on the correct pad, so the sim misses this line today; the review's Q3 (restore the correct-placement rate, reopen #158 as a regression) is the next owner question. |
| Pre-scan default (2026-12-21, evening) | **Off** by default; the triggered mode stays the opt-in, the every-round mode is not used. Evidence on one tree (69778c2, D455 pair at 1.2 m, seeds 101-103, TIMEOUT 3300; results/area-11-edge-cases.md, lane blocks E and 2): high40 off 103 picks ok / 28 operator items in 61 min, triggered 108 / 34 in 84 min (+36%), every round 106 / 25 in 102 min (+66%); heap_covered off 57 / 12 in 27 min, triggered 52 / 12 in 35 min (+33%), every round 48 / 13 in 46 min (+74%). Every pick gap is inside the about 15 picks per seed run-to-run spread (#158 bisect); the time cost is not. Owner: close it as off, triggered opt-in. The in-tree default was already off (SortSettings.prescan False; PRESCAN=triggered or 1 for a run). Tall piles (#161) may re-open it for the pre-scan heights only. |
| Overhead layout (2026-12-21) | The D455 pair moves to a lens height of **1.2 m** and the whole frame comes down with it (columns 48-3/4 in, top ring 1.238 m carrying the camera pipes at 1.280 m; docs/frame-build-v4-2026-12-21.md, issue #162). Reasons: about 2.1x finer depth than at 1.64 m (model 3.5 mm against 6.1 mm; a baseline-scaled model until a D455 is measured), each camera still covers its half of the 0.80 m pick disc (2.28 x 1.33 m footprint, 0.4 m overlap at the seam), the D455 near limit (0.52 m) clears a 12 in pile. Because the housings are then within the tool's reach, the software ceiling stays 1.12 m (the 1.25 m decision of the same morning, #157, withdrawn); a refused transit stops for the operator. Fiducial tags sized at 0.56 px/mm; the scenario suite and the pre-scan A/B to be re-run at 1.2 m before the pre-scan default changes. |
| Overhead layout (superseded 2026-12-21) | PAIR of RealSense D455s straight down at 1.64 m, one over the pile at (0, 0.457) and one over the pads at (0, -0.457), no ceiling over the arm, with the triggered wrist pre-scan for the hover views the overhead cannot see past the arm (owner, 2026-12-20 ~21:00 UTC, from results/area-3-view-fusion-v2.md "D455 profile": the 95 mm baseline gives one camera at 1.64 m the parked ranking of a D435 at 1.2 m, P@5 0.82 against 0.85; at the hover any single overhead camera is held to 0.72 by the arm and the pre-scan takes it to 0.94; the D455 quad at 1.2 m would score 0.97 / 0.93 but keeps the 1.17 m ceiling). Chosen over the Gemini 335L for one SDK across the wrist D405, Viam's RealSense module and UFACTORY's vision code. A model from the baseline, not a measurement: the bench day checks it (one D455 beside the D435s at 1.2 and 1.64 m, to be bought). Supersedes the quad decision of 2026-12-19, kept below for the record; the 1.2 m ceiling layers (#66, PR #100) become belt-and-braces rather than a requirement. Issue #150. |
| Overhead layout (superseded 2026-12-20) | Quad of four D435s straight down at 1.2 m at (+-0.55, +-0.457) (owner, 2026-12-19, from results/area-3-view-fusion-v2.md: covers 0.999 of the table with the arm over the pile, top-5 precision 0.85 against 0.58 at 1.64 m, merges with 0.0 mm exact-depth spread; four at 1.64 m add no detail). Five or more D435s are in inventory. Before any mount is lowered: check the arm's transit poses over a full sort against a 1.2 m ceiling and add a planner ceiling; then run heap and high40 with the quad feeding the ranking. The native 87 deg depth view against the 69 deg colour view is not settled (independent-pixel noise model). |
| OAK cameras | If OAK cameras are used, the OAK-D Pro / OAK 4 D Pro PoE (dot projector, 75 mm baseline, 77 x 53 deg depth, on-camera inference), not the LR (no projector) or the Wide (owner asked for the best fit, 2026-12-19; docs/camera-options-2026-12-19.md). Modelled only, as noise profile OAKDPRO. |
| Wrist pre-scan policy | Triggered, not per round (owner, 2026-12-19): scan once, keep the ranking as a pick plan, check each planned target against the overhead frame, rescan on target change, pile-top shift, large-area change, failed or empty pick, refused pair or stack, or an exhausted plan; one-pose local rescan before a full one; pose set unchanged. Being built and measured (area-3-prescan-adaptive). |
| Cloud GPU lane | DigitalOcean GPU Droplet, RTX 4000 Ada at $0.76 per hour in tor1, for headless scenario campaigns in parallel with the local card (owner, 2026-12-19; cloud/do-lane/README.md). A/B comparisons stay on one host and every row names its host. The owner holds the API token, the create approval and the teardown. |
| Set-down and pick contact | Stack heights come from the cameras (pad camera plane fit per pad, branch area-3-pad-height); the 850's UFACTORY 6-axis F/T sensor (docs/force-sensor-2026-12-19.md) is a safety backstop that stops a descent on early contact, at the pick and the set-down, never the release trigger; the phone is released from a short planned drop of about 10 mm (owner, 2026-12-19, after the high40 replay showed phones pressed into stacked pads). Branch area-4-force-setdown. |
| Phone on its edge | A phone standing on a long edge or end may be nudged over with the arm only when it is the last item on the table (owner, 2026-12-19): no neighbour to knock, and the overhead view is re-read after the nudge. Otherwise it is left for the operator as today (results/area-11-edge-cases.md, on_edge and on_end). Not built yet; after area-4-force-setdown merges, since the nudge is a guarded sideways push through the same contact primitive. |
| Tilted phones at the pick | Queued 2026-12-19 (owner, after the high30 replay: an iPhone 6 at 19 deg was taken straight down, carried tilted and dropped 71 mm off the pad). Today the tool is always vertical, the loop measures tilt but only ranks tilted phones last (FLAT_ENOUGH_DEG 10) and lowers the carry height, and the simulated cup seals at any tilt. Owner, later the same day: angle the tool toward the face for the grip, at least partly, because the 850's cup is small with little flex; so the tilted approach is the primary policy and defer is the fallback where the wrist cannot reach. Owner, 22:50 the same day: align to the surface BY DEFAULT and do not depend on the cup's compliance unless required; the loop change does not wait for the bench seal measurement (that only sets the threshold); started as issue #21. Work: (1) a tilt-limited seal in the sim from the real cup's limit (assume a stiff cup); (2) above the limit, either approach along the face normal (the 850's wrist can; needs a non-tool-down IK target and a reach check in the pile) or defer the phone until the pile changes, with the last-item nudge rule; (3) measure on high30 and high40, where 18 to 25 deg tilts occur. Branch area-4-tilt-pick; the study and the IK part start now, the loop change waits for area-4-force-setdown to merge. |
| Reject area, pads, cap | Confirmed by the owner 2026-12-19 (asked in the plan review, issue #42): a reject area for non-phone objects and stuck pairs, three pads per brand, stack cap 8. Landed on branch issue-2-reject-zone (issue #2; the stopped agent's area-4-reject-zone-wip rebased onto fix/wrist-cam-tilt after the force-sensor merge, its stale lock edits dropped): reject zone at azimuth 174 deg, 0.70 m, 0.20 x 0.14 m, flat 3 x 3 grid of 9 set-downs; 18 pads (0.17 x 0.09 m, two arcs at 0.46 and 0.70 m, 61 mm apart at least) filled in order; SortSettings.max_stack = 8 per pad (24 per brand); the guarded set-down path treats reject as flat; pad_height uses each pad's footprint. Rerun at seed 100, commit a7aafca: stuck_pair 6/6 with both pairs (4 phones) in reject and 0 operator; clutter 12/13, 4 rejected (non-phones and units), 3 operator; stuck_stack 7/7, stack refused and rejected (scorer finds one of its phones there); drop_30 5/12, 3 of 5 drops found at predicted spots. Details: results/area-11-edge-cases.md, hand-over of 2026-12-20. |
| Bench day | Owner, 2026-12-19: half a day NEXT week (not this week) with the boom D435s, real phones and the vacuum cup: measure the D435 depth-noise profile at 1.2 and 1.64 m (bench A), and the same for one D455 beside them if it has arrived (the pair decision of 2026-12-20 rests on the baseline model until then). The vacuum gripper is not on hand (issue #41), so the cup's seal against tilt (bench B) waits for it to arrive with the 850; until then the stiff-cup seal angles stay assumptions. docs/bench-day.md to be prepared first (issue #10). |
| Hardware dates | Owner, 2026-12-19: tables and pipe frame arrive within two weeks; the UFACTORY 6-axis F/T sensor is ordered with the 850 (measure its flange height on arrival, cell/tools.py FT_SENSOR_HEIGHT_M). Board milestones set accordingly. |
| GPU lock | Owner, 2026-12-19: the local GPU lock stays ONE slot (the eGPU dock's stability comes first); the Hyperstack VM is the second queue slot. The two-job concurrency test (issue #9) is not planned. |
| Owner feedback loop | Owner, 2026-12-19: observations from replays go through a review web page on the Tailscale network (session started that evening): one GitHub issue per observation labelled owner-feedback with the pick's RESULT block, a frame grab, video time, scenario and seed, severity and a guessed area label attached; the coordinating session triages each one (what it is, which issue it joins, when) before any work starts; nothing depends on a chat session. |
| Review hub | Owner, 2026-12-19 evening: the Tailscale review page is to grow into the review-and-decision hub (docs/review-hub-plan-2026-12-19.md, eight panels as issues #58 to #65); first panels: close the loop (triage replies on the page), decision queue (one-tap answers to needs-owner issues) and live status (both GPUs, cloud cost, CI). GitHub stays the record; the page never moves hardware. |
| Parallel work | 3 to 4 sessions at once: one GPU-heavy, one arm or Viam, one or two code and planning. PLAN-v2.md (in progress) lays out the areas. |

## Decisions added 2026-12-19 (from the owner)

| Topic | Decision |
|---|---|
| Reject area (2026-12-19) | The cell gets a REJECT area, a seventh zone `reject` in `pad_layout()`: a holding place for what is not a sortable phone, an object the loop gripped that is not a phone (charger, box, case, coil) and a unit the after-lift check refuses as not one phone (a stuck pair or stack). Distinct from the unknown pad, which stays for phones whose brand could not be read; the brand set stays six and nothing ever goes from reject to a brand pad. Placed at azimuth 174 deg, 0.65 m (just past the west end of the pad arc), 0.22 x 0.16 m with the long side radial: 78 mm clear of the apple pad, 0.47 m from the station, corners at 0.76 m, inside cam2's footprint. A refused unit goes straight to reject (one set-back first only when the thickness refusal is within 1 mm of the limit); a gripped non-phone is carried there when the hold is sound after the lift (else released and marked a stray for the clean-up, which tries once more and then lists it for the operator); set-downs are flat on a 3 x 3 offset grid, never stacked. Details and numbers: results/area-11-edge-cases.md, "Reject area". |
| Three pads per brand (2026-12-19) | THREE pads per brand instead of one: 18 brand pads (apple, samsung, google, motorola, other, unknown: three each) plus the reject zone, all under cam2 and inside the 0.80 m tool-down reach. Names `apple-1`, `apple-2`, `apple-3` (`cell.geometry.brand_of_pad`, `pad_names`); the brand set stays six and the classifier is untouched. Layout: two concentric arcs on the south half, pads 0.17 x 0.09 m with the long side radial: twelve on the outer arc at 0.70 m (azimuth 192 to 348 deg, two per brand west to east, the brand's -2 and -3) and six on the inner arc at 0.46 m (one per brand, its -1, at 188, 211, 234 and 306, 329, 352 deg, the middle left open for the station, which does not move at (0, -0.33)); 61 mm minimum between any two pads, 59 mm from the station, corners 0.38 to 0.79 m from the base, every pad wholly inside cam2's footprint and south of the seam. The reject area moved to the west end of the outer arc (azimuth 174 deg, 0.70 m, 0.20 x 0.14 m long side along the arc, 55 mm from apple-2; the 50 mm rule of this layout replaces the 60 mm one). The loop fills a brand's pads in order and moves to the next when the current one reaches the stack cap; only when all three are full does the brand's phone go to the operator list ("pads full", console count). Since 2026-12-20 14:50 UTC (owner, issue #98) that stops the run instead: no new pick, other brands are not sorted first, stop reason "pads full for <brand> (code -915)" and one operator item (results/area-4-overflow-stop.md). Stack cap confirmed by the owner: `SortSettings.max_stack` = 8 per pad, 24 per brand. A phone already on the cup when its brand's pads are full goes to a free unknown pad. |
| Drops seen in the carry (2026-12-19) | The hold is watched during every carry move (SimArm at every physics step; the real arm's vacuum held bit through `cell.arm.HoldWatcher`, a hook for MirrorArm and ViamArm, not wired); the carry stops at the step the hold is lost and the TCP position and time go on the PickResult; one wrist frame looks for the fallen phone (`drop_seen_at`); the clean-up scans the predicted spots first and reports found-at-predicted-spot against found-by-full-scan. |

## The cell, as the sim will build it

Units are metres in the sim. World origin is the arm centre mark on the seam,
tabletop at z = 0, x along the seam, y across it, z up. That is also the
arm's base frame, so sim and SDK coordinates agree (the SDK uses mm).

| Item | Dimension |
|---|---|
| Tables | Two Uline H-9625-SMAP, each 2.438 x 1.219 m, long sides together, top at 0.890 m above the floor, 44 mm maple top; a seam gap to be measured |
| Columns | Four, 42.2 mm pipe, centres 2.235 m apart (1.1175 m from centre each way), 1.238 m (48-3/4 in) tall above the tabletop (frame v4, 2026-12-21, docs/frame-build-v4-2026-12-21.md; v3 was 1.676 m) |
| Top ring | Four rails at 1.238 m (v3: 1.676 m) |
| Lower ring | Four rails at 0.627 m (0.610 m below the top ring; v3: 1.066 m). At the edge of a tool-horizontal stretch (tip 1.10 m at that height against the rail at 1.096 m): the reduced-mode TCP boundary of +-1050 mm keeps the tip inside |
| Braces | Eight, 0.559 m, column to top rail, 0.38 and 0.48 m below the top rail |
| Camera pipes | Two, parallel to the seam, at y = +0.46 and y = -0.46 m, resting on the top ring (axis 1.280 m; v3: about 1.70 m) |
| Cameras | One RealSense D455 per pipe, in line with the arm centre (x = 0), lens straight down at 1.20 m, underside at 1.168 m or higher (the 1.12 m software ceiling plus 50 mm; v3: D435 at 1.64 m, underside 1.50 m) |
| Lights | Four LED bars, one per lower-ring rail (0.67 m), centred, aimed up at the diffusing cover on the top ring and camera pipes (about 1.36 m); light-v3 on v4 (PR #164): table mean 204, std 6, no saturation, no bands from the camera pipes |
| Arm | Base at the origin; reach about 0.85 m plus tool |

Numbers that follow from this (to be confirmed by the sim in Phase 1):

- D435 colour at 1280x720 has a 69 x 42 degree field. From 1.55 m it sees
  about 2.15 x 1.21 m, 0.6 px/mm: a 150 x 75 mm phone is about 90 x 45 px.
  The wide axis runs along the pipe, so the two cameras together cover about
  2.1 m along the seam and 2.1 m across it, with 0.3 m of overlap at the seam.
  That matches the arm's reach circle; the table corners are outside both.
- D435 depth at 1.5 m is good to a few centimetres. It cannot tell a phone
  lying on another phone (8 mm) from one on the table. Overlaps must come
  from colour cues or from the wrist camera.
- D405 at 0.25 m sees about 0.47 x 0.28 m at 2.7 px/mm with depth good to
  under a millimetre. It resolves stacking and refines the pick point.
- Overhead cameras locate; the wrist camera inspects and confirms. The
  software is built that way.

## Progress (updated 2026-12-17 evening)

Done: Phase 1 steps 1 to 4, 6 and 7 (cell model, cameras, 850 swap, tool
study, lighting with even light, bars, lit cover flat and pitched);
clearance against the frame; Phase 2 steps 1, 2, 3 and 7 (arm interface
with real and fake backends, SimArm on the Isaac 850 with a surface-gripper
cup, ground-truth perception, calibration routine proved on synthetic data);
Phase 3 step 1 (eight textured phone stand-ins with labels). First
pick-and-place through the interface placed a phone 1 mm from its target.
Status 2026-12-18 early: the sorting loop runs end to end in both modes,
the sim-only arm with the controller as IK oracle (10 of 10 on one pile,
29 of 34 over four random piles, 12 s per cycle, about 300 phones/hour at
conservative speeds) and the controller-driven mirror (8 of 8, 13 s per
cycle in real time). Decision: the oracle arm is the daily driver, the
mirror the verification mode. Cameras render only for snapshots. The loop
now runs on camera perception (overhead masks + depth to locate, wrist depth
to refine height and tilt): 10 of 10 at 12.3 s per cycle; only the per-phone
mask and the model label are still synthetic. The calibration board rendered
in the sim on the flange solves the overhead camera to 0.4 mm and 0.03 deg
(calib-v3); twice the motion speeds give 23 of 24 at 6.9 s per cycle, about
520 phones/hour (sort-bench-fast.log). Next: the Phase 3 training-image writer and a first detector to replace the mask
stand-in, and the Viam evaluation, now started: viam-server 1.0.0 runs locally from a hand-written config with no account,
the Python SDK connects, and the UFACTORY module (built from source, one simulator patch) drives the Docker 850 through
Viam with joint reads in 0.6 ms and moves landing within 0.06 deg (RESULTS.md, Control stack: Viam;
config and patch under viam/). ViamArm (`cell/arm_viam.py`) runs the arm contract over Viam against the same controller with
moves landing within 0.2 mm. The sorting loop runs through Viam with the Isaac mirror following (mirror-v2: 8 of 8 at 14.0 s,
against 12.7 s through the SDK; transits capped at 40 deg/s because the module's servo streaming
trusts the client's speed). A Python Viam camera module now serves Isaac's colour, depth and point clouds (viam/sim_camera,
2 to 30 ms per fetch, table plane recovered within 1 mm). The Phase 3 detector runs as a Viam vision service on those frames (detections in 34 ms, 7 of 8
phones, object point clouds in 51 ms). The motion service plans straight lines within 0.4 mm and routes round declared obstacles; with it
the Viam mirror sort ran 8 of 8 at 13.2 s (audit 2026-12-18: that run and the 14.1 s one used the module's own moves, not the motion service; a planned loop run is still to be measured). The cup and the cell (tables, frame) are declared to the
planner, which lifts the cup over obstacles and refuses lines through them in the standalone probes (the loop figure of 14.1 s with every
move planned). Left on the Viam side: the RealSense module for the real cameras and a Viam account. Elsewhere:
a classifier worth the name for the model identity.

Also done: the reach map from the 850 controller's own IK (0.15 to 0.80 m
tool-down, pile and zones all inside); control stack step 1 (UFACTORY's
Docker controller running on localhost, real SDK against it, zero pose and
error codes confirmed, SimArm's flange offset corrected to zero); the
sorting loop as a module with fake-arm tests. Running or next: control stack
step 2 (MirrorArm: controller motion, Isaac physics and cameras) sorting a
pile, the batch benchmark on it, rendering the calibration board in the sim,
the analytic or controller IK for reachability checks inside the loop,
drop-zone layout once the real model list is known. Numbers for everything
are in RESULTS.md.

## Control stack (added 2026-12-17 evening; it was missing from the first plan)

Three layers, each with a choice. What exists today is the first option in
each row; the sim's own IK was never meant to be the real cell's planner.

| Layer | Today (sim only) | Vendor path | Platform path |
|---|---|---|---|
| Motion: IK, interpolation, limits | `cell/ik.py` Jacobian IK plus trapezoidal TCP profiles in `SimArm`; no planner, no branch choice, fails near the base | The xArm controller: `set_position` does its own linear interpolation, joint limits, speed and acceleration handling. UFACTORY ships this controller as a Docker simulator (Studio on port 18333, SDK ports 502 to 504 and 30000 to 30003), reachable with the real Python SDK | Viam's motion service: collision-free planning against a frame system with obstacles; the `viam:ufactory` module executes on the arm and applies vendor protections |
| Device access | `SimArm` behind the `cell/arm.py` contract | `RealArm` over `xarm-python-sdk`, identical calls against the Docker controller or the real 850 | Viam components: arm and gripper from `viam:ufactory`, cameras from `viam:camera:realsense`, plus data capture and remote access |
| Physics, cameras, suction | Isaac Sim: PhysX, RTX cameras, surface-gripper cup | none (the Docker simulator moves joints; it does not simulate force, contact or cameras) | none; Viam consumes images and poses, it does not simulate |

Recommended shape: the sorting program talks to a controller through the
SDK contract; in development that controller is UFACTORY's Docker simulator,
and Isaac Sim mirrors its reported joint angles to provide physics, suction
and the three cameras. Then the motion semantics, error codes and timing in
development are the vendor's own, and the swap to the real 850 is an IP
address. Our Jacobian IK stays as the mirror's fallback and for sweeps. An
analytic IK for the 850 (spherical wrist, eight closed-form branches) is a
day's work and makes "unreachable" a definite answer instead of a timeout,
which the sorting loop needs whichever controller is used. Viam sits above
either: if the cell will run on Viam, its motion service replaces hand-written
approach paths and its RealSense module replaces our capture code, and the
Docker-plus-Isaac rig becomes Viam's development target. Viam's xArm6
pick-and-place tutorial with a wrist D435 is close to this cell.

Steps this adds:
1. Pull the UFACTORY Docker simulator, start a 6-axis 850 (model code to be
   confirmed; the guide lists xArm 5, 6 and 7), connect `RealArm` to it, run
   the existing `tests/test_arm.py` contract against it. Note what differs
   from `FakeArm` and `SimArm` (codes, timing, limits).
2. `MirrorArm`: Isaac follows the Docker controller's joint angles each frame;
   suction and cameras stay Isaac's. The sorting loop then runs against the
   vendor controller unchanged.
3. Analytic IK for the 850 in `cell/ik850.py`, used by `SimArm` for
   reachability and branch choice; compared against the Docker controller's
   `get_inverse_kinematics` if the SDK exposes it (it does in the API list).
4. If Viam is chosen: `viam-server` with the ufactory and realsense modules,
   our sorting loop ported to the Viam SDK, Isaac as the simulated backend;
   evaluate its motion service on the pile approach.

## Phase 1: digital model and frame check (week 1)

Goal: a scene that matches the build instructions, and numbers that say
whether the frame, cameras and arm work together. Deliverable: a section in
RESULTS.md with images, pixel sizes, coverage, reach and clearance figures.

1. `cell_geometry.py`: one module holding every dimension above (inches
   converted once), used by all later scripts. Change a number here and
   every script follows.
2. `cell-v1.py`: build the platform: two table tops with the seam gap, the
   four columns, both rings, eight braces, two camera pipes, all as cylinders
   of 42.2 mm, plus the arm base plate. Overhead view and a side view saved.
3. `cell-v2.py`: the two D435s on the pipes and the D405 on the wrist with
   correct fields of view and resolutions (the Isaac library has a D455
   body; the D435 and D405 optics are set by focal length). Print px/mm at
   the tabletop, the footprint of each camera, the overlap, and the pixel
   size of a phone at the centre and at the edge of reach.
4. `cell-v3.py`: swap in the `uf850` model from the Isaac library (the Lite6
   stays as a fallback). Retune its joint drives to the 850's spec: the Lite6
   asset's drives are weak (joint 4 turns at 6 deg/s with the shipped
   effort cap; see RESULTS.md). Print the retuned speeds.
5. `reach-v1.py`: with the v4 IK, sweep a grid of tabletop points at pick
   height with the tool pointing down and record which are reachable, with
   which joint margins. Output a reach map image over the table. Also check
   clearance of the arm's full upright reach to the lower ring and camera
   pipes (the document assumes 1.40 m at the camera positions).
6. `tool-v1.py`: stand-in tools for the comparison the decision needs: the
   UFactory vacuum gripper and a finger gripper, each at its real length and
   width. Report what each can pick from a pile of touching and overlapping
   phones (suction lifts one from the top; fingers need a gap) and how much
   of the reach each keeps. Recommendation goes in RESULTS.md.
7. Lighting switch: `EVEN_LIGHT` keeps the dome light; `BAR_LIGHTS` adds four
   rectangular lights on the lower ring aimed at the centre. Compare overhead
   images of a glossy dark phone under both.

## Phase 2: sorting software against the sim (weeks 1 to 2)

Goal: the pick-and-sort program running end to end in the sim behind an
interface that the real 850 will satisfy unchanged.

1. `cell/arm.py`: an `Arm` interface with the subset of the xArm SDK the
   program needs: `set_position(x, y, z, roll, pitch, yaw, speed, wait)`,
   `get_position()`, `set_servo_angle(...)`, `get_servo_angle()`,
   `set_vacuum_gripper(on)` or `set_gripper(...)`, state and error reporting.
   Two backends: `SimArm` (Isaac, the v4 IK plus a motion profile at the
   850's speeds) and `RealArm` (a thin wrapper over `xarm-python-sdk`,
   installed in the venv, untested until the arm arrives). Same base frame,
   mm and degrees, so a script written against one runs on the other.
2. Suction in the sim: phones become rigid bodies with collision; the tool
   uses `isaacsim.robot.surface_gripper`, which attaches on contact and
   releases on command. A finger gripper variant if Phase 1 points that way.
3. `cell/perception.py`: `find_phones(overhead_images) -> poses` and
   `classify(wrist_image) -> model`. First versions read the sim's ground
   truth so the manipulation side can be built and measured; the vision
   model replaces them later behind the same calls.
4. `sort-v1.py`: the loop. Scan from overhead, pick the top-most unobstructed
   phone, move the wrist camera over it (v4), confirm and refine the pose,
   descend, grip, lift, carry to the drop zone for its model, release,
   re-scan. Handles face-down phones and phones lying on others.
5. Drop zones: defined in `cell_geometry.py` within reach, one per model
   group, as marked rectangles on the tabletop. Stacking within a zone or
   tiling across it is a parameter.
6. Batch runs: `sort-bench-v1.py` runs N random layouts headless and reports
   cycle time per phone, success rate, misses, and any contact between the
   arm and the frame, other phones or the table. Entries in RESULTS.md.
7. Calibration path: the real cell needs overhead-camera-to-base and
   wrist-camera-to-flange transforms. `calib-v1.py` renders a ChArUco board
   in the sim and solves both the same way they will be solved on the real
   arm, then compares to the known sim transforms. The real-arm routine is
   then already written.

## Depth and point clouds (decided 2026-12-17 evening)

Every sim camera renders depth already and Replicator can emit point clouds;
nothing uses them yet because the sorting loop runs on ground truth. Plan:
the wrist D405 (sub-millimetre at 0.25 m) supplies the three numbers each pick
needs, face height, tilt and whether a neighbour lies on top, behind the same
Detection records the ground-truth stub fills today; the overhead D435 depth
(centimetres at 1.6 m) is a coarse occupancy and pile-height cue only.
Rendered depth is perfect; real RealSense depth has holes on dark glossy
screens and distance-dependent noise, so a noise model or real captures are
needed before depth-based logic is trusted. Point clouds and depth go into
the Phase 3 training writer.

## Phase 3: synthetic training images (week 3)

Goal: labelled images from the sim's cameras in a format a detector trains on,
with enough variation to be worth training on.

1. Phone stand-ins with randomised screen and back textures, logos, sizes
   and cases, face up and down, touching and stacked. Real scans or CAD can
   replace them later without changing the pipeline.
2. Domain randomisation: lighting (even, the four bars, each bar's intensity
   and colour), table finish, camera pose jitter, layout.
3. A Replicator writer for RGB, depth, 2D boxes, instance masks and model
   labels from both overhead cameras and the wrist camera, in COCO format.
   Throughput from the camera_load numbers: about 40 fps for one camera,
   less with annotators; estimate images per hour and run long jobs headless.
4. A small detector trained on the output as a smoke test, evaluated on
   held-out sim layouts; later on real photos.

## Cross-cutting

- Repo layout: `cell/` package for shared code (geometry, arm interface,
  perception, utilities), versioned scripts at the top level, RESULTS.md for
  numbers, this file for the plan. Each step ends in a commit.
- libxml2: try a user-space copy on the library path so the asset importer
  loads; that opens URDF and CAD import (a custom tool, a scanned phone).
  No system packages.
- GPU: 16 GB on a Gen2 x4 link. Keep images on the GPU where possible; the
  camera_load numbers (43 fps for one 720p camera, 13 for five) set the budget.
- The CPU governor sits on powersave. Changing it needs your say-so; the
  plan does not depend on it.
- Isaac Sim 6.2 rc on Ubuntu 26.04 is unsupported. Anything that fails
  oddly gets a minimal reproduction before a workaround.

## Risks

- The `uf850` asset may differ from the real arm (drive tuning, tool flange,
  joint limits). Checked against the 850's datasheet in Phase 1 step 4.
- Suction physics in the sim is an approximation. The grip success numbers
  from Phase 2 say when the tool can lift, not how well a real cup seals.
- Sim-to-real gap in images. Phase 3 is only worth much once real photos
  exist to compare against.
- The ROS 2 bridge does not start on 26.04. The plan avoids ROS entirely.

## Decisions needed from you (not blocking the start)

1. Tool: vacuum or finger gripper. The tool study (RESULTS.md) says suction;
   the sim now assumes a single 30 mm cup on a 200 mm stalk.
2. The list of phone models or brands to sort, and so how many drop zones.
3. Where on the table phones are placed for pickup (which side of the seam,
   how large an area) and where the drop zones may go.
4. D435 resolution and frame rate you plan to run on the real cameras.
5. Table finish (bare maple, mat, paper) for the sim's table texture.
6. The measured seam gap once the tables are set.
7. Lighting: the bars on the lower ring put mirror images of themselves into
   the overhead cameras at 0.7 to 0.9 m from the centre; a lit white cover
   (flat or pitched, your choice by construction) removes the problem. Which
   way will the real cell go?
