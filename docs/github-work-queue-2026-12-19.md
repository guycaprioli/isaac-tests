# GitHub work queue, 2026-12-19

Every piece of work is an issue in guycaprioli/isaac-tests. This file lists the first 46 issues, made from docs/plan-review-2026-12-19.md, PLAN.md, PLAN-v2.md, the `results/*.md` hand-overs and the unmerged branches.

## Conventions

- Start from an issue. Branch `issue-<n>-<topic>`, or the existing `area-N-topic` branch with the issue named in the PR. The PR closes the issue (`Closes #n`). CI must be green.
- Results files stay the evidence, PLAN.md the decisions, issues the state.
- Labels: `area-1` to `area-11` and `area-cloud` (PLAN-v2 areas); `needs-bench` (real cameras, cup, arm); `needs-gpu` (Isaac run under the GPU lock); `needs-owner` (owner decision); `in-flight` (a branch exists); `agent-ok` (no GPU, no hardware, no shared-file conflict, safe for an outside agent); `wip-salvage`.
- Milestones: Close-out of in-flight branches; Bench day 1 (cameras, cup, phones); Arm delivery; Phase 3 synthetic data.
- Board columns (Now / Next / Blocked (bench or owner) / Done) are recorded per issue below. The GitHub Project could not be created: the gh token lacks the `project` scope (`gh auth refresh -s project,read:project` is owner-only). Until then, filter issues by milestone and label.
- Outside agents (Codex, Gemini, Jules): take only `agent-ok` issues; AGENTS.md and GEMINI.md point to CLAUDE.md. Never run anything that needs the GPU, cameras or arm.

## Issues

| # | Title | Labels | Milestone | Column | Source |
|---|---|---|---|---|---|
| #1 | area-3: commit quad-low WIP and run the arm-transit ceiling check | area-3, in-flight, needs-gpu, wip-salvage | Close-out of in-flight branches | Now | docs/plan-review-2026-12-19.md 4.1 #1; branch area-3-quad-low; PLAN.md row 'Overhead layout' |
| #2 | area-11: salvage-merge reject area, 3 pads per brand, stack cap 8 | area-11, in-flight, wip-salvage, needs-owner | Close-out of in-flight branches | Now | docs/plan-review-2026-12-19.md 3.6, 4.1 #2; branch area-4-reject-zone-wip; results/area-11-edge-cases.md |
| #3 | area-4: merge force set-down guard with defaults off | area-4, in-flight, needs-gpu | Close-out of in-flight branches | Now | docs/plan-review-2026-12-19.md 4.1 #3; branch area-4-force-setdown; results/area-4-motion.md |
| #4 | area-9: salvage GPU-leak diagnosis and cell.memwatch; adopt a workaround | area-9, in-flight, wip-salvage, needs-gpu | Close-out of in-flight branches | Now | docs/plan-review-2026-12-19.md 3.6, 4.1 #4; branch area-9-gpu-memory-leak-wip; results/area-9-machine.md |
| #5 | area-3: finish triggered pre-scan runs at 3 seeds and merge | area-3, in-flight, needs-gpu | Close-out of in-flight branches | Now | docs/plan-review-2026-12-19.md 4.1 #5; branch area-3-prescan-adaptive; results/area-3-view-fusion.md |
| #6 | area-4: keep tilt-pick study, do not wire into the loop yet | area-4, in-flight | Close-out of in-flight branches | Blocked (bench or owner) | docs/plan-review-2026-12-19.md 4.1 #6; branch area-4-tilt-pick; PLAN.md row 'Tilted phones at the pick' |
| #7 | area-10: delete 48 merged worktree branches and drop abd5816 | area-10 | Close-out of in-flight branches | Next | docs/plan-review-2026-12-19.md 3.6, 4.1 #7 |
| #8 | area-10: freeze the pre-hardware baseline on the merged tree | area-10, needs-gpu | Close-out of in-flight branches | Next | docs/plan-review-2026-12-19.md 4.2; PLAN-v2.md week 4 |
| #9 | area-9: two-job concurrency test on the local GPU | area-9, needs-gpu | Close-out of in-flight branches | Next | docs/plan-review-2026-12-19.md 1 (line 4), 4.2; results/area-9-machine.md |
| #10 | area-6: write docs/bench-day.md with exact commands for items A to E | area-6, agent-ok | Bench day 1 (cameras, cup, phones) | Next | docs/plan-review-2026-12-19.md 4.2, 4.3 |
| #11 | area-3: noise-fit script producing a D435_MEASURED depth-noise profile | area-3, agent-ok | Bench day 1 (cameras, cup, phones) | Next | docs/plan-review-2026-12-19.md 4.2; results/area-3-view-fusion-v2.md |
| #12 | area-6: bench A, D435 noise on a flat board and on 10 phones | area-6, needs-bench, needs-owner | Bench day 1 (cameras, cup, phones) | Blocked (bench or owner) | docs/plan-review-2026-12-19.md 3.5, 4.3 A |
| #13 | area-8: bench B, DP-30 seal against tilt and surface | area-8, needs-bench, needs-owner | Bench day 1 (cameras, cup, phones) | Blocked (bench or owner) | docs/plan-review-2026-12-19.md 3.5, 4.3 B; results/area-8-tools.md |
| #14 | area-1: bench C, one presorted lot through the brand classifier | area-1, needs-bench | Bench day 1 (cameras, cup, phones) | Blocked (bench or owner) | docs/plan-review-2026-12-19.md 4.3 C; results/area-1-brands.md |
| #15 | area-6: bench D, live table-frame calibration with the A4/A3 board | area-6, needs-bench | Bench day 1 (cameras, cup, phones) | Blocked (bench or owner) | docs/plan-review-2026-12-19.md 4.3 D; results/area-6-hardware.md; results/calibration.md |
| #16 | area-3: bench E, dump 20 phones and measure tilt and stacks with the D405 | area-3, needs-bench | Bench day 1 (cameras, cup, phones) | Blocked (bench or owner) | docs/plan-review-2026-12-19.md 3.3, 4.3 E |
| #17 | area-6: level the boom cameras and write results/area-6-cameras.md | area-6, needs-bench | Bench day 1 (cameras, cup, phones) | Blocked (bench or owner) | docs/plan-review-2026-12-19.md 1; results/area-6-hardware.md; results/area-2-data.md |
| #18 | area-5: run the detector on a real D435 frame through Viam | area-5, needs-bench | Bench day 1 (cameras, cup, phones) | Blocked (bench or owner) | results/area-5-viam.md hand-over; results/area-6-hardware.md |
| #19 | area-1: fine-tune classifier on real crops | area-1, needs-bench | Bench day 1 (cameras, cup, phones) | Next | results/area-1-brands.md; docs/plan-review-2026-12-19.md 4.4 |
| #20 | area-3: rerun the frozen baseline with D435_MEASURED and the measured seal limit | area-3, needs-gpu, needs-bench | Bench day 1 (cameras, cup, phones) | Blocked (bench or owner) | docs/plan-review-2026-12-19.md 4.4 |
| #21 | area-4: wire tilt-aware pick and last-item nudge into the loop | area-4, needs-gpu | Bench day 1 (cameras, cup, phones) | Blocked (bench or owner) | PLAN.md rows 'Tilted phones at the pick', 'Phone on its edge'; branch area-4-tilt-pick; docs/plan-review-2026-12-19.md 4.4 |
| #22 | area-4: drop recovery at DROP_RATE 0.1 on 20 and 40 phones | area-4, needs-gpu | Close-out of in-flight branches | Next | results/area-4-drop-recovery.md hand-over (cell/cleanup.py, _cleanup_pass in cell/sorting.py) |
| #23 | area-4: bench the blended approach and flip the two defaults | area-4, needs-gpu | Close-out of in-flight branches | Next | results/area-4-motion.md hand-over |
| #24 | area-3: wire stack_top_fn from pad-height into sort_pile and compare with dead reckoning | area-3, needs-gpu | Close-out of in-flight branches | Next | results/area-3-pad-height.md hand-over |
| #25 | area-5: verify planned transits in mirror-v2 after the cell/arm_viam.py fix | area-5, needs-gpu | Close-out of in-flight branches | Next | results/viam.md hand-over; docs/plan-review-2026-12-19.md 3.9 |
| #26 | area-7: add cam2 to the sim camera publisher and Viam sim configs | area-7 | Close-out of in-flight branches | Next | results/area-7-layout.md hand-over |
| #27 | area-8: test five redundant cup welds against one weld in PhysX | area-8, needs-gpu | Bench day 1 (cameras, cup, phones) | Next | results/area-8-tools.md hand-over (tool-v2.py) |
| #28 | area-9: check-isaac-v1 | area-9, needs-gpu | Close-out of in-flight branches | Next | docs/plan-review-2026-12-19.md 1 (area 9); PLAN-v2.md area 9 |
| #29 | area-3: correlated-pixel depth noise model for view fusion | area-3, agent-ok | Bench day 1 (cameras, cup, phones) | Next | results/area-3-view-fusion-v2.md hand-over |
| #30 | area-1: replace the nexus_5 back placeholder mark | area-1, agent-ok | Phase 3 synthetic data | Next | results/area-1-brands.md hand-over |
| #31 | area-3: segmentation head (area 3 step 4) | area-3, needs-gpu | Phase 3 synthetic data | Next | results/area-3-perception.md hand-over |
| #32 | area-4: train the detector on wrist frames | area-4, needs-gpu | Phase 3 synthetic data | Next | results/area-4-drop-recovery.md hand-over; results/phase-3-data.md |
| #33 | area-2: realism-v1 and 300 real images, the sim-to-real gap number | area-2, needs-bench | Phase 3 synthetic data | Blocked (bench or owner) | results/area-2-data.md hand-over; docs/plan-review-2026-12-19.md 1 |
| #34 | area-cloud: fix the bootstrap 'controller SDK check failed' on the HS VM | area-cloud, needs-gpu | Close-out of in-flight branches | Next | docs/plan-review-2026-12-19.md 4.6, 3.7; cloud/ READMEs |
| #35 | area-cloud: 3-seed A/B repeats on the cloud lane | area-cloud, needs-gpu | Close-out of in-flight branches | Next | docs/plan-review-2026-12-19.md 4.6, 3.9 |
| #36 | area-11: rerun the edge-case campaign on the merged tree | area-11, needs-gpu | Close-out of in-flight branches | Next | results/area-11-edge-cases.md; docs/plan-review-2026-12-19.md 3.6 |
| #37 | area-6: arm bring-up, stage 1 (reduced mode) and re-measure swept speeds | area-6, needs-bench | Arm delivery | Blocked (bench or owner) | results/area-4-motion.md and area-5-viam.md hand-overs; PLAN.md row 'Control path' |
| #38 | area-4: 850 stop latency and guarded descent measurement | area-4, needs-bench | Arm delivery | Blocked (bench or owner) | docs/plan-review-2026-12-19.md 3.5; docs/force-sensor-2026-12-19.md; results/area-8-tools.md |
| #39 | area-7: frame and tables as built, 18-pad layout check | area-7, needs-bench, needs-owner | Arm delivery | Blocked (bench or owner) | results/area-7-layout.md; docs/plan-review-2026-12-19.md 3.4 |
| #40 | Owner: can you give half a day this week to a bench session? | area-6, needs-owner | Bench day 1 (cameras, cup, phones) | Blocked (bench or owner) | docs/plan-review-2026-12-19.md section 5 |
| #41 | Owner: is the xArm Vacuum Gripper on hand and can it run off a 24 V bench supply? | area-8, needs-owner | Bench day 1 (cameras, cup, phones) | Blocked (bench or owner) | docs/plan-review-2026-12-19.md section 5 |
| #42 | Owner: do the reject area, three pads per brand and stack cap 8 stand? | area-11, needs-owner | Close-out of in-flight branches | Blocked (bench or owner) | docs/plan-review-2026-12-19.md section 5 |
| #43 | Owner: camera height, 1.2 m quad only if ceiling check and measured noise pass, else 1.64 m? | area-3, needs-owner | Bench day 1 (cameras, cup, phones) | Blocked (bench or owner) | docs/plan-review-2026-12-19.md section 5 |
| #44 | Owner: is the UFACTORY F/T sensor ordered? | area-4, needs-owner | Arm delivery | Blocked (bench or owner) | docs/plan-review-2026-12-19.md section 5 |
| #45 | Owner: may the GPU lock become two-slot if a 2-job test gives >= 1.6x? | area-9, needs-owner | Close-out of in-flight branches | Blocked (bench or owner) | docs/plan-review-2026-12-19.md section 5 |
| #46 | Owner: when do the tables and frame arrive? | area-7, needs-owner | Arm delivery | Blocked (bench or owner) | docs/plan-review-2026-12-19.md section 5 |

## Project board

https://github.com/users/guycaprioli/projects/1 (Status: Now / Next / Blocked (bench or owner) / Done; linked to the repository; all 46 issues added).

