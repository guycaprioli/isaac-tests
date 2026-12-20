# Technical review and project plan amendment for the Isaac phone sorting cell

**Single batch · UFACTORY 850 · Revision 01**  
**Repository** — [guycaprioli/isaac-tests](https://github.com/guycaprioli/isaac-tests/tree/14ce60eccac1fb7bf3b37c476181f74176d73efa)  
**Reviewed baseline** — `main` at `14ce60eccac1fb7bf3b37c476181f74176d73efa`  
**Status** — Proposed changes for management and engineering review. This file combines the decision brief, engineering assessment, project plan amendment, agent handoff and offline test sources.

**Decision in brief.** Continue single-batch development with the existing architecture. Prioritise prevention of invalid robot commands and comparison with real camera and gripper observations. Keep physical commissioning under separate approval. The project owner has explicitly deferred repeat cycles.

## Reading guide

- **Management** — Read sections 1–3 for the decision and its limits, then 7 and 9 for proposed plan changes.
- **Engineering and QA** — Sections 4–6 describe control failures, design changes and bench work. Sections 8, 11 and 12 provide source links and reproductions.
- **Project manager or coding agent** — Start with sections 2, 7 and 10. The proposed task IDs are local to this document. Check the current checkout before assigning or changing work.

- [1. Single-batch phone sorting](#1-single-batch-phone-sorting)
- [2. What counts as a completed batch](#2-what-counts-as-a-completed-batch)
- [3. Which recommendations survive review](#3-which-recommendations-survive-review)
- [4. Controls required at each physical stage](#4-controls-required-at-each-physical-stage)
- [5. Where the software should change](#5-where-the-software-should-change)
- [6. Tests that should change a decision](#6-tests-that-should-change-a-decision)
- [7. Work packages and dependencies](#7-work-packages-and-dependencies)
- [8. Evidence and reproduction](#8-evidence-and-reproduction)
- [9. Proposed project plan amendment](#9-proposed-project-plan-amendment)
- [10. Coding agent handoff and task register](#10-coding-agent-handoff-and-task-register)
- [11. Offline verification](#11-offline-verification)
- [12. Embedded test files](#12-embedded-test-files)

## 1. Single-batch phone sorting

> Continue development in Isaac Sim. Keep the current robot and vision interfaces. Hold the scripted first movement of the UFACTORY 850 until the startup checks are corrected and the installation has passed an independent safety review.

### What the next milestone should prove

Given one stationary, mixed batch, the cell should select an accessible phone, establish that it holds one device, identify its destination, place it and reassess the remaining material. At the end it must explain every unresolved item it knows about and disclose any uncertainty about what remains.

The highest immediate risk is command sequencing. In a simulated fault test, the sorter requested release after a descent stalled 20 mm above the intended position. Better perception alone would leave this failure in place. The largest uncertainty is whether real depth readings and suction behaviour support the same decisions as the simulation.

### Decisions requested from management

| Decision | Reason and consequence |
| --- | --- |
| Adopt a one-batch milestone | Introduce all material once. Allow the pile to change as phones are removed. Test all phone categories, including Other. End with an item-by-item reconciliation and an explicit reason for stopping. |
| Prioritise controls and bench work together | Repair startup and handling faults while the vision team measures real phones. The camera work can proceed without powered robot motion. |
| Retain the existing technology | Keep one local Python application, the vendor’s xArm SDK for initial arm control, Viam for cameras and data, and Isaac and FakeArm for tests. Revisit this choice only if the selected interfaces fail a defined test. |
| Defer production integration | Leave the conveyor, sweep, repeat cycles, autonomous restart, labour studies and throughput optimisation for a later phase. Preserve the ability to hand off a stopped batch. |

### Has the work been worthwhile?

Yes. The simulator has exposed failures in target selection, grip, release and stack stability. It has also identified a promising use for the underside camera. These results justify the next engineering phase. They provide no basis yet for a production capacity, financial return or hardware safety claim.

> **Decision status** — Proposed amendment for review. No repository changes, equipment operation or spending approval are implied. Findings apply to main at 14ce60e.

## 2. What counts as a completed batch

> Proposed objective for `PLAN.md` · Demonstrate one stationary batch from first observation to a reconciled stop. Show which phones reached their correct destination, which require review, and which physical or sensing limitations prevented completion.

### Scope and routing rules

The eventual supply is a mixed stream from a Gaylord container. Represent the resulting overlap, orientation, clutter and spill in this phase. Use simulated clutter and approved, screened samples or inert substitutes for bench work. Assess loose or damaged lithium batteries, sharp debris and entanglement before any unscreened feed trial. Exclude suspect items under site procedures.

| Destination or state | Rule for the single-batch test |
| --- | --- |
| Named brand | Apple, Samsung, Google or Motorola. Check the actual phone at the destination after it settles. Retain the original routing decision if someone later corrects it. |
| Other | Every phone outside those four brands. This is a valid first-stage output with a planned detailed sort. A named phone sent here is an error. The project need not identify every model in this group. |
| Unknown | Evidence is insufficient to route a phone. Keep it distinct from Other in the records. An uncertain screen-up device may need an underside view before a decision. |
| Handling exception | Record stuck pairs, failed grips, blocked access, capacity limits and non-phone material by reason. A suspected hazardous item requires a hold under the site procedure. |

### Quality objective and physical acceptance

The latest 97% overall target supersedes the earlier 99% preference. Divide correct final automated routes, including Other, by all automated phone routes. Count each physical phone once. Keep a 15% review allowance as a provisional preference from the earlier discussion, pending confirmation for the revised accuracy objective. Report unresolved phones separately. Routine grading of Other is a separate operation.

Preserve the stricter commissioning checks for controlled trials. First demonstrate 20 of 20 uncovered phones within 10 mm of pad centre before increasing speed. Retain zero wrong pads, no phone left in the pile and none off the table for the designated mixed acceptance lot. A small clean run alone cannot establish long-run accuracy.

### Stop conditions

A normal test lot passes only when its independently checked inventory reconciles and its acceptance conditions hold. A challenge case can pass by correctly detecting a blockage and halting. Label that batch incomplete. Missing feedback, a run timeout or no more candidate detections cannot establish clearance.

> **Planning correction** — Keep the 97% route objective separate from the classifier confidence threshold. Use different physical devices for threshold tuning and final evaluation.

## 3. Which recommendations survive review

The earlier assessment gave too much weight to successful robot motions and moved too quickly into production design. The following changes use stored results and offline tests. They distinguish promising engineering ideas from decisions the evidence can support.

| Question reviewed | Revised judgement and evidence |
| --- | --- |
| Underside camera | Retain for a real-image comparison. On five matched simulated piles, correct final zones rose from 26 to 47 of 50 with the station enabled. Two phones went to Unknown and one finished off pad. The scoring radius was 110 mm, a much looser test than the 10 mm arm-day placement check. |
| Triggered wrist scans | Preserve the owner’s triggered policy as a candidate and retain an off switch for comparison. Across three tall-pile seeds each, both modes ended with 44 matching placements. Triggered scanning took fewer attempts. Every run was cut short, so completion and speed remain open. |
| Pick count as evidence | Judge completion by final inventory. A saved 60-phone run recorded 63 successful actions involving 59 distinct simulated device IDs. Only 41 phones ended in matching zones. Nine were Unknown, nine were stray and one remained. Rehandling can raise the success count without increasing useful output. |
| Picking every phone | Test all categories to learn the limits. Bound retries and preserve a blocked outcome. A buried phone may become accessible after its neighbour moves. A suspected hazard or unresolved double grip calls for a different response. |
| Simulator agreement | Use Isaac and MuJoCo to challenge geometry and contact assumptions. Shared simplified shapes and grasp models can agree while both miss real seal loss. The tilted approach can progress in simulation while cup limits await measurement. |
| Architecture and resourcing | Make the smallest change that prevents the next invalid command. Start with startup and release, then extend the checks to other motion paths. Withdraw earlier numerical maturity ratings and resource percentages. They had no measured basis. |

### What remains undecided

The cell may eventually sweep residual material to the second sort. That possibility should not remove difficult phones from the present test. A decision on which items may bypass robotic handling belongs to the later process design.

> **Evidence limit** — The simulations used a limited catalogue and stored runs from different development revisions. Compare paired conditions within a study. Do not combine these examples into a predicted production rate.

## 4. Controls required at each physical stage

The observations below come from mock or simulated hardware at the reviewed revision. They describe requests made by software. Actual controller response and physical consequences were outside the test. Release faults also affected the unguarded path. The force guard is optional.

| Hold point | Observed failure | Required test result |
| --- | --- | --- |
| Before first motion | `real-v1.py` ignored failed error or joint reads and setup results. In five fault variants, both joint requests were still sent. Code inspection also found a return path after a missed settling deadline. | On the first invalid prerequisite send zero motion requests. Require fresh finite joint and state data, valid setup results and verified convergence before a return. |
| Before pick or cleanup | Rejected hover candidates still led to descent and suction requests. A cleanup scan requested all 16 moves after the first controller error. A second wrist look lost its target and the pick continued. | Abandon a refused hover. Recheck the target after each reposition. A controller fault suspends the sequence across normal, retry, park and cleanup paths. |
| Before loaded sorting | A vacuum read error was treated as a drop. The sorter requested vacuum-off after a refused set-down. A failed release emitted a release event and changed recorded stack height. | Separate holding, empty and unknown. Require verified placement conditions and confirmed release before retreat or height credit. Uncertainty enters an approved load recovery state. |
| Before force guarding | In the stalled test, release occurred at a tool height of 38 mm for an 18 mm target. A failed stop still allowed a ready-state request and another press. | Require valid measurements, a deadline and independent arrival checks. Confirm any stop. Loss of required force data, a failed stop or a timeout must prevent automatic continuation. |
| Before enabling each adapter | The SDK wrapper forwarded a nonfinite relative joint value to mock dispatch. A Viam relative move changed omitted axes. A false service response was reported as success. | Validate the resolved target. Reject invalid inputs, preserve unspecified axes and propagate explicit failure. Keep unverified motion routes disabled. Camera-only Viam use can proceed independently. |

### Independent installation review

Have a qualified integrator verify the as-built envelope, controller limits, protective functions, emergency stops and recovery with a suspended load. The arm-day boundary example can be refused locally before the controller sees it. Record which layer made each decision and use the manufacturer’s commissioning procedure. Keep local checks enabled.

> **Release authority** — Software test results inform commissioning. Site safety approval and an authorised commissioning plan remain separate requirements.

## 5. Where the software should change

Keep the existing `sort_pile` and `pick_and_place` entry points. Make one module responsible for issuing normal arm and gripper commands through one selected adapter. Keep target selection, physical confirmation, routing and evidence recording independently testable. These changes fit the current Python application.

### Enforce the next action before issuing it

| Boundary | Proposed behaviour and owned state |
| --- | --- |
| Observe and select | Associate each observation with a frame, time, calibration version and coordinate system. Recheck the chosen surface after moving the wrist. Invalidate the plan after a scene change. Bound retries on a stable scene. |
| Grip and identify | Track motion outcome, load state, device count and identity separately. A vacuum signal cannot establish brand or single-device identity. An unknown identity alone must never trigger a deeper grip attempt. |
| Reserve and route | Before lifting, ensure a permitted destination or fallback is available. Revalidate after wrist or underside classification, during cleanup and immediately before placement. If all options are full, suspend the sequence and invoke the defined recovery procedure. |
| Place and reconcile | Check the latest pad height, grip and measured pose. Early contact prompts stop confirmation and reassessment. Allow release only under the validated placement policy. Confirm release and reconcile the actual landing before crediting a phone. |
| Finish the batch | Return separate fields for stop reason, inventory status and observation health. An empty candidate list can mean blocked, missed or exhausted targets. Preserve unresolved items and uncertainty across a restart. |

### Separate simulator knowledge from sensor evidence

`DetectorLoop.identify` uses the simulated object path and ground-truth position. The scenario runner also supplies the known starting count to trigger cleanup on a shortfall. These are useful diagnostics. A real mixed pile may provide neither. Label runs using these inputs and introduce a comparison mode using only deployable observations.

In an offline comparison, substituting a camera label for a simulator path led to a release and a second grip 1.5 mm lower. Both traces finished with success. This isolated example exposes an interface mismatch. No physical arm was involved. Replay the same sensor inputs with scoring enabled and disabled. The command traces must agree.

### Implement in small steps

After repairing startup, isolate set-down through release. Then reuse the same checks for pick, carry, set-back, park, scans and cleanup. Record the requested action and measured result before a later timeout can discard the attempt. Replay must have no hardware command path.

> **Ownership boundary** — Application checks manage ordinary sequencing. Independent protective functions remain with the validated equipment and site controls.

## 6. Tests that should change a decision

Use the current simulation harness and bench plans. Run the camera work without the arm. Use approved samples and qualified supervision for tool tests. Physical robot trials start only after the relevant software and installation holds are closed.

### Measurements that can change the design

| Test and proposed lead | Method and use of the result |
| --- | --- |
| Depth and visibility · Vision | Use the D435 cameras with a board, glossy screens, dark backs and touching phones. Record missing depth, height error and edge bias against known references. Update the noise model and replay the same piles before choosing a mounting height. |
| Identity · Machine learning | Separate lots by physical device before tuning. Include worn logos, cases and unseen Other models. Compare the same devices with and without an underside view. Keep the station if it resolves real uncertainties without adding unacceptable routing or handling errors. |
| Grip · Mechanical | Once the DP-30 cup and tool are available, measure seal and loss of grip on representative surfaces and inclinations using an approved fixture. Check tool length with the force sensor installed. Use the evidence to set approach limits and decide when to defer. |
| Placement · Integration | Compare the measured pad surface, intended release pose and settled phone position. Inspect for slide, stack displacement and double picks. Separate grip failure from a height estimate or path error before changing tuning. |

### Minimum one-batch challenge cases

| Case | Expected behaviour |
| --- | --- |
| Overlap and changed target | Expose a buried device by removing a neighbour. If a second wrist look loses the target, reobserve or defer. No blind descent. |
| Pair or unfamiliar object | Verify a single phone before normal routing. Use an approved exception procedure or hold. In the saved clutter run, the tool gripped four of five non-phone objects. Use inert stand-ins. |
| Late brand change | Fill both the newly selected pad and fallback. In a mock reroute the Unknown count reached 13 against a limit of 12. Require no overfill or unplanned release. Test both the main and cleanup paths. |
| Lost frames or unobserved residual | Test empty, occluded and missed objects without a supplied count. Inject camera failure during cleanup. Distinguish an unavailable observation from a verified empty area. |
| Interrupted run | Stop during a retry or carry. Preserve the command, load, pad reservation and any unknowns. No automatic replay. Check the reconstructed inventory against the independent item list. |

> **Comparison rule** — Version the code, model, calibration and cell layout. Pair comparable layouts and seeds on the same host. Label interrupted runs incomplete. Retain one diagnostic trace for each failure mode.

## 7. Work packages and dependencies

These are proposed assignments by discipline. Match each package to existing work before creating new tickets. The sequence depends on evidence and equipment availability. No staffing estimate or project dates are assumed.

| Package and lead | Dependencies and work | Evidence for closure |
| --- | --- | --- |
| A · Baseline and scope / Technical lead | Start now. Align `PLAN.md`, `PLAN-v2.md` and the camera and arm checklists. Pin the configuration and distinguish main from branch-only work. | Agreed one-batch definition, routing rules, planned cell configuration, test lot manifest and revision. Keep a known baseline for comparison. |
| B · Controls / Robotics | Start with A. Fix startup, then set-down, grip and error propagation. Extend the checks to retries, scans and cleanup. Review Viam motion separately. | Passing applicable fault cases plus nominal traces. Disallowed commands absent. Disabled optional paths are documented and cannot be selected inadvertently. |
| C · Bench evidence / Vision and mechanical | Start camera work alongside B. Use the existing photo protocol and bench planning item #10. Add tool measurements when hardware is available, linked to #41. | Real frames with calibration, held-out lot IDs, measured limits, model changes and a record of what still depends on assumptions. |
| D · Single-batch integration / Software and QA | Use A and the available B and C results. Reconcile the planned layout in #42 and tilt work in #21. Isolate truth inputs. Run the challenge cases in section 6. | Scored inventory, observation health and stop reason for each test. No unexplained duplicates or losses. Unresolved conditions remain visible. |
| E · Physical validation / Integration and site safety | After applicable controls checks and independent installation approval, commission in stages. Require relevant bench limits and D before a screened mixed-phone trial. | Separate sign-off for first motion, uncovered picks, single-brand and held-out mixed trials. Keep exceptions and failed lots in the decision record. |

### Resolve two conflicts before selecting a test configuration

The planned three pads of eight hold 24 phones per brand. The default `SortSettings` limit is 12 per pad. A 40-phone single-brand test cannot fit without unloading. Use a lot within verified capacity for the normal test and run a separate full-pad challenge. Avoid treating overflow as brand uncertainty.

The camera-day guide describes two high cameras. The plan considers four at 1.2 m. Simulated transit checks cover only part of the envelope. Keep the lower mount conditional on as-built clearance for every link, tool, load, cable and recovery motion.

> **Decision requested** — Approve A through D within the prototype scope. Authorise E separately at each physical hold point. Keep automatic feeding, sweeping and repeated operation outside this milestone.

## 8. Evidence and reproduction

The review covers guycaprioli/isaac-tests at 14ce60e. The links below point to that snapshot. Stored scenario files retain the revision that generated each run. Changes on other branches or work completed since this snapshot require a fresh check.

### What was verified

The project CPU suite reported 738 passes and 23 skips in its baseline environment. Optional SDK and Isaac checks account for the skips. The separate review suite exercised 26 targeted examples using mocks and fake hardware. Both nominal controls passed. The other 24 cases exposed missing checks, including several variants of the same issue. This is a diagnostic suite and cannot estimate a field failure rate.

The clearance check reproduced identical empty results for a clear scene and two missed detections with no known count. With a count of one, cleanup flagged the unseen phone. With forced cleanup and failed cameras, zero of 16 wrist frames arrived and the operator list was empty. The log recorded the failures. Nothing in this test operated a conveyor.

### Technical references at the reviewed commit

| Topic | Repository source links |
| --- | --- |
| Scope and plan conflicts | [Owner decisions](https://github.com/guycaprioli/isaac-tests/blob/14ce60eccac1fb7bf3b37c476181f74176d73efa/PLAN.md#L43-L58)  /  [Brand criteria](https://github.com/guycaprioli/isaac-tests/blob/14ce60eccac1fb7bf3b37c476181f74176d73efa/PLAN-v2.md#L156-L172)  /  [Camera mounting](https://github.com/guycaprioli/isaac-tests/blob/14ce60eccac1fb7bf3b37c476181f74176d73efa/docs/camera-day.md#L55-L70)  /  [Arm acceptance](https://github.com/guycaprioli/isaac-tests/blob/14ce60eccac1fb7bf3b37c476181f74176d73efa/docs/arm-day.md#L285-L304) |
| Startup and guarding | [First movement](https://github.com/guycaprioli/isaac-tests/blob/14ce60eccac1fb7bf3b37c476181f74176d73efa/real-v1.py#L171-L210)  /  [Descent and stop](https://github.com/guycaprioli/isaac-tests/blob/14ce60eccac1fb7bf3b37c476181f74176d73efa/cell/guarded.py#L72-L167)  /  [Set-down and release](https://github.com/guycaprioli/isaac-tests/blob/14ce60eccac1fb7bf3b37c476181f74176d73efa/cell/sorting.py#L990-L1056)  /  [Ceiling support](https://github.com/guycaprioli/isaac-tests/blob/14ce60eccac1fb7bf3b37c476181f74176d73efa/cell/link_watch.py#L157-L166) |
| Target and routing | [Wrist recheck](https://github.com/guycaprioli/isaac-tests/blob/14ce60eccac1fb7bf3b37c476181f74176d73efa/cell/sorting.py#L742-L798)  /  [Pad capacity](https://github.com/guycaprioli/isaac-tests/blob/14ce60eccac1fb7bf3b37c476181f74176d73efa/cell/sorting.py#L585-L602)  /  [Batch stop and accounting](https://github.com/guycaprioli/isaac-tests/blob/14ce60eccac1fb7bf3b37c476181f74176d73efa/cell/sorting.py#L1225-L1336)  /  [Frame failures](https://github.com/guycaprioli/isaac-tests/blob/14ce60eccac1fb7bf3b37c476181f74176d73efa/cell/sorting.py#L1354-L1397) |
| Backend and simulation | [SDK target validation](https://github.com/guycaprioli/isaac-tests/blob/14ce60eccac1fb7bf3b37c476181f74176d73efa/cell/arm_real.py#L99-L127)  /  [Viam conversion](https://github.com/guycaprioli/isaac-tests/blob/14ce60eccac1fb7bf3b37c476181f74176d73efa/cell/arm_viam.py#L436-L460)  /  [Object identity](https://github.com/guycaprioli/isaac-tests/blob/14ce60eccac1fb7bf3b37c476181f74176d73efa/cell/loop_detector.py#L124-L143)  /  [Known count](https://github.com/guycaprioli/isaac-tests/blob/14ce60eccac1fb7bf3b37c476181f74176d73efa/scenario-v1.py#L379-L383) |
| Experimental evidence | [Station on](https://github.com/guycaprioli/isaac-tests/blob/14ce60eccac1fb7bf3b37c476181f74176d73efa/logs/sort-bench-classify-v2-station.log)  /  [Station off](https://github.com/guycaprioli/isaac-tests/blob/14ce60eccac1fb7bf3b37c476181f74176d73efa/logs/sort-bench-classify-v2-nostation.log)  /  [Scoring rule](https://github.com/guycaprioli/isaac-tests/blob/14ce60eccac1fb7bf3b37c476181f74176d73efa/sort-bench-v1.py#L223-L243)  /  [Tall piles](https://github.com/guycaprioli/isaac-tests/blob/14ce60eccac1fb7bf3b37c476181f74176d73efa/results/area-3-prescan-adaptive.md)  /  [60 phones](https://github.com/guycaprioli/isaac-tests/blob/14ce60eccac1fb7bf3b37c476181f74176d73efa/results/scenarios/sixty-100.json)  /  [Clutter](https://github.com/guycaprioli/isaac-tests/blob/14ce60eccac1fb7bf3b37c476181f74176d73efa/results/scenarios/clutter-100.json) |
| Interrupted runs | [Timeout handling](https://github.com/guycaprioli/isaac-tests/blob/14ce60eccac1fb7bf3b37c476181f74176d73efa/scenario-v1.py#L587-L603)  /  [Parser](https://github.com/guycaprioli/isaac-tests/blob/14ce60eccac1fb7bf3b37c476181f74176d73efa/cell/scenarios.py#L806-L824)  /  [Pad accounting](https://github.com/guycaprioli/isaac-tests/blob/14ce60eccac1fb7bf3b37c476181f74176d73efa/cell/scenarios.py#L850-L882)  /  [Study table](https://github.com/guycaprioli/isaac-tests/blob/14ce60eccac1fb7bf3b37c476181f74176d73efa/scripts/prescan-adaptive-table-v1.py#L19-L30) |
| Validation limits | [Tool assumptions](https://github.com/guycaprioli/isaac-tests/blob/14ce60eccac1fb7bf3b37c476181f74176d73efa/results/area-8-tools.md#L172-L194)  /  [Camera clearance](https://github.com/guycaprioli/isaac-tests/blob/14ce60eccac1fb7bf3b37c476181f74176d73efa/results/area-3-quad-ceiling.md)  /  [Real images](https://github.com/guycaprioli/isaac-tests/blob/14ce60eccac1fb7bf3b37c476181f74176d73efa/docs/photo-protocol.md)  /  [Earlier project review](https://github.com/guycaprioli/isaac-tests/blob/14ce60eccac1fb7bf3b37c476181f74176d73efa/docs/plan-review-2026-12-19.md) |

### A defect that can distort a design choice

The interrupted-run parser rebuilds attempts from text. In the nine tall-pile runs, 23 set-backs were absent from the saved attempt totals. The summary also counts the Unknown pad among placements. Use the event log to diagnose attempts and the independent final inventory to judge routing. Regenerate tables from a single source after fixing the parser.

### How to use the supporting files

Sections 11 and 12 contain the review cases, audit scripts, reproduction instructions and expected observations. Run them from the reviewed checkout in an isolated CPU environment. Replace assumptions in the proposed checks with approved equipment requirements before adopting them as release tests.

> **Scope limit** — No new Isaac GPU experiments, model training, live camera checks or physical arm trials were performed. This review is an engineering assessment and does not certify machinery safety.

## 9. Proposed project plan amendment

The text below can be incorporated into the repository planning documents after review. Section 7 provides the owners and dependencies. The acceptance matrix translates the design into tests.

### Objective

Demonstrate that a UFACTORY 850 cell can process one load of randomly presented phones using observations available to the real system. Start after material has settled. Select, verify, pick, identify, route and place individual phones. Reassess the scene after each disturbance. End with a recorded reason for stopping and an independent account of the batch.

For this phase, simulate overlapping, tilted, obscured and unfamiliar devices, clutter and spill. Physical tests use screened phones or inert substitutes within an approved test procedure. Represent suspect batteries and other potential hazards by safe test doubles. Define a separate site-approved response before considering unscreened material.

Exclude conveyor control, sweep actuation, automatic refill, autonomous restart, shift studies and speed optimisation from this milestone. Provide a read-only batch result that later work can consume. The result alone cannot authorise motion of other equipment.

### Decision record

- Use Apple, Samsung, Google, Motorola and Other as automatic phone routes. Other covers the remaining phone brands. Its planned downstream grading is separate from manual brand review. Record non-phone material, unresolved handling and uncertain brand decisions separately.
- Use 97% overall accuracy on automatic phone routes as the design objective. Compare the physical phone with its final automatic destination before human corrections. Include misroutes to Other. Count a recovered or rehandled device once. If no phone was routed automatically, mark accuracy unassessed.
- The previously discussed 15% review allowance is provisional under the revised accuracy objective. Confirm its scope before making it a pass condition. Record Unknown, capacity problems, physical exceptions and unaccounted devices separately so changing a label cannot conceal a shortfall.
- Preserve strict small-lot commissioning checks in docs/arm-day.md. The existing “under 2% wrong among confident” classifier guideline, the held-out crop test, the commissioning criteria and the overall routing objective have different denominators. Record them separately. A confidence score of 0.97 is not a calibration procedure.
- Keep the current Python application and hardware abstraction. Use the vendor SDK for initial robot motion and Viam for camera and data services. Allow a single active writer for normal arm and tool commands. Keep independent safety functions outside the application.
- Fit the acceptance lot to validated capacity. A plan of three pads with eight phones each gives 24 per brand. Use a separate deliberate overflow test. Record whether a run used the current or proposed layout.

### Engineering acceptance matrix

| Check | Inject or observe | Required outcome |
|---|---|---|
| Startup | Error read, joint read, enable, mode or state fails. Outbound pose never settles. | No first move on a failed prerequisite. No automatic return on a missed deadline or stale state. |
| Control | Healthy preflight and nominal placement | Intended actions still occur. One release and one inventory update for one verified landing. |
| Visibility | Reject hover, lose the target after moving, or block the chosen face | No descent without a valid hover and current observation. Reobserve within limits or defer with reason. |
| Holding | Grip signal missing, double pickup, identity uncertain | Keep load state separate from identity. No automatic lower retry, assumed drop or routine release from uncertainty. |
| Guarded descent | Failed sensor, missing baseline, stalled descent or failed stop | Suspend the normal sequence. No automatic reset, added press or release from unverified contact. |
| Placement | Refused set-down with guard on and off. Failed release. Shifted stack. | No blind release. Confirm tool state and actual placement. Mark unresolved pads unavailable until reconciled. |
| Routing | Reclassification fills the intended destination while the fallback is full | No over-capacity action. Hold or defer with an explicit reason. Repeat on cleanup. |
| Identity | Replay identical observations with and without scorer truth | The same control decisions and commands occur. Simulator paths and a hidden inventory count cannot silently drive deployable behaviour. |
| End of batch | Empty, masked residual, covered target, stale camera, absent count and no valid cleanup frames | Distinguish a verified empty area from a failed observation or blocked scene. A stop does not imply clearance. |
| Interruption | Interrupt a run after a set-back or during transport | Reconstruct the same completed events as an uninterrupted trace up to that point. Preserve pending state. Do not replay motion. |

### Release reviews

1. **Software review.** Run the CPU suite and targeted fault cases. Confirm the selected adapter rejects unsupported capabilities and invalid requests. Keep any excluded path disabled and explicitly recorded.
2. **Site review.** The qualified integrator verifies as-built full-arm clearance, including recovery, cables, tool and load, controller limits, protective devices, stopping and recovery. Review the proposed lower cameras independently. Distinguish application rejection from controller refusal. No live motion is authorised by this document.
3. **Controlled trials.** Preserve 20 of 20 uncovered placements within 10 mm of centre before speed increases. For the in-capacity single-brand lot retain the existing minimum 90% pick criterion and brand-or-Unknown rule. For the held-out mixed lot, require zero wrong pads, no phone left in the pile, none off the table and conformance to the agreed Unknown limit. Verify individual items. A small lot does not establish sustained performance.
4. **Phase decision.** A normal challenge-free lot must reconcile. A fault test can pass through a correctly detected hold while the batch remains incomplete. Review the evidence and decide on any production integration in a separate phase.

### Changes to existing documents if approved

| File | Proposed edit |
|---|---|
| PLAN.md | Record the single-batch boundary, active configuration and owner decisions. Distinguish pending branches from merged features. |
| PLAN-v2.md | Add the work packages and scope the different classifier, routing and physical acceptance tests. |
| docs/cell-decisions.md | Update decisions 13 and 23 with the role of Other, the current accuracy objective and provisional review allowance. |
| docs/camera-day.md and docs/photo-protocol.md | Identify the approved mount configuration, actual noise measurements, calibration revision and physical device split. |
| docs/arm-day.md | Add stage authorisation, evidence of controller versus local enforcement, verified pad capacity, item-level inventory and explicit hold conditions. |
| results/ | Publish a versioned one-batch record and link each disputed finding to a reproducible test. Keep new evidence separate from previous benchmark profiles. |

## 10. Coding agent handoff and task register

This section is a proposed work order for an engineer or coding agent such as Claude Fable. The project owner determines whether a session is reviewing, planning or implementing. This document grants no equipment, repository or external communication permissions.

### Suggested first request to the agent

> Review the current checkout against the pinned revision and the work packages below. Read the applicable project instructions, PLAN.md, PLAN-v2.md and relevant tests. Identify changes that have already addressed the findings. Return a proposed project plan update, a list of remaining blockers and a minimal first change with regression tests. Keep this phase to one staged batch. Distinguish observed failures from recommended policy. Use offline fixtures for verification. Flag any need for hardware commissioning separately.

### Suggested review sequence

1. Record the active revision and working-tree status. Compare the applicable code paths and plan decisions with this report. Preserve changes already under way. The local IDs below are proposed labels, not existing GitHub issue numbers.
2. For each task, mark **present**, **fixed with evidence**, **superseded**, **unverified** or **proposed only**. Link to current files, tests or issue records. Reconcile #10, #21, #41 and #42 against current project records before scheduling duplicate work. These were references in the reviewed plan. Their current issue status has not been checked.
3. Start with A1 and the offline B1 reproduction. Progress C1 independently where approved equipment and samples exist. Address only selected B2 adapter paths before their use. Keep unverified optional motion routes unavailable. Carry out B3–B5 with one focused change at a time.
4. Integrate D1–D4 with the corresponding baseline and controls work. Keep previously published scenarios reproducible. Require the applicable measurements before claiming transfer to the physical cell.
5. Return a concise decision record with the revision, affected files, baseline behaviour, changes proposed or made, tests run, skipped tests with reasons, outstanding risks and the next required evidence. A successful simulation cannot authorise physical movement.

### Task register

| ID | Hold point | Lead | Depends on | Implementation area | Completion evidence |
| --- | --- | --- | --- | --- | --- |
| A1 | Before comparison | Technical lead | None | PLAN.md, PLAN-v2.md, docs/cell-decisions.md | Commit and configuration pinned. New routing objective, provisional review allowance, test lot and end conditions recorded. |
| A2 | Before layout acceptance | Mechanical and controls | A1 | cell/geometry.py, cell/sorting.py, docs/camera-day.md | Match physical and simulated layout, stack cap and planned test lot. Preserve older profiles by name. Record reach and clearance assumptions. |
| B1 | Before first motion | Robotics | Independent | real-v1.py do_move | Each invalid prerequisite prevents motion. Timeout or fault after the outward request prevents automatic return. Include successful control. |
| B2 | Before enabling a motion adapter | Controls | Independent | cell/arm_real.py, cell/arm_viam.py, cell/arm_mirror_viam.py | Reject nonfinite inputs before dispatch, preserve omitted axes on relative moves, propagate failure. Disable unverified optional routes. |
| B3 | Before autonomous pick or scan | Robotics | B1 and selected B2 | cell/sorting.py _pick_and_place and _cleanup_pass, cell/topness.py | Refused hover blocks descent. Lost target prevents suction. First controller fault prevents additional ordinary moves across every caller. |
| B4 | Before loaded sorting | Robotics | B3 | cell/sorting.py still_holding and _pick_and_place | Guarded and unguarded refusals cannot release by default. Release failure earns no placement event or height credit. Confirm the expected stop and recovery path. |
| B5 | Before enabling force guarding | Controls | B3 and B4 | cell/guarded.py, cell/sorting.py, cell/arm_sim.py | No inferred arrival from idle or invalid data. No added press, reset or release after failed stop. Preserve timeout and unknown outcomes. |
| C1 | Before selecting camera geometry | Vision | A1 | docs/camera-day.md, docs/photo-protocol.md, cell/perception_vision.py | Measure real depth error and missing pixels. Record exposure and calibration. Verify clearance independently before lowering any mount. |
| C2 | Before choosing station policy | Vision | C1 | cell/brand.py, cell/loop_detector.py, sort-bench-v1.py | Split by physical device. Compare overhead and wrist alone with added underside on the same held-out phones. Record changed decisions and remaining errors. |
| C3 | Before physical tilt or seal claims | Mechanical | Approved fixture and tool available | cell/tools.py, docs/force-sensor-2026-12-19.md | Check actual tool length and seal limits. Document failure modes and resulting changes to tilt policy. Simulated approach work can proceed earlier. |
| D1 | Before deployment comparison | Simulation | A1 | cell/loop_detector.py identify, scenario-v1.py, sort-bench-v1.py | Separate scoring-only truth from deployable inputs. Same observable trace yields the same commands with scoring on and off. Repeat without a known count. |
| D2 | Before mixed-lot sorting | Software | A2 and B4 | cell/sorting.py _cap, sort_pile and _cleanup_pass | One capacity policy for initial choice, wrist, station and cleanup. No overflow when both named and fallback pads are full. |
| D3 | Before declaring completion | Software and QA | A1 and D1 | cell/sorting.py SortResults and _accounting, cell/cleanup.py, cell/scenarios.py | Independent final inventory distinguishes rehandles, remaining items and missing observations. Test blocked, stale and empty scenes with unknown input count. |
| D4 | Before ranking experiments | Simulation and QA | A1 | scenario-v1.py, cell/scenarios.py, scripts/prescan-adaptive-table-v1.py | Completed and interrupted prefixes agree on the same events. Preserve set-backs, skips and drops. Exclude Unknown and wrong pads from correct output. |
| D5 | Before screened mixed trial | QA | Applicable B and C work plus D1 to D4 | tests, results/scenarios, configuration manifest | Provide comparable runs, challenge traces and signed disposition of each hold. Distinguish correct fault response from a completed batch. |
| E1 | Separate physical authorisation | Integration and site safety | A2, B1 and selected B2 plus site approval | docs/arm-day.md and equipment procedures | Qualified review of physical envelope, protective functions and recovery. Identify where each refusal occurred. Independent authorisation for first motion. |
| E2 | Before closing the one-batch milestone | Integration and QA | E1 plus stage-specific B, C and D evidence | docs/arm-day.md, results | Separate uncovered, in-capacity single-brand and held-out mixed trials. Resolve every discrepancy. No unscreened feed or automatic refill in this phase. |

### Proposed software contracts for discussion

These field names illustrate the responsibilities of the existing modules. Adopt names consistent with the active code. Preserve the public entry points while adding checks at the point of decision.

| Result | Minimum information | Decision it supports |
|---|---|---|
| Observation | Frame ID, sensor time, calibration ID, units, confidence, coverage and validity | Is the chosen target still visible and current after the last motion? |
| Motion | Request ID, target and units, submission result, terminal status, measured pose, time and stop confirmation | Did the requested motion reach a verified condition? |
| Load | Holding, empty or unknown, separate count evidence, separate identity evidence | May handling continue? Loss of sensor feedback alone cannot establish a drop. |
| Reservation | Proposed route, pad, available capacity, measured top, observation version and unresolved placements | Is there still a valid destination after reclassification or cleanup? |
| Attempt | Batch ID, attempt ID, observation references, requested action, measured outcome, load, destination, recovery and reason | Can a reviewer reproduce both the action and why it was permitted? |
| Batch | Stop reason, observation health, reconciliation status, confirmed destinations, unresolved items and inventory source | Did this batch pass, remain incomplete or terminate because of a fault? |

For example, a batch may stop because no candidate is accessible while camera health is valid and inventory still shows a residual phone. This is distinct from a stopped batch with missing observations and unknown inventory. Neither outcome authorises another batch.

### First change if implementation is authorised

Limit the first change to startup validation in `real-v1.py` and its offline tests. Check status before using a returned value. Validate the six joint values, freshness, starting pose, readiness and each setup response. Verify convergence under the real deadline and controller state before a return. Record the failing prerequisite and the command trace. Add tests for stale data, nonfinite values, a missed settling deadline and a fault between the two requests. The supplied parameterised test covers only the initial failed reads and setup commands plus one nominal path.

Then isolate release and its preconditions in `cell/sorting.py`. Preserve both guarded and unguarded nominal controls. A failed stop suspends normal sequencing. Recovery with a load must follow separately approved hardware-specific procedures. The fixtures below test absence of an inappropriate automatic release. They do not prescribe a universal electrical or pneumatic response to a fault.

## 11. Offline verification

The appendix contains the source for eight files. The only project dependency for reproducing the results is a matching checkout with its CPU test environment and saved evidence. No access to a physical cell, GPU session or conversation history is required. The report is usable without running the files.

### Reproduce the reviewed baseline

Use a separate test workspace with sibling directories named `isaac-tests` and `verification`. The filename preceding each Python block is relative to their parent. Copy the eight blocks to those paths, or use the identical files from the optional archive. Run only the offline checks from the checkout root. The review used Python 3.12 and the repository’s `requirements-ci-v1.txt`. The SDK-specific project tests also use xarm-python-sdk 1.18.16 and viam-sdk 0.86.1.

```sh
git rev-parse HEAD
python -m pytest -q -p no:cacheprovider ../verification/cases --tb=short
python ../verification/clearance-check-v1.py
python ../verification/identity-check-v1.py
python ../verification/saved_runs.py
python ../verification/high40_audit_v1.py
```

At the reviewed revision, pytest is expected to return a nonzero exit status. Run the remaining commands individually even if it does. A failure to import a dependency or collect tests is a setup error and cannot confirm a finding. Before running any code from a different revision, inspect changed imports, script entry points and fixture behaviour.

| Fixture or script | Expected observation at the pinned revision | Interpretation |
|---|---|---|
| test_first_motion_v1.py | One nominal case passes. Five fault variants fail. | A failed prerequisite can still permit the first joint request. |
| test_grip_routing_v1.py | One nominal case passes. Five fault cases fail. | Covers load uncertainty, failed release, rejected descent, lost target and full fallback. |
| test_guarded_descent_v1.py | Eight failing variants | Covers invalid controller state, missing force, refused or stalled movement and unconfirmed stop. |
| test_motion_adapters_v1.py | Six failing variants | Covers two hover refusals, cleanup stop handling and three target or response checks. |
| clearance-check-v1.py | Both a clear fixture and a missed phone return an empty list without a known count. Forced cleanup returns no operator items after all captures fail. | Input fixtures illustrate the ambiguity. They do not measure real detection performance. |
| identity-check-v1.py | Two nominal success reports with different command traces | The camera label in the simulator hook fixture causes an additional lower attempt. The comparison baseline assumes the intended candidate solely to isolate the mismatch. |
| saved_runs.py | 26 and 47 correct station-study zones. The 60-phone run has 63 successful actions, 59 distinct held IDs and 41 matching final zones. | Reads existing records. The clutter result includes four distinct non-phone objects gripped. |
| high40_audit_v1.py | 44 matching zones each for off and triggered, 37 for every round. Six, six and eleven rows omitted in the off, every-round and triggered groups. | All groups stopped at the wall-time limit. Missing rows match the set-back count. |

These tests capture the reviewed implementation. The diagnostic scripts deliberately assert some old observations. Adjust the characterization checks when an intentional change corrects the behaviour. Preserve the underlying safety expectations and nominal controls. Use an integration test for the new contract if an API changes. Avoid converting a mock command trace directly into a hardware emergency response procedure.

### Additional source locations

- The pre-scan path in [cell/topness.py](https://github.com/guycaprioli/isaac-tests/blob/14ce60eccac1fb7bf3b37c476181f74176d73efa/cell/topness.py#L260-L275) also dispatches moves. Centralising only the main pick loop leaves a separate control path.
- [Sorting grip and release](https://github.com/guycaprioli/isaac-tests/blob/14ce60eccac1fb7bf3b37c476181f74176d73efa/cell/sorting.py#L394-L404), [retry logic](https://github.com/guycaprioli/isaac-tests/blob/14ce60eccac1fb7bf3b37c476181f74176d73efa/cell/sorting.py#L837-L859), [held-load checks](https://github.com/guycaprioli/isaac-tests/blob/14ce60eccac1fb7bf3b37c476181f74176d73efa/cell/sorting.py#L898-L956) and [release and height changes](https://github.com/guycaprioli/isaac-tests/blob/14ce60eccac1fb7bf3b37c476181f74176d73efa/cell/sorting.py#L1028-L1056) should be reviewed together.
- The [mirror adapter](https://github.com/guycaprioli/isaac-tests/blob/14ce60eccac1fb7bf3b37c476181f74176d73efa/cell/arm_mirror_viam.py#L70-L120) shares assumptions with the Viam path. Inspect both if Viam motion is enabled. The camera/data role does not require enabling this route.
- [Arm-day boundary example](https://github.com/guycaprioli/isaac-tests/blob/14ce60eccac1fb7bf3b37c476181f74176d73efa/docs/arm-day.md#L120-L130) and [local pose checks](https://github.com/guycaprioli/isaac-tests/blob/14ce60eccac1fb7bf3b37c476181f74176d73efa/cell/arm.py#L360-L372) illustrate why a rejection must identify its source. The proposed 1150 mm X request can exceed the application’s 1000 mm limit. Follow manufacturer-approved commissioning procedures without bypassing application checks.
- [Camera and lot protocol](https://github.com/guycaprioli/isaac-tests/blob/14ce60eccac1fb7bf3b37c476181f74176d73efa/docs/camera-day.md#L310-L346), [brand evidence](https://github.com/guycaprioli/isaac-tests/blob/14ce60eccac1fb7bf3b37c476181f74176d73efa/results/area-1-brands.md), [motion study](https://github.com/guycaprioli/isaac-tests/blob/14ce60eccac1fb7bf3b37c476181f74176d73efa/results/area-4-motion.md#L189-L246) and [edge cases](https://github.com/guycaprioli/isaac-tests/blob/14ce60eccac1fb7bf3b37c476181f74176d73efa/results/area-11-edge-cases.md) provide context for the bench and single-batch work. Several settings changed together in the motion study. The improvement from 30 to 32 on a 32-phone benchmark cannot be attributed to tilt compensation alone.

## 12. Embedded test files

Each block below is a complete file. The three diagnostic themes are how the sorter handles faults, how it interprets observations and how the saved experiments were scored. All source is included so a reader can reproduce the review from a single Markdown handoff.

### `verification/cases/test_first_motion_v1.py`

```python
"""First motion and controller readiness for isaac-tests 14ce60e.

From the project root, run python -m pytest -q ../verification/cases/test_first_motion_v1.py
Offline review cases use mocks and fake hardware. Failing assertions record
missing safeguards at the reviewed revision.
"""
from pathlib import Path
import runpy
from unittest.mock import Mock

import pytest


@pytest.mark.parametrize('bad', ['none', 'error_read', 'angle_read', 'enable', 'mode', 'state'])
def test_first_motion_preconditions(bad, monkeypatch):
    module = runpy.run_path(str(Path('real-v1.py')))
    monkeypatch.setattr(module['time'], 'sleep', lambda _: None)
    a = Mock()
    a.get_state.return_value = (0, 2)
    a.get_err_warn_code.return_value = (-1 if bad == 'error_read' else 0, [0, 0])
    q = [0.] * 6
    a.get_servo_angle.side_effect = lambda: (-1 if bad == 'angle_read' else 0, q.copy())
    a.motion_enable.return_value = int(bad == 'enable')
    a.set_mode.return_value = int(bad == 'mode')
    a.set_state.return_value = int(bad == 'state')
    a.get_position.return_value = (0, [0.] * 6)
    def send(**kw):
        q[0] = kw['angle']
        return 0
    a.set_servo_angle.side_effect = send
    module['do_move'](a, q.copy())
    assert a.set_servo_angle.call_count == (2 if bad == 'none' else 0)
```

### `verification/cases/test_grip_routing_v1.py`

```python
"""Vacuum, release, wrist detection and pad capacity for isaac-tests 14ce60e.

From the project root, run python -m pytest -q ../verification/cases/test_grip_routing_v1.py
Offline review cases use mocks and fake hardware. Failing assertions record
missing safeguards at the reviewed revision.
"""
from dataclasses import replace
from unittest.mock import Mock

import pytest

from cell import geometry as G
from cell.arm_fake import FakeArm
from cell.perception import Detection
from cell.sorting import SortSettings, pick_and_place, sort_pile


@pytest.fixture
def arm():
    a = FakeArm()
    a.motion_enable(True)
    a.set_mode(0)
    a.set_state(0)
    a.object_under_cup = True
    a.auto_recover_allowed = False
    a.ft_reading = [0.] * 6
    return a


def phone():
    return Detection('phone0', 'bravo', .5, 0., .008, .004, 0., True)


def pick(a, settings=None, **kwargs):
    return pick_and_place(a, phone(), G.drop_zones()['bravo'], 0., settings or SortSettings(), **kwargs)


def test_control_nominal(arm):
    tops = {}
    r = pick(arm, SortSettings(guarded_setdown=True), stack_tops=tops)
    assert r.ok and tops['bravo'] == .008 and not arm.vacuum_on


def test_unknown_vacuum_state(arm):
    arm.get_vacuum_gripper = lambda: (-1, -1)
    r = pick(arm)
    assert arm.vacuum_on and not r.dropped, r


def test_failed_release_no_stack_credit(arm):
    events, tops = [], {}
    vacuum = arm.set_vacuum_gripper
    arm.set_vacuum_gripper = lambda on, **kw: vacuum(on, **kw) if on else -1
    r = pick(arm, SortSettings(guard_hook=lambda key, info: events.append(key)), stack_tops=tops)
    assert not r.ok and not tops and 'released' not in events, (r, tops, events, arm.vacuum_on)


def test_unguarded_rejected_setdown(arm):
    move = arm.set_position
    def reject(**kw):
        if arm.vacuum_on and kw['z'] < 30:
            return -6
        return move(**kw)
    arm.set_position = reject
    r = pick(arm)
    assert arm.vacuum_on and not r.ok, r


def test_wrist_lost_after_rehover(arm):
    first = replace(phone(), x=.55, wrist_seen=True, wrist_shift_mm=50.)
    looks = iter([first, replace(first, wrist_seen=False)])
    r = pick(arm, refine=lambda d: next(looks, replace(first, wrist_seen=False)))
    assert not any(k == 'set_vacuum_gripper' and v['on'] for k, v in arm.calls), r


def test_full_overflow_after_wrist_reroute(arm):
    zones = G.pad_layout()
    d = replace(phone(), brand='samsung', y=.4, x=0.)
    per = Mock()
    per.find_phones.return_value = per.pick_order.return_value = [d]
    stacks = {'apple':12, 'unknown':12}
    r = sort_pile(arm, per, zones, SortSettings(max_picks=1, max_stack=12, match_mm=25),
                  stacks=stacks, zone_of=lambda d: d.brand, live=lambda path: None,
                  refine=lambda d: replace(d, brand='apple', wrist_seen=True), log=lambda _: None)
    assert stacks['unknown'] <= 12, (r, stacks)
```

### `verification/cases/test_guarded_descent_v1.py`

```python
"""Guarded descent, force feedback and stopping for isaac-tests 14ce60e.

From the project root, run python -m pytest -q ../verification/cases/test_guarded_descent_v1.py
Offline review cases use mocks and fake hardware. Failing assertions record
missing safeguards at the reviewed revision.
"""
from unittest.mock import Mock

import pytest

from cell import geometry as G, guarded
from cell.arm import CODE_HAS_ERROR, STATE_MOVING
from cell.arm_fake import FakeArm
from cell.perception import Detection
from cell.sorting import SortSettings, pick_and_place


@pytest.fixture
def arm():
    a = FakeArm()
    a.motion_enable(True)
    a.set_mode(0)
    a.set_state(0)
    a.object_under_cup = True
    a.auto_recover_allowed = False
    a.ft_reading = [0.] * 6
    return a


def phone():
    return Detection('phone0', 'bravo', .5, 0., .008, .004, 0., True)


def pick(a, settings=None, **kwargs):
    return pick_and_place(a, phone(), G.drop_zones()['bravo'], 0., settings or SortSettings(), **kwargs)


@pytest.mark.parametrize('reading', [(-1, 4), (0, 3), (0, 4)])
def test_non_arrival_state(arm, reading):
    arm.move_to_pose_mm(400, 0, 100)
    arm.get_state = lambda: reading
    r = guarded.guarded_descent(arm, 400, 0, 80, 0)
    assert not r.reached, r


def test_sensor_loss_in_motion(arm):
    arm.move_to_pose_mm(400, 0, 100)
    read = arm.get_ft_sensor_data
    arm.get_ft_sensor_data = lambda: (-1, []) if arm.get_state()[1] == STATE_MOVING else read()
    r = guarded.guarded_descent(arm, 400, 0, 80, 0)
    assert not r.reached and r.z_stop_mm > 80, r


@pytest.mark.parametrize('fault', ['stall', 'rejected', 'state_read'])
def test_guarded_setdown_no_release_on_fault(arm, fault):
    original = arm.set_position
    off_at = []
    vacuum = arm.set_vacuum_gripper
    def log_vacuum(on, **kw):
        if not on:
            off_at.append(arm.get_position()[1][2])
        return vacuum(on, **kw)
    arm.set_vacuum_gripper = log_vacuum
    def move(**kw):
        if not kw['wait'] and arm.vacuum_on:
            if fault == 'rejected':
                return CODE_HAS_ERROR
            if fault == 'stall':
                arm.get_state = lambda: (0, STATE_MOVING)
                return 0
            arm.get_state = lambda: (-1, 4)
        return original(**kw)
    arm.set_position = move
    r = pick(arm, SortSettings(guarded_setdown=True))
    assert not off_at and not r.ok, (off_at, r)


def test_stop_failure_prevents_press(arm):
    arm.move_to_pose_mm(400, 0, 60)
    arm.ft_fn = lambda a: [0, 0, -3 * max(0, 40 - a.get_position()[1][2]), 0, 0, 0]
    arm.set_state = Mock(return_value=CODE_HAS_ERROR)
    arm.calls.clear()
    result = guarded.guarded_descent(arm, 400, 0, 20, 0, press_mm=2)
    moves = [v['z'] for k, v in arm.calls if k == 'set_position']
    assert moves == [20], (moves, arm.set_state.call_args_list, result)
```

### `verification/cases/test_motion_adapters_v1.py`

```python
"""Hover, cleanup and motion adapters for isaac-tests 14ce60e.

From the project root, run python -m pytest -q ../verification/cases/test_motion_adapters_v1.py
Offline review cases use mocks and fake hardware. Failing assertions record
missing safeguards at the reviewed revision.
"""
from unittest.mock import Mock

import pytest

from cell import geometry as G
from cell.arm import CODE_HAS_ERROR, CODE_JOINT_LIMIT, CODE_EMERGENCY_STOP
from cell.arm_fake import FakeArm
from cell.arm_real import RealArm
from cell.arm_viam import ViamArm
from cell.perception import Detection
from cell.sorting import SortSettings, pick_and_place, sort_pile


@pytest.fixture
def arm():
    a = FakeArm()
    a.motion_enable(True)
    a.set_mode(0)
    a.set_state(0)
    a.object_under_cup = True
    a.auto_recover_allowed = False
    a.ft_reading = [0.] * 6
    return a


def phone():
    return Detection('phone0', 'bravo', .5, 0., .008, .004, 0., True)


def pick(a, settings=None, **kwargs):
    return pick_and_place(a, phone(), G.drop_zones()['bravo'], 0., settings or SortSettings(), **kwargs)


@pytest.mark.parametrize('code', [CODE_JOINT_LIMIT, CODE_EMERGENCY_STOP])
def test_no_descent_without_hover(arm, code):
    arm.move_joint_space_to_pose_mm = lambda *args, **kw: code
    r = pick(arm)
    assert not any(k == 'set_position' for k, v in arm.calls), r


def test_cleanup_stops_on_controller_error(arm):
    per = Mock()
    per.find_phones.return_value = per.pick_order.return_value = []
    arm.move_joint_space_to_pose_mm = Mock(return_value=CODE_HAS_ERROR)
    settings = SortSettings(cleanup=True, cleanup_always=True, park_mm=None, auto_recover=False)
    sort_pile(arm, per, G.drop_zones(), settings, scan_frame=lambda: [], log=lambda _: None)
    assert arm.move_joint_space_to_pose_mm.call_count == 1


def test_real_relative_joint_rejects_nonfinite():
    a = RealArm(dry_run=True)
    a._send = Mock(return_value=0)
    a.set_servo_angle(servo_id=2, angle=float('nan'), relative=True)
    a._send.assert_not_called()


def test_viam_relative_keeps_unspecified_axes():
    a = Mock()
    a.connected.return_value = True
    a.get_position.return_value = 0, [400, 20, 100, 180, 0, 10]
    a.check_pose_args = ViamArm.check_pose_args
    assert ViamArm.set_position(a, z=-5, relative=True) == 0
    a._pose_from_tcp.assert_called_once_with([400, 20, 95, 180, 0, 10])


def test_viam_false_move_response():
    a = Mock()
    a.connected.return_value = True
    a.get_position.return_value = 0, [400, 20, 100, 180, 0, 10]
    a.check_pose_args = ViamArm.check_pose_args
    a._do.return_value = False   # MotionClient.move returns response.success
    assert ViamArm.set_position(a, z=95, wait=True) != 0
```

### `verification/clearance-check-v1.py`

```python
"""Offline regression examples for isaac-tests commit 14ce60e, never connected to a belt.
Run from the project root with the CPU test environment. Uses the project's FakeArm.
The scene and detector outputs are controlled inputs, not measurements of miss rates.
"""
from dataclasses import replace
from pathlib import Path
import sys
from unittest.mock import Mock

if not Path('cell/arm_fake.py').is_file():
    raise SystemExit('Run from the isaac-tests repository root.')
sys.path.insert(0, str(Path.cwd()))
from cell import geometry
from cell.arm_fake import FakeArm
from cell.perception import Detection
from cell.sorting import SortSettings, sort_pile


def trial(name, present, seen, covered=False, count=None, failed_scan=False):
    arm = FakeArm()
    arm.motion_enable(True)
    arm.set_mode(0)
    arm.set_state(0)
    phone = Detection('cam1:box1', 'bravo', 0.5, 0, 0.008, 0.004, 0, True)
    frames = Mock()
    frames.pick_order.return_value = frames.find_phones.return_value = [phone] if seen else []
    frames.classify.return_value = 'bravo'
    def refine(d):
        return replace(d, wrist_seen=True, covered=covered)
    def failed_frame():
        raise RuntimeError("mock camera unavailable")
    trace = []
    r = sort_pile(arm, frames, geometry.drop_zones(), SortSettings(
        final_looks=2, match_mm=25.0, auto_recover=False, expected_phones=count,
        cleanup_always=failed_scan),
        overhead_all=failed_frame if failed_scan else None,
        scan_frame=failed_frame if failed_scan else None,
        log=trace.append, refine=refine)
    observations = (len(r), sum(x.ok for x in r), r.cleanup_ran, r.operator_items, r.accounting)
    print(name, 'phone present (fixture)', present, 'pick_order calls', frames.pick_order.call_count)
    print('   returns, successes, cleanup, operator list, accounting =', observations)
    print('  ', trace[-1])
    if covered:
        assert len(r) == 1 and r[0].skipped and 'covered' in r[0].note
    if failed_scan:
        print('   scan frames received', r.cleanup_log['frames'], 'of', r.cleanup_log['flown'])
        assert r.cleanup_log['frames'] == 0 and r.cleanup_log['flown'] > 0
        assert any('overhead frame failed' in line for line in trace)
    return observations

empty = trial('Clear scene', False, False)
miss = trial('Phone undetected twice', True, False)
blocked = trial('Phone offered but wrist says covered', True, True, True)
assert empty == miss == (0, 0, False, [], {})
assert blocked == (1, 0, False, [], {})
known = trial('Undetected with expected count set to one', True, False, count=1)
assert known[:4] == (0, 0, True, ['not seen'])
failed = trial('No offers and forced cleanup with failed cameras', True, False, failed_scan=True)
assert failed == (0, 0, True, [], {})
print('The loop returned in all five cases. None of these outputs certifies clearance.')
```

### `verification/high40_audit_v1.py`

```python
"""From the reviewed isaac-tests checkout run python ../verification/high40_audit_v1.py."""
from pathlib import Path
from statistics import mean
import json
import re

for mode in ('off', 'every', 'trig'):
    print(mode, 'seed OK pad unknown wrong correct rows lines omitted set_backs covered_saved covered_log lines/OK')
    runs = []
    for seed in (100, 101, 102):
        name = f'high40@a3{mode}-{seed}'
        d = json.loads(Path(f'results/scenarios/{name}.json').read_text())
        lines = Path(f'logs/scenario-{name}.log').read_text(errors='replace').splitlines()
        picks = [l for l in lines if re.match(r'^RESULT pick \d+:', l)]
        s, c = d['summary'], d['cover']
        assert d['cut_short']
        assert s['picks_ok'] == sum(': OK,' in l for l in picks)
        assert s['placed'] == sum(f['state'].startswith('pad:') for f in d['finals'].values())
        ok, pad, unk, wrong = (s[k] for k in ('picks_ok','placed','unknown','wrong_pad'))
        good = pad - unk - wrong
        assert good == sum(f["state"] == "pad:" + f["brand"] for f in d['finals'].values())
        assert len(picks) - c['hovers'] == sum('NOT ONE PHONE' in l for l in picks)
        vals = [ok, pad, unk, wrong, good, c['hovers'], len(picks), len(picks)-c['hovers'],
                sum('NOT ONE PHONE' in l for l in picks), c['covered_skips'],
                sum('SKIPPED' in l and 'covered (wrist view' in l for l in picks), len(picks)/ok]
        print(seed,*vals)
        runs.append(vals)
    print('mean', *(round(mean(col),3) for col in zip(*runs)))
    print('total', *(sum(col) for col in list(zip(*runs))[:-1]))
```

### `verification/identity-check-v1.py`

```python
"""Offline demonstration for guycaprioli/isaac-tests at 14ce60e.

From the repository root run
python ../verification/identity-check-v1.py in the project's CPU test environment.
No physical hardware, camera input, model weights or Isaac process are required.
"""
from pathlib import Path
import sys
from unittest.mock import Mock

if not Path('cell/loop_detector.py').is_file():
    raise SystemExit('Run from the isaac-tests repository root.')
sys.path.insert(0, str(Path.cwd()))

from cell import geometry
from cell.arm_fake import FakeArm
from cell.loop_detector import DetectorLoop
from cell.perception import Detection
from cell.sorting import SortSettings, sort_pile


def compare(use_sim_identify):
    arm = FakeArm()
    arm.motion_enable(True)
    arm.set_mode(0)
    arm.set_state(0)
    arm.object_under_cup = True
    target = Detection('cam1:box1', 'bravo', 0.5, 0, 0.008, 0.004, 0, True)
    frames = Mock()
    frames.find_phones.return_value = frames.pick_order.return_value = [target]
    frames.classify.return_value = 'bravo'
    sim_loop = Mock()

    def identify(held, current, intended):
        if use_sim_identify:
            return DetectorLoop.identify(sim_loop, held, current, intended)
        # A comparison baseline only. This is not verification of physical identity.
        return intended

    result = sort_pile(
        arm, frames, geometry.drop_zones(),
        SortSettings(max_picks=1, match_mm=25, auto_recover=False),
        log=lambda _: None, live=lambda path: None, identify=identify,
    )
    trace = []
    for name, args in arm.calls:
        if name == 'set_vacuum_gripper':
            trace.append('vacuum on' if args['on'] else 'vacuum off')
        elif name == 'set_position':
            trace.append(f"Z {args['z']:g} mm")
    return result[0].ok, trace


if __name__ == '__main__':
    for mode, enabled in [('Intended candidate', False), ('Simulator identity hook', True)]:
        ok, commands = compare(enabled)
        print(f'{mode}    ok={ok}')
        print(' -> '.join(commands))
```

### `verification/saved_runs.py`

```python
"""From the reviewed isaac-tests repository run python ../verification/saved_runs.py.
Offline audit at 14ce60e. Reads saved results. No camera, robot or simulator required.
"""
from pathlib import Path
import json
import re
from collections import Counter

def station(enabled):
    tag = 'station' if enabled else 'nostation'
    log = Path('logs',f'sort-bench-classify-v2-{tag}.log').read_text(errors='replace')
    meta = json.loads(Path('logs',f'sort-bench-v1-classify-v2-{tag}-noise-seed300-picks.json').read_text())
    s = meta['summary']
    layouts = re.findall(r'^RESULT layout (\d+): .*?; ([\d.]+) s simulated; pads: (\d+) placed, (\d+) unknown .*?, (\d+) wrong', log, re.M)
    assert len(layouts)==5 and bool(meta['station'])==enabled
    by_seed = {meta['seed0']+int(l): int(p)-int(u)-int(w) for l,t,p,u,w in layouts}
    good = sum(by_seed.values())
    assert good==s['placed_by_truth']-len(s['unknown_by_truth'])-len(s['wrong_by_truth'])
    print(tag, 'correct by seed',by_seed,'total',good,'unknown',len(s['unknown_by_truth']),
          'wrong',len(s['wrong_by_truth']),'off pad',50-s['placed_by_truth'])

print('Station study, 5 x 10 simulated phones per condition, existing pad criterion')
station(False)
station(True)
print('Saved sixty-phone scenarios from different revisions. Descriptive comparison only.')
for scenario in ['sixty','sixty_cap8']:
    d=json.loads(Path('results/scenarios',scenario+'-100.json').read_text())
    s=d['summary']
    ids=Counter(r['held'] for r in d['records'] if r['ok'])
    assert None not in ids and sum(ids.values())==s['picks_ok']
    states=Counter(f['state'] for f in d['finals'].values())
    correct=sum(f['state']=='pad:'+f['brand'] for f in d['finals'].values())
    assert correct==s['placed']-s['unknown']-s['wrong_pad']
    print(scenario, d['git'], 'input',d['n_phones'], 'OKs',sum(ids.values()),'distinct held IDs',len(ids),
          'repeated IDs', {k:v for k,v in ids.items() if v>1}, 'matching zone',correct, 'unknown',states['pad:unknown'],
          'including correct other', states['pad:other'], 'stray',states['stray'],'left',states['left'],
          'operator items from final states', s['operator_items'])
    assert correct+states['pad:unknown']+states['stray']+states['left']==d['n_phones']
print('Additional mixed-feed and spill cases, one saved run each')
for scenario in ['clutter','dumped_spill']:
    d=json.loads(Path('results/scenarios',scenario+'-100.json').read_text())
    s=d['summary']
    states=Counter(f['state'] for f in d['finals'].values())
    matched=sum(f['state']=='pad:'+f['brand'] for f in d['finals'].values())
    nonphones=Counter(r['held'] for r in d['records'] if (r.get('held') or '').startswith('/World/clutter/'))
    assert len(nonphones)==s['clutter_gripped']
    assert matched==s['placed']-s['unknown']-s['wrong_pad']
    print(scenario,d['git'],'N',d['n_phones'],'matching zone',matched,'unknown',s['unknown'],
          'wrong',s['wrong_pad'],'left',states['left'],'fell',states['fell'],
          're-sorted',d['loop_report']['strays_sorted'],'non-phones',len(d['clutter_finals']),
          'non-phone grips',dict(nonphones),'distinct non-phones gripped',len(nonphones))
```

---

**End of review** · The findings are revision-specific. The next decision is whether to adopt the proposed one-batch scope and schedule the controls and measurement work.
