# Isaac phone sorter | Critical review

Reviewed [main at 14ce60e](https://github.com/guycaprioli/isaac-tests/tree/14ce60eccac1fb7bf3b37c476181f74176d73efa). All line references are to this revision.

**Decision — continue simulation work. Hold the scripted first motion until finding 1 is fixed. Hold automated physical sorting until the motion, grip and routing controls below are verified on the chosen backend.** This offline software review cannot certify hardware safety. Commands below describe requests observed at software boundaries. A controller can reject them. No arm, camera, GPU, Isaac runtime or live Viam service was used.

The main design problem is that the loop can decide whether a pick succeeded only after performing its next physical action. The return-code history is useful for diagnostics. Each transition also needs a check before sending the next command. The existing fake arm, shared interface and saved per-run logs make this practical to test.

## Findings in order of action

### 1. First motion can proceed on stale controller data

**Block first motion.** [real-v1.py lines 171–210](https://github.com/guycaprioli/isaac-tests/blob/14ce60eccac1fb7bf3b37c476181f74176d73efa/real-v1.py#L171-L210). The script checks the state read but ignores the status of the error and angle reads. The installed xArm SDK 1.18.16 can return cached values with unsuccessful status in both getters (xarm/x3/base.py, get_servo_angle and get_err_warn_code). The three setup commands run inside a log message, with no branches on their results. In five independent fault cases the mock received both joint commands. The normal control also received two, as expected.

Check each status immediately. Require six fresh finite angles, no error, an idle arm and valid agreement with the starting pose. Stop setup at its first failure. After the outward move, verify measured convergence and fresh state before attempting the return. Currently exhausting the five-second settling loop still allows the return when the command code was zero. Exercise the same decision logic in dry-run mode. Today the dry run covers run_pass but skips do_move.

**Acceptance** — zero motion requests on each failed prerequisite. No automatic return after invalid feedback, a new controller fault or a missed settling deadline.

### 2. A rejected hover does not prevent descent

**Block sorting.** [cell/sorting.py lines 627–646](https://github.com/guycaprioli/isaac-tests/blob/14ce60eccac1fb7bf3b37c476181f74176d73efa/cell/sorting.py#L627-L646), 736–743, 808–845, 990–1001 and 1348–1377. The move helper handles positive controller faults only. After every hover candidate returned joint-limit code −7 or emergency-stop code −9, the loop still submitted Cartesian motion and suction. With automatic recovery disabled, a cleanup scan issued all 16 transit requests when the first and every subsequent request returned controller error 1.

Treat an unreachable candidate as retryable only at a verified safe pose. Exhaustion must abandon that pick before descent. A stop, disconnect or unknown motion state must terminate the sequence immediately. Apply the same policy to parking, scan moves, retries and guarded commands. Logging a failure in the final pick result cannot undo a gripper or motion request.

### 3. Guarded descent can authorize release without arrival

**Block force-guarded operation.** [cell/guarded.py lines 72–118](https://github.com/guycaprioli/isaac-tests/blob/14ce60eccac1fb7bf3b37c476181f74176d73efa/cell/guarded.py#L72-L118), 133–167 and cell/sorting.py lines 702–728, 1028–1048. These features are off by default. When enabled, several distinct faults collapse into normal completion.

- A failed state read, pause and stopped state each reported arrival at 99.875 mm on a descent to 80 mm. The logic tests only whether motion is reported.
- A missing baseline becomes zero. Losing all force readings during the move let the fake arm complete the entire descent. Initial sensor unavailability also disables the requested guard by design at cell/sorting.py lines 195–208 and 666–668. A hardware profile should distinguish optional sensing from required sensing.
- A stalled descent set a timeout note while retaining the successful submission code. The sorter released at 38 mm instead of the planned 18 mm and returned success. An unsuccessful state read caused release at 37.875 mm. These are tool positions in the fake fixture.
- When the stop command failed, the guard still requested ready state and another downward press. Both stop and ready return values go unchecked.
- Static inspection of cell/arm_sim.py lines 407–412 shows that a tracking timeout is saved in the move log while the state becomes idle. A state-only guard can miss this in simulation too.

Separate command acceptance from terminal outcomes such as verified arrival, confirmed contact, timeout, lost feedback and failed stop. Require a valid baseline and live finite samples when guarding is required. Verify the stop before any press. Never automatically resume after an unconfirmed stop. Check actual pose including Z and explicitly handle first-poll idle before movement begins. Preserve the project's early-contact policy only after valid contact and stop confirmation.

### 4. Unknown grip, unsuccessful set-down and failed release need separate handling

**Block sorting, including the default unguarded path.** [cell/sorting.py lines 394–404](https://github.com/guycaprioli/isaac-tests/blob/14ce60eccac1fb7bf3b37c476181f74176d73efa/cell/sorting.py#L394-L404), 900–905, 951–953, 991–994, 1028–1056.

- A failed vacuum read became a confirmed drop. The loop then switched off a cup the fake still reported internally as holding a phone at hover.
- With the unguarded final descent refused at −6, the loop still turned off vacuum. A guarded request refused with controller error 1 also reached release. Both picks were ultimately marked failed.
- An unsuccessful vacuum-off command left suction on, emitted a released event and added 8 mm to the height record. This corrupts the height estimate even though the successful-placement counter does not advance.

Distinguish holding, empty and unknown. On uncertainty, stop sequencing and enter the hardware-specific load recovery procedure. Require verified placement or valid contact before release. Confirm successful release before retreat, height updates or placement events. Reconcile the pad if actual placement is uncertain. Verify similar behavior for the pile set-back path at lines 927–935.

### 5. Motion adapters can change the requested target or mask failure

**Block affected operations.** [cell/arm_viam.py lines 436–460](https://github.com/guycaprioli/isaac-tests/blob/14ce60eccac1fb7bf3b37c476181f74176d73efa/cell/arm_viam.py#L436-L460), cell/arm_mirror_viam.py lines 70–79 and 109–120, cell/arm_real.py lines 114–127.

- A relative Z request of −5 mm from [400, 20, 100, 180, 0, 10] produced [800, 40, 95, 360, 0, 20] before Viam pose conversion. Omitted fields take current values and are added a second time. The mirror shim repeats the calculation. Use zero for omitted relative deltas and validate the resolved target.
- Viam SDK 0.86.1 MotionClient.move returns response.success. The direct adapter returned code 0 for a mocked False. The mirror checks exceptions only. Distinguish the motion service's explicit False from methods that return None on success.
- RealArm checks a zero placeholder for relative joint calls. A NaN reached the mocked dispatch boundary. This establishes a missing wrapper check. Firmware behavior was outside the test. Validate actual shape, finite values and resolved limits or reject unsupported relative requests.

### 6. A later wrist observation can invalidate the target and destination

**High.** [cell/sorting.py lines 759–798](https://github.com/guycaprioli/isaac-tests/blob/14ce60eccac1fb7bf3b37c476181f74176d73efa/cell/sorting.py#L759-L798), 587–602, 968–972, 1292–1297, 1422–1428.

- A first wrist look moved the target by 50 mm. After repositioning, the second look reported no phone. The loop still requested suction and the fake returned success. Apply the initial bounded re-image and skip rule after each change of hover.
- The initial destination had space. The wrist reclassified the phone to a full Apple pad, so the sorter routed it to an already full unknown pad, raising its count from 12 to 13. Use a shared capacity check after every reclassification, including station and cleanup. Reserve fallback capacity before lifting when the final class is uncertain. Define an explicit recovery outcome if a held item has no available destination.

### 7. The proposed controller-boundary check can give false assurance

**Review the commissioning procedure.** docs/arm-day.md lines 120–130 proposes an X target of 1150 mm. The RealArm Cartesian path rejects X beyond 1000 mm locally (cell/arm.py lines 109, 360–372 and cell/arm_real.py lines 99–108). A local −6 cannot demonstrate that the controller enforced its own boundary. Record which layer refused the request. Require a qualified operator to validate the controller safety configuration independently using the manufacturer's procedure. Keep the local limits in place.

## Benchmark audit

[Adaptive pre-scan report](https://github.com/guycaprioli/isaac-tests/blob/14ce60eccac1fb7bf3b37c476181f74176d73efa/results/area-3-prescan-adaptive.md#L129-L190). The three-seed summary at line 171 is current. The detailed means at lines 144–145, interpretation at 175–181 and handover use older counts. All nine high40 runs stopped at the wall budget. Each mode has three 40-phone simulations with seeds 100, 101 and 102. Totals below use the stored final states and raw numbered pick lines.

| Mode | Loop OK | On any pad | Unknown | Wrong brand pad | Correct brand pad | Logged attempts | Saved hovers | Covered skips in log |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Off | 50 | 50 | 6 | 0 | 44 | 148 | 142 | 92 |
| Every round | 40 | 41 | 4 | 0 | 37 | 78 | 72 | 31 |
| Triggered | 48 | 49 | 5 | 0 | 44 | 117 | 106 | 56 |

**Keep off as the default.** Triggered used 31 fewer attempts than off (21% fewer) for the same total correct placements. Correct placements by seed were 12/14/18 off and 13/14/17 triggered. This supports fewer attempts in these runs. It does not establish a throughput gain, statistical equivalence or full-sort performance. The every-round mode used the fewest attempts and completed fewer correct placements. The scan itself costs time.

Two measurement issues explain the differences.

1. scenario-v1.py line 600 reconstructs interrupted runs from text. cell/scenarios.py lines 812–822 omit the NOT ONE PHONE set-back format and use a generic skipped fault. The 23 missing rows across the nine runs equal 23 set-backs. The stored covered-skip total is zero against 179 explicit log entries. The regular expression also excludes DROPPED lines. Persist one structured record per attempt before testing the time budget. Compare completed and interrupted scoring on identical events.
2. scripts/prescan-adaptive-table-v1.py lines 19–30 reads placed directly from the summary. cell/scenarios.py lines 858–868 increments placed for every pad, including unknown. The report describes it as correctly placed. Separate OK actions, all pads and correct-brand placements. Generate summaries and narrative numbers from the same records. The companion script directly checks final brand against pad for these nine runs.

## Verification and reproduction

- Project CI command on Python 3.12.14 with requirements-ci-v1.txt gave 738 passed, 23 skipped and two Pillow deprecation warnings.
- After installing the project's pinned xarm-python-sdk 1.18.16 and viam-sdk 0.86.1 in an isolated environment, the overlapping arm, Viam and obstacle subset gave 116 passed. Two asynchronous tests initially timed out in the sandbox, where even an empty cross-thread asyncio task timed out. The unchanged subset passed outside that restriction using mock or disconnected clients. Do not add these counts to the CI total.
- The separate review suite gave **two passing controls and 24 failing safeguard cases** at the reviewed revision. The failures are deliberate assertions of proposed behavior across several variants of the same defects. The file is outside the project suite. It can be used as a starting point for regression tests. A real safety response must be validated separately from fake-arm behavior.
- Scope covered first motion, motion adapters, guarded descent, release, routing and the high40 experiment. I did not rerun GPU experiments, train or evaluate model weights, examine every script or validate physical behavior.

Place the two Python review files one directory above the checkout. Run the following from the repository root in a test environment containing the CPU dependencies. The SDK subset also requires the two versions above.

```sh
python -m pytest tests -q -p no:cacheprovider -rs
python -m pytest tests/test_arm.py tests/test_arm_viam.py tests/test_obstacles.py -q -p no:cacheprovider -rs
python -m pytest -q -p no:cacheprovider ../test_review_v1.py --tb=short
python ../high40_audit_v1.py
```

For the original CI baseline, run the first command before installing the optional SDK packages. The third command is expected to return a nonzero exit status at 14ce60e. The fourth reads the saved logs and JSON files only.
