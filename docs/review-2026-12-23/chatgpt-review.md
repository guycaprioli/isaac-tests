document:
Robot arm code review — main
I would hold off on the first powered pick until the critical findings below are resolved. Several affect the one-phone program itself, independently of the unfinished batch sorter.
I reviewed guycaprioli/isaac-tests⁠� at commit be2f85e, following your requested reading and review order. I also checked the real-arm adapter, the FMEA, the interface specification and UFACTORY's Python SDK.
I reproduced several failures using the repository's fake arm and injected controller faults. All ten existing tests in test_guarded.py passed when invoked directly. The full pytest suite was unavailable in this environment. No real arm or Isaac Sim was used.
New means the specific failure mechanism was absent from the supplied gap list. Where an existing FMEA row claims protection that fails, I have identified it.
Critical — address before powered testing
1. The program can deliberately drop a securely held phone
NEW · Confirmed on the pretend arm
cell/pick_one.py:229–235, 392–397, 542–543, 554–560
A failed vacuum sensor read returns None. The program treats that exactly like a phone coming off the cup.
During the stationary hold, even one failed read invokes _dropped(), which switches suction off and commands the arm home.
Trigger: Interrupt communication with the vacuum sensor while the phone is suspended, leaving arm communication working.
Reproduced result: Suction switched off at 100 mm while the pretend arm still held the phone. The record said dropped while hanging.
This undermines FMEA W9 and W11. The batch sorter actually handles unknown vacuum readings more conservatively.
2. Stop verification can approve an arm that travelled well beyond its limit
NEW · Confirmed on the fake arm
cell/guarded.py:179–207
The function sends stop, sends ready, and then records the position against which it measures stopping distance.
Any movement during those first two controller calls disappears from the measurement.
Trigger: Delay the controller's response to the stop command while descending.
Reproduced result:
Measurement
Result
Position when stop requested
60.0 mm
Position after stopping
47.5 mm
Actual travel
12.5 mm
Permitted drift
3.0 mm
Verification returned
True
Real stopping latency is already recognized in FT-09. This is a separate defect in how that latency is checked.
3. The force guard can command another downward press after exceeding maximum force
NEW · Confirmed on the fake arm
cell/guarded.py:246–255, 334–356
The initial contact threshold and maximum pressing force are handled in separate moves. After the initial contact, the code starts the second press without first checking whether the measured force already exceeds the maximum.
Trigger: Contact a rigid obstruction that immediately produces 15 N, with press_max_n set to 10 N.
Reproduced result: The controller received another downward target 2 mm below contact. The guard subsequently stopped that move and returned a successful contact outcome.
The amount of additional physical pressure will depend on the controller's response time and tool compliance.
4. A press can be reported complete before it has started moving
NEW · Confirmed with injected controller timing
cell/guarded.py:259–274, 343–356
The compliant press runs with need_arrival=False. The first nonmoving state can finish the operation immediately, regardless of whether movement has started or the target has been reached.
Trigger: The controller accepts the press command but reports its previous idle state during the first poll.
Reproduced result: The guard returned contact while the underlying fake arm was still moving.
The caller can switch suction on or queue the lift while the press is still executing. Force monitoring has already ended.
5. A failed stop can be followed by another movement command
NEW · Confirmed on the fake arm
cell/guarded.py:210–213, 347–349, 357–362
cell/sorting.py:1379–1394
A failed stop following lost feedback or a stall does not always produce STOP_FAILED. The sorting recovery code checks the outcome name and can consequently command a retreat despite stop_ok=False.
Trigger: Lose force feedback during descent, make the stop command fail, then allow position and state reads to answer again.
Reproduced result: The log acknowledged that the stop was unverified, yet the program commanded a retreat to 150 mm.
This breaks the intended protection in issue #72.
6. The backup suction-only descent can start after a failed position read
NEW · High confidence
cell/pick_one.py:426–448
_creep_to_seal() reads the starting position, issues a downward movement, and only afterward checks whether the starting position was readable.
It also continues descending when the vacuum signal cannot be read.
Trigger: Enable touch = "seal" and interrupt position or vacuum feedback during the approach.
The arm can descend toward its lower limit without a working contact signal. This is particularly important if the force sensor cannot be installed and W12 becomes the bench-day fallback.
High severity — dropped phones, collisions and false success
7. The final 15 mm of the one-phone descent is unmonitored
NEW in the one-phone program · Confirmed
cell/pick_one.py:475–486, 547–550
The approach to 15 mm above the release point watches suction. The final movement does not, in either force or seal mode.
Trigger: Lose the phone during that final movement.
Reproduced result: The pretend arm was empty before suction was switched off, yet the result was picked and put down.
Gap 7 describes this problem in the batch sorter. It also exists in the supposedly protected one-phone program, contrary to W9.
8. A stale pile detection can cause release from approximately 154 mm
NEW · Confirmed on the fake arm
cell/sorting.py:1877–1894, 1935, 2087, 2382, 2412–2414
When no dedicated live callback is supplied, the sorter searches the normal pile detections for the picked phone.
If that detection is stale, it interprets the phone remaining near the tabletop as a phone hanging an enormous distance below the cup.
Trigger: Return the original 8 mm phone detection after lifting to 150 mm.
Test
Release height
Reported success
Stale pile detection
154 mm
Yes
No held-phone measurement
12 mm
Yes
This is distinct from gap 1. The dedicated wrist callback avoids this particular fallback, but the public sorting function permits it.
9. An implausible force reading still authorizes release
NEW failure of an existing protection · Confirmed
cell/sorting.py:2114–2134, 2158–2161, 2193–2196
The sorter recognizes an implausibly early contact or a reading exceeding the sensor's rated capacity. It uses that information to protect the stack-height record, but still releases the phone.
Trigger: Introduce a false force spike or an unexpected obstruction during guarded placement.
Reproduced result: A simulated 500 N reading caused release at 35.75 mm instead of the planned 18 mm. The pick returned success.
FMEA Q4 covers record corruption. The release authorization remains exposed.
10. A timed-out lift can be followed by a sideways carry
NEW consequence of gaps 13 and 14 · Confirmed
cell/sorting.py:1843–1855, 1931–1935, 2089–2107
A movement timeout is classified as a soft result. The sorter checks whether suction is holding, but does not establish that the lift actually reached clearance height before starting the transit.
Trigger: Return code 100 on the lift while leaving the arm at pick height.
Reproduced result: The sorter attempted the pad transit from 10 mm above the table, completed the release sequence, then marked the pick failed.
Gap 13 captures the counting error. The potential low-height collision is the more serious consequence.
11. A successful movement code alone authorizes release
NEW failure of FMEA J6 · Confirmed with injected fault
cell/sorting.py:1396–1407, 1423–1429, 2110–2112, 2158–2161
For an unguarded set-down, code zero is sufficient authorization to release. The actual TCP position is read but never required to match the release point.
Trigger: Make the movement return zero while leaving the arm at hover height.
Reproduced result: Suction switched off at 150 mm and the pick returned success.
The software behavior is confirmed. How frequently the real controller could produce such a discrepancy remains unknown.
12. Station avoidance silently disappears when its preview fails
NEW failure of FMEA S3 · High confidence
cell/sorting.py:1180–1192, 1213–1226
cell/arm.py:169–171, 189–198
The station protection depends on reading the current position, obtaining inverse kinematics and reading current joints.
If any of those preview operations fail, _station_transit() returns None. The caller interprets that as permission to execute an ordinary transit.
Trigger: Make the preview joint read fail temporarily, then allow the subsequent motion command to succeed.
The arm can execute the very low station crossing PR #196 was intended to prevent.
13. A missing pile-height measurement can restore the fixed 150 mm hover
NEW · Confirmed
cell/sorting.py:2274–2293, 2644–2649, 2714–2721
A configured pile-height callback returning None is treated like a system without pile measurement configured. The default fixed hover is accepted.
Trigger: Configure pile_top_fn and have it return None after a camera or measurement failure.
Reproduced result: The sorter proceeded with a 150 mm hover and no stop code.
A callback returning an explicitly invalid PileTop behaves correctly. The two failure representations produce materially different outcomes.
14. The arm's software floor does not protect the interior of a joint move
KNOWN — related to gap 20 · High confidence
cell/arm.py:643–655, 661–668, 721–731, 743–759
Cartesian targets are checked against the floor. Joint trajectories are sampled for their highest point, but have no equivalent lowest-point check.
Trigger: Choose two valid endpoints whose intervening joint-space arc dips below the safe height, or crosses a raised pad.
Both endpoints can pass while part of the physical movement violates clearance.
Medium severity
Finding
Location
Trigger and consequence
Status
Paused or stopped state accepted as arrival
pick_one.py:398–402
Pause within 2 mm of the target. The move can return success and permit the next operation.
NEW, confirmed with injected state
Contact is evaluated before interruption
guarded.py:246–269
A force trip coincides with pause or stop. Contact processing can take precedence and initiate the press sequence.
NEW, high confidence
Recording delays emergency handling
pick_one.py:590–596
A motion exception reaches the recorder before the outer session performs its emergency stop. A blocked disk write delays that stop for exceptions without an earlier stop.
NEW, high confidence
Mixed phone thickness corrupts placement height
sorting.py:1065, 2074–2077
Seven 10 mm phones followed by an 8 mm phone produce a 56 mm estimate for a 70 mm stack. The default 4 mm clearance still leaves a 10 mm intrusion.
KNOWN, FMEA J1
Unconfirmed placements do not consume capacity
sorting.py:2183–2192, 2458–2467
A release becomes uncertain on a nearly full pad. The next phone can exceed its physical capacity.
KNOWN, FMEA J11
SDK code 101 conflicts with simulated hold loss
arm.py:75
A real SDK CHECK_FAILED can be handled as a soft hold-loss result. Relevant especially to gripper operations.
KNOWN, #128
Existing gaps I independently confirmed
The following items in your original list remain particularly important.
Gap
Location
Exposure
2 — Release verification
sorting.py:695–718, 1120–1134
The SDK's vacuum-off result can conceal a physically attached phone.
3 — Late seal
sorting.py:1843–1855, 1899–1902
A late-forming seal can be released from hover height.
4 — Unguarded movements
sorting.py:899–926, 1726–1734, 1786–1790
Tilted descent, retry and nudge bypass the force guard.
5 — Camera-derived approach
sorting.py:1735–1743
A sufficiently underestimated surface is struck during the fast approach before force monitoring begins.
7 — Real hold monitoring
arm.py:367–377, sorting.py:1165–1177
The real adapter accepts the watch flag without implementing continuous monitoring.
9 — Camera exceptions
sorting.py:1836–1838, 1877–1879
A failed image can interrupt the sequence with a phone held.
13 — Incorrect placement accounting
sorting.py:2204–2205, 2550–2555
A physically placed phone can be omitted from the stack count.
14 — Unbounded real movements
arm.py:515–539, sorting.py:1191–1198
Blocking calls have no explicit movement deadline.
I also verified the vacuum behavior and code 101 collision against the UFACTORY SDK source⁠�.
My assessment for bench day
The most significant discovery is that the one-phone program has independent safety problems even if the entire sorting loop is left disconnected.
I would prioritize these five protections before the first powered pick.
Preserve suction whenever holding feedback becomes unknown.
Measure stopping distance from the position captured before requesting the stop.
Prevent additional pressing when maximum force has already been exceeded.
Require verified motion completion throughout the press and placement sequence.
Prevent any automatic recovery movement following an unverified stop.
The existing simulator results do not establish these protections. Several failures required only a single delayed response, missing reading or unexpected controller state.
No repository files were changed.
