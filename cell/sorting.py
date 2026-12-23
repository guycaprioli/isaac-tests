"""The sorting loop as a function, written only against cell.arm.Arm and
cell.perception.Perception, so it runs on the sim, the fake arm or the real 850."""
from __future__ import annotations

import copy
import inspect
import math
import time
from dataclasses import dataclass, field, replace as _dc_replace
from typing import Dict, List, Optional

from cell import capacity as CAP
from cell import cleanup as CL
from cell import geometry as G
from cell.perception import RANK_TOL_M, overlap_fraction
from cell import tools as T
from cell import unit_check as UC
from cell import guarded as GD
from cell import tilt_pick as TPK
from cell import motion_outcome as MO
from cell import pile_top as PT
from cell.arm import VACUUM_OFF, VACUUM_ON_EMPTY, VACUUM_ON_HOLDING


@dataclass
class PickResult:
    path: str
    model: str
    ok: bool
    cycle_s: float
    note: str = ""
    codes: List[int] = field(default_factory=list)
    zone: str = ""                     # the zone the phone went to (its model unless a zone_of says otherwise)
    detour_s: float = 0.0              # simulated seconds spent on the under-view station detour (0 = none)
    station_used: bool = False
    brand: str = ""                    # the brand the phone was routed by, "" when sorting by model
    brand_confidence: Optional[float] = None
    brand_views: str = ""              # e.g. "cam1+wrist+station"
    skipped: bool = False              # the pick was given up at the hover (nothing seen, or covered): no descend, no grip
    stopped: bool = False              # a controller error with auto_recover off: the pick ended there, the error is left standing
    error_code: int = 0                # the controller's error code when stopped (get_err_warn_code), else 0
    dropped: bool = False              # the phone was gone after a carry segment: no set-down, the clean-up looks for it
    drop_segment: str = ""             # "station transit" or "pad transit"
    drop_tcp_mm: Optional[tuple] = None   # where the TCP was when the hold was lost (x, y, z mm): from the hold watch, else the end of the segment
    drop_t: float = 0.0                # the arm clock at the loss (the watch) or at the end of the segment (no watch)
    drop_frac: float = 1.0             # how far through the segment the hold was lost (1.0 = only noticed at its end)
    drop_detect: str = ""              # "step" (the hold watch, during the carry) or "segment" (checked after it)
    drop_seen_at: Optional[tuple] = None   # (x, y) m where the wrist camera saw the fallen phone, None when it saw nothing
    cleanup: bool = False              # a pick of the clean-up pass (a stray), not of the pile
    x_mm: float = 0.0                  # where the pick was aimed (the phone's centre), for the drop and operator lists
    y_mm: float = 0.0
    unit_trip: bool = False            # the one-phone test after the lift failed and the unit was set back down in the pile (x_mm, y_mm: where)
    unit_reason: str = ""              # why the unit is not one phone (cell.unit_check.unit_trip), also on the trip that routes it away
    rejected: str = ""                 # "non-phone" or "unit" when the pick set something down flat in the reject area (zone is then "reject")
    reject_reason: str = ""            # why: the object that was gripped, or the unit check's reason
    phones: int = 1                    # for a rejected unit, how many phones it holds (at least 2); 0 for a non-phone object
    non_phone_stray: bool = False      # a gripped object that is not a phone was let go where it lay (the hold was not sound): for the clean-up
    # The tilted pick (issue #21): the face tilt the pick was planned from (the wrist's, else the overhead's), how far the
    # tool was tipped toward the face normal, the residual left (face - tool); deferred_tilt: skipped because the residual
    # would exceed the cup's working limit (held until the pile changes, no miss); nudged: the last-item nudge ran.
    pick_tilt_deg: float = 0.0
    tilted: bool = False
    tool_tilt_deg: float = 0.0
    residual_deg: float = 0.0
    deferred_tilt: bool = False
    nudged: bool = False
    gripped: bool = False              # the cup sealed (or the jaws held) on something: the phone was carried at least off the pile
    pile_raises: int = 0               # transits raised to a tall pile's floor (issues #114, #161): up, across at the floor, down
    pile_hover_mm: float = 0.0         # the hover / carry TCP the pick ran at (0: the fixed hover_mm, no pile top wired)
    # The refusal policy (issue #71, cell.motion_outcome): the code of the refusal that abandoned the pick (every hover
    # candidate refused, a refused descent) or escalated to a stop (refused with the phone on the cup, below the hover),
    # and the fault code that stopped it (a controller error, the e-stop, a disconnect, an unknown state). 0: none.
    refused_code: int = 0
    fault_code: int = 0
    stop_reason: str = ""              # cell.motion_outcome.ControllerError.stop_reason() when the pick stopped the run
    # The release check (issue #73): the vacuum-off command returned ok but the grip state read back unknown, and the cup read
    # empty only at the retreat hover. The phone left the cup over the pad but the placement is not confirmed: no pad record,
    # no "released" event, not counted as placed; the pad is marked unconfirmed (SortResults.pads_uncertain) and listed.
    release_uncertain: bool = False
    # The capacity check (issue #75, cell.capacity): why the phone had no destination when the pick was given up for it
    # before the grip (every pad of its brand and the fallback full): sort_pile lists it as pads full. "" otherwise.
    no_destination: str = ""
    # The jaw path (issue #167, FMEA E10 to E12, F10, F11): the pre-check's refusal kind ("edge", "body", "unseen"; "" when
    # the pick went ahead or the tool is a cup) and the jaw figures of the pick: the width opened for and its source
    # (wrist or overhead), the opening read after the close and what it says (cell.tools.jaw_width_check), the
    # pre-check's per-side counts. Empty for a cup tool.
    jaw_refused: str = ""
    jaw: dict = field(default_factory=dict)


@dataclass
class SortSettings:
    hover_mm: float = 150.0
    approach_mm: float = 2.0           # cup tip above the face centre before suction
    approach_guard_mm: float = 5.0     # give up the grip if the descend ended farther off than this
    hover_verify_mm: float = 5.0       # the descent gate (issue #71): the TCP must read within this of the commanded hover before any descent or grip
    # Issue #158 (FMEA S3): the joint-1 angle no joint-space transit sweeps across (cell.arm.Arm.j1_cut_deg): the station's
    # azimuth, so a carry at the inner pads' radius never passes the station box; None: the old nearest-branch rule.
    j1_cut_deg: Optional[float] = math.degrees(math.atan2(G.STATION[1], G.STATION[0]))
    # ... and when no branch inside the limits avoids it (joint 1 wound past it), the transit goes over the station box at
    # this TCP height (mm): the station hover's, which the detour already carries at. None: no raise.
    station_clear_mm: Optional[float] = G.STATION_HOVER_Z * 1000.0
    station_margin_m: float = 0.09          # ... and a transit with one end over the box grown by this (a phone's half length) and the other low
    turn_back_on_unverified: bool = True   # issue #158 / #192 (FMEA S2): the unit-check half turn as a joint-space hover move, and one that does not arrive verified goes back to the hover it left (joint space, verified again) instead of leaving the gate shut
    retry_lower_mm: float = 1.5        # second try this much lower
    fast: tuple = (250.0, 2500.0)      # mm/s, mm/s^2 for transit
    slow: tuple = (80.0, 1000.0)       # for approach and set-down
    suction_timeout_s: float = 1.5
    place_clearance_m: float = 0.004
    land_tolerance_mm: float = 40.0
    # The placement check reads the pad's phone back through the perception (cam1 only). A pad that is not wholly in
    # that camera's view (every brand pad: they sit on the south half under cam2) gives a box cut by the image edge
    # or nothing, and its centre is off by 50 to 65 mm: demo-record-heap20.log marked three phones sitting on the
    # apple pad "landed 58 to 65 mm off" and the loop then refused them as already sorted. So the check runs only
    # for a pad whose centre is this far inside the pile camera's footprint; None checks every pad (the old rule).
    verify_view_margin_m: Optional[float] = 0.14
    # A pad's stack cap (overnight campaign, pads_full). Phones stack on a pad one on the other and nothing else
    # limits the height. A warning is logged when a stack gets within two of the cap; when every pad of a known brand
    # is at the cap and the next phone to pick is of that brand, the run stops for the operator (issue #98, owner
    # 2026-12-20 14:50 UTC: CODE_PADS_FULL, no new pick, phones of other brands are not sorted first). 0 turns the
    # cap off. 12 phones are about 0.1 m, inside the 0.15 m hover clearance; the stack's stability is untested past 8.
    max_stack: int = 8             # per pad; three pads per brand, so 24 per brand before the operator (owner, 2026-12-19)
    max_picks: int = 60
    max_misses: int = 2                # give up on a phone after this many failed attempts
    transit_deg_s: float = 60.0        # joint-space transit speed and acceleration
    transit_deg_s2: float = 600.0
    # The under-view station (PLAN-v2 area 1 step 6): after the lift, a phone whose fused brand
    # confidence is below station_threshold is carried over the station for a frame of its
    # underside before the pad is chosen. Needs a station_view callback; fires only on
    # detections a classifier has scored (brand_probs set), never on ground truth.
    station: bool = False
    station_threshold: float = 0.826   # classify-v1's calibrated threshold (brand-calibration.json)
    station_pause_s: float = 0.3       # let the held phone stop swinging before the frame
    station_hover: Optional[tuple] = None   # (x, y, z) m; None = cell.geometry.station_hover()
    station_rule: str = "fused"             # see wants_station; "any_view" fires more often
    # The wrist's say at the hover (PLAN-v2 area 3 step 3). A refine hook that sets
    # Detection.wrist_seen False means nothing was found where the overhead said: re-image
    # `reimage` times, then skip the phone. A wrist centre more than `moved_mm` from the
    # overhead's means the phone moved since the overhead image: trust the wrist, re-hover
    # over its centre and look again before the descend. A wrist verdict of covered skips the
    # phone until the pile has changed (sort_pile holds it until the next successful pick).
    reimage: int = 1
    moved_mm: float = 15.0
    # The bounded second look (issue #75): after every hover change the wrist looks again from the new hover and the pick
    # goes on only if it sees a phone within this many mm of the centre the hover was planned on (the new target); beyond
    # it, or nothing seen after the re-image, the pick is skipped there (no descent, no vacuum; one re-image per hover
    # change). None: moved_mm, the threshold that triggers the re-hover (a phone that moves again is not where we aimed).
    relook_bound_mm: Optional[float] = None
    # The wrist split (PLAN-v2 area 3 step 5 at the hover): the refine hook is asked, with
    # wrist_split=True, to part the face under the cup from a coplanar touching neighbour (which
    # the overhead at real-camera noise cannot tell apart and may have boxed as one) and to
    # re-centre the pick on the piece under the aimed point (WristDepthRefiner split=True, the
    # detection's wrist_split_applied, wrist_neighbour, wrist_seam_straddle, wrist_pick_shift_mm).
    # The keyword goes to hooks that accept it (DetectorLoop.refine); others are called as before.
    # Off by default (ground-truth and mask perceptions have no merged faces); DetectorLoop's
    # settings_kwargs turns it on for the detector perception.
    wrist_split: bool = False
    # After a skipped pick the arm would stay at the hover over the pile, in the overhead
    # camera's view; with park_mm set ((x, y, z) mm) it moves there first, so the next overhead
    # frame sees the pile and not the arm. The real cell has the same constraint.
    park_mm: Optional[tuple] = None
    # How phones are told apart between frames: by path (0, the default: stage paths or mask
    # ids are stable), or by position within this many millimetres when the perception numbers
    # its detections per frame (detector boxes).
    match_mm: float = 0.0
    # When perception offers nothing, look this many times in all before the loop ends (a
    # detector can miss a phone in one frame and find it in the next).
    final_looks: int = 1
    # The set-down yaw (PLAN-v2 area 4): a pad takes the phone at its yaw or half a turn round;
    # place_yaw_for picks the one whose wrist solution stays wrist_margin_deg from joint 5 = 0
    # and then costs the smaller transit. The half-turn retry after a short set-down remains.
    place_yaw_choice: bool = True
    wrist_margin_deg: float = 10.0
    # A set-down whose wait times out (code 100) with the TCP within this of its target has
    # arrived: the sim's settle wants the drives within 0.57 deg of their targets, which a phone
    # already resting on the stack denies it; the controller's own wait would have returned.
    setdown_arrived_mm: float = 5.0
    # The grip state (issue #73, cell.sorting.grip_state): HOLDING, EMPTY or UNKNOWN (a read that failed or gave no value).
    # UNKNOWN is re-read grip_read_retries more times grip_read_pause_s apart before it counts; it is never a drop.
    # After the lift or a carry segment an UNKNOWN stops the run with the phone treated as held (vacuum on, no new pick).
    # After the vacuum-off a HOLDING read-back gets one more off command; still holding, the arm lifts
    # release_stuck_lift_mm at the slow speed (off the stack, the phone still on the cup) and the run stops.
    grip_read_retries: int = 2
    grip_read_pause_s: float = 0.1
    release_stuck_lift_mm: float = 20.0
    # The approach from the hover (PLAN-v2 area 4 step 2). Default: one straight line at the slow
    # speed. blended_approach: a line at the fast speed to blend_slow_mm above the end point, sent
    # as the SDK's blended line (radius blend_radius_mm, wait False) so the controller runs it
    # into the slow last stretch without a stop (SimArm runs both as one speed profile, see
    # cell.profile.multi_trapezoid). The landing guard (approach_guard_mm) and everything after
    # it are unchanged; a short descend (the retry 1.5 mm lower) is never blended. Measured
    # (results/area-4-motion.md step 2): the descend 1.86 to 0.92 s in the sim, 1.95 to 0.93 s on
    # the controller (radius 0; radius 5 took 1.13 s, a stop at the via point 1.33 s), landings
    # and seals unchanged on 8 picks. Off by default until the detector bench at RealSense noise
    # has run with it; blend-probe-v1.py and sort-bench-v1.py BLENDED=1 are the runs.
    blended_approach: bool = False
    blend_slow_mm: float = 20.0
    blend_radius_mm: float = 0.0
    # The lift after the grip at the fast speed instead of the slow one (1.84 to 0.73 s in the
    # sim, 1.95 to 0.94 s on the controller, the cup held on every pick). Off by default, as above.
    lift_fast: bool = False
    # The error-recovery policy (docs/arm-day.md, section D). A move that comes back with a
    # controller code outside CODES_SOFT (a collision, a speed fault, the reduced-mode boundary,
    # "has error") is either cleared on the spot with arm.recover() and the loop carries on
    # (True, fine on the fake and Isaac arms, where nothing can break), or it ends the pick and
    # the loop at once with the error left standing for a person to clear in Studio or by a
    # deliberate recover() at the console (False). The setting is ANDed with the backend's
    # arm.auto_recover_allowed, which is False on RealArm and on ViamArm and MirrorArm unless
    # built with sim=True: against a real controller the loop stops whatever this says.
    auto_recover: bool = True
    # The clean-up pass (PLAN.md decisions of 2026-12-18): when the pile is done and a phone was
    # dropped in transit (or cleanup_always), the arm parks, the overhead camera is read over the
    # whole table, the wrist camera flies a serpentine of hover poses (cell.cleanup.scan_poses)
    # over the work area, detections are merged (within stray_merge_mm one phone), what lies
    # within placed_mm of a recorded set-down is a sorted phone, and every other phone is picked
    # like any pile phone. What the arm cannot reach or never sees again is reported.
    cleanup: bool = True
    cleanup_always: bool = False
    cleanup_on_shortfall: bool = True  # also run it when expected_phones is set and fewer phones were placed than that (dumped_spill: 16 phones lay off the patch, never offered, no drop)
    scan_cam_height_m: float = CL.SCAN_CAMERA_HEIGHT_M
    scan_reach_m: float = CL.SCAN_REACH_M
    scan_settle_s: float = 0.3
    stray_merge_mm: float = CL.MERGE_MM
    placed_mm: float = CL.PLACED_MM
    stray_reach_m: float = 0.76        # a stray farther from the base than this is left to the operator
    on_cleanup_start: Optional[object] = None   # a callable run when the clean-up begins (scripts: drop rate for the clean-up carries)
    # The wrist pre-scan (results/area-3-view-fusion.md): before each round of picks the arm flies the wrist D405 over the
    # pile in two or three poses 0.35 m over the mound top and the fused cloud joins the topness ranking
    # (cell.topness.WristPrescan and RankedPerception). False: off (the benchmarks). True: on, wired by the perception
    # set-up (DetectorLoop.use_prescan replaces it with the WristPrescan, a callable). Any callable is run as is.
    prescan: object = False
    prescan_poses: int = 3
    # When the pre-scan flies (cell.prescan_plan, results/area-3-prescan-adaptive.md): "off", "every_round" (before every
    # round, as above) or "triggered" (scan once, pick from the plan the ranking gave while a cheap check on each round's
    # overhead frame says it still holds, rescan on a trigger: the target's patch or box changed, the pile top moved, a
    # large area changed, a pick failed or lifted nothing, the unit check refused a unit, a drop, the plan ran out, or
    # prescan_cap picks on one scan; a change confined to one place gets one local pose over it first). None follows the
    # old boolean: prescan True is "every_round", False "off". "triggered" needs the scan wired (DetectorLoop.use_prescan
    # does it for any mode but "off").
    prescan_mode: Optional[str] = None
    prescan_cap: int = 0               # most picks on one scan in "triggered" (0: no cap)
    # The cheap check's thresholds, from the D435 noise at 1.64 m (cell/prescan_plan.py has the numbers behind them):
    plan_height_tol_mm: float = 8.0    # the target footprint's mean height may differ from its plan-time mean by this
    plan_match_mm: float = 25.0        # the planned target is the current detection within this of its plan-time centre
    plan_yaw_deg: float = 20.0         # and within this yaw (mod 180)
    plan_cell_mm: float = 40.0         # cells of the change map
    plan_cell_change_mm: float = 15.0  # a cell changed when its mean moved more than this
    plan_area_m2: float = 0.008        # this much changed area (five 40 mm cells, three quarters of a phone footprint) is a large change
    plan_top_tol_mm: float = 10.0      # the highest cell outside the picked phones may move this much
    plan_mask_margin_m: float = 0.04   # a picked phone's footprint grown by this is left out of the area and top checks
    plan_local_radius_m: float = 0.10  # a change within this of one place gets a local rescan (one pose) first
    prefer_on_top: bool = True         # after a covered skip, the neighbour lying on that phone is taken first
    attempt_hook: Optional[object] = None   # a callable(det) run before each pick attempt (scripts: score the choice against the truth)
    # The jaw pick pre-check (issue #167, FMEA E10 to E12; jaw tools only, the cup path never reads these). The hook is a
    # callable(det, tool, width_m, unseen) returning a cell.jaw_check.JawAccess from the wrist cloud at the hover, or None
    # when it has no cloud (then no check). A refusal skips the pick at the hover, no descent, and holds the phone until
    # the pile changes (no miss), like a covered phone. jaw_unseen: "allow" (an edge strip the wrist could not see is
    # reported and counted) or "refuse". jaw_extra_mm: a close reading wider than the width opened for by more than this
    # is logged as "extra" (two phones, or a phone and something else; logged and counted, no action: owner decision).
    jaw_precheck: bool = True
    jaw_access_hook: Optional[object] = None
    jaw_unseen: str = "allow"
    jaw_extra_mm: float = 8.0
    expected_phones: Optional[int] = None   # when the script knows how many phones there were: "not seen" is the shortfall
    # The one-phone test after the lift (scenario stuck_pair, cell.unit_check): phones taped together come up as one unit
    # and the top phone's brand would send both to its pad. After the lift the unit's face extents and whether the
    # coplanar neighbour the wrist split found came up too (WristDepthRefiner.held_unit), and its thickness from the
    # hover (the step down from the face to what it lay on), are checked against the catalogue's largest phone. A unit
    # that fails is set back down at a free spot in the pile (cell.unit_check.free_spot) and tried again later; its
    # second failure sends it to the unknown pad, never a brand pad. Needs a live hook whose detection carries held_unit.
    unit_check: bool = True
    # The F/T sensor backstop (area 4, force set-down; results/area-4-force-setdown.md). Policy: the force reading
    # never triggers the release or the grip; the planned heights stay the computed ones, the sensor only stops a
    # descent early when the tool meets something above the planned end (an overshoot of the estimate).
    # guarded_setdown: from the pad hover fast to guarded_approach_mm above the planned release height, then down
    # at guarded_speed_mm_s polling the sensor to the release height, release_drop_mm above the pad's planned top
    # (the phone drops the rest); a tool-axis force more than contact_force_n off its value at the start of the slow
    # segment stops the arm and the phone is released there (an "early contact", logged with how early). Off: the
    # old set-down to place_clearance_m above count x thickness, no sensing. Also used for the unit check's
    # set-back-down in the pile (planned top: the table). guarded_pick: the same on the pick descent, to the computed
    # grip height (cup: approach_mm above the estimated top); a trip grips at the stop height, after a compliant
    # press of up to guarded_press_mm while the force stays under guarded_press_max_n (cup only, for the seal).
    # Both need a backend whose get_ft_sensor_data answers 0 (cell.arm.Arm.has_ft_sensor); with either on and no sensor
    # answering, the pick is refused before any motion and the run stops (issue #72: a guarded run never silently
    # completes unguarded). Off by default (the owner, 2026-12-19: guards stay off until the bench day proves them).
    # Terminal outcomes (issue #72, cell.guarded.Outcome): the phone is released only after ARRIVED (the TCP reads within
    # guard_arrive_tol_mm of the planned release point, the controller not moving) or CONTACT (a confirmed trip with a
    # valid baseline and a verified stop, not below the planned release height); the pick grips only after the same.
    # Any other outcome keeps the vacuum as it is, backs up to the hover when the arm still answers and stops the run with
    # a stop reason; the one soft case is a timed-out pick descent (nothing on the cup), which abandons that pick.
    guarded_setdown: bool = False
    guarded_pick: bool = False
    guarded_speed_mm_s: float = 25.0
    guarded_acc_mm_s2: float = 500.0
    guarded_approach_mm: float = 20.0
    contact_force_n: float = 3.0
    release_drop_mm: float = 10.0
    guarded_press_mm: float = 2.0
    guarded_press_max_n: float = 10.0
    guard_arrive_tol_mm: float = 5.0   # ARRIVED: the live TCP within this of the commanded end (as setdown_arrived_mm)
    # A trip whose contact lies more than implausible_trip_mm above the planned release surface (the planned top plus
    # release_drop_mm: a genuine trip is always at least the drop above the planned top), or whose reading is above the
    # sensor's capacity (ft_capacity_n, 400 N for the UFACTORY sensor), is logged as an "implausible trip" with its
    # trace and never overwrites the pad's record (the record goes on as if there had been no trip). The phone is
    # still released where the arm stopped: the backstop has done its job either way.
    implausible_trip_mm: float = 10.0
    ft_capacity_n: float = 400.0
    # The pad's stack top, from outside (the pad camera estimator, cell/pad_height.py on area-3-pad-height):
    # stack_top_fn(pad_name) -> the measured top height of the pad's stack in metres (base frame, table z = 0), or
    # None when it has none. Consulted before each placement: a value is the planned top (the release goes
    # release_drop_mm above it on the guarded path, place_clearance_m above it on the old one). None falls back to
    # the pad's record (the last placement's top plus its thickness; a backstop trip sets it from the contact height)
    # and, with no record, to count x thickness. A trip is logged with the difference to this estimate.
    stack_top_fn: Optional[object] = None
    # Instrument: guard_hook(kind, info) is called with kind "pick_plan", "pick", "setdown_plan", "setdown",
    # "released" (after a release the grip read confirmed, and after the retreat) and "release_uncertain" (the vacuum-off
    # came back ok, the grip read did not answer: no "released" follows) and "no_destination" (issue #75: a held phone with
    # no pad below the cap and no reject-area room; the run stops) (dicts with the heights, see _pick_and_place);
    # scripts add the truth from the stage. Never steers.
    guard_hook: Optional[object] = None
    # A ceiling for the arm (PLAN.md "Overhead layout": cameras lowered to 1.2 m). When set (metres, world z), every
    # planned joint-space transit's joint solution is checked by forward kinematics before it runs
    # (cell.link_watch.CeilingCheck, hooked into backends that offer transit_checks and link_fk: SimArm); a crossing is
    # logged as a RESULT line with the part and its height, and raises CeilingCrossing with ceiling_raise. Detection only:
    # the motion is not changed (the planner constraint belongs to the SDK / Viam side).
    ceiling_z_m: Optional[float] = None
    ceiling_raise: bool = False
    # The reject area (owner's decision of 2026-12-19, cell.geometry.REJECT_ZONE): a gripped object that is not a phone is carried
    # there when the hold is sound, a unit the one-phone test refuses goes there directly (a marginal thickness refusal gets one
    # set-back first). Needs a zone named "reject" in `zones`; without one the old rules hold (release in place, unknown pad).
    reject_area: bool = True
    # Issue #158 (FMEA S4): every first refusal of the unit check is set back in the pile once and only the second refusal of
    # the same unit goes to the reject area (decision 29 sends it there directly; a switch for the owner's A/B, default off).
    unit_set_back_first: bool = False
    # Issue #158 (FMEA S5): max_picks counts only the rows that reached the descent (a skip at the hover is free), with
    # 3 x max_picks rows in all as the hard bound; False: every row counts (the old rule). An A/B switch, default off.
    budget_attempts_only: bool = False
    # Drops are noticed during the carry (owner, 2026-12-19): with a backend that can watch the gripper while a move runs
    # (cell.arm.Arm.hold_watch; SimArm at every physics step) a carry stops at the step the hold was lost, the TCP position and
    # time of the loss go on the PickResult, and with `scan_frame` one wrist frame looks for the fallen phone below
    # (`drop_seen_at`), which the clean-up pass visits first. False: the hold is read only after each segment, as before.
    hold_watch: bool = True
    locate_drops: bool = True
    drop_locate_radius_m: float = 0.30      # a fallen phone lies within this of the TCP's ground point (a near-vertical fall from under 0.35 m)
    drop_locate_settle_s: float = 0.4
    cleanup_early_exit: bool = True         # skip the full serpentine when every drop was found at its predicted spot and the count reconciles
    # Surface alignment at the pick (issue #21, owner 2026-12-19: align to the face BY DEFAULT, do not depend on the cup's
    # compliance unless required; results/area-4-tilt-pick.md for the study, area-4-tilt-pick-loop.md for the runs). A cup
    # tool and a face whose tilt and tilt direction are known (Detection.tilt_dir_deg; the wrist plane fit at the hover):
    # above tilt_align_min_deg the tool is turned at the hover, in joint space, toward the face normal by up to
    # tool_tilt_max_deg (the gripper body's limit), the tool yaw chosen from tilt_yaw_candidates IK solutions to keep the
    # wrist off its singularity and the joint travel short (cell.tilt_pick.plan_tilt); the cup comes in along the tool axis
    # as one straight line, grips, goes back along it to the hover and the tool is levelled there in joint space, so the
    # phone is carried flat but for the residual (face tilt - tool tilt), which held_sag_m takes. When the IK refuses the
    # tilt, tilt_step_deg less is tried, down to vertical. A face tilted over defer_tilt_deg (the cap plus the stiff cup's
    # 8.5 deg working residual), or one the IK cannot bring within that residual, is deferred: skipped at the hover and
    # held until the pile changes, without a miss. tilt_last_item: what happens to a deferred phone that is the last one
    # on the table (PLAN.md "Phone on its edge"): "nudge" (try at the reachable tilt when the residual there is under
    # the cup's no-seal angle, else push its top edge over and re-read the overhead; tilt_max_nudges per run), "try"
    # (always try at the reachable tilt), "leave" (for the operator). One line turns it off: SortSettings(tilt_approach=False)
    # (the old loop: vertical only, the old FLAT_ENOUGH_DEG rank).
    tilt_approach: bool = True
    tilt_align_min_deg: float = 3.0
    tool_tilt_max_deg: float = 20.0
    defer_tilt_deg: float = 28.5
    tilt_step_deg: float = 5.0
    tilt_yaw_candidates: int = 12
    tilt_ik_margin_deg: float = 2.0
    tilt_last_item: str = "nudge"
    tilt_max_nudges: int = 2
    nudge_speed_mm_s: float = 40.0
    # Heights from the measured pile top (issues #114, #161; FMEA row G10; results/area-4-pile-heights.md). pile_top_fn() ->
    # cell.pile_top.PileTop (the overhead depth's estimate with its validity and age; DetectorLoop.pile_top); None: today's
    # fixed heights, nothing checked. Wired, before every round and every pick: a top that is not valid stops the run before
    # any move (CODE_PILE_TOP_UNKNOWN: the pile could be above the default); a top at or below pile_top_assumed_m keeps every
    # height as it is (hover_mm); above it, the pile hover, the wrist refine, the carry, the pad hover and the return transit
    # run at top + pile_margin_mm (the pick's settings carry it as hover_mm), transits are raised to it over the pile patch
    # (up first, across, down at the far end) and a transit planned under it is refused (CODE_UNDER_PILE_TOP); past
    # pile_hover_max_mm the run stops for the operator (CODE_PILE_TOO_TALL). The ceiling check refuses anything over it as before.
    pile_top_fn: Optional[object] = None
    pile_margin_mm: float = PT.PILE_MARGIN_MM
    pile_top_assumed_m: float = PT.PILE_TOP_ASSUMED_M
    pile_hover_max_mm: float = PT.PILE_HOVER_MAX_MM
    pile_centre: Optional[tuple] = None          # the patch the floor applies over (None: cell.geometry.PILE_CENTRE)
    pile_floor_mm: Optional[float] = None        # set per pick by sort_pile in a tall pile: the lowest transit TCP over the patch

    @classmethod
    def swept(cls, **overrides) -> "SortSettings":
        """The fastest setting of the SDK speed sweep (PLAN-v2 area 4 step 1, speed-v1.py,
        results/area-4-motion.md): joint transits 150 deg/s at the SDK's 1100 deg/s^2 cap, lines
        250 mm/s, approach and set-down 150 mm/s. On the controller simulator 32 of 32 picks over
        two piles with no controller error, set-down fault, drop or fling; the controller's own
        motion 6.9 s a pick against 11.8 s at the defaults. Every number is the simulator's: the
        real arm runs in reduced mode first (docs/arm-day.md, section D) and area 6 step 5
        re-measures. The blended approach and the fast lift were measured at the default speeds
        and are not switched on here; pass them as overrides."""
        kw = dict(transit_deg_s=150.0, transit_deg_s2=1100.0, fast=(250.0, 2500.0), slow=(150.0, 1500.0))
        kw.update(overrides)
        return cls(**kw)


PRESCAN_MODES = ("off", "every_round", "triggered")


def prescan_mode(s: "SortSettings") -> str:
    """The pre-scan mode a SortSettings asks for: prescan_mode when set, else the old boolean (True: every_round)."""
    m = getattr(s, "prescan_mode", None)
    if m:
        if m not in PRESCAN_MODES:
            raise ValueError(f"SortSettings.prescan_mode {m!r}: expected one of {PRESCAN_MODES}")
        return m
    return "every_round" if s.prescan else "off"


CODES_SOFT = MO.CODES_SOFT             # (100, 41, 101) wait timeout, suction timeout and a carry stopped by the hold watch (CODE_HOLD_LOST) are not controller errors
CODE_WAIT_FINISH_TIMEOUT = 100
CODE_NO_OBJECT = 41                    # a jaw close that found nothing: the same soft code as the suction timeout
BRAND_THRESHOLD = 0.8                  # below this brand confidence a phone goes to the unknown bin


ControllerError = MO.ControllerError     # a fault (or a refusal that cannot be retried) and the policy says stop (cell.motion_outcome)


def auto_recover_allowed(arm) -> bool:
    """Whether this backend lets a program clear controller errors unattended (cell.arm.Arm)."""
    # Fail safe: a backend that does not say is treated like a real arm (the audit of
    # 2026-12-18 asked for this; FakeArm and SimArm say True through cell.arm.Arm).
    return bool(getattr(arm, "auto_recover_allowed", False))


def will_auto_recover(arm, s: "SortSettings") -> bool:
    """The effective policy: the setting, and the backend allows it."""
    return bool(s.auto_recover) and auto_recover_allowed(arm)


def check_move(arm, s: "SortSettings", code, where: str, escalate: str = "") -> str:
    """The one classification of an arm command's result (cell.motion_outcome) with the loop's recovery policy: returns
    ok / soft / refused / recovered, raises ControllerError on a fault (or on a refusal when `escalate` says why it
    cannot be retried)."""
    return MO.check(arm, code, where, auto_recover=will_auto_recover(arm, s), escalate=escalate)


def tool_of(arm) -> T.ToolSpec:
    """The arm's end effector: its `tool` ToolSpec when it has one, else the single cup every
    backend had before cell/tools.py (so the fake arm and the real arm keep the cup path)."""
    t = getattr(arm, "tool", None)
    return t if isinstance(t, T.ToolSpec) else T.DEFAULT_TOOL


def model_zone_of(det) -> str:
    """The Phase 2 sort key: one zone per model name."""
    return det.model or G.UNKNOWN_ZONE


def brand_zone_of(det, lookup: Optional[Dict[str, str]] = None, threshold: float = BRAND_THRESHOLD) -> str:
    """The sort key of PLAN-v2 area 1: the brand zone, or the unknown bin.

    det.brand wins when set; a brand_confidence below `threshold` sends the phone to
    the unknown bin, None (not scored, as from ground truth) counts as sure. With no
    brand on the detection the model name is looked up in `lookup` (model -> brand).
    A brand without a zone of its own lands in "other"; nothing known -> "unknown"."""
    brand = getattr(det, "brand", None)
    if brand:
        conf = getattr(det, "brand_confidence", None)
        if conf is not None and conf < threshold:
            return G.UNKNOWN_ZONE
    elif lookup and det.model in lookup:
        brand = lookup[det.model]
    if not brand:
        return G.UNKNOWN_ZONE
    return brand if brand in G.BRAND_ZONES else "other"


class ThresholdMismatch(ValueError):
    """The routing or station threshold is not the loaded classifier's (issue #137, FMEA U6): refused before any motion."""


def zone_threshold_of(zone_of) -> Optional[float]:
    """The confidence threshold a zone rule routes by: brand_zone_of's (BRAND_THRESHOLD unless a partial gives one), a
    callable's own `threshold` attribute, else None (a rule that is not brand-thresholded, or one that cannot be read)."""
    import functools
    if zone_of is None:
        return None
    if isinstance(zone_of, functools.partial) and zone_of.func is brand_zone_of:
        return float(zone_of.keywords.get("threshold", BRAND_THRESHOLD))
    if zone_of is brand_zone_of:
        return BRAND_THRESHOLD
    t = getattr(zone_of, "threshold", None)
    return float(t) if t is not None else None


def check_thresholds(s: "SortSettings", classifier, zone_of=None, zone_threshold: Optional[float] = None, tol: float = 1e-9,
                     allow_override: bool = False) -> float:
    """One threshold source (issue #137): the loaded classifier's calibration file. Raises ThresholdMismatch when the
    classifier's live threshold was overridden, when the station threshold differs, or when the zone rule's threshold
    differs or cannot be read. Returns the threshold. `allow_override` (the sim scripts, whose THRESHOLD= switch stays,
    #184) takes the classifier's live threshold as the source instead of refusing the override. The defaults
    (BRAND_THRESHOLD, station_threshold) are unchanged: which classifier is the default is the owner's call."""
    cal = getattr(classifier, "cal", None) or {}
    if "threshold" not in cal:
        raise ThresholdMismatch(f"the classifier carries no calibration threshold ({getattr(classifier, 'weights_path', classifier)!r})")
    want = float(cal["threshold"])
    problems = []
    live = getattr(classifier, "threshold", want)
    if allow_override:
        want = float(live)
    elif abs(float(live) - want) > tol:
        problems.append(f"the classifier's threshold {float(live):.4f} is not its calibration file's {want:.4f} (overridden)")
    if abs(float(s.station_threshold) - want) > tol:
        problems.append(f"station_threshold {float(s.station_threshold):.4f} is not the classifier's {want:.4f}")
    zt = zone_threshold if zone_threshold is not None else zone_threshold_of(zone_of)
    if zone_of is not None and zt is None:
        problems.append(f"the zone rule's threshold cannot be read ({zone_of!r}); pass zone_threshold")
    elif zt is not None and abs(float(zt) - want) > tol:
        problems.append(f"the zone rule's threshold {float(zt):.4f} is not the classifier's {want:.4f}")
    if problems:
        raise ThresholdMismatch("refused before any motion: " + "; ".join(problems))
    return want


def now_s(arm) -> float:
    """Simulated time for a pure sim arm, wall time for anything that runs in real time."""
    if getattr(arm, "wall_clock", False) or getattr(arm, "sim_time", None) is None:
        return __import__("time").time()
    return arm.sim_time


def brand_lookup(models) -> Dict[str, str]:
    """model name -> brand for a list of PhoneModel; stand-ins without a brand count as other."""
    return {m.name: getattr(m, "brand", "other") for m in models}


def wants_station(det, threshold: float, rule: str = "fused") -> bool:
    """A scored detection that still needs the under-view frame. rule "fused" (default): the
    fused confidence is below the threshold. rule "any_view": that, or any single view on
    its own is below it. The overhead and wrist views show the same face, so when one of
    them is unsure the other's certainty is not independent evidence; sort-brand-v2's first
    run had a face-up iPhone read "other" at 0.97 from the wrist and 0.42 overhead. With the
    same-face weights of cell.brand.VIEW_WEIGHTS that pair fuses to 0.78 and the fused rule
    fires; any_view fired 7 of 9 times against fused's 4 on the same pile and let one
    screen view at the station spoil a right back reading (results/area-1-brands.md)."""
    probs = getattr(det, "brand_probs", None)
    if probs is None:
        return False
    conf = getattr(det, "brand_confidence", None)
    if conf is None or conf < threshold:
        return True
    return rule == "any_view" and any(max(p) < threshold for p in probs)


def accepts_keyword(fn, name: str) -> bool:
    """Whether a callable takes `name` as a keyword (named, or through **kwargs)."""
    try:
        params = inspect.signature(fn).parameters
    except (TypeError, ValueError):
        return False
    return name in params or any(p.kind == p.VAR_KEYWORD for p in params.values())


def call_refine(refine, det, s: "SortSettings"):
    """The wrist look: the refine hook with the loop's wrist_split setting when it takes it."""
    if accepts_keyword(refine, "wrist_split"):
        return refine(det, wrist_split=s.wrist_split)
    return refine(det)


class SortResults(list):
    """What sort_pile returns: the list of PickResult it always did, plus the drop recovery
    bookkeeping (PLAN.md decisions of 2026-12-18)."""
    def __init__(self, *a):
        super().__init__(*a)
        self.drops: List[dict] = []              # one per carry that lost its phone
        self.setdowns: List[dict] = []           # where phones were deliberately put down (x, y, zone)
        self.cleanup_ran = False
        self.strays_found = 0
        self.strays_sorted = 0
        self.operator_items: List[str] = []      # what the operator collects by hand
        self.cleanup_log: dict = {}              # poses, frames, detections, time
        self.pad_full: List[dict] = []           # phones left because no pad below max_stack: the unknown bin, a wrist re-route (a known brand at pick time stops the run, pads_full_stop)
        self.on_top_marked, self.on_top_errors, self.on_top_looks = 0, 0, 0   # the neighbour-on-top preference: phones marked, errors, covered skips examined
        self.accounting: dict = {}               # N, placed, operator, unaccounted, over (when expected_phones is set)
        self.unit_trips: List[dict] = []         # one per failed one-phone test (cell.unit_check): where, which trip, why
        self.prescan_unwired = False             # SortSettings.prescan was True but no perception set-up wired it
        self.prescan_planner = None              # the cell.prescan_plan.TriggeredPrescan in prescan_mode "triggered" (scans, triggers, stale plans)
        self.unit_routed: List[dict] = []        # units sent to the unknown pad on their second trip (no reject area): one operator item each (to split by hand)
        self.stack_top_m: Dict[str, float] = {}  # per pad: the stack top the next placement plans with (see SortSettings.stack_top_fn)
        self.rejected: List[dict] = []           # set down flat in the reject area: kind "non-phone" or "unit", reason, where from, phones
        self.non_phone_strays: List[dict] = []   # non-phone objects gripped without a sound hold and let go where they lay: the clean-up tries once more
        self.drops_found_predicted = 0           # clean-up strays within 150 mm of a predicted drop spot (the wrist's sighting or the TCP ground point)
        self.drops_found_full = 0                # strays only the full scan found
        self.nonphone_operator = 0               # operator items that are non-phone objects (not among the N phones)
        self.stop_reason = ""                    # why the run ended early (issue #71): a fault or an escalated refusal; "" when it ran out of phones
        self.stop_code = 0                       # the command code behind stop_reason
        self.pads_full_stop: dict = {}           # issue #98: the stop at a known brand's full pads (brand, path, phones left, where: pile or clean-up)
        self.release_uncertain: List[dict] = []  # issue #73: releases the grip read could not confirm (pad, pick, where): operator items
        self.pads_uncertain: Dict[str, int] = {} # issue #73: per pad, phones that may lie on it beyond its count and record (see _pick_and_place)
        self.reserved: Dict[str, int] = {}       # issue #75: zone -> slots held by the phone in flight (cell.capacity); empty between picks
        self.reservations: List[dict] = []       # issue #75: one per attempted pick: brand, primary, fallback, outcome, released
        self.record_halt = ""                    # issue #140, FMEA U1: the recorder's first write failure; the run stops before the next pick


def pads_of(brand, zones) -> List[str]:
    """The pads of a brand in the order they are filled: apple-1, apple-2, apple-3 (three per brand since 2026-12-19); a layout
    whose zones are plain names (the model layout, older tests) has the one pad of that name (cell.capacity.pads_of)."""
    return CAP.pads_of(brand, zones)


def pad_for(brand, zones, stacks, cap) -> Optional[str]:
    """The first pad of `brand` below the stack cap (`cap` 0 or None: no cap), else None: every pad of the brand is full.
    A thin wrapper of cell.capacity.destination_for with no fallback (kept for the older callers and tests)."""
    return CAP.destination_for(brand, zones, stacks, cap or 0, fallback=False).zone


def pick_destination(brand, zones, stacks, s, reserved=None) -> "CAP.Destination":
    """Where the loop sends a phone of `brand` it is about to pick (issue #75; the pile and the clean-up ask the same): the
    brand's first pad below the cap; with every pad of the brand full, in a plain one-pad layout an unknown pad below the cap
    (the old pick-time diversion, a test fixture), in the three-pad layout nothing: pads full, and for a known brand
    the run stops for the operator (issue #98, CODE_PADS_FULL). `reserved`: slots held by phones in flight."""
    pads = pads_of(brand, zones)
    legacy = bool(pads) and pads[0] == brand and brand != G.UNKNOWN_ZONE
    return CAP.destination_for(brand, zones, stacks, s, reserved, fallback=legacy)


def reject_spot_of(zones, k: int):
    """The k-th flat set-down in the reject area of `zones` (a zone tuple), on the offset grid about its centre."""
    x, y, yaw = zones[G.REJECT_ZONE]
    u, v = G.reject_offset(k)
    c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    return (x + u * c - v * s, y + u * s + v * c, yaw)


HOLDING, EMPTY, UNKNOWN = "holding", "empty", "unknown"      # the grip state (issue #73)
# Not SDK codes: what a grip or release check is called when it stops the run (cell.motion_outcome.ControllerError).
# Negative, so auto-recovery never treats them as a positive controller code; next to cell.guarded's -901 to -907.
CODE_GRIP_UNKNOWN = -911          # the grip state could not be read after the lift or a carry: the phone may be on the cup
CODE_RELEASE_FAILED = -912        # the vacuum-off (or jaw open) did not let go: the phone is on the cup over the pad
CODE_SETDOWN_UNVERIFIED = -913    # the final set-down did not arrive (no ok code, not within setdown_arrived_mm): no release
CODE_NO_DESTINATION = -914        # issue #75: a held phone has no pad below its cap, no fallback and no reject-area room
CODE_PADS_FULL = -915             # issue #98: every pad of a known brand is at the cap when its next phone is to be picked:
                                  # the run stops before the pick (nothing held, no vacuum call), the operator empties or swaps pads
# -916 to -918 are cell.pile_top's, -920 cell.arm's ceiling (and -921 the floor of PR #200).
CODE_RECORD_FAILED = -919         # issue #140, FMEA U1: a pick record or frame could not be written: the run stops before the next pick
# Stop codes of a run that ends by an exception (issue #140, FMEA U3), so stops can be counted by cause (owner
# 2026-12-22): the batch manifest's stop_code. A camera refusal (cell.frames_real.FrameRefused, PR #195) by its code
# family, the string code kept in the reason; any other exception -929.
CODE_EXCEPTION = -929
CAMERA_REFUSAL_CODES = {
    "camera_missing": -930, "camera_unexpected": -931, "camera_model": -931, "camera_serial": -931, "usb_link": -932,
    "time_domain": -933, "frame_stale": -934, "frame_frozen": -935, "camera_settings": -936, "frame_light": -937,
    "calibration_missing": -938, "calibration_serial": -938, "calibration_rms": -938, "calibration_size": -938,
    "calibration_intrinsics": -938, "calibration_kind": -938, "frame_timeout": -939,
}
CODE_CAMERA_REFUSED = -940         # a camera refusal whose code is not in the table above


def stop_code_of(exc: BaseException) -> int:
    """The stop code a run ending by `exc` records (FMEA U3): a camera refusal's by its code, a controller fault's own
    negative code when it carries one, else CODE_EXCEPTION. 0 for an operator interrupt (Ctrl-C, SystemExit)."""
    if isinstance(exc, (KeyboardInterrupt, SystemExit)):
        return 0
    if type(exc).__name__ == "FrameRefused" or (hasattr(exc, "camera") and isinstance(getattr(exc, "code", None), str)):
        return CAMERA_REFUSAL_CODES.get(getattr(exc, "code", ""), CODE_CAMERA_REFUSED)
    code = getattr(exc, "code", None)
    if isinstance(code, int) and not isinstance(code, bool) and code < 0:
        return code
    return CODE_EXCEPTION


def pads_full_stops(brand) -> bool:
    """Whether a phone of `brand` with no pad below the cap stops the run (issue #98, owner 2026-12-20 14:50 UTC): a
    known brand does; the unknown bin does not (its full pads keep the old rule: the phone is left, an operator item)."""
    return bool(brand) and brand != G.UNKNOWN_ZONE


def pads_full_reason(brand) -> str:
    """SortResults.stop_reason of the pads-full stop."""
    return f"pads full for {brand} (code {CODE_PADS_FULL})"


def pads_full_item(brand, n_pads, total, cap, left, where="the pile") -> str:
    """The one operator item of the pads-full stop: the brand, its pads, and the phones left (`left`: brand -> count)."""
    n_left = sum(left.values())
    per = ", ".join(f"{n} {b}" for b, n in sorted(left.items(), key=lambda kv: (-kv[1], kv[0])))
    return (f"pads full for {brand}: run stopped ({n_pads} pad(s), {total} phones, limit {cap} each); {n_left} phone(s) left in "
            f"{where}" + (f" ({per})" if per else "") + f": empty or swap the {brand} pads and restart")


def _finite(v) -> bool:
    try:
        return math.isfinite(float(v))
    except (TypeError, ValueError):
        return False


def grip_state(arm) -> str:
    """HOLDING, EMPTY or UNKNOWN, from one read: the simulator's gripped object, else the jaw width (jaw tool), else the
    controller's vacuum state. The vacuum's held bit counts only with an ok code: state 1 is HOLDING, 0 (on, nothing held)
    and -1 (off) are EMPTY; a non-ok code, a missing or non-finite value, any other state or an exception is UNKNOWN."""
    try:
        if hasattr(arm, "gripped_object"):
            return HOLDING if arm.gripped_object() is not None else EMPTY
        tool = tool_of(arm)
        if tool.kind == "jaws":
            c, pos = arm.get_gripper_position()
            if c != 0 or not _finite(pos):
                return UNKNOWN
            return HOLDING if T.jaw_holding(float(pos) / tool.pulses_per_mm, tool) else EMPTY
        c, st = arm.get_vacuum_gripper()
    except Exception:
        return UNKNOWN
    if isinstance(c, bool) or c != 0 or not _finite(st):
        return UNKNOWN
    st = float(st)
    if st == VACUUM_ON_HOLDING:
        return HOLDING
    if st in (VACUUM_ON_EMPTY, VACUUM_OFF):
        return EMPTY
    return UNKNOWN


def _pause(arm, seconds: float) -> None:
    """A short wait between grip reads: sim time on a simulator, the fake arm's clock, else the wall clock."""
    if seconds <= 0:
        return
    if hasattr(arm, "run"):
        arm.run(seconds)
    elif hasattr(arm, "advance"):
        arm.advance(seconds)
    else:
        time.sleep(seconds)


def read_grip(arm, s: "SortSettings") -> str:
    """grip_state with s.grip_read_retries re-reads s.grip_read_pause_s apart while it answers UNKNOWN."""
    st = grip_state(arm)
    for _ in range(max(0, int(s.grip_read_retries))):
        if st != UNKNOWN:
            break
        _pause(arm, s.grip_read_pause_s)
        st = grip_state(arm)
    return st


def still_holding(arm) -> bool:
    """Whether the gripper holds something now (one read, grip_state is HOLDING): the simulator's gripped object, else
    the jaw width, else the controller's vacuum state (the held bit). An unknown state is not a hold here; the carry
    and lift checks use read_grip, where UNKNOWN is never a drop."""
    return grip_state(arm) == HOLDING


def _result(det, ok, t, note, codes, zone_name, detour_s=0.0, station_used=False, skipped=False, stopped=False, error_code=0):
    conf = getattr(det, "brand_confidence", None)
    return PickResult(det.path, det.model or "?", ok, t, note, codes, zone_name, detour_s, station_used,
                      getattr(det, "brand", None) or "", conf, "+".join(getattr(det, "brand_views", None) or []), skipped,
                      stopped, error_code)


class PhoneLedger:
    """Misses and holds per phone across frames. Phones are told apart by path, or, when the
    perception numbers its detections per frame (detector boxes), by position: the same phone
    is the one within match_mm in x and y and 6 mm in top height (a phone lying on another
    has its centre near the lower one's, 8 mm higher). A row follows the phone's latest
    position. `hold(det, n_ok)` parks a phone until the pile has changed, i.e. the count of
    successful picks has moved on from n_ok."""

    def __init__(self, match_mm: float = 0.0):
        self.match_m = match_mm / 1000.0
        self.rows: List[dict] = []

    def _row(self, det, create=False):
        for r in self.rows:
            if self.match_m <= 0:
                same = r["path"] == det.path
            else:
                same = math.hypot(r["x"] - det.x, r["y"] - det.y) <= self.match_m and abs(r["z"] - det.z_top) <= 0.006
            if same:
                r["x"], r["y"], r["z"] = det.x, det.y, det.z_top
                return r
        if not create:
            return None
        r = {"path": det.path, "x": det.x, "y": det.y, "z": det.z_top, "misses": 0, "held_at": None, "prefer_at": None, "tilt_deferred": False}
        self.rows.append(r)
        return r

    def misses(self, det) -> int:
        r = self._row(det)
        return r["misses"] if r else 0

    def miss(self, det, n: int = 1) -> None:
        self._row(det, create=True)["misses"] += n

    def hold(self, det, n_ok: int) -> None:
        self._row(det, create=True)["held_at"] = n_ok

    def prefer(self, det, n_ok: int) -> None:
        """det lies on top of a phone the wrist found covered: take it next, until the pile has changed."""
        self._row(det, create=True)["prefer_at"] = n_ok

    def preferred(self, det, n_ok: int) -> bool:
        r = self._row(det)
        return r is not None and r.get("prefer_at") == n_ok

    def defer_tilt(self, det, n_ok: int) -> None:
        """Too tilted to pick now (issue #21): held until the pile has changed, marked so the last-item rule can find it."""
        r = self._row(det, create=True)
        r["held_at"], r["tilt_deferred"] = n_ok, True

    def tilt_deferred(self, det) -> bool:
        r = self._row(det)
        return bool(r is not None and r.get("tilt_deferred"))

    def held(self, det, n_ok: int) -> bool:
        r = self._row(det)
        return r is not None and r["held_at"] is not None and r["held_at"] == n_ok


def held_sag_m(d) -> float:
    """How far the lowest corner of a carried phone hangs below its centre plane: half the face
    diagonal times sin(tilt), the tilt as measured on the held phone (0 when unknown)."""
    tilt = abs(float(getattr(d, "tilt_deg", 0.0) or 0.0))
    if tilt < 0.5:
        return 0.0
    length = float(getattr(d, "length", 0.15) or 0.15)
    width = float(getattr(d, "width", 0.075) or 0.075)
    return 0.5 * math.hypot(length, width) * math.sin(math.radians(min(tilt, 90.0)))


def wrap_deg(a: float) -> float:
    return (float(a) + 180.0) % 360.0 - 180.0


def place_yaw_for(arm, x_mm: float, y_mm: float, yaw_deg: float, s: SortSettings) -> float:
    """The tool yaw for a set-down at pad (x, y): `yaw_deg` or `yaw_deg + 180`, which place a
    rectangle the same way. With an inverse kinematics (the controller as oracle) the choice is
    the candidate whose joint solution at the pad hover, in the branch nearest the arm's current
    joints, keeps joint 5 at least `s.wrist_margin_deg` from zero (the wrist singularity, where
    joints 4 and 6 line up) and then needs the smaller joint travel; without one, the candidate
    nearer the tool's current yaw, so the wrist turns at most a quarter turn. Off with
    `s.place_yaw_choice` False (the yaw as given, the pre-area-4 behaviour)."""
    yaw_deg = wrap_deg(yaw_deg)
    if not s.place_yaw_choice:
        return yaw_deg
    cands = [yaw_deg, wrap_deg(yaw_deg + 180.0)]
    from cell.arm import nearest_branch, tool_down_rpy
    c, cur = arm.get_servo_angle()
    scored = []
    if c == 0 and cur is not None and len(cur) >= 6:
        for cand in cands:
            code, q = arm.inverse_kinematics(x_mm, y_mm, s.hover_mm, *tool_down_rpy(cand))
            if code != 0 or q is None:
                continue
            q = nearest_branch(q[:6], cur[:6], j1_cut=getattr(arm, "j1_cut_deg", None))
            travel = max(abs(float(a) - float(b)) for a, b in zip(q, cur[:6]))
            scored.append((abs(float(q[4])) < s.wrist_margin_deg, travel, cand))
    if scored:
        scored.sort(key=lambda t: (t[0], t[1]))        # away from the singularity first, then the shorter transit
        return scored[0][2]
    c, pos = arm.get_position()
    if c == 0 and pos and len(pos) >= 6:
        return min(cands, key=lambda cand: abs(wrap_deg(cand - pos[5])))
    return yaw_deg


def setdown_diagnostics(arm, target, q_hover=None, live=None, det=None) -> str:
    """One line on where a set-down stopped: the TCP against its target, the joints at the pad
    hover and now (joint 5 is the wrist-singularity joint), the IK oracle's knot chain and the
    settle state when the backend keeps them (SimArm.last_oracle, last_settle), and the held
    phone's height and tilt when `live` can measure it."""
    import numpy as _np
    parts = []
    c, pos = arm.get_position()
    if c == 0 and pos:
        d = [pos[i] - target[i] for i in range(3)]
        parts.append(f"tcp ({pos[0]:.1f}, {pos[1]:.1f}, {pos[2]:.1f}) vs target ({target[0]:.1f}, {target[1]:.1f}, {target[2]:.1f}): "
                     f"off ({d[0]:.1f}, {d[1]:.1f}, {d[2]:.1f}) mm, rpy ({pos[3]:.1f}, {pos[4]:.1f}, {pos[5]:.1f}) for yaw {target[3]:.1f}")
    c, q = arm.get_servo_angle()
    if c == 0 and q:
        parts.append(f"joints now {[round(float(v), 1) for v in q[:6]]}" + (f" at the hover {[round(float(v), 1) for v in q_hover[:6]]}" if q_hover else "")
                     + f", J5 {q[4]:.1f}")
    o = getattr(arm, "last_oracle", None)
    if o and o.get("knots"):
        k = _np.array(o["knots"])
        steps = _np.abs(_np.diff(k, axis=0)) if len(k) > 1 else _np.zeros((1, 6))
        parts.append(f"oracle chain {o['n']} knots, fallback {o.get('fallback')}, |J5| min {_np.min(_np.abs(k[:, 4])):.1f}, "
                     f"max step per joint {[round(float(v), 1) for v in steps.max(axis=0)]}, last knot {[round(float(v), 1) for v in k[-1]]}")
    st = getattr(arm, "last_settle", None)
    if st:
        parts.append("settle " + ", ".join(f"{k2} {v:.2f}" for k2, v in st.items()))
    if live is not None and det is not None:
        try:
            d = live(det.path)
            if d is not None:
                parts.append(f"held phone z {d.z_centre * 1000:.1f} mm, tilt {d.tilt_deg:.1f} deg, at ({d.x:.3f}, {d.y:.3f})")
        except Exception as exc:          # diagnostics must never fail the pick
            parts.append(f"live: {exc}")
    return "; ".join(parts)


def nudge_phone(arm, det, s: SortSettings) -> List[int]:
    """The last-item nudge (PLAN.md "Phone on its edge", issue #21): push the top edge of a phone standing on edge (or
    tilted past what the tool can align to) so it falls flat, then back to the hover; the overhead is re-read at the next
    look. The tool stays vertical; it comes down 50 mm on the side the face looks toward (tilt_dir_deg; the phone's short
    axis when unknown) to 15 mm under the phone's highest point and moves 110 mm across at nudge_speed_mm_s. Unguarded:
    the guarded push through the F/T sensor (cell.guarded is vertical only) is not built; on the sim the cup30 stalk only
    pushes with SimArm(cup_contact=True). Returns the move codes."""
    d = det.tilt_dir_deg if getattr(det, "tilt_dir_deg", None) is not None else det.yaw_deg + 90.0
    ux, uy = math.cos(math.radians(d)), math.sin(math.radians(d))
    top_mm = max(float(det.z_max or 0.0), float(det.z_top)) * 1000.0
    z = max(20.0, top_mm - 15.0)
    sx, sy = det.x * 1000 + 50.0 * ux, det.y * 1000 + 50.0 * uy
    ex, ey = det.x * 1000 - 60.0 * ux, det.y * 1000 - 60.0 * uy
    yaw = det.yaw_deg
    # Every result is classified (issue #71): a fault raises ControllerError; a refused hover ends the nudge before it
    # comes down; a refusal below the hover escalates to a stop.
    codes = [arm.move_joint_space_to_pose_mm(sx, sy, s.hover_mm, yaw_deg=yaw, speed_deg_s=s.transit_deg_s, mvacc_deg_s2=s.transit_deg_s2)]
    if check_move(arm, s, codes[-1], f"nudge hover ({sx:.0f}, {sy:.0f})") != MO.OK:
        return codes
    low = "the nudge is below the hover"
    codes.append(arm.move_to_pose_mm(sx, sy, z, yaw_deg=yaw, speed=s.slow[0], mvacc=s.slow[1]))
    check_move(arm, s, codes[-1], f"nudge descent to ({sx:.0f}, {sy:.0f}, {z:.0f})", escalate=low)
    codes.append(arm.move_to_pose_mm(ex, ey, z, yaw_deg=yaw, speed=s.nudge_speed_mm_s, mvacc=s.slow[1]))
    check_move(arm, s, codes[-1], f"nudge push to ({ex:.0f}, {ey:.0f}, {z:.0f})", escalate=low)
    codes.append(arm.move_to_pose_mm(ex, ey, s.hover_mm, yaw_deg=yaw, speed=s.fast[0], mvacc=s.fast[1]))
    check_move(arm, s, codes[-1], f"nudge back to the hover ({ex:.0f}, {ey:.0f})", escalate=low)
    return codes


def pick_and_place(arm, det, zone, stack_height_m: float, s: SortSettings, zones=None, lookup=None,
                   stacks=None, live=None, log=None, refine=None, zone_of=None, station_view=None,
                   unit_trips: int = 0, pile_xy=None, stack_tops=None, reject_k: int = 0, locate=None,
                   last_item: Optional[str] = None, uncertain_pads: Optional[Dict[str, int]] = None,
                   reservation: Optional["CAP.Reservation"] = None, reserved: Optional[Dict[str, int]] = None) -> PickResult:
    """One phone: hover, descend, grip (one retry), lift, [station detour,] carry, set down,
    release, retreat.

    If the cup comes up with a different phone than intended (a neighbour in the
    pile), that phone is sorted instead (`lookup(path)` gives its Detection and
    `zones` its zone). A hold on anything that is not a phone is released at once.
    `zone_of(det)` names the zone a detection belongs to (default: its model).
    With `s.station` and a `station_view(det, pose)` callback, a phone whose brand is
    still in doubt after the lift is carried over the under-view station; the callback
    captures the station camera, adds that view to the detection and returns it, and
    the pad is chosen again from the fused answer.

    The tool (cell.sorting.tool_of) decides the grip: a cup tool descends to approach_mm
    above the face centre and switches the vacuum; a jaw tool opens to the phone's width
    plus a clearance, turns its jaws across the width, descends so the pads straddle the
    phone (cell.tools.jaw_approach_z), closes until the pads stall and reads the width to
    know it holds a phone, and releases by opening. Everything else is the same path.

    A controller error with the recovery policy off (SortSettings.auto_recover and the
    backend's auto_recover_allowed) ends the pick where it is: the result has `stopped`
    True, the controller's error code and a note; the arm is left as it was, with the
    error standing and the vacuum untouched.

    Every command result is classified (issue #71, cell.motion_outcome): a fault (the e-stop, a disconnect, a positive
    controller code with recovery off, an unknown code) stops the pick the same way (`fault_code`); a refused hover is
    retried with the next yaw candidate only once the arm reads where it was, and when every candidate is refused the
    pick is abandoned before any descent (`refused_code`, no vacuum). No descent and no grip without the descent gate:
    the last hover command returned ok and the TCP reads within hover_verify_mm of it. A refusal below the hover or with
    the phone on the cup cannot be retried and stops the pick with the phone held (no release).

    A cup tool with SortSettings.tilt_approach (the default) aligns the tool to a tilted face (issue #21, see
    SortSettings); `last_item` is the policy for a phone the plan defers when it is the last one on the table
    ("nudge", "try", "leave"; None: not the last item, defer it).

    The grip and the release are checked (issue #73, cell.sorting.grip_state: HOLDING / EMPTY / UNKNOWN). An UNKNOWN
    read (after its re-reads) is never a drop: after the lift or a carry segment it stops the run with the phone treated
    as held (vacuum on). The vacuum goes off only after a verified set-down (ok, or a wait timeout within
    setdown_arrived_mm, or a guarded ARRIVED / CONTACT); the release counts only when the grip reads EMPTY afterwards. Then,
    in this order: the retreat, the pad's record (stack_tops), the "released" hook, the placed result. A release that
    still reads HOLDING after one more off command lifts release_stuck_lift_mm slowly and stops the run; one that reads
    UNKNOWN emits "release_uncertain", retreats, and reads again at the hover: still not EMPTY stops the run, EMPTY returns
    `release_uncertain` with the pad marked in `uncertain_pads` (pad -> phones that may lie on it beyond its count and
    record). The next set-down at a marked pad plans from the camera (stack_top_fn) when it answers, else from one more
    phone per mark.

    Capacity (issue #75, cell.capacity): every routing decision (the first look, the wrist's re-route, a neighbour that came
    up instead, the station's answer, a unit sent to the unknown pad) asks cell.capacity.destination_for, which never
    returns a full pad. `reserved` holds the slots of phones in flight and `reservation` this phone's own (sort_pile
    reserves the expected pad and a fallback before the pick); a phone's own slots are room for it. Before the grip, no
    destination gives the pick up (`no_destination`, no vacuum); a neighbour on the cup with none is let go where it lies;
    a held phone with no pad goes to the reject area when it has room, else the run stops (CODE_NO_DESTINATION) with the
    vacuum on and the phone carried back over the pick's hover (where it came from).

    The bounded second look (issue #75): after every hover change (the re-hover over the wrist's centre, the unit check's
    half turn) the wrist looks again and the pick goes on only with a phone within relook_bound_mm (default moved_mm) of the
    new hover's target; beyond it or nothing seen after the re-image: skipped, no descent, no vacuum."""
    t0 = now_s(arm)
    tinfo = {}
    try:
        res = _pick_and_place(arm, det, zone, stack_height_m, s, zones, lookup, stacks, live, log, refine, zone_of, station_view,
                              unit_trips, pile_xy, stack_tops, reject_k, locate, last_item=last_item, tinfo=tinfo,
                              uncertain_pads=uncertain_pads, reservation=reservation, reserved=reserved)
        for k in ("pick_tilt_deg", "tilted", "tool_tilt_deg", "residual_deg", "deferred_tilt", "nudged", "gripped", "pile_raises", "jaw_refused", "jaw"):
            if k in tinfo:
                setattr(res, k, tinfo[k])
        return res
    except ControllerError as exc:
        held = bool(tinfo.get("gripped")) and not tinfo.get("released")
        if exc.refused:
            note = (f"move refused (code {exc.code}) on {exc.where}: {exc.reason}; the sequence stops with the arm where it is"
                    + (" and the phone on the cup (no release)" if held else "") + ": a person decides how to go on")
        elif exc.kind == "controller error":
            note = (f"controller error {exc.error_code} (move code {exc.code}) on {exc.where}; auto-recovery is off for this arm, "
                    f"the error is left standing: clear it in Studio or with a deliberate arm.recover()")
        else:
            note = (f"{exc.kind} (code {exc.code}, controller error {exc.error_code}) on {exc.where}; the sequence stops at once, "
                    f"no further move or gripper command" + (", the phone is left on the cup" if held else ""))
        if log is not None:
            log("RESULT   STOP: " + note)
        r = _result(det, False, now_s(arm) - t0, note, [exc.code], (zone_of or model_zone_of)(det),
                    stopped=True, error_code=exc.error_code)
        for k in ("pick_tilt_deg", "tilted", "tool_tilt_deg", "residual_deg", "deferred_tilt", "nudged", "gripped", "pile_raises", "jaw_refused", "jaw"):
            if k in tinfo:
                setattr(r, k, tinfo[k])
        if exc.refused:
            r.refused_code = exc.code
        else:
            r.fault_code = exc.code
        r.stop_reason = exc.stop_reason()
        return r


def _pick_and_place(arm, det, zone, stack_height_m, s, zones, lookup, stacks, live, log, refine, zone_of, station_view,
                    unit_trips=0, pile_xy=None, stack_tops=None, reject_k=0, locate=None, last_item=None, tinfo=None,
                    uncertain_pads=None, reservation=None, reserved=None) -> PickResult:
    """pick_and_place's body; raises ControllerError when the policy says to stop."""
    reserved = reserved if reserved is not None else {}

    def _dest(z, held=False):
        """The one capacity check (issue #75, cell.capacity.destination_for): the brand's first pad below the cap, else an
        unknown pad below the cap, else (held: the phone is on the cup and cannot wait) the reject area below its capacity,
        else Destination(None). A name with no pad in the layout (the model layout's plain names) goes where it says."""
        if not pads_of(z, zones):
            return CAP.Destination(z, CAP.PAD)
        d = CAP.destination_for(z, zones, stacks, s, CAP.others(reserved, reservation), fallback=True, allow_reject=held,
                                reject_used=reject_k)
        if log is not None and d.kind == CAP.FALLBACK:
            log(f"RESULT   every pad of {z} is full (limit {s.max_stack} each): this phone goes to the unknown pad {d.zone}")
        elif log is not None and d.kind == CAP.REJECT:
            log(f"RESULT   no pad for the held phone ({d.why}): to the reject area")
        return d

    def no_destination_before_grip(d, where):
        """No place for the phone and it is not on the cup: give the pick up (sort_pile lists it as pads full)."""
        note = f"no destination {where}: {d.why}; abandoned before the grip, no vacuum"
        if log is not None:
            log("RESULT   " + note)
        r = _result(det, False, now_s(arm) - t0, note, codes, zone_name, skipped=True)
        r.no_destination = d.why
        return r

    zone_of = zone_of or model_zone_of
    uncertain_pads = uncertain_pads if uncertain_pads is not None else {}
    zone_name = zone_of(det)
    codes = []
    t0 = now_s(arm)
    if zones:
        first_dest = _dest(zone_name)                   # the brand's first pad below the cap (the first look may already say it is full)
        if not first_dest.ok:
            return no_destination_before_grip(first_dest, "at the first look")
        if first_dest.zone in zones:
            zone_name = first_dest.zone
            zone, stack_height_m = zones[zone_name], (stacks or {}).get(zone_name, 0) * det.thickness
    tool = tool_of(arm)
    jaws = tool.kind == "jaws"
    jaw_w = [float(getattr(det, "width", 0.075) or 0.075)]   # the width the jaws open for (issue #167: the wrist's when it has one)
    px, py, ptop = det.pick_point()
    errs = []
    # The hardware profile (issue #72): with a guard on, an F/T sensor must answer before anything moves.
    guards_on = bool(s.guarded_setdown or s.guarded_pick)
    ft_live = bool(getattr(arm, "has_ft_sensor", lambda: False)()) if (guards_on or s.guard_hook is not None) else False
    if guards_on and not ft_live:
        raise ControllerError(GD.CODE_GUARD_UNAVAILABLE, "the guard check before the pick (guarded_setdown or guarded_pick "
                              "is on and no F/T sensor answers): refused before any motion", 0, kind="guard unavailable")

    def grasp():
        if not jaws:
            c = arm.set_vacuum_gripper(True, wait=True, timeout=s.suction_timeout_s)
            check_move(arm, s, c, "vacuum on")    # a fault ends the pick here; 41 (no seal) is soft
            return c
        c = arm.set_gripper_position(tool.closed_pulses, wait=True, auto_enable=True)
        check_move(arm, s, c, "jaws close")
        if c != 0:
            return c
        c, pos = arm.get_gripper_position()
        if c == 0 and tinfo is not None:            # issue #167: the opening read against the width opened for (F10, F11)
            read = float(pos) / tool.pulses_per_mm
            verdict = T.jaw_width_check(read, jaw_w[0], tool, s.jaw_extra_mm)
            jd = tinfo.setdefault("jaw", {})
            jd.setdefault("reads_mm", []).append(round(read, 1))
            jd["read_mm"], jd["read_check"] = round(read, 1), verdict
            if log is not None:
                log(f"RESULT   jaw close: read {read:.1f} mm against {jaw_w[0] * 1000:.1f} mm ({jd.get('width_source', '?')}): {verdict}")
        return 0 if c == 0 and T.jaw_holding(pos / tool.pulses_per_mm, tool) else CODE_NO_OBJECT

    def release(width_m):
        if not jaws:
            c = arm.set_vacuum_gripper(False)
            check_move(arm, s, c, "vacuum off")
            return c
        c = arm.set_gripper_position(T.jaw_open_mm(width_m, tool) * tool.pulses_per_mm, wait=True, auto_enable=True)
        check_move(arm, s, c, "jaws open")
        return c

    def settle_release():
        if hasattr(arm, "run"):
            arm.run(0.3)

    def release_checked(width_m, where, yaw):
        """The release with its check (issue #73). Returns EMPTY (the grip reads empty: the release is confirmed) or UNKNOWN
        (the off command came back ok, the grip state cannot be read). A failed off code or a HOLDING read-back gets one
        more off command; still holding (or the off command never came back ok and the grip does not read empty), the arm
        lifts s.release_stuck_lift_mm at the slow speed with the phone on the cup and the run stops (ControllerError
        CODE_RELEASE_FAILED). A fault code on the off command stops at once (check_move, issue #71). A jaw tool on a
        backend with no gripped-object report cannot read a hold from its opened width: its off code is the check."""
        readable = not jaws or hasattr(arm, "gripped_object")
        first = len(codes)
        c = release(width_m)
        codes.append(c)
        settle_release()
        st = read_grip(arm, s) if readable else (EMPTY if MO.classify(c) == MO.OK else UNKNOWN)
        if MO.classify(c) != MO.OK or st == HOLDING:
            if log is not None:
                log(f"RESULT   release at {where}: {'jaws open' if jaws else 'vacuum off'} code {c}, grip reads {st}: "
                    f"sending the off command once more")
            c = release(width_m)
            codes.append(c)
            settle_release()
            st = read_grip(arm, s) if readable else (EMPTY if MO.classify(c) == MO.OK else UNKNOWN)
        if st == EMPTY:
            superseded.update(i for i in range(first, len(codes) - 1) if codes[i] != 0)   # the retry made good
            return EMPTY
        if st == UNKNOWN and MO.classify(c) == MO.OK:
            superseded.update(i for i in range(first, len(codes) - 1) if codes[i] != 0)
            return UNKNOWN
        why = ("the grip still reads holding after two off commands" if st == HOLDING
               else f"the off command came back {c} twice and the grip reads {st}")
        lifted = ""
        tcp = read_tcp()
        if tcp is not None and s.release_stuck_lift_mm > 0:
            try:
                c_l = mv(tcp[0], tcp[1], min(s.hover_mm, tcp[2] + s.release_stuck_lift_mm), yaw, False,
                         escalate="the lift after a failed release, the phone on the cup")
                lifted = f"; lifted {s.release_stuck_lift_mm:.0f} mm slowly (code {c_l})"
            except ControllerError as exc:
                lifted = f"; the lift failed: {exc.stop_reason()}"
        raise ControllerError(CODE_RELEASE_FAILED, f"release at {where}: {why}{lifted}; the phone is on the cup there, no record, "
                              f"no released event", MO.err_code(arm), kind="release failed")

    def after_carry(segment):
        """The grip read after the lift or a carry segment (issue #73): HOLDING or EMPTY; UNKNOWN (after its re-reads)
        stops the run with the phone treated as held: the vacuum stays on and no new pick is tried under it."""
        st = read_grip(arm, s)
        if st == UNKNOWN:
            raise ControllerError(CODE_GRIP_UNKNOWN, f"the grip state read after the {segment}: no answer after "
                                  f"{1 + max(0, int(s.grip_read_retries))} reads; the phone may still be on the cup (treated as held, "
                                  f"vacuum left on)", MO.err_code(arm), kind="grip state unknown")
        return st

    def grip_z_mm(d):
        return T.jaw_approach_z(d.z_top, d.thickness, tool) * 1000 if jaws else d.z_top * 1000 + s.approach_mm

    watch_ok = bool(s.hold_watch and hasattr(arm, "set_hold_watch") and not jaws)

    def mv(x, y, z, yaw, fast, transit=False, radius=None, wait=True, carry=False, escalate=""):
        """One move, its result classified (check_move): a fault raises ControllerError; a refusal raises too when
        `escalate` says why it cannot be retried (below the hover, or the phone on the cup)."""
        sp = s.fast if fast else s.slow
        if carry and watch_ok:
            arm.set_hold_watch(True)              # the backend stops the carry at the step the hold is lost
        try:
            return _mv(x, y, z, yaw, fast, transit, radius, wait, sp, escalate)
        finally:
            if carry and watch_ok:
                arm.hold_watch = False

    def _mv(x, y, z, yaw, fast, transit, radius, wait, sp, escalate=""):
        if transit and s.j1_cut_deg is not None and s.station_clear_mm is not None:
            # issue #158 (FMEA S3): a low transit whose joint-1 sweep crosses the station's side goes over the station box
            c = _station_transit(x, y, z, yaw, sp, escalate)
            if c is not None:
                return c
        if transit and s.pile_floor_mm is not None:
            # A tall pile (issues #114, #161): over the pile patch no transit runs under the measured top plus margin. Up
            # first (a straight line) when the arm is lower, across at the floor, then straight down when the target is lower.
            c = _floor_transit(x, y, z, yaw, sp, escalate)
            if c is not None:
                return c
        if transit:        # hover to hover across the table: joint space, so the path arcs round the base
            c = arm.move_joint_space_to_pose_mm(x, y, z, yaw_deg=yaw, speed_deg_s=s.transit_deg_s, mvacc_deg_s2=s.transit_deg_s2)
        elif radius is not None:   # the SDK's blended line: runs into the next move without a stop
            c = arm.move_to_pose_mm(x, y, z, yaw_deg=yaw, speed=sp[0], mvacc=sp[1], radius=radius, wait=wait)
        else:
            c = arm.move_to_pose_mm(x, y, z, yaw_deg=yaw, speed=sp[0], mvacc=sp[1])
        # a fault (or an escalated refusal) raises; a positive controller code is cleared on sim backends (auto_recover)
        check_move(arm, s, c, f"{'transit' if transit else 'move'} to ({x:.0f}, {y:.0f}, {z:.0f}) yaw {yaw:.0f}", escalate)
        if not wait:                                      # a blended segment: the next move's record covers both
            return c
        last = arm.moves[-1] if getattr(arm, "moves", None) else {}
        errs.append((c, last.get("pos_err_mm"), last.get("ang_err_deg")))
        return c

    def _station_transit(x, y, z, yaw, sp, escalate):
        """Issue #158 (FMEA S3): None when the joint-space transit to (x, y, z) does not sweep joint 1 across the station's
        azimuth (s.j1_cut_deg) or both ends are at or above s.station_clear_mm; else straight up to that height, the transit
        across at it, straight down, and the last code. The branch is previewed as the backend will take it (its IK and
        cell.arm.nearest_branch with the arm's j1_cut_deg); no IK on the backend: None (the plain transit)."""
        clear = float(s.station_clear_mm)
        if s.pile_floor_mm is not None:
            clear = max(clear, float(s.pile_floor_mm))
        c0, cur = arm.get_position()
        start = tuple(float(v) for v in cur[:3]) if c0 == 0 and cur else None
        if start is None or (start[2] >= clear - 1.0 and z >= clear - 1.0):
            return None
        from cell.arm import j1_crosses, nearest_branch, tool_down_rpy
        try:
            ck, q = arm.inverse_kinematics(x, y, z, *tool_down_rpy(yaw))
            cj, qcur = arm.get_servo_angle()
        except (AttributeError, NotImplementedError):
            return None
        if ck != 0 or q is None or cj != 0 or not qcur or len(qcur) < 6:
            return None
        tgt = nearest_branch(q[:6], qcur[:6], j1_cut=getattr(arm, "j1_cut_deg", None))
        crosses = j1_crosses(float(qcur[0]), float(tgt[0]), float(s.j1_cut_deg))
        hx, hy = (G.STATION_SIZE[0] / 2 + s.station_margin_m) * 1000, (G.STATION_SIZE[1] / 2 + s.station_margin_m) * 1000

        def over(px_, py_):
            return abs(px_ - G.STATION[0] * 1000) <= hx and abs(py_ - G.STATION[1] * 1000) <= hy
        at_station = over(start[0], start[1]) or over(x, y)        # leaving or reaching the station hover: no slope past the box
        if not crosses and not at_station:
            return None
        if tinfo is not None:
            tinfo["station_raises"] = tinfo.get("station_raises", 0) + 1
        if log is not None:
            why = (f"joint 1 {float(qcur[0]):.0f} -> {float(tgt[0]):.0f} deg crosses {s.j1_cut_deg:.0f}" if crosses
                   else "one end over the station box")
            log(f"RESULT   transit over the station: {why}; up to {clear:.0f} mm, across, down to ({x:.0f}, {y:.0f}, {z:.0f})")
        if start[2] < clear - 1.0:
            c = arm.move_to_pose_mm(start[0], start[1], clear, yaw_deg=yaw, speed=sp[0], mvacc=sp[1])
            check_move(arm, s, c, f"up over the station ({start[0]:.0f}, {start[1]:.0f}, {clear:.0f}) yaw {yaw:.0f}", escalate)
            if MO.classify(c) != MO.OK:
                return c
        c = arm.move_joint_space_to_pose_mm(x, y, max(z, clear), yaw_deg=yaw, speed_deg_s=s.transit_deg_s, mvacc_deg_s2=s.transit_deg_s2)
        check_move(arm, s, c, f"transit over the station to ({x:.0f}, {y:.0f}, {max(z, clear):.0f}) yaw {yaw:.0f}", escalate)
        if z < clear - 1.0 and MO.classify(c) == MO.OK:
            c = arm.move_to_pose_mm(x, y, z, yaw_deg=yaw, speed=sp[0], mvacc=sp[1])
            check_move(arm, s, c, f"down from over the station to ({x:.0f}, {y:.0f}, {z:.0f}) yaw {yaw:.0f}", escalate)
        last = arm.moves[-1] if getattr(arm, "moves", None) else {}
        errs.append((c, last.get("pos_err_mm"), last.get("ang_err_deg")))
        return c

    def _floor_transit(x, y, z, yaw, sp, escalate):
        """The transit at the tall pile's floor: None when nothing needs raising (the plain transit runs, after the check),
        else the last code of up / across / down. Refused (CODE_UNDER_PILE_TOP) when the plan is still under the floor."""
        floor = float(s.pile_floor_mm)
        centre = s.pile_centre or G.PILE_CENTRE
        c0, cur = arm.get_position()
        start = tuple(float(v) for v in cur[:3]) if c0 == 0 and cur else None
        up = start is not None and start[2] < floor - 1.0
        down = z < floor - 1.0
        if not up and not down:
            why = PT.transit_under_top(start, (x, y, z), floor, centre)
            if why:
                log(f"RESULT   transit refused: {why}; code {PT.CODE_UNDER_PILE_TOP}, nothing sent")
                check_move(arm, s, PT.CODE_UNDER_PILE_TOP, f"transit to ({x:.0f}, {y:.0f}, {z:.0f}) under the pile top", escalate)
                return PT.CODE_UNDER_PILE_TOP
            return None
        if tinfo is not None:
            tinfo["pile_raises"] = tinfo.get("pile_raises", 0) + 1
        if up:
            c = arm.move_to_pose_mm(start[0], start[1], floor, yaw_deg=yaw, speed=sp[0], mvacc=sp[1])
            check_move(arm, s, c, f"up to the pile floor ({start[0]:.0f}, {start[1]:.0f}, {floor:.0f}) yaw {yaw:.0f}", escalate)
            if MO.classify(c) != MO.OK:
                return c
        c = arm.move_joint_space_to_pose_mm(x, y, max(z, floor), yaw_deg=yaw, speed_deg_s=s.transit_deg_s, mvacc_deg_s2=s.transit_deg_s2)
        check_move(arm, s, c, f"transit at the pile floor to ({x:.0f}, {y:.0f}, {max(z, floor):.0f}) yaw {yaw:.0f}", escalate)
        if down and MO.classify(c) == MO.OK:
            c = arm.move_to_pose_mm(x, y, z, yaw_deg=yaw, speed=sp[0], mvacc=sp[1])
            check_move(arm, s, c, f"down from the pile floor to ({x:.0f}, {y:.0f}, {z:.0f}) yaw {yaw:.0f}", escalate)
        last = arm.moves[-1] if getattr(arm, "moves", None) else {}
        errs.append((c, last.get("pos_err_mm"), last.get("ang_err_deg")))
        return c

    def phase(name, t_start):
        if log is not None:
            log(f"RESULT   phase {name} {now_s(arm) - t_start:.2f} s")

    def descend(x, y, z_end, yaw):
        """From where the tool is (the hover) straight down to z_end at the slow speed; with
        s.blended_approach the first part at the fast speed as a blended line, slow for the last
        s.blend_slow_mm. A short move (the retry 1.5 mm lower) is never blended."""
        c0, pos = arm.get_position()
        z_from = pos[2] if c0 == 0 and pos else s.hover_mm
        blended = s.blended_approach and z_from - z_end > s.blend_slow_mm + 1.0
        t_d = now_s(arm)
        if blended:
            mv(x, y, z_end + s.blend_slow_mm, yaw, True, radius=s.blend_radius_mm, wait=False)
        c = mv(x, y, z_end, yaw, False)
        phase("descend blended" if blended else "descend", t_d)
        return c

    def mv_pose(pt, rpy, fast, joint=False, escalate=""):
        """A full-pose move for the tilted pick: joint space (the reorientation at the hover) or a straight line."""
        sp = s.fast if fast else s.slow
        x, y, z = (float(v) for v in pt)
        if joint:
            c = arm.move_joint_space_to_pose_rpy_mm(x, y, z, *rpy, speed_deg_s=s.transit_deg_s, mvacc_deg_s2=s.transit_deg_s2)
        else:
            c = arm.move_to_pose_rpy_mm(x, y, z, *rpy, speed=sp[0], mvacc=sp[1])
        check_move(arm, s, c, f"{'joint move' if joint else 'line'} to ({x:.0f}, {y:.0f}, {z:.0f}) rpy ({rpy[0]:.0f}, {rpy[1]:.0f}, {rpy[2]:.0f})",
                   escalate)
        last = arm.moves[-1] if getattr(arm, "moves", None) else {}
        errs.append((c, last.get("pos_err_mm"), last.get("ang_err_deg")))
        return c

    def descend_tilted(p):
        """Reorient at the hover in joint space to the tilted pose on the tool axis, then one straight line along the
        axis to the contact point (the cup approach_mm off the face centre)."""
        t_d = now_s(arm)
        c1 = mv_pose(p.hover_mm, p.rpy, False, joint=True)
        phase("reorient", t_d)
        if c1 not in (0, CODE_WAIT_FINISH_TIMEOUT):
            return c1
        hover["reoriented"] = True
        t_l = now_s(arm)
        c = mv_pose(p.contact_mm, p.rpy, False)
        phase("descend tilted", t_l)
        return c

    use_ft_set = bool(s.guarded_setdown) and ft_live
    use_ft_pick = bool(s.guarded_pick) and ft_live

    def hook(kind, **info):
        if s.guard_hook is not None:
            try:
                s.guard_hook(kind, info)
            except Exception as exc:        # an instrument must never end a pick
                if log is not None:
                    log(f"RESULT   guard hook {kind} failed: {type(exc).__name__}: {exc}")

    def peak_begin():
        if hasattr(arm, "ft_peak_begin"):
            arm.ft_peak_begin()

    def peak_end():
        return arm.ft_peak_end() if hasattr(arm, "ft_peak_end") else None

    def xy_err_mm(x, y):
        c, pos = arm.get_position()
        return math.hypot(pos[0] - x, pos[1] - y) if c == 0 and pos else None

    def planned_top(zname, d, fallback_m):
        """(top m, source) for pad zname: stack_top_fn, else the pad's record, else fallback_m (count x thickness)."""
        if s.stack_top_fn is not None:
            try:
                v = s.stack_top_fn(zname)
            except Exception:
                v = None
            if v is not None:
                return float(v), "camera"
        if stack_tops is not None and zname in stack_tops:
            return float(stack_tops[zname]), "record"
        return float(fallback_m), "count"

    def guarded(x, y, z_end, yaw, press=0.0):
        g = GD.guarded_descent(arm, x, y, z_end, yaw, speed=s.guarded_speed_mm_s, acc=s.guarded_acc_mm_s2,
                               threshold_n=s.contact_force_n, press_mm=press, press_max_n=s.guarded_press_max_n, trace=True,
                               arrive_tol_mm=s.guard_arrive_tol_mm)
        # the move command's own code goes through the one classification: a fault stops here, a refusal returns
        check_move(arm, s, g.code, f"guarded descent to ({x:.0f}, {y:.0f}, {z_end:.0f})")
        errs.append((g.code, xy_err_mm(x, y), None))
        if log is not None and not g.ok:
            log(f"RESULT   guarded descent to ({x:.0f}, {y:.0f}, {z_end:.0f}): {g.outcome.upper()}"
                + (f" ({g.note})" if g.note else "") + f", tcp z {g.z_stop_mm:.1f}, last Fz {g.last_fz_n}, stop verified {g.stop_ok}")
        return g

    def guard_failed(g, x, y, z_end, yaw, what, soft_ok=False):
        """A guarded descent that ended neither ARRIVED nor CONTACT (issue #72): no release, no grip. Back up to the hover
        over (x, y) when the stop was verified and the arm still answers (issue 204, FMEA W20: never after a stop that was
        not, whatever the outcome is called), then stop the run (ControllerError with the
        outcome's code). soft_ok (the pick descent, nothing on the cup): a timeout that backed up cleanly returns the
        note instead, and the caller abandons the pick."""
        where = f"{what} to ({x:.0f}, {y:.0f}, {z_end:.0f}): {g.outcome}" + (f" ({g.note})" if g.note else "")
        backed = False
        if g.outcome != GD.Outcome.STOP_FAILED and g.stop_ok is not False and GD.arm_answers(arm):
            try:
                backed = MO.classify(mv(x, y, s.hover_mm, yaw, False, escalate="the arm is below the hover")) == MO.OK
            except ControllerError as exc:
                where += f"; the back-up to the hover failed: {exc.stop_reason()}"
        where += "; backed up to the hover" if backed else "; left where it stopped"
        if soft_ok and backed and g.outcome == GD.Outcome.TIMEOUT:
            return where
        raise ControllerError(g.guard_code, where, MO.err_code(arm), kind=f"guarded descent {g.outcome}")

    def put_down(x, y, top_m, carry, yaw, where):
        """The set-down descent from the hover over (x, y) mm: (code, planned TCP z mm, GuardResult or None, peak N)."""
        drop_m = s.release_drop_mm / 1000.0 if use_ft_set else s.place_clearance_m
        z_rel = (top_m + drop_m + carry) * 1000.0
        peak_begin()
        if not use_ft_set:
            c = mv(x, y, z_rel, yaw, False)
            return c, z_rel, None, peak_end()
        z_app = min(s.hover_mm, z_rel + s.guarded_approach_mm)
        c = mv(x, y, z_app, yaw, True)
        if c not in (0, CODE_WAIT_FINISH_TIMEOUT):
            return c, z_rel, None, peak_end()
        g = guarded(x, y, z_rel, yaw)
        pk = peak_end()
        if g.outcome == GD.Outcome.REJECTED:      # a refused move code (a fault raised in guarded): the caller's yaw retry
            return g.code, z_rel, g, pk
        if g.ok and not (math.isfinite(g.z_stop_mm) and g.z_stop_mm >= z_rel - s.guard_arrive_tol_mm):
            g.note = (g.note + "; " if g.note else "") + f"{g.outcome} but the TCP reads at z {g.z_stop_mm:.1f}, below the planned release height {z_rel:.1f}"
            g.outcome = GD.Outcome.INTERRUPTED
        if not g.ok:
            # No release: the phone stays on the cup, the run stops with the reason (a held phone has nowhere else to go).
            guard_failed(g, x, y, z_rel, yaw, f"guarded set-down at {where} with the phone on the cup")
        if log is not None and g.tripped:
            log(f"RESULT   early contact at {where}: stopped {g.early_mm:.1f} mm above the planned release height "
                f"(contact tcp {g.z_contact_mm:.1f} mm, planned {z_rel:.1f}), {g.peak_n:.1f} N over the carried load")
        return 0, z_rel, g, pk

    def setdown_arrived(code) -> bool:
        """Whether a set-down move ended where a release is allowed (issue #73): code 0, or a wait timeout (100) with the
        TCP within s.setdown_arrived_mm of the target (a phone resting on the stack denies the sim's settle). The guarded
        path returns 0 only after ARRIVED or a verified CONTACT (put_down stops the run otherwise)."""
        if code == 0:
            return True
        return code == CODE_WAIT_FINISH_TIMEOUT and errs and errs[-1][1] is not None and errs[-1][1] <= s.setdown_arrived_mm

    def unverified_setdown(x, y, yaw, where, code):
        """A final set-down that did not arrive (issue #73): the vacuum stays on. Back up to the hover over (x, y) at the
        slow speed when the arm takes it, then stop the run (the phone is on the cup)."""
        err = errs[-1][1] if errs else None
        why = f"set-down at {where} ended with code {code}" + (f", {err:.1f} mm from the target" if err is not None else "")
        try:
            c_b = mv(x, y, s.hover_mm, yaw, False, escalate="the back-up after an unverified set-down, the phone on the cup")
            why += f"; backed up to the hover (code {c_b})"
        except ControllerError as exc:
            why += f"; the back-up failed: {exc.stop_reason()}"
        raise ControllerError(CODE_SETDOWN_UNVERIFIED, why + "; no release, the phone is on the cup", MO.err_code(arm),
                              kind="set-down not verified")

    def read_tcp():
        """The TCP (x, y, z) mm, or None when it cannot be read; a fault code from the read stops the pick."""
        c, pos = arm.get_position()
        if c != 0:
            check_move(arm, s, c, "position read")
            return None
        if not pos or len(pos) < 3 or not all(math.isfinite(float(v)) for v in pos[:3]):
            return None
        return tuple(float(v) for v in pos[:3])

    def at_mm(target, tol=None):
        """Whether the TCP reads within tol (s.hover_verify_mm) of target (x, y, z) mm."""
        p = read_tcp()
        return p is not None and math.dist(p, tuple(float(v) for v in target[:3])) <= (s.hover_verify_mm if tol is None else tol)

    # The descent gate (issue #71): the hover the last hover command reached, ok and verified; None: no descent, no grip.
    hover = {"at": None}

    def hover_move(x, y, yaw, fast, transit):
        """A move to the hover over (x, y) mm: the gate opens only on ok and a verified arrival, else it closes.
        Returns (code, outcome)."""
        before = read_tcp()
        c = mv(x, y, s.hover_mm, yaw, fast, transit=transit)
        o = MO.classify(c)
        if o == MO.OK and (errs[-1][1] is None or errs[-1][1] < s.hover_verify_mm) and at_mm((x, y, s.hover_mm)):
            hover["at"] = (x, y, s.hover_mm)
            return c, MO.OK
        if o == MO.REFUSED:
            # a refusal moves nothing: it is retried (with another candidate) only from where the arm verifiably was
            if before is None or not at_mm(before):
                raise ControllerError(c, f"hover at ({x:.0f}, {y:.0f})", MO.err_code(arm), kind="unknown state")
            return c, MO.REFUSED
        hover["at"] = None
        return c, (o if o != MO.OK else "not arrived")

    def descent_permitted() -> bool:
        return hover["at"] is not None and at_mm(hover["at"])

    def abandon(code, why, back=False):
        """Give the pick up before (or at) the descent: no grip. back: first back up to the verified hover."""
        if back and hover["at"] is not None:
            mv(*hover["at"][:2], s.hover_mm, pick_yaw, False, escalate="the arm is below the hover")
        note = f"{why} (code {code}): abandoned before the grip, no vacuum"
        if log is not None:
            log("RESULT   " + note)
        r = _result(det, False, now_s(arm) - t0, note, codes, zone_name)
        r.refused_code = int(code) if MO.classify(code) == MO.REFUSED else 0
        return r

    # A round cup does not care about yaw: try the phone's own yaw first (so the phone's
    # orientation relative to the tool is known) and turn by 90 deg if the pose is unreachable.
    # Jaws must close across the width, so they only get the quarter turns.
    yaw_candidates = T.pick_yaw_candidates(det.yaw_deg, tool)
    pick_yaw = yaw_candidates[0]
    t_tr = now_s(arm)
    hover_codes = []
    superseded = set()        # indices into codes of refusals another candidate made good: they do not fail the pick
    for cand in yaw_candidates:
        c_h, o_h = hover_move(px * 1000, py * 1000, cand, True, True)
        codes.append(c_h)
        hover_codes.append(c_h)
        if o_h == MO.OK:
            pick_yaw = cand
            superseded.update(i for i in range(len(codes) - len(hover_codes), len(codes) - 1) if MO.classify(codes[i]) == MO.REFUSED)
            break
    phase("transit pile", t_tr)
    if hover["at"] is None:
        # Every candidate refused (or not reached): the pick is abandoned here, before any descent or vacuum.
        last = next((c for c in reversed(hover_codes) if MO.classify(c) == MO.REFUSED), hover_codes[-1])
        why = ("every hover candidate refused" if all(MO.classify(c) == MO.REFUSED for c in hover_codes)
               else "no hover candidate reached")
        return abandon(last, f"{why} (codes {hover_codes})")
    yaw_shift = pick_yaw - det.yaw_deg           # how far the tool is turned from the phone's axis
    relook_bound = s.moved_mm if s.relook_bound_mm is None else s.relook_bound_mm

    def second_look(target, where):
        """The bounded re-image after a hover change (issue #75): look from the new hover, re-image once (s.reimage) when
        nothing is seen; returns (detection, None) with a phone within relook_bound of `target` (the centre the hover was
        planned on), else (None, skip result): no descent, no vacuum."""
        tx, ty = target.x, target.y               # before the call: a refiner moves the detection it is given
        again = call_refine(refine, target, s)
        looks_rh = 1
        while again is not None and again.wrist_seen is False and looks_rh <= s.reimage:
            looks_rh += 1
            if log is not None:
                log(f"RESULT   wrist: no phone at {where}, re-imaging")
            again = call_refine(refine, target, s)
        if again is None:                        # the hook gave no answer: the look did not confirm the target
            note = f"no wrist answer at {where}: abandoned before the descent, no vacuum"
        elif again.wrist_seen is False:
            note = f"no detection at {where} ({looks_rh} looks): abandoned before the descent, no vacuum"
        else:
            off_mm = 1000.0 * math.hypot(again.x - tx, again.y - ty)
            if off_mm <= relook_bound:
                return again, None
            note = (f"the second look at {where} sees a phone {off_mm:.0f} mm from the target (bound {relook_bound:.0f} mm): "
                    f"moved again or another phone; abandoned before the descent, no vacuum")
        if log is not None:
            log("RESULT   " + note)
        return None, _result(det, False, now_s(arm) - t0, note, codes, zone_name, skipped=True)

    if refine is not None:                        # the wrist camera looks before the descend
        refined = call_refine(refine, det, s)
        # Nothing where the overhead said: re-image, then skip the phone (sort_pile counts a miss).
        looks = 1
        while refined is not None and refined.wrist_seen is False and looks <= s.reimage:
            looks += 1
            if log is not None:
                log("RESULT   wrist: no phone at the hover, re-imaging")
            refined = call_refine(refine, det, s)
        if refined is not None and refined.wrist_seen is False:
            return _result(det, False, now_s(arm) - t0, f"no detection at the hover ({looks} looks)", codes, zone_name, skipped=True)
        if refined is not None and getattr(refined, "wrist_split_applied", False) and log is not None:
            nb = getattr(refined, "wrist_neighbour", None)
            log(f"RESULT   wrist split: a coplanar neighbour under the cup's reach{'' if nb is None else f' at ({nb[0]:.3f}, {nb[1]:.3f})'}; "
                f"pick re-centred on the piece under the aim at ({refined.x:.3f}, {refined.y:.3f}), {refined.wrist_shift_mm:.0f} mm from the overhead's"
                + (f"; the cup would straddle the seam: pick moved {refined.wrist_pick_shift_mm:.0f} mm into the piece" if getattr(refined, "wrist_seam_straddle", False) else ""))
        # The phone moved since the overhead image (or the overhead aimed between two phones and the
        # split re-centred the pick): trust the wrist, hover over its centre, look again.
        if refined is not None and refined.wrist_seen and refined.wrist_shift_mm > s.moved_mm:
            shift = refined.wrist_shift_mm
            if log is not None:
                why = "the split re-centred the pick" if getattr(refined, "wrist_split_applied", False) else "phone moved"
                log(f"RESULT   wrist: {why} {shift:.0f} mm from the overhead's estimate; trusting the wrist, re-hovering")
            c_rh, o_rh = hover_move(refined.x * 1000, refined.y * 1000, pick_yaw, True, False)
            codes.append(c_rh)
            if o_rh != MO.OK:
                # the re-hover over the wrist's centre was refused (or not reached): no descent from the old hover
                return abandon(c_rh, f"re-hover over the wrist's centre {'refused' if o_rh == MO.REFUSED else o_rh}")
            # The second look (issues #73, #75): nothing at the new hover after the re-image, or a phone beyond the bound
            # of the wrist's centre, gives the pick up there; never descend on an estimate the wrist has not confirmed.
            again, skip = second_look(refined, f"the re-hover over the wrist's centre ({shift:.0f} mm from the overhead's estimate)")
            if skip is not None:
                return skip
            refined = again
            refined.wrist_shift_mm = shift
        # The wrist sees something lying on the phone: not this one yet.
        if refined is not None and refined.wrist_seen and refined.covered:
            return _result(refined, False, now_s(arm) - t0, "covered (wrist view at the hover)", codes, zone_name, skipped=True)
        if refined is not None:
            yaw_shift = pick_yaw - refined.yaw_deg
            det = refined
            px, py, ptop = det.pick_point()
            if log is not None:
                log(f"RESULT   wrist refine: centre ({px:.3f}, {py:.3f}), top {ptop * 1000:.1f} mm, tilt {det.tilt_deg:.1f} deg, yaw {det.yaw_deg:.0f}")
            # A coplanar neighbour on the far side of the cup from the wrist camera would be out of its view after the
            # lift, so the one-phone test could not see it come up: turn the tool half round (the cup does not care).
            if s.unit_check and not jaws and getattr(det, "wrist_split_applied", False):
                c_t, tcp_t = arm.get_position()
                if c_t == 0 and UC.turn_for_neighbour((tcp_t[0] / 1000, tcp_t[1] / 1000), getattr(det, "wrist_camera_xy", None),
                                                      (px, py), getattr(det, "wrist_neighbour", None)):
                    turned = wrap_deg(pick_yaw + 180.0)
                    # issue #158 (FMEA S2): a joint-space move (joint 6 half round in place); the straight line came back soft
                    c_turn, o_turn = hover_move(px * 1000, py * 1000, turned, False, s.turn_back_on_unverified)
                    if o_turn == MO.OK:
                        pick_yaw = turned
                        if log is not None:
                            log(f"RESULT   unit check: tool turned to yaw {pick_yaw:.0f} so the wrist camera is over the neighbour after the lift")
                        # the wrist camera now looks from the other side: the bounded second look (issue #75)
                        again, skip = second_look(det, "the turned hover")
                        if skip is not None:
                            return skip
                        det = again
                        px, py, ptop = det.pick_point()
                        yaw_shift = pick_yaw - det.yaw_deg
                    elif o_turn != MO.REFUSED and s.turn_back_on_unverified:
                        # issue #158 / #192 (FMEA S2): the turn did not arrive verified and closed the gate; back to the hover
                        # it left (the pre-turn yaw) with the same verified move: the gate opens again only on a verified
                        # arrival, else the descent check below abandons the pick as before. The pick goes on un-turned.
                        c_back, o_back = hover_move(px * 1000, py * 1000, pick_yaw, False, True)
                        codes.append(c_back)
                        if log is not None:
                            log(f"RESULT   unit check: the half turn did not arrive verified ({o_turn}, code {c_turn}); back to the "
                                f"hover at yaw {pick_yaw:.0f}: {'verified, the pick goes on un-turned' if o_back == MO.OK else f'{o_back} (code {c_back})'}")
            if zones is not None:                 # the wrist view may have changed the brand answer
                d_wr = _dest(zone_of(det))
                if not d_wr.ok:
                    return no_destination_before_grip(d_wr, "after the wrist view")
                new_zone = d_wr.zone
                if new_zone in zones and new_zone != zone_name:
                    if log is not None:
                        log(f"RESULT   re-routed after the wrist view: {zone_name} -> {new_zone}")
                    zone_name, zone = new_zone, zones[new_zone]
                    stack_height_m = (stacks or {}).get(new_zone, 0) * det.thickness
    # Surface alignment (issue #21): tip the tool toward the face normal when the face leans more than the threshold.
    tinfo = tinfo if tinfo is not None else {}
    tplan = None
    pick_tilt = float(getattr(det, "tilt_deg", 0.0) or 0.0)
    tdir = getattr(det, "tilt_dir_deg", None)
    tinfo["pick_tilt_deg"] = pick_tilt
    if s.tilt_approach and not jaws and tdir is not None and pick_tilt > s.tilt_align_min_deg:
        res_max = max(0.0, s.defer_tilt_deg - s.tool_tilt_max_deg)
        tplan = TPK.plan_tilt(arm, px, py, ptop, pick_tilt, float(tdir), pick_yaw, hover_mm=s.hover_mm, approach_mm=s.approach_mm,
                              tool_max_deg=s.tool_tilt_max_deg, residual_max_deg=res_max, step_deg=s.tilt_step_deg,
                              n_yaw=s.tilt_yaw_candidates, margin_deg=s.tilt_ik_margin_deg, wrist_margin_deg=s.wrist_margin_deg)
        if tplan.deferred:
            no_seal = tool.seal_none_deg if tool.seal_none_deg is not None else TPK.SEAL_NONE_DEG
            reach = tplan.reach
            if last_item == "try" or (last_item == "nudge" and reach is not None and reach.residual_deg < no_seal):
                if log is not None:
                    log(f"RESULT   tilt: last phone on the table, tilted {pick_tilt:.0f} deg: trying at the reachable tool tilt "
                        f"{0.0 if reach is None else reach.tool_tilt_deg:.0f} deg (residual {pick_tilt if reach is None else reach.residual_deg:.0f})")
                tplan = reach
            elif last_item == "nudge":
                if log is not None:
                    log(f"RESULT   tilt: last phone on the table, tilted {pick_tilt:.0f} deg toward {float(tdir):.0f}: {tplan.note}; nudging it over")
                codes.extend(nudge_phone(arm, det, s))
                tinfo["nudged"] = True
                return _result(det, False, now_s(arm) - t0, f"tilted {pick_tilt:.0f} deg, last phone on the table: nudged over (re-read next look)",
                               codes, zone_name, skipped=True)
            else:
                tinfo["deferred_tilt"] = True
                tinfo["residual_deg"] = tplan.residual_deg
                why = ("last phone on the table, left for the operator" if last_item == "leave" else "deferred until the pile changes")
                note = (f"tilted {pick_tilt:.0f} deg toward {float(tdir):.0f}: the tool reaches {tplan.reach_tilt_deg:.0f} deg, residual "
                        f"{tplan.residual_deg:.0f} over {res_max:.1f}: {why}")
                if log is not None:
                    log("RESULT   tilt " + note)
                return _result(det, False, now_s(arm) - t0, note, codes, zone_name, skipped=True)
    tilted = tplan is not None and tplan.tilted
    if tplan is not None:
        tinfo.update(tilted=tilted, tool_tilt_deg=tplan.tool_tilt_deg if tilted else 0.0,
                     residual_deg=tplan.residual_deg if tilted else pick_tilt)
        if log is not None:
            if tilted:
                log(f"RESULT   tilted pick: tilt {pick_tilt:.1f} deg toward {float(tdir):.0f}, tool {tplan.tool_tilt_deg:.1f} deg, residual "
                    f"{tplan.residual_deg:.1f} deg, yaw {tplan.yaw_deg:.0f} ({tplan.note})"
                    + ("; the force guard is vertical only: unguarded line along the tool axis" if use_ft_pick else ""))
            else:
                log(f"RESULT   tilted pick: tilt {pick_tilt:.1f} deg toward {float(tdir):.0f}: {tplan.note}")
    else:
        tinfo["residual_deg"] = pick_tilt

    def back_to_hover(fast=False):
        """From the pick height back to the vertical hover over the pick: along the tool axis then levelled in joint space
        when tilted, else straight up."""
        low = "the arm is below the hover" + (", the phone on the cup" if tinfo.get("gripped") else "")
        if tilted:
            mv_pose(tplan.hover_mm, tplan.rpy, fast, escalate=low)
            return mv(px * 1000, py * 1000, s.hover_mm, tplan.yaw_deg, True, transit=True, escalate=low)
        return mv(px * 1000, py * 1000, s.hover_mm, pick_yaw, fast, escalate=low)

    if jaws:
        # issue #167 (FMEA F10): the width from the wrist face when it saw one inside the phone window, else the overhead's
        w_pick, w_src = T.jaw_pick_width(det.width, getattr(det, "wrist_width", None),
                                         wrist_ok=bool(getattr(det, "wrist_seen", False)) and not getattr(det, "face_from_seed", False))
        jaw_w[0] = w_pick
        jd = tinfo.setdefault("jaw", {})
        jd.update(width_mm=round(w_pick * 1000, 1), width_source=w_src, overhead_width_mm=round(float(det.width) * 1000, 1),
                  wrist_width_mm=(None if getattr(det, "wrist_width", None) is None else round(float(det.wrist_width) * 1000, 1)),
                  open_mm=round(T.jaw_open_mm(w_pick, tool), 1))
        if not T.jaw_fits(w_pick, tool):
            return PickResult(det.path, det.model or "?", False, now_s(arm) - t0,
                              f"{w_pick * 1000:.0f} mm phone wider than the {tool.stroke_mm:.0f} mm stroke less clearance", codes, zone_name)
        # issue #167 (FMEA E10 to E12): where fingers cannot go, from the wrist cloud at the hover
        if s.jaw_precheck and s.jaw_access_hook is not None:
            acc = None
            try:
                yaw_kw = {"tool_yaw": pick_yaw} if accepts_keyword(s.jaw_access_hook, "tool_yaw") else {}
                acc = s.jaw_access_hook(det, tool, w_pick, s.jaw_unseen, **yaw_kw)
            except Exception as exc:             # an instrument failing is not a refusal: say so, go on without it
                if log is not None:
                    log(f"RESULT   jaw pre-check failed: {type(exc).__name__}: {exc}")
            if acc is not None:
                jd["access"] = {"kind": acc.kind, "reason": acc.reason, "body_block": acc.body_block, "unseen_sides": acc.unseen_sides,
                                "sides": [{"side": q.side, "n": q.n_points, "block": q.n_block,
                                           "gap_mm": (None if q.gap_mm == float("inf") else round(q.gap_mm, 1)),
                                           "top_mm": round(q.top_mm, 1)} for q in acc.sides]}
                if log is not None:
                    log(f"RESULT   jaw pre-check: {'free' if acc.ok else 'REFUSED ' + acc.reason}; points per edge "
                        f"{'/'.join(str(q.n_points) for q in acc.sides)}, blockers {'/'.join(str(q.n_block) for q in acc.sides)}, "
                        f"body {acc.body_block}, unseen {acc.unseen_sides}; width {w_pick * 1000:.1f} mm ({w_src})")
                if not acc.ok:
                    tinfo["jaw_refused"] = acc.kind
                    return _result(det, False, now_s(arm) - t0, f"jaw refused: {acc.reason}", codes, zone_name, skipped=True)
        codes.append(release(w_pick))            # open the jaws for this phone before the descend
    gz = grip_z_mm(det)
    if not descent_permitted():
        # The descent gate: the last hover command must have returned ok and the TCP must read at that hover.
        return abandon(0, f"descent gate closed: the arm does not read at the verified hover {hover['at']}")
    hook("pick_plan", x_mm=px * 1000, y_mm=py * 1000, est_top_mm=ptop * 1000, grip_z_mm=gz, guarded=use_ft_pick, path=det.path)
    gp = None
    if tilted:
        peak_begin()
        codes.append(descend_tilted(tplan))
        pk_pick = peak_end()
        if MO.classify(codes[-1]) == MO.REFUSED:
            if hover.get("reoriented"):           # the line along the axis was refused: level the tool again at the hover
                mv(px * 1000, py * 1000, s.hover_mm, tplan.yaw_deg, True, transit=True, escalate="the tool is tipped at the hover")
            return abandon(codes[-1], "tilted descent refused")
    elif use_ft_pick:
        z_app = min(s.hover_mm, gz + s.guarded_approach_mm)
        t_d = now_s(arm)
        c_app = mv(px * 1000, py * 1000, z_app, pick_yaw, True)
        if MO.classify(c_app) == MO.REFUSED:
            return abandon(c_app, "approach to the guarded descent refused")
        peak_begin()
        gp = guarded(px * 1000, py * 1000, gz, pick_yaw, press=0.0 if jaws else s.guarded_press_mm)
        pk_pick = peak_end()
        codes.append(c_app if c_app not in (0, CODE_WAIT_FINISH_TIMEOUT) else gp.code)
        phase("descend guarded", t_d)
        if gp.outcome == GD.Outcome.REJECTED and MO.classify(gp.code) == MO.REFUSED:
            return abandon(gp.code, "guarded descent refused", back=True)
        if not gp.ok:
            # issue #72: no grip without ARRIVED or a verified CONTACT; a failed stop never gets the press (cell.guarded)
            why = guard_failed(gp, px * 1000, py * 1000, gz, pick_yaw, "guarded pick descent", soft_ok=True)
            return abandon(gp.guard_code, why)
    else:
        peak_begin()
        codes.append(descend(px * 1000, py * 1000, gz, pick_yaw))
        pk_pick = peak_end()
        if MO.classify(codes[-1]) == MO.REFUSED:
            return abandon(codes[-1], "descent refused", back=True)
    c_z, tcp_z = arm.get_position()
    z_now = tcp_z[2] if c_z == 0 and tcp_z else float("nan")
    if log is not None and (gp is not None or pk_pick is not None):
        contact = gp.z_contact_mm if gp is not None and gp.tripped else None
        log(f"RESULT   pick descent: est top {ptop * 1000:.1f} mm, grip target {gz:.1f}, stopped {z_now:.1f}"
            + (f", CONTACT at {contact:.1f} mm ({contact - gz:+.1f} vs target, {contact - ptop * 1000:+.1f} vs est top), press {gp.press_mm:.1f} mm"
               if contact is not None else (", no contact" if gp is not None else ", unguarded"))
            + (f", peak {pk_pick:.1f} N" if pk_pick is not None else "") + (f", guard peak {gp.peak_n:.1f} N" if gp is not None else ""))
    hook("pick", x_mm=px * 1000, y_mm=py * 1000, est_top_mm=ptop * 1000, grip_z_mm=gz, z_stop_mm=z_now, guarded=use_ft_pick,
         tripped=bool(gp is not None and gp.tripped), z_contact_mm=(gp.z_contact_mm if gp is not None else None),
         press_mm=(gp.press_mm if gp is not None else 0.0), peak_n=pk_pick, guard_peak_n=(gp.peak_n if gp is not None else None), path=det.path,
         trace=(gp.trace[-8:] if gp is not None else None))
    if (errs[-1][1] is not None and errs[-1][1] > s.approach_guard_mm) or (tilted and errs[-1][2] is not None and errs[-1][2] > 2.0):
        bad = errs[-1]              # the descent's own figures: the move back to the hover appends to errs after this
        if tilted:
            back_to_hover()
        else:
            mv(px * 1000, py * 1000, s.hover_mm, pick_yaw, False, escalate="the arm is below the hover")
        # either figure can be missing (the tilted path reports no angle, a planner refusal no position): never format None
        return PickResult(det.path, det.model or "?", False, now_s(arm) - t0,
                          "could not reach the pick pose: "
                          + (f"{bad[1]:.0f} mm" if bad[1] is not None else "? mm")
                          + ", " + (f"{bad[2]:.1f} deg" if bad[2] is not None else "? deg")
                          + f" off (code {bad[0]})", codes, zone_name)
    grip = grasp()
    held = arm.gripped_object() if hasattr(arm, "gripped_object") else (det.path if grip == 0 else None)
    if grip != 0 or (held is not None and lookup is not None and lookup(held) is None):
        if jaws or (held is not None and grip == 0):
            release(jaw_w[0])                      # holding the table or the like (or closed jaws): let go before moving
        if tilted:                                 # the retry goes further along the tool axis, not straight down
            codes.append(mv_pose(tuple(c + a * s.retry_lower_mm for c, a in zip(tplan.contact_mm, tplan.axis)), tplan.rpy, False))
        elif not (gp is not None and gp.tripped):  # after a backstop trip the tool is on the phone already: no lower retry
            codes.append(mv(px * 1000, py * 1000, grip_z_mm(det) - s.retry_lower_mm, pick_yaw, False))
        grip = grasp()
        held = arm.gripped_object() if hasattr(arm, "gripped_object") else (det.path if grip == 0 else None)
    codes.append(grip)
    tinfo["gripped"] = grip == 0 and held is not None
    picked = det
    pile_zone_name = zone_name
    non_phone = ""        # what the cup holds when it is not a phone and is to be carried to the reject area
    grip_z_m = 0.0
    reject_ok = bool(s.reject_area and zones and G.REJECT_ZONE in zones and reject_k < G.REJECT_CAPACITY)
    if grip == 0 and held is not None and held != det.path:
        other = lookup(held) if lookup is not None else None
        if other is None and reject_ok and still_holding(arm):
            # Not a phone, and the gripper reports a hold: lift it and, if the hold is still there, carry it to the reject area.
            non_phone = str(held)
            c_g, tcp_g = arm.get_position()
            grip_z_m = tcp_g[2] / 1000 if c_g == 0 and tcp_g else det.z_top
            zone_name, zone, stack_height_m = G.REJECT_ZONE, reject_spot_of(zones, reject_k), 0.0
            if log is not None:
                log(f"RESULT   not a phone: the cup closed on {non_phone}; lifting it to carry to the reject area")
        elif other is None:                         # not a phone, and no sound hold (or no reject area): let go where it lies
            release(jaw_w[0])
            codes.append(back_to_hover())
            r = PickResult(det.path, det.model or "?", False, now_s(arm) - t0,
                           f"cup closed on {held}; moves (code, mm, deg) {errs}", codes, zone_name)
            r.non_phone_stray = bool(s.reject_area and zones and G.REJECT_ZONE in zones)   # the clean-up tries once more
            r.x_mm, r.y_mm = px * 1000, py * 1000
            return r
        else:
            picked = other                          # sort the phone we actually have
            if zones is not None and pads_of(zone_of(picked), zones):
                d_nb = _dest(zone_of(picked))
                if not d_nb.ok:
                    # issue #75: the neighbour has no pad below the cap; it is still down in the pile (not lifted): let it go
                    # where it lies, as a non-phone without a sound hold is, rather than carry it with nowhere to go.
                    release(jaw_w[0])
                    codes.append(back_to_hover())
                    note = f"the cup came up on the neighbour {held}, which has no destination ({d_nb.why}): let go where it lies"
                    if log is not None:
                        log("RESULT   " + note)
                    r = _result(det, False, now_s(arm) - t0, note, codes, zone_name)
                    r.x_mm, r.y_mm = px * 1000, py * 1000
                    return r
                zone_name = d_nb.zone
                zone = zones[zone_name]
                stack_height_m = (stacks or {}).get(zone_name, 0) * picked.thickness
    zx, zy, zyaw = zone
    if live is not None and log is not None and grip == 0:
        d0 = live(picked.path)
        sr = getattr(arm, "last_seal_residual_deg", None)
        log(f"RESULT   after grip: holding {arm.gripped_object() if hasattr(arm, 'gripped_object') else '?'}, phone z {d0.z_centre * 1000 if d0 else float('nan'):.1f} mm, "
            f"tcp {[round(v, 1) for v in arm.get_position()[1][:3]]}" + (f", seal residual {sr:.1f} deg" if sr is not None else ""))
    t_l = now_s(arm)
    # A refused lift cannot be retried with another candidate: the arm is down in the pile (with the phone, if it held).
    lift_why = "the lift is refused below the hover" + (" with the phone on the cup" if grip == 0 else "")
    if tilted:
        # Back along the tool axis to the hover point, then level the tool there in joint space: the phone is carried flat
        # but for the residual. From here on the tool is vertical at the plan's yaw.
        codes.append(mv_pose(tplan.hover_mm, tplan.rpy, bool(s.lift_fast), escalate=lift_why))
        phase("lift tilted", t_l)
        t_lv = now_s(arm)
        codes.append(mv(px * 1000, py * 1000, s.hover_mm, tplan.yaw_deg, True, transit=True, escalate=lift_why))
        phase("relevel", t_lv)
        pick_yaw = tplan.yaw_deg
        yaw_shift = pick_yaw - det.yaw_deg
    else:
        codes.append(mv(px * 1000, py * 1000, s.hover_mm, pick_yaw, bool(s.lift_fast), escalate=lift_why))
        phase("lift fast" if s.lift_fast else "lift", t_l)
    # The tilt the phone keeps on the cup relative to level: the residual after a tilted pick (the tool was levelled),
    # else the face tilt it was gripped at. A neighbour that came up instead keeps its own tilt.
    tilt_src = picked
    if picked is det and tplan is not None and tilted:
        tilt_src = copy.copy(picked)
        tilt_src.tilt_deg = tplan.residual_deg
    hang_m = 0.0          # how far the phone's top hangs below the cup tip once lifted
    sag_m = 0.0           # how far a tilted phone's lowest corner hangs below its centre plane
    carry_live = None     # measured TCP height above the held phone's lowest point
    held_meas = None      # what the wrist measured of the unit on the cup (cell.unit_check.HeldUnit)
    if non_phone and after_carry("lift") != HOLDING:
        # The after-lift check: the object did not come up with the cup. Let go (the pump off), leave it where it is for the
        # clean-up to try once more and list for the operator if it fails again.
        release(jaw_w[0])
        if log is not None:
            log(f"RESULT   not a phone ({non_phone}): the hold was lost on the lift, left where it lies as a stray")
        r = PickResult(det.path, det.model or "?", False, now_s(arm) - t0,
                       f"cup closed on {non_phone}; the hold was not sound after the lift; moves (code, mm, deg) {errs}", codes, pile_zone_name)
        r.non_phone_stray, r.x_mm, r.y_mm = True, px * 1000, py * 1000
        return r
    if live is not None and grip == 0 and not non_phone:
        d1 = live(picked.path)
        held_meas = getattr(d1, "held_unit", None) if d1 is not None else None
        c1, tcp1 = arm.get_position()
        if d1 is not None and c1 == 0:
            # A phone gripped as it lay tilted in the pile keeps that tilt on the cup (the seal is
            # rigid), so its low corner hangs half a diagonal times sin(tilt) below its centre: a
            # 150 x 75 mm phone at 12 deg hangs 17 mm lower than the level model says, and a
            # set-down to the level height presses that corner into the stack 17 mm early (the
            # code-100 set-downs short by 18 to 50 mm of results/area-4-motion.md).
            # The wrist camera's held-phone measurement has no tilt (it sees the face from above);
            # the tilt the phone was gripped at, measured at the hover, is the one it keeps.
            sag_m = max(held_sag_m(d1), held_sag_m(tilt_src))
            if jaws:
                carry_live = max(0.0, tcp1[2] / 1000 - (d1.z_centre - d1.thickness / 2)) + sag_m
            else:
                hang_m = max(0.0, tcp1[2] / 1000 - (d1.z_centre + d1.thickness / 2))
                carry_live = hang_m + d1.thickness + sag_m
        if log is not None:
            log(f"RESULT   after lift: holding {arm.gripped_object() if hasattr(arm, 'gripped_object') else '?'}, phone z {d1.z_centre * 1000 if d1 else float('nan'):.1f} mm, "
                f"tcp {[round(v, 1) for v in tcp1[:3]]}, hang {hang_m * 1000:.1f} mm"
                + (f", tilt {max(d1.tilt_deg, tilt_src.tilt_deg):.1f} deg: low corner {sag_m * 1000:.1f} mm under the centre" if d1 is not None and sag_m > 0.0005 else ""))
    if grip != 0:
        release(jaw_w[0])
        return PickResult(det.path, det.model or "?", False, now_s(arm) - t0,
                          f"no grip (code {grip}, held {held}); moves (code, mm, deg) {errs}", codes, zone_name)
    det = picked

    def lost(segment):
        """The phone is gone after a carry segment: no descend, no release at the pad. The pump
        goes off where the arm is; the clean-up pass looks for the phone at the end."""
        ev = arm.take_hold_event() if watch_ok else None
        c_l, tcp_l = arm.get_position()
        tcp = tuple(ev["tcp_mm"][:3]) if ev else (tuple(tcp_l[:3]) if c_l == 0 and tcp_l else None)
        t_loss = ev["t"] if ev else now_s(arm)
        frac = ev["frac"] if ev else 1.0
        release(jaw_w[0])
        if log is not None and tcp is not None:
            log(f"RESULT   drop detected in carry at ({tcp[0]:.0f}, {tcp[1]:.0f}, {tcp[2]:.0f}) mm after {segment} {frac:.2f}"
                + ((f" (hold watch, noticed {now_s(arm) - t_loss:.2f} s after the loss)" if getattr(arm, "sim_time", None) is not None else " (hold watch)")
                   if ev else " (only checked after the segment)"))
        seen = None
        if locate is not None and tcp is not None and s.locate_drops:
            seen = locate((tcp[0] / 1000, tcp[1] / 1000))
            if log is not None:
                log("RESULT   drop locator: " + (f"the wrist camera sees a phone at ({seen[0]:.3f}, {seen[1]:.3f}) m, "
                                                  f"{1000 * math.hypot(seen[0] - tcp[0] / 1000, seen[1] - tcp[1] / 1000):.0f} mm from the TCP's ground point"
                                                  if seen else "the wrist camera sees no phone below"))
        r = PickResult(det.path, det.model or "?", False, now_s(arm) - t0, "dropped in transit", codes, zone_name,
                       dropped=True, drop_segment=segment, x_mm=px * 1000, y_mm=py * 1000)
        r.drop_tcp_mm, r.drop_t, r.drop_frac, r.drop_detect, r.drop_seen_at = tcp, t_loss, frac, "step" if ev else "segment", seen
        return r
    # The lift check (issue #73): the grip read before any carry. UNKNOWN stops the run (after_carry); EMPTY: the phone
    # came off on the lift, it is near the pick spot (the drop path: pump off here, the clean-up looks for it).
    if not non_phone and after_carry("lift") == EMPTY:
        return lost("lift")
    # TCP height above the phone's bottom while carried: a cup holds the top (thickness plus
    # the hang), jaws hold the sides (the part of the thickness below the pads).
    carry_m = carry_live if carry_live is not None else (T.jaw_carry_offset(det.thickness, tool) if jaws else det.thickness + hang_m)
    if non_phone:
        carry_m = max(0.004, grip_z_m)     # the cup closed on its top at this height: its bottom hangs that far below the cup
    detour_s, station_used = 0.0, False
    no_dest_why = ""      # issue #75: the held phone had no pad below the cap and goes to the reject area (why)

    def held_destination(z, where):
        """Where a phone on the cup goes (issue #75): _dest(held=True), i.e. a pad below the cap, the reserved fallback
        (an unknown pad) or the reject area. With none of them: the explicit recovery outcome, never a full pad. The
        phone stays on the cup (vacuum on), is carried back over the pick's hover (it came from there: should it fall, it
        falls into the pile, not onto a full stack or a person's side of the cell) and the run stops
        (CODE_NO_DESTINATION, kind "no destination"). Returns the zone name."""
        nonlocal no_dest_why
        d = _dest(z, held=True)
        if d.ok:
            if d.kind == CAP.REJECT:
                no_dest_why = d.why
            return d.zone
        hook("no_destination", brand=z, why=d.why, where=where, x_mm=px * 1000, y_mm=py * 1000, held=getattr(det, "path", None))
        if log is not None:
            log(f"RESULT   NO DESTINATION for the held phone ({z}) {where}: {d.why}; vacuum on, back over the pick's hover, stop")
        mv(px * 1000, py * 1000, s.hover_mm, pick_yaw, True, transit=True, carry=True,
           escalate="the move back over the pile is refused with the phone on the cup and no destination")
        raise ControllerError(CODE_NO_DESTINATION, f"{where}: no destination for the held phone ({d.why}); it is held over "
                              f"the pick's hover at ({px * 1000:.0f}, {py * 1000:.0f}) mm, vacuum on", MO.err_code(arm),
                              kind="no destination")

    unit_reason = ""
    unit_extra_m = 0.0    # a unit of more than one phone routed to a pad: how much thicker it is than one phone
    if s.unit_check and held_meas is not None:
        if held_meas.thickness_m is None and picked is not None:
            held_meas.thickness_m = getattr(picked, "wrist_unit_thickness", None)
        unit_reason = UC.unit_trip(held_meas) or ""
        if log is not None:
            hm = held_meas
            log(f"RESULT   unit check: face {('?' if hm.length_m is None else f'{hm.length_m * 1000:.0f}')} x {('?' if hm.width_m is None else f'{hm.width_m * 1000:.0f}')} mm"
                f"{' (clipped)' if hm.clipped else ''}{f', {hm.stray_face_pts} stray face points dropped' if getattr(hm, 'stray_face_pts', 0) else ''}, thickness {('?' if hm.thickness_m is None else f'{hm.thickness_m * 1000:.1f}')} mm, "
                f"neighbour came up {'?' if hm.co_lifted is None else ('yes' if hm.co_lifted else 'no')}: "
                + (f"NOT ONE PHONE ({unit_reason}), trip {unit_trips + 1}" if unit_reason else "one phone"))
    if unit_reason:
        extra_m = max(0.0, (held_meas.thickness_m or 0.0) - det.thickness)   # a stack's bottom hangs this much lower than one phone's
        has_unknown = bool(pads_of(G.UNKNOWN_ZONE, zones))
        # Where a refused unit goes: straight to the reject area (a marginal thickness refusal gets one set-back first), else,
        # with no reject area, back to the pile once and then to the unknown pad.
        marginal = reject_ok and UC.marginal(held_meas)
        # issue #158 (FMEA S4): with unit_set_back_first every first refusal is set back once (loose phones separate)
        set_back = not (reject_ok or has_unknown) or (unit_trips + 1 < UC.TRIPS_TO_UNKNOWN and (marginal or not reject_ok or s.unit_set_back_first))
        if set_back:
            # Set it back down at a free spot in the pile; the next look tries it again, the second trip routes it away.
            fx, fy = UC.free_spot(pile_xy or [], G.PILE_CENTRE, G.PILE_SIZE / 2, exclude=(px, py))
            codes.append(mv(fx * 1000, fy * 1000, s.hover_mm, pick_yaw, True, transit=True, carry=True,
                            escalate="the set-back transit is refused with the unit on the cup"))
            if after_carry("set-back transit") == EMPTY:
                return lost("set-back transit")
            c_sb, _, g_sb, _ = put_down(fx * 1000, fy * 1000, 0.0, carry_m + extra_m, pick_yaw, "the pile set-back")
            # a refused set-back descent leaves the unit on the cup above the pile: no release from up there
            check_move(arm, s, c_sb, f"set-back descent at ({fx * 1000:.0f}, {fy * 1000:.0f})", escalate="the unit is on the cup above the pile")
            codes.append(c_sb)
            if not setdown_arrived(c_sb):        # issue #73: no release from a set-back descent that did not arrive
                unverified_setdown(fx * 1000, fy * 1000, pick_yaw, "the pile set-back", c_sb)
            st_sb = release_checked(det.width, "the pile set-back", pick_yaw)
            tinfo["released"] = st_sb == EMPTY
            codes.append(mv(fx * 1000, fy * 1000, s.hover_mm, pick_yaw, True, escalate="the arm is below the hover"))
            if st_sb == UNKNOWN:
                hook("release_uncertain", pad="pile", x_mm=fx * 1000, y_mm=fy * 1000, held=None, record_mm=None, where="the pile set-back")
                st_h = read_grip(arm, s)
                if st_h != EMPTY:
                    raise ControllerError(CODE_GRIP_UNKNOWN if st_h == UNKNOWN else CODE_RELEASE_FAILED,
                                          f"the grip read at the hover after the pile set-back: {st_h}; the unit may be on the cup",
                                          MO.err_code(arm), kind="grip state unknown" if st_h == UNKNOWN else "release failed")
                tinfo["released"] = True
            if s.park_mm is not None:             # clear the overhead camera's view of the pile, as after a skip
                c_pk = arm.move_joint_space_to_pose_mm(*s.park_mm, yaw_deg=0.0, speed_deg_s=s.transit_deg_s, mvacc_deg_s2=s.transit_deg_s2)
                check_move(arm, s, c_pk, f"park at {tuple(round(v) for v in s.park_mm)}")
            if log is not None:
                log(f"RESULT   unit check: set back down in the pile at ({fx:.3f}, {fy:.3f}); a second trip sends it to the "
                    f"{'reject area' if reject_ok else 'unknown pad'}")
            r = _result(det, False, now_s(arm) - t0, f"not one phone ({unit_reason}): set back down at ({fx:.3f}, {fy:.3f})", codes, zone_name)
            r.unit_trip, r.unit_reason, r.x_mm, r.y_mm = True, unit_reason, fx * 1000, fy * 1000
            return r
        if reject_ok:
            zone_name, zone, stack_height_m = G.REJECT_ZONE, reject_spot_of(zones, reject_k), 0.0   # a flat set-down, never a brand pad
            if log is not None:
                log(f"RESULT   unit check: not one phone ({unit_reason}), trip {unit_trips + 1}: to the reject area")
        else:
            zone_name = held_destination(G.UNKNOWN_ZONE, "the unit's second trip")   # never a brand pad, never a full one
            if zone_name == G.REJECT_ZONE:
                zone, stack_height_m = reject_spot_of(zones, reject_k), 0.0
            else:
                zone = zones[zone_name]
                stack_height_m = (stacks or {}).get(zone_name, 0) * det.thickness
            if log is not None:
                log(f"RESULT   unit check: trip {unit_trips + 1} of the same unit: to the {zone_name} pad for the operator")
        zx, zy, zyaw = zone
        carry_m += extra_m
        unit_extra_m = extra_m
    if not unit_reason and not non_phone and s.station and station_view is not None and wants_station(det, s.station_threshold, s.station_rule):
        t_st = now_s(arm)
        hx, hy, hz = s.station_hover or G.station_hover()
        codes.append(mv(hx * 1000, hy * 1000, hz * 1000, pick_yaw, True, transit=True, carry=True,
                        escalate="the station transit is refused with the phone on the cup"))
        if after_carry("station transit") == EMPTY:
            return lost("station transit")
        if hasattr(arm, "run"):
            arm.run(s.station_pause_s)
        c_tcp, tcp = arm.get_position()
        if c_tcp == 0:
            # The phone hangs hang_m under the cup with its long axis where the pick left it
            # (the tool yaw at the station is the pick yaw, so the phone's yaw is unchanged).
            pose = {"x": tcp[0] / 1000, "y": tcp[1] / 1000, "z_top": tcp[2] / 1000 - hang_m,
                    "z_bottom": tcp[2] / 1000 - hang_m - det.thickness, "yaw_deg": det.yaw_deg}
            seen = station_view(det, pose)
            if seen is not None:
                det = seen
        station_used = True
        detour_s = now_s(arm) - t_st
        if zones is not None:
            new_zone = held_destination(zone_of(det), "after the station")     # issue #75: the shared capacity check
            if new_zone == G.REJECT_ZONE:
                zone_name, zone, stack_height_m = G.REJECT_ZONE, reject_spot_of(zones, reject_k), 0.0
                zx, zy, zyaw = zone
            elif new_zone in zones:
                zone_name, zone = new_zone, zones[new_zone]
                zx, zy, zyaw = zone
                stack_height_m = (stacks or {}).get(new_zone, 0) * det.thickness
        if log is not None:
            conf = det.brand_confidence
            log(f"RESULT   station: {'+'.join(det.brand_views or [])} -> {det.brand} "
                f"{'?' if conf is None else f'{conf:.2f}'} -> {zone_name}, detour {detour_s:.1f} s")
    # the phone's long axis sits yaw_shift behind the tool; turn the tool so the phone lands along the zone
    # (or half a turn from it, the same placement for a rectangle: whichever keeps the wrist clear, place_yaw_for)
    place_yaw = place_yaw_for(arm, zx * 1000, zy * 1000, zyaw + yaw_shift, s)
    if unit_reason and held_meas is not None and held_meas.centre_dx is not None:
        # A unit of two phones hangs off-centre (the cup holds one of them): set its middle on the pad, not the cup.
        a = math.radians(place_yaw - pick_yaw)
        dx, dy = held_meas.centre_dx, held_meas.centre_dy
        zx, zy = zx - (dx * math.cos(a) - dy * math.sin(a)), zy - (dx * math.sin(a) + dy * math.cos(a))
    if zone_name == G.REJECT_ZONE:
        est_top_m, top_src = 0.0, "flat"                   # the reject area: a flat set-down on the table at a fresh spot, never a stack
    elif use_ft_set or s.stack_top_fn is not None:
        est_top_m, top_src = planned_top(zone_name, det, stack_height_m)
    else:
        est_top_m, top_src = stack_height_m, "count"       # the old path, unchanged
    # A pad with an unconfirmed release (issue #73): the camera's top when it answers resolves it; otherwise plan as if
    # each unconfirmed phone lies there (the worse case for a collision: at most one thickness more drop if it does not).
    unsure_n = 0 if zone_name == G.REJECT_ZONE else int(uncertain_pads.get(zone_name, 0) or 0)
    if unsure_n and top_src != "camera":
        est_top_m += unsure_n * det.thickness
        top_src = f"{top_src}+{unsure_n} unconfirmed"
        if log is not None:
            log(f"RESULT   pad {zone_name} has {unsure_n} unconfirmed release(s) and no camera top: planning {unsure_n} phone(s) higher, "
                f"est top {est_top_m * 1000:.1f} mm")
    place_z = est_top_m + (s.release_drop_mm / 1000.0 if use_ft_set else s.place_clearance_m) + carry_m   # TCP height at the release (cup: top + drop + thickness + hang)
    t_tr = now_s(arm)
    codes.append(mv(zx * 1000, zy * 1000, s.hover_mm, place_yaw, True, transit=True, carry=True))
    if MO.classify(codes[-1]) == MO.REFUSED:
        # Refused from the verified hover (nothing moved): the one other candidate, half a turn round (the same placement
        # for a rectangle); a second refusal stops with the phone on the cup.
        if log is not None:
            log(f"RESULT   pad transit refused (code {codes[-1]}) at yaw {place_yaw:.0f}: trying yaw {place_yaw + 180.0:.0f}")
        place_yaw += 180.0
        superseded.add(len(codes) - 1)
        codes.append(mv(zx * 1000, zy * 1000, s.hover_mm, place_yaw, True, transit=True, carry=True,
                        escalate="both pad transit yaws are refused with the phone on the cup"))
    phase("transit pad", t_tr)
    if after_carry("pad transit") == EMPTY:
        return lost("pad transit")
    q_hover = arm.get_servo_angle()[1] if log is not None else None
    t_sd = now_s(arm)
    held_path = arm.gripped_object() if hasattr(arm, "gripped_object") else None
    hook("setdown_plan", pad=zone_name, x_mm=zx * 1000, y_mm=zy * 1000, est_top_mm=est_top_m * 1000, source=top_src,
         carry_mm=carry_m * 1000, z_target_mm=place_z * 1000, guarded=use_ft_set, held=held_path, count=(stacks or {}).get(zone_name, 0))
    c_sd, _, g_sd, pk_sd = put_down(zx * 1000, zy * 1000, est_top_m, carry_m, place_yaw, f"pad {zone_name}")
    codes.append(c_sd)
    phase("setdown guarded" if g_sd is not None else "setdown", t_sd)
    c_z, tcp_z = arm.get_position()
    z_stop = tcp_z[2] if c_z == 0 and tcp_z else float("nan")
    contact_top_m = None
    implausible = ""
    if g_sd is not None and g_sd.tripped and g_sd.z_contact_mm is not None:
        contact_top_m = g_sd.z_contact_mm / 1000.0 - carry_m      # what the held phone's lowest point touched
        # A genuine set-down trip always lies at least release_drop_mm above the planned top (the descent ends that
        # far above it), so the limit counts from there: more than implausible_trip_mm above the planned release surface.
        above_mm = (contact_top_m - est_top_m) * 1000.0 - s.release_drop_mm
        if above_mm > s.implausible_trip_mm:
            implausible = f"contact {above_mm:.1f} mm above the planned release surface (top + {s.release_drop_mm:.0f} mm; limit {s.implausible_trip_mm:.0f})"
        if g_sd.peak_n > s.ft_capacity_n:
            implausible = (implausible + "; " if implausible else "") + f"{g_sd.peak_n:.0f} N, above the sensor's {s.ft_capacity_n:.0f} N capacity"
        if implausible and log is not None:
            log(f"RESULT   implausible trip at pad {zone_name}: {implausible}; the pad's record is kept; trace (tcp z mm, dFz N) {g_sd.trace[-8:]}")
    if log is not None:
        log(f"RESULT   set-down at pad {zone_name}: est top {est_top_m * 1000:.1f} mm ({top_src}, {(stacks or {}).get(zone_name, 0)} phones), "
            f"carry {carry_m * 1000:.1f}, target tcp {place_z * 1000:.1f}, stopped {z_stop:.1f}"
            + (f", EARLY CONTACT: surface at {contact_top_m * 1000:.1f} mm, {contact_top_m * 1000 - est_top_m * 1000:+.1f} vs the estimate" if contact_top_m is not None else "")
            + (f", peak {pk_sd:.1f} N" if pk_sd is not None else "") + (f", guard peak {g_sd.peak_n:.1f} N" if g_sd is not None else ""))
    hook("setdown", pad=zone_name, x_mm=zx * 1000, y_mm=zy * 1000, est_top_mm=est_top_m * 1000, source=top_src, carry_mm=carry_m * 1000,
         z_target_mm=place_z * 1000, z_stop_mm=z_stop, guarded=use_ft_set, tripped=contact_top_m is not None,
         z_contact_mm=(g_sd.z_contact_mm if g_sd is not None else None), peak_n=pk_sd,
         guard_peak_n=(g_sd.peak_n if g_sd is not None else None), held=held_path,
         trace=(g_sd.trace[-8:] if g_sd is not None else None), implausible=implausible, unit_extra_mm=unit_extra_m * 1000)
    if codes[-1] == CODE_WAIT_FINISH_TIMEOUT and errs[-1][1] is not None and errs[-1][1] <= s.setdown_arrived_mm:
        if log is not None:
            log(f"RESULT   set-down wait timed out {errs[-1][1]:.1f} mm from the target: arrived (the phone rests on the stack)")
        codes[-1] = 0
    if codes[-1] != 0 and log is not None:
        log("RESULT   set-down fault: " + setdown_diagnostics(arm, (zx * 1000, zy * 1000, place_z * 1000, place_yaw), q_hover, live, det))
    if codes[-1] != 0 and ((errs[-1][1] is not None and errs[-1][1] > 10.0) or MO.classify(codes[-1]) == MO.REFUSED):
        # The set-down pose sits near a wrist singularity at some zones; a rectangle placed
        # half a turn round is the same placement, so try the other yaw. A refused set-down (nothing moved) takes the
        # same path from the hover; refused again, the phone stays on the cup (no release from above the pad).
        held_why = "the set-down is refused at both yaws with the phone on the cup"
        codes.append(mv(zx * 1000, zy * 1000, s.hover_mm, place_yaw, False, escalate=held_why))
        place_yaw += 180.0
        codes.append(mv(zx * 1000, zy * 1000, s.hover_mm, place_yaw, True, transit=True, escalate=held_why))
        if use_ft_set:
            # the other yaw is guarded too (issue #72): put_down releases nothing and stops the run on a bad outcome.
            # A contact here is logged but does not update the pad's record (it goes on from the planned top).
            c_y, _, _, _ = put_down(zx * 1000, zy * 1000, est_top_m, carry_m, place_yaw, f"pad {zone_name} (other yaw)")
            check_move(arm, s, c_y, f"guarded set-down at pad {zone_name} (other yaw)", escalate=held_why)
            codes.append(c_y)
        else:
            codes.append(mv(zx * 1000, zy * 1000, place_z * 1000, place_yaw, False, escalate=held_why))
    # issue #73: the vacuum goes off only after a verified set-down; then the release is read back before anything counts.
    if not setdown_arrived(codes[-1]):
        unverified_setdown(zx * 1000, zy * 1000, place_yaw, f"pad {zone_name}", codes[-1])
    st_rel = release_checked(det.width, f"pad {zone_name}", place_yaw)
    tinfo["released"] = st_rel == EMPTY
    # The order after a confirmed release: the retreat, the pad's record, the "released" event, the placed result. A
    # failed retreat still records the release (the phone is down) and then stops the run.
    retreat_exc = None
    try:
        retreat = mv(zx * 1000, zy * 1000, s.hover_mm, place_yaw, True, escalate="the retreat is refused below the hover")
    except ControllerError as exc:
        retreat_exc, retreat = exc, exc.code
    codes.append(retreat)
    if st_rel == UNKNOWN:
        # The off command came back ok, the grip state did not answer: no record, no "released"; read again at the hover.
        hook("release_uncertain", pad=zone_name, x_mm=zx * 1000, y_mm=zy * 1000, yaw_deg=place_yaw - yaw_shift, held=held_path,
             record_mm=(stack_tops[zone_name] * 1000 if stack_tops is not None and zone_name in stack_tops else None),
             where=f"pad {zone_name}")
        if retreat_exc is not None:
            raise retreat_exc
        st_h = read_grip(arm, s)
        if st_h != EMPTY:
            raise ControllerError(CODE_GRIP_UNKNOWN if st_h == UNKNOWN else CODE_RELEASE_FAILED,
                                  f"the grip read at the hover over pad {zone_name} after the vacuum-off: {st_h}; the phone may be on the cup",
                                  MO.err_code(arm), kind="grip state unknown" if st_h == UNKNOWN else "release failed")
        tinfo["released"] = True
        if zone_name != G.REJECT_ZONE:
            uncertain_pads[zone_name] = int(uncertain_pads.get(zone_name, 0) or 0) + 1
        note = (f"release not confirmed at pad {zone_name}: the grip state did not answer after the vacuum-off, the cup read empty "
                f"at the retreat hover; no pad record, not counted as placed, the pad is marked unconfirmed")
        if log is not None:
            log("RESULT   " + note)
        r = _result(det, False, now_s(arm) - t0, note, codes, zone_name, detour_s, station_used)
        r.release_uncertain, r.unit_reason = True, unit_reason
        r.x_mm, r.y_mm = px * 1000, py * 1000
        return r
    if stack_tops is not None and zone_name != G.REJECT_ZONE:
        # The pad's record: the contact surface plus this phone after a trip, else the planned top plus this phone.
        # An implausible trip leaves it as if there had been no trip. A unit of two phones adds its own thickness.
        stack_tops[zone_name] = (contact_top_m if contact_top_m is not None and not implausible else est_top_m) + det.thickness + unit_extra_m
    if unsure_n and (top_src == "camera" or ((use_ft_set or s.stack_top_fn is not None) and stack_tops is not None)):
        uncertain_pads.pop(zone_name, None)   # resolved: the camera measured the pad, or the record (read next time) now includes it
    hook("released", pad=zone_name, x_mm=zx * 1000, y_mm=zy * 1000, yaw_deg=place_yaw - yaw_shift, held=held_path,
         record_mm=(stack_tops[zone_name] * 1000 if stack_tops is not None and zone_name in stack_tops else None))
    if retreat_exc is not None:
        raise retreat_exc
    # The phone is down once the release happened; a slow retreat is noted, not a failed pick.
    ok = all(c == 0 for i, c in enumerate(codes[:-1]) if i not in superseded)
    note = "" if ok and retreat == 0 else (f"retreat code {retreat}" if ok else f"codes {codes}; moves {errs}")
    if unit_reason:
        note = (note + "; " if note else "") + (f"not one phone ({unit_reason}), to the reject area" if zone_name == G.REJECT_ZONE
                                                 else f"not one phone ({unit_reason}), second trip: unknown pad")
    if non_phone:
        note = (note + "; " if note else "") + f"not a phone ({non_phone}), to the reject area"
    r = _result(det, ok, now_s(arm) - t0, note, codes, zone_name, detour_s, station_used)
    r.unit_reason = unit_reason
    if no_dest_why and zone_name == G.REJECT_ZONE and not non_phone and not unit_reason:
        note = (note + "; " if note else "") + f"no pad below the cap ({no_dest_why}), to the reject area"
        r.note = note
    if zone_name == G.REJECT_ZONE:
        r.rejected = "non-phone" if non_phone else ("unit" if unit_reason else "no-destination")
        r.reject_reason = non_phone or unit_reason or no_dest_why
        r.phones = 0 if non_phone else (UC.phones_in(held_meas) if unit_reason else 1)
        r.x_mm, r.y_mm = px * 1000, py * 1000
    return r



def sort_pile(arm, perception, zones: Dict[str, tuple], settings: Optional[SortSettings] = None,
              log=print, stacks: Optional[Dict[str, int]] = None, thickness_default: float = 0.008,
              refine=None, zone_of=None, station_view=None, identify=None, live=None,
              scan_frame=None, overhead_all=None, recorder=None) -> List[PickResult]:
    """Pick until perception offers nothing more or max_picks is reached. Verifies each
    placement through perception when it can see the phone afterwards.

    `zone_of(det)` names the zone for a detection. Default: the model name from
    perception.classify (the Phase 2 layout); pass brand_zone_of (or a partial of it)
    with G.pad_layout() to sort by brand with an unknown bin.
    `identify(held, current, intended)` maps what the arm reports holding to one of the
    current detections (default: by path, which works when detections carry the stage path);
    `live(path)` measures the held phone after the grip and the lift (default: the
    perception's detection with that path; a wrist-camera measurement for a perception
    whose paths are not stable).

    A phone lost during a carry is logged and the loop carries on (PickResult.dropped). When the
    pile is done and phones were dropped (SortSettings.cleanup), the clean-up pass runs: the
    arm looks over the table, `scan_frame()` (a detector run on the wrist frame at the pose the
    arm is at, giving detections in the base frame) at each hover pose and `overhead_all()` (the
    overhead's detections over the whole table, not only the pile; default
    perception.find_phones) are merged, deliberate placements are subtracted, and every stray is
    picked like a pile phone. The returned list is a SortResults (a list with the drop and
    clean-up bookkeeping as attributes).

    `recorder` (cell.recorder.Recorder, issue #140): each pick, the clean-up's included, gets a record keyed
    `<batch>-<seq>`; a failed record write stops the run before the next pick (CODE_RECORD_FAILED, FMEA U1)."""
    s = settings or SortSettings()
    from cell.perception import Perception as _Perception
    _Perception.DEFER_TILT_DEG = s.defer_tilt_deg if s.tilt_approach else None    # the rank's tilt key follows the loop's policy (issue #21)
    if s.ceiling_z_m is not None:
        from cell.link_watch import install_ceiling
        install_ceiling(arm, s.ceiling_z_m, log=log, raise_on_cross=s.ceiling_raise)
    if hasattr(type(arm), "set_floor_for_layout"):     # issue #118: the z floor, table top and each zone's surface minus the margin
        arm.set_floor_for_layout(zones, log=log)
    if zone_of is None:
        zone_of = lambda d: perception.classify(d) or G.UNKNOWN_ZONE   # noqa: E731
    stacks = stacks if stacks is not None else {k: 0 for k in zones}
    results = SortResults()
    stack_tops: Dict[str, float] = results.stack_top_m
    ledger = PhoneLedger(s.match_mm)
    trips = UC.TripLedger()                       # units that failed the one-phone test, by where they were set back down
    if hasattr(arm, "j1_cut_deg"):                # issue #158 (FMEA S3): no joint-space transit sweeps across the station's side
        arm.j1_cut_deg = s.j1_cut_deg
    n_ok = 0
    # Heights from the measured pile top (issues #114, #161, FMEA G10): pile["h"] is the last cell.pile_top.PileHeights.
    pile = {"h": PT.pile_heights(None, s.hover_mm), "said": None}
    results.pile_heights = []                     # one row per pick when a pile top is wired: pick, top m, hover mm, tall

    def measure_heights(where):
        """The heights for what comes next, from s.pile_top_fn (None: today's fixed hover_mm). A RESULT line when they change."""
        if s.pile_top_fn is None:
            return pile["h"]
        try:
            top = s.pile_top_fn()
        except Exception as exc:                  # a source that fails is a top that is not known
            top = PT.PileTop(None, False, reason=f"the pile top source failed ({type(exc).__name__}: {exc})")
        h = PT.pile_heights(top, s.hover_mm, s.pile_margin_mm, s.pile_top_assumed_m, s.pile_hover_max_mm)
        pile["h"] = h
        key = (h.ok, h.tall, round(h.hover_mm))
        if key != pile["said"]:
            pile["said"] = key
            log(f"RESULT   pile heights ({where}): {h.describe()}")
        return h

    def settings_for_pick():
        """The pick's settings: in a tall pile hover_mm is the derived height and pile_floor_mm the transit floor."""
        h = pile["h"]
        return _dc_replace(s, hover_mm=h.hover_mm, pile_floor_mm=h.floor_mm) if h.tall else s

    def in_a_zone(d):
        for zname, (zx, zy, zyaw) in zones.items():
            hx, hy = G.zone_size(zname)[0] / 2 + 0.03, G.zone_size(zname)[1] / 2 + 0.03
            c, sn = math.cos(math.radians(zyaw)), math.sin(math.radians(zyaw))
            dx, dy = d.x - zx, d.y - zy
            if abs(c * dx + sn * dy) <= hx and abs(-sn * dx + c * dy) <= hy:
                return True
        return False

    def locate_drop(tcp_xy, known_xy):
        """One wrist frame after a drop: the phone the detector sees within the fall radius of the TCP's ground point, that is not
        one of the pile phones seen before the pick and not in a zone (None: nothing seen, or no wrist scan on this perception)."""
        if scan_frame is None:
            return None
        if hasattr(arm, "run") and s.drop_locate_settle_s > 0:
            arm.run(s.drop_locate_settle_s)            # let the phone come to rest
        try:
            found = list(scan_frame())
        except Exception as exc:
            log(f"RESULT   drop locator: wrist frame failed ({exc})")
            return None
        best, bd = None, s.drop_locate_radius_m
        for d in found:
            dd = math.hypot(d.x - tcp_xy[0], d.y - tcp_xy[1])
            if dd <= bd and not in_a_zone(d) and all(math.hypot(d.x - kx, d.y - ky) > 0.04 for kx, ky in known_xy):
                best, bd = d, dd
        return (best.x, best.y) if best is not None else None

    results.nudges = 0
    last_item_now = None              # the last-item policy for this round's first candidate (make_order sets it)

    def stop_run(reason, code=0):
        """The run ends early (issue #71): record why, once, and say it in a RESULT line."""
        if not results.stop_reason:
            results.stop_reason, results.stop_code = reason, int(code or 0)
            log(f"RESULT stop reason: {reason}")

    def park():
        """The park move (out of the overhead's view), classified: None, or the ControllerError of a fault. In a tall pile
        (issues #114, #161) across at the pile's floor first, then straight down onto the park pose."""
        try:
            h = pile["h"]
            px, py, pz = s.park_mm
            if h.tall and h.floor_mm is not None and pz < h.floor_mm - 1.0:
                c = arm.move_joint_space_to_pose_mm(px, py, h.floor_mm, yaw_deg=0.0, speed_deg_s=s.transit_deg_s, mvacc_deg_s2=s.transit_deg_s2)
                check_move(arm, s, c, f"park via ({px:.0f}, {py:.0f}, {h.floor_mm:.0f}) over the pile top")
                if MO.classify(c) == MO.OK:
                    c = arm.move_to_pose_mm(px, py, pz, yaw_deg=0.0, speed=s.fast[0], mvacc=s.fast[1])
                    check_move(arm, s, c, f"park down to {tuple(round(v) for v in s.park_mm)}")
                return None
            c = arm.move_joint_space_to_pose_mm(*s.park_mm, yaw_deg=0.0, speed_deg_s=s.transit_deg_s, mvacc_deg_s2=s.transit_deg_s2)
            check_move(arm, s, c, f"park at {tuple(round(v) for v in s.park_mm)}")
        except ControllerError as exc:
            return exc
        return None

    def attempt(det, model, n_cand, cleanup=False, last_item=None):
        """One pick through _attempt, recorded by the recorder when there is one (issue #140)."""
        if recorder is not None:
            recorder.begin_pick(det, zone=model, cleanup=cleanup, candidates=n_cand)
        res, stop = _attempt(det, model, n_cand, cleanup, last_item)
        if recorder is not None:
            recorder.record_pick(res, stacks=stacks, results=results)
            if recorder.failed and not results.record_halt:
                results.record_halt = recorder.failed
        return res, stop

    def record_lost():
        """FMEA U1: True (after stopping the run) when the recorder failed a write; checked before each new pick."""
        if not results.record_halt:
            return False
        log(f"RESULT STOP: the batch record failed ({results.record_halt}); nothing held, no new pick: the operator checks the "
            f"record disk and resumes the batch")
        stop_run(f"record lost: {results.record_halt}", CODE_RECORD_FAILED)
        return True

    results.record_lost = record_lost

    def _attempt(det, model, n_cand, cleanup=False, last_item=None):
        """One pick of `det` for zone `model` with the full per-pick bookkeeping; returns
        (result, stop): stop is True when a controller error ends the loop."""
        nonlocal n_ok
        zone = zones[model]
        current = {d.path: d for d in perception.find_phones()}
        if cleanup:
            current.setdefault(det.path, det)
        lookup = (lambda path: identify(path, current, det)) if identify is not None else (lambda path: current.get(path))
        live_fn = live if live is not None else (lambda path: next((d for d in perception.find_phones() if d.path == path), None))
        label = model if model == det.model else f"{det.model} -> {model}"
        log(f"RESULT {'clean-up try' if cleanup else 'try'} {len(results) + 1}: {det.path} ({label}) at ({det.x:.3f}, {det.y:.3f}) top {det.z_top * 1000:.1f} mm "
            f"(max {det.z_max * 1000:.1f}), yaw {det.yaw_deg:.0f}, tilt {det.tilt_deg:.0f} deg, "
            f"{'face ?' if det.face_up is None else ('face up' if det.face_up else 'face down')}, {n_cand} candidates")
        if s.attempt_hook is not None and not cleanup:
            s.attempt_hook(det)
        seen_at = copy.copy(det)                  # where the overhead saw it: the wrist may move the detection, the next frame's will not
        # issue #75: before the lift, hold the expected pad and a fallback (an unknown pad slot, else a reject-area slot) so a
        # reclassification after the lift always has a place; released below whatever the outcome.
        rsv = CAP.reserve(zone_of(det), model, zones, stacks, s, results.reserved, reject_used=len(results.rejected))
        entry = {"pick": len(results) + 1, "path": det.path, "brand": rsv.brand, "primary": rsv.primary, "fallback": rsv.fallback,
                 "cleanup": cleanup, "outcome": "", "released": False}
        results.reservations.append(entry)
        if rsv.primary is None:
            # cannot happen after pick_destination (the same check, nothing else in flight); kept as the rule: no slot, no pick
            CAP.release(rsv, results.reserved)
            entry["outcome"], entry["released"] = "not attempted", True
            res = _result(det, False, 0.0, f"no slot could be reserved on {model}: not attempted", [], model, skipped=True)
            res.no_destination = f"no slot on {model}"
            res.cleanup = cleanup
            results.pad_full.append({"path": det.path, "zone": zone_of(det), "x": det.x, "y": det.y, "stack": stacks.get(model, 0)})
            log(f"RESULT skip {det.path}: no slot could be reserved on {model}; left for the operator")
            ledger.miss(seen_at, s.max_misses)
            return res, False
        if rsv.fallback is None and log is not None:
            log(f"RESULT   reservation: {rsv.primary}, no fallback slot (every unknown pad and the reject area full): a reclassification "
                f"to a full brand after the lift would stop the run")
        s_pick = settings_for_pick()
        try:
            res = pick_and_place(arm, det, zone, stacks.get(model, 0) * det.thickness, s_pick,
                                 zones=zones, lookup=lookup, stacks=stacks, live=live_fn, log=log,
                                 refine=refine, zone_of=zone_of, station_view=station_view,
                                 unit_trips=(max(trips.trips(det.x, det.y), UC.TRIPS_TO_UNKNOWN - 1) if cleanup else trips.trips(det.x, det.y)),
                                 pile_xy=[(d.x, d.y) for d in current.values()], stack_tops=stack_tops,   # in the clean-up there is no pile to set a unit back into
                                 reject_k=len(results.rejected),
                                 locate=lambda tcp_xy: locate_drop(tcp_xy, [(d.x, d.y) for d in current.values() if math.hypot(d.x - det.x, d.y - det.y) > 0.02]),
                                 last_item=last_item, uncertain_pads=results.pads_uncertain, reservation=rsv, reserved=results.reserved)
        finally:
            CAP.release(rsv, results.reserved)
            entry["released"] = rsv.released
        if s.pile_top_fn is not None:
            h = pile["h"]
            res.pile_hover_mm = h.hover_mm
            results.pile_heights.append({"pick": len(results) + 1, "top_m": h.top.z_m if h.top is not None else None,
                                         "hover_mm": h.hover_mm, "tall": h.tall, "raises": res.pile_raises})
        entry["outcome"] = _outcome_of(res)
        res.cleanup = cleanup
        if res.unit_trip or res.unit_reason:
            n_trip = trips.trip((det.x, det.y), (res.x_mm / 1000, res.y_mm / 1000) if res.unit_trip else (det.x, det.y))
            results.unit_trips.append({"pick": len(results) + 1, "from": (det.x, det.y), "to": (res.x_mm / 1000, res.y_mm / 1000),
                                       "trip": n_trip, "reason": res.unit_reason, "routed": res.zone if not res.unit_trip else ""})
            if not res.unit_trip:                 # routed away (reject area or unknown pad): the unit has left the pile, its row is done
                trips.close(det.x, det.y)
                if res.ok and not res.rejected:
                    results.unit_routed.append({"x": det.x, "y": det.y, "zone": res.zone, "reason": res.unit_reason})
        if not res.x_mm and not res.y_mm:
            res.x_mm, res.y_mm = det.x * 1000, det.y * 1000
        placed_model = res.zone or model          # the zone the phone went to (its brand, when sorting by brand)
        if res.stopped:
            results.append(res)
            log(f"RESULT pick {len(results)}: {det.path} ({det.model}) -> {placed_model}: STOPPED, {res.cycle_s:.1f} s, {res.note}")
            stop_run(res.stop_reason or f"fault: controller error {res.error_code}", res.fault_code or res.refused_code or (res.codes[-1] if res.codes else 0))
            if res.fault_code and MO.fault_kind(res.fault_code) == "controller error":
                log(f"RESULT stop: controller error {res.error_code} left standing after {n_ok} placed; "
                    f"a person clears it (Studio, or arm.recover() at the console) and restarts the loop")
            return res, True
        if res.dropped:
            # Not a failed try of that phone (it is no longer where it was): no miss in the ledger.
            results.append(res)
            results.drops.append({"path": res.path, "model": res.model, "zone": placed_model, "segment": res.drop_segment,
                                  "from_mm": (res.x_mm, res.y_mm), "pick": len(results), "tcp_mm": res.drop_tcp_mm, "seen_at": res.drop_seen_at,
                                  "detect": res.drop_detect, "t": res.drop_t, "frac": res.drop_frac})
            log(f"RESULT   dropped in transit after {res.drop_segment}: {res.model}, clean-up at the end")
            log(f"RESULT pick {len(results)}: {res.path} ({res.model}) -> {placed_model}: DROPPED in transit after {res.drop_segment}, {res.cycle_s:.1f} s")
            return res, False
        if res.release_uncertain:
            # issue #73: the phone left the cup over the pad but the grip read never confirmed the release. Not placed, not
            # a miss (it is no longer in the pile); the set-down spot is recorded so the clean-up leaves it, the operator checks.
            results.append(res)
            zone_used = zones.get(placed_model, zone)
            results.release_uncertain.append({"pick": len(results), "path": res.path, "zone": placed_model,
                                              "x": zone_used[0], "y": zone_used[1], "cleanup": cleanup})
            results.setdowns.append({"x": zone_used[0], "y": zone_used[1], "zone": placed_model})
            log(f"RESULT pick {len(results)}: {res.path} ({res.model}) -> {placed_model}: RELEASE UNCONFIRMED, {res.cycle_s:.1f} s, {res.note}")
            return res, False
        if res.unit_trip:
            # Not a failed try of a phone: the unit was set back down elsewhere and is tried again from there.
            results.append(res)
            log(f"RESULT pick {len(results)}: {res.path} ({res.model}) -> set back in the pile: NOT ONE PHONE, {res.cycle_s:.1f} s, {res.note}")
            return res, False
        if res.no_destination:
            # issue #75: no pad below the cap for this phone (found at the first look or after the wrist's re-route): pads full,
            # as the routing before the pick would have said; the phone stays for the operator.
            results.append(res)
            results.pad_full.append({"path": det.path, "zone": zone_of(det), "x": det.x, "y": det.y,
                                     "stack": sum(stacks.get(p, 0) for p in pads_of(zone_of(det), zones))})
            ledger.miss(seen_at, s.max_misses)
            log(f"RESULT pick {len(results)}: {det.path} ({det.model}) -> {placed_model}: NO DESTINATION, {res.cycle_s:.1f} s, {res.note}")
            return res, False
        if res.skipped:
            # Covered at the wrist is a fact about the pile, not a failed try: the phone waits for
            # the pile to change. Nothing seen at the hover counts against the phone.
            if res.nudged:
                results.nudges += 1                   # the pile was changed by the push: re-read, no miss, no hold
            elif res.deferred_tilt:
                ledger.defer_tilt(seen_at, n_ok)      # too tilted for the tool now: wait for the pile to change, no miss
            elif res.jaw_refused:
                ledger.hold(seen_at, n_ok)            # issue #167: no room for the fingers now: wait for the pile to change, no miss
            else:
                if "covered" not in res.note:
                    ledger.miss(seen_at)
                ledger.hold(seen_at, n_ok)            # not before the pile has changed
            if s.park_mm is not None:             # clear the overhead camera's view of the pile
                t_park = now_s(arm)
                exc = park()
                res.cycle_s += now_s(arm) - t_park
                if exc is not None:               # a fault on the park ends the run here
                    res.stopped, res.error_code, res.fault_code, res.stop_reason = True, exc.error_code, exc.code, exc.stop_reason()
                    results.append(res)
                    log(f"RESULT pick {len(results)}: {det.path} ({det.model}) -> {placed_model}: STOPPED, {res.cycle_s:.1f} s, "
                        f"{res.note}; park: {exc.stop_reason()}")
                    stop_run(exc.stop_reason(), exc.code)
                    return res, True
            if "covered" in res.note and s.prefer_on_top:   # the neighbours lying on it are the phones to take next
                try:
                    on_top = [o for o in perception.find_phones()
                              if math.hypot(o.x - seen_at.x, o.y - seen_at.y) > 0.02 and overlap_fraction(seen_at, o) >= 0.1
                              and o.z_top >= seen_at.z_top - RANK_TOL_M]
                except Exception as exc:
                    on_top = []
                    results.on_top_errors += 1
                    log(f"RESULT   covered phone: neighbour search failed ({type(exc).__name__}: {exc})")
                results.on_top_looks += 1
                results.on_top_marked += len(on_top)
                for o in on_top:
                    ledger.prefer(o, n_ok)
                if on_top:
                    log(f"RESULT   covered phone at ({seen_at.x:.3f}, {seen_at.y:.3f}): {len(on_top)} neighbour(s) on top of it, taken first")
            results.append(res)
            log(f"RESULT pick {len(results)}: {det.path} ({det.model}) -> {placed_model}: SKIPPED at the hover, {res.cycle_s:.1f} s, {res.note}")
            return res, False
        if res.ok:
            # Placement check by path: only when paths are stable (detector boxes are numbered per
            # frame, so a box of the same name is another phone); the script scores against truth.
            after = None if (s.match_mm > 0 or res.rejected) else next((d for d in perception.find_phones() if d.path == res.path), None)
            zone_used = zones.get(placed_model, zone)
            if after is not None and s.verify_view_margin_m is not None and not G.in_camera_view(
                    zone_used[0], zone_used[1], G.PILE_CAMERA, s.verify_view_margin_m):
                after = None                          # the pad is not in the pile camera's view: no honest read-back
            if after is not None:
                err = math.hypot(after.x - zone_used[0], after.y - zone_used[1]) * 1000
                if err > s.land_tolerance_mm:
                    res.ok = False
                    res.note = f"landed {err:.0f} mm off the zone centre"
                else:
                    res.note = f"{err:.0f} mm off centre"
            if res.ok and res.rejected:
                spot = reject_spot_of(zones, len(results.rejected))
                results.rejected.append({"kind": res.rejected, "reason": res.reject_reason, "phones": res.phones, "from": (det.x, det.y),
                                         "spot": (spot[0], spot[1]), "pick": len(results) + 1, "cleanup": cleanup})
                results.setdowns.append({"x": spot[0], "y": spot[1], "zone": G.REJECT_ZONE})
                n_ok += 1
                what = ("a non-phone object (" + res.reject_reason.rsplit('/', 1)[-1] + ")" if res.rejected == "non-phone"
                        else f"a phone with no pad below the cap ({res.reject_reason})" if res.rejected == "no-destination"
                        else f"a unit of {res.phones} phones")
                log(f"RESULT   rejected: {what} "
                    f"set down flat in the reject area at ({spot[0]:.3f}, {spot[1]:.3f}), {len(results.rejected)} there")
            elif res.ok:
                stacks[placed_model] = stacks.get(placed_model, 0) + 1
                if s.max_stack and stacks[placed_model] >= s.max_stack - 2:
                    log(f"RESULT   warning: pad {placed_model} holds {stacks[placed_model]} phones, the limit is {s.max_stack}")
                n_ok += 1
                results.setdowns.append({"x": zone_used[0], "y": zone_used[1], "zone": placed_model})
        if res.non_phone_stray and not cleanup:
            results.non_phone_strays.append({"x": det.x, "y": det.y, "path": det.path, "det": seen_at})
            ledger.miss(seen_at, s.max_misses)        # the clean-up tries it once more; the pile loop does not
        if not res.ok and not cleanup:
            ledger.miss(seen_at)
        results.append(res)
        swapped = f" (aimed at {det.path})" if res.path != det.path else ""
        detour = f", station detour {res.detour_s:.1f} s" if res.station_used else ""
        refused = f", REFUSED code {res.refused_code}" if res.refused_code else ""
        log(f"RESULT pick {len(results)}: {res.path} ({res.model}){swapped} -> {placed_model}: {'OK' if res.ok else 'FAILED'}, "
            f"{res.cycle_s:.1f} s{detour}{refused}, {res.note}, stack {stacks.get(placed_model, 0)}")
        if getattr(arm, "wall_clock", False) and getattr(arm, "moves", None):
            recent = arm.moves[-9:]
            log("RESULT   moves (kind, code, s, max target step deg): " + "; ".join(
                f"{m.get('kind')} {m.get('code')} {m.get('sim_s', 0):.1f}s {m.get('ang_err_deg', 0):.1f}" for m in recent))
        return res, False

    def make_order():
        """This round's candidates: (what perception offers, the loop's order after its own filters and fallbacks)."""
        nonlocal last_item_now
        last_item_now = None
        for look in range(max(1, s.final_looks)):
            offered = perception.pick_order()
            order = [d for d in offered
                     if ledger.misses(d) < s.max_misses and not ledger.held(d, n_ok) and not in_a_zone(d)   # sorted phones stay sorted
                     and not (not pads_of(G.UNKNOWN_ZONE, zones) and trips.trips(d.x, d.y) >= UC.TRIPS_TO_UNKNOWN)]  # a rejected unit with no unknown pad: the operator's
            order.sort(key=lambda d: not ledger.preferred(d, n_ok))      # the phone found lying on a covered one comes first (stable)
            if order or offered:
                break
            if look + 1 < s.final_looks:
                log("RESULT   nothing offered, looking again")
        if not order and offered and s.tilt_approach:
            # The last phone on the table was deferred as too tilted: the last-item rule (issue #21, PLAN.md "Phone on its edge").
            table = [d for d in perception.find_phones() if not in_a_zone(d)]
            if len(table) == 1 and ledger.tilt_deferred(table[0]) and ledger.misses(table[0]) < s.max_misses:
                pol = s.tilt_last_item
                if pol == "nudge" and results.nudges >= s.tilt_max_nudges:
                    pol = "try"
                last_item_now = pol
                log(f"RESULT   last phone on the table is the deferred tilted one: last-item rule {pol}")
                return offered, table
        if not order and offered:
            # Every free phone is held or out of tries: try the highest covered phone rather than
            # stop with a heap still standing (a pile of 20 can show one free phone at a time).
            seen = [d for d in perception.find_phones() if d.covered and d.path not in {o.path for o in offered}
                    and ledger.misses(d) < s.max_misses and not ledger.held(d, n_ok) and not in_a_zone(d)]
            seen.sort(key=lambda d: (-round(d.z_top, 3), d.tilt_deg))
            if seen:
                log(f"RESULT   free phones all held: trying the highest of {len(seen)} covered ones")
                order = seen
        return offered, order

    mode = prescan_mode(s)
    planner = None
    if mode == "triggered":
        if callable(s.prescan):
            from cell import prescan_plan as PP
            planner = PP.TriggeredPrescan(s.prescan, s, getattr(s.prescan, "centre", G.PILE_CENTRE), log=log,
                                          flagged=getattr(perception, "was_flagged", None), sigma_m=float(getattr(perception, "sigma_m", 0.0) or 0.0),
                                          preferred=lambda d: ledger.preferred(d, n_ok))
            try:
                s.prescan.planner = planner       # reachable when sort_pile ends in an exception (scenario-v1's wall budget)
            except AttributeError:
                pass
        else:
            results.prescan_unwired = True
            log("RESULT   warning: SortSettings.prescan_mode is triggered but nothing wired the scan (DetectorLoop.use_prescan); no pre-scan")
    results.prescan_planner = planner
    if s.pile_top_fn is not None and callable(s.prescan) and getattr(s.prescan, "min_tcp_fn", False) is None:
        # the pre-scan's lowest TCP and its park follow the loop's pile heights (tall piles only; None: 0.15 m as before)
        s.prescan.min_tcp_fn = lambda: (pile["h"].hover_mm / 1000.0) if pile["h"].tall else None
    if mode != "off" and callable(s.prescan) and hasattr(s.prescan, "auto_recover"):
        try:
            s.prescan.auto_recover = will_auto_recover(arm, s)     # the pre-scan's moves follow the loop's recovery policy
        except AttributeError:
            pass
    stopped = False
    def budget_left() -> bool:
        """issue #158 (FMEA S5): every row counts (the old rule), or with budget_attempts_only only the rows that reached the
        descent, with 3 x max_picks rows in all as the hard bound."""
        if not s.budget_attempts_only:
            return len(results) < s.max_picks
        return sum(1 for r in results if not r.skipped) < s.max_picks and len(results) < 3 * s.max_picks

    while budget_left():
        if record_lost():
            stopped = True
            break
        h_round = measure_heights("before the round")
        if not h_round.ok:                    # no move: the pile top is unknown or past the envelope (issues #114, #161)
            log(f"RESULT STOP: {h_round.reason}; nothing held, no move: the operator checks the pile and the overhead")
            stop_run(h_round.reason, h_round.code)
            stopped = True
            break
        try:
            # The pre-scan flies the arm outside pick_and_place (cell/topness.py): a fault there ends the run as well.
            if mode == "every_round":
                if callable(s.prescan):
                    s.prescan()
                elif not results.prescan_unwired:
                    results.prescan_unwired = True
                    log("RESULT   warning: SortSettings.prescan is on but nothing wired it (DetectorLoop.use_prescan); no pre-scan")
            elif planner is not None:
                planner.start_round()
            offered, order = make_order()
            if planner is not None and order:
                pick = planner.choose(order, offered, getattr(perception, "last_capture", None))
                if pick is None:                      # the cheap check set a trigger: scan now, plan afresh on the new order
                    planner.start_round()
                    offered, order = make_order()
                    pick = planner.choose(order, offered, getattr(perception, "last_capture", None)) if order else None
                if pick is not None:
                    order = [pick] + [d for d in order if d is not pick]
        except ControllerError as exc:
            log(f"RESULT   STOP: pre-scan: {exc}")
            stop_run("pre-scan " + exc.stop_reason(), exc.code)
            stopped = True
            break
        if not order:
            log(f"RESULT stop: perception offers {len(offered)} phones, {sum(1 for d in offered if ledger.misses(d) >= s.max_misses)} out of tries, "
                f"{sum(1 for d in offered if ledger.held(d, n_ok))} held as covered, {sum(1 for d in offered if in_a_zone(d))} in a zone")
            break
        det = order[0]
        brand = zone_of(det)
        if not pads_of(brand, zones):
            log(f"RESULT skip {det.path}: no zone for {brand}")
            ledger.miss(det, s.max_misses)
            continue
        dest = pick_destination(brand, zones, stacks, s, results.reserved)   # issue #75: the one capacity check (cell.capacity)
        if not dest.ok and pads_full_stops(brand):
            # issue #98 (owner, 2026-12-20 14:50 UTC): a capacity problem, not a scheduling one. The run stops here, at the
            # first phone of the full brand that would have been picked: no new pick, other brands are not sorted first.
            # Nothing is held (the last pick ended), so no vacuum call and no move: the arm stays at its hover or park.
            pads = pads_of(brand, zones)
            total = sum(stacks.get(p, 0) for p in pads)
            left: Dict[str, int] = {}
            for d in perception.find_phones():
                if not in_a_zone(d):
                    b = zone_of(d)
                    left[b] = left.get(b, 0) + 1
            if not left:
                left = {brand: 1}
            results.pads_full_stop = {"brand": brand, "path": det.path, "x": det.x, "y": det.y, "pads": len(pads), "stack": total,
                                      "left": sum(left.values()), "left_by_brand": left, "where": "pile"}
            results.operator_items.append(pads_full_item(brand, len(pads), total, s.max_stack, left))
            log(f"RESULT STOP: pads full for {brand} ({len(pads)} pad(s), {total} phones, limit {s.max_stack} each) at {det.path}; "
                f"{sum(left.values())} phone(s) left on the table {left}; no pick, nothing held: the operator empties or swaps the pads")
            stop_run(pads_full_reason(brand), CODE_PADS_FULL)
            stopped = True
            break
        if not dest.ok:
            pads = pads_of(brand, zones)
            total = sum(stacks.get(p, 0) for p in pads)
            results.pad_full.append({"path": det.path, "zone": brand, "x": det.x, "y": det.y, "stack": total})
            log(f"RESULT skip {det.path}: pads full for {brand} ({len(pads)} pad(s), {total} phones, limit {s.max_stack} each); left for the operator")
            ledger.miss(det, s.max_misses)
            continue
        model = dest.zone             # the brand's first pad below the cap; a full one-pad zone: an unknown pad below the cap
        h_pick = measure_heights("before the pick")       # the frame make_order just took
        if not h_pick.ok:
            log(f"RESULT STOP: {h_pick.reason}; nothing held, no move: the operator checks the pile and the overhead")
            stop_run(h_pick.reason, h_pick.code)
            stopped = True
            break
        seen = copy.copy(det)
        res, stop = attempt(det, model, len(order), last_item=last_item_now)
        if planner is not None:
            planner.after_pick(seen, res)
        if stop:
            stopped = True
            break

    short = (s.cleanup_on_shortfall and s.expected_phones is not None
             and sum(1 for r in results if r.ok and not r.rejected) + _rejected_phones(results) + len(results.pad_full) + len(results.unit_routed) < s.expected_phones)
    if not stopped and s.cleanup and (results.drops or results.non_phone_strays or s.cleanup_always or short):
        _cleanup_pass(arm, perception, zones, s, log, stacks, results, attempt, zone_of, scan_frame, overhead_all)
    elif results.drops and not s.cleanup:
        log(f"RESULT clean-up is off: {len(results.drops)} dropped phone(s) left on the table for the operator")
    if not results.cleanup_ran:               # no clean-up to try a released non-phone object once more: it is the operator's
        for n in results.non_phone_strays:
            results.operator_items.append(f"({n['x'] * 1000:.0f}, {n['y'] * 1000:.0f}) mm an object that is not a phone, the hold was not sound")
            results.nonphone_operator += 1
    if not pads_of(G.UNKNOWN_ZONE, zones):
        for r in trips.rows:
            if r["trips"] >= UC.TRIPS_TO_UNKNOWN:
                results.operator_items.append(f"({r['x'] * 1000:.0f}, {r['y'] * 1000:.0f}) mm not one phone (failed the one-phone test {r['trips']} times)")
    for u in results.unit_routed:             # one more phone than the placement counted, at least: the operator splits it
        results.operator_items.append(f"({u['x'] * 1000:.0f}, {u['y'] * 1000:.0f}) mm unit of more than one phone on the {u['zone']} pad "
                                      f"(failed the one-phone test twice: {u['reason']})")
    for ru in results.release_uncertain:      # issue #73: a phone probably on the pad, not counted: the operator checks it
        results.operator_items.append(f"pad {ru['zone']}: release not confirmed (pick {ru['pick']}), check the pad and its count")
    for pf in results.pad_full:
        results.operator_items.append(f"({pf['x'] * 1000:.0f}, {pf['y'] * 1000:.0f}) mm pads full for {pf['zone']} ({pf['stack']} phones, limit {s.max_stack} per pad)")
    _accounting(results, s, log)
    return results


def _rejected_phones(results) -> int:
    """The phones among the rejected: a refused unit holds at least two, a non-phone object none, a phone that had no pad
    below the cap (issue #75, kind "no-destination") one."""
    return (sum(max(2, e["phones"]) for e in results.rejected if e["kind"] == "unit")
            + sum(1 for e in results.rejected if e["kind"] == "no-destination"))


def _outcome_of(res) -> str:
    """One word for a pick's end (issue #75, SortResults.reservations): placed, rejected, dropped, stopped, abandoned, failed."""
    if res.stopped:
        return "stopped"
    if res.dropped:
        return "dropped"
    if res.ok and res.rejected:
        return "rejected"
    if res.ok:
        return "placed"
    if res.release_uncertain:
        return "release uncertain"
    if res.no_destination:
        return "no destination"
    if res.skipped or res.refused_code:
        return "abandoned"
    return "failed"


def _accounting(results, s, log):
    """One line that has to add up: expected phones = placed + operator items + unaccounted (a phone neither placed nor
    listed: still in the pile, covered or out of tries). A negative unaccounted means items were counted twice."""
    if s.expected_phones is None:
        return
    placed = sum(1 for r in results if r.ok and not r.rejected)
    operator = len(results.operator_items)
    rej_phones = _rejected_phones(results)
    rej_objects = sum(1 for e in results.rejected if e["kind"] == "non-phone")
    non_phone = rej_objects + results.nonphone_operator          # objects that are not among the N phones
    rej_count = rej_phones + rej_objects                          # a refused unit counts its phones, an object one
    left = s.expected_phones + non_phone - placed - rej_count - operator
    results.accounting = {"N": s.expected_phones, "placed": placed, "operator": operator, "unaccounted": max(0, left), "over": max(0, -left),
                          "operator_not_seen": sum(1 for o in results.operator_items if o == "not seen"),
                          "rejected": rej_count, "rejected_phones": rej_phones, "rejected_objects": rej_objects, "non_phone_objects": non_phone}
    tail = (f"; OVER by {-left}: more items than phones, some counted twice" if left < 0 else "; reconciles" if left == 0 else "; still in the pile or lost")
    pf = getattr(results, "pads_full_stop", None)
    if pf:                                     # issue #98: the stop's one operator item stands for every phone it left
        results.accounting["left_at_stop"] = pf["left"]
        tail += f"; stopped: pads full for {pf['brand']}, {pf['left']} phone(s) left in the {pf['where']}"
    if not results.rejected and not results.nonphone_operator:
        log(f"RESULT accounting: N {s.expected_phones} = placed {placed} + operator {operator} (not seen {results.accounting['operator_not_seen']}) + unaccounted {max(0, left)}" + tail)
    else:
        log(f"RESULT accounting: placed {placed} + rejected {rej_count} ({rej_phones} phones in refused units, {rej_objects} non-phone objects) "
            f"+ operator {operator} (not seen {results.accounting['operator_not_seen']}, non-phone {results.nonphone_operator}) + unaccounted {max(0, left)} "
            f"= N {s.expected_phones} + non-phone objects {non_phone}" + tail)


def _cleanup_pass(arm, perception, zones, s, log, stacks, results, attempt, zone_of, scan_frame, overhead_all):
    """The clean-up pass after the pile (see sort_pile): scan, merge, subtract placements, pick
    the strays, report what is left to the operator. A fault on any of its moves (a scan pose, a park) ends it at once
    with the stop reason (issue #71): no further move."""
    try:
        _cleanup_pass_body(arm, perception, zones, s, log, stacks, results, attempt, zone_of, scan_frame, overhead_all)
    except ControllerError as exc:
        log(f"RESULT   STOP: clean-up: {exc}")
        if not results.stop_reason:
            results.stop_reason, results.stop_code = "clean-up " + exc.stop_reason(), exc.code
            log(f"RESULT stop reason: {results.stop_reason}")
        results.cleanup_log["stopped"] = exc.stop_reason()


def _cleanup_pass_body(arm, perception, zones, s, log, stacks, results, attempt, zone_of, scan_frame, overhead_all):
    t0 = now_s(arm)
    results.cleanup_ran = True
    n_drops = len(results.drops)
    log(f"RESULT clean-up: starting, {n_drops} dropped phone(s), {len(results.setdowns)} set-downs recorded")
    codes_ok = lambda c: c == 0 or c in CODES_SOFT   # noqa: E731

    def fly(x, y, z):
        """A scan or park move, classified: a fault raises ControllerError (the pass ends); a refusal is skipped (nothing
        moved, the arm is at the last scan pose)."""
        c = arm.move_joint_space_to_pose_mm(x, y, z, yaw_deg=0.0, speed_deg_s=s.transit_deg_s, mvacc_deg_s2=s.transit_deg_s2)
        check_move(arm, s, c, f"clean-up move to ({x:.0f}, {y:.0f}, {z:.0f})")
        return c

    if s.on_cleanup_start is not None:
        s.on_cleanup_start()
    if s.park_mm is not None:                     # out of the overhead camera's view
        fly(*s.park_mm)
    # (b) the overhead camera over the whole table
    over = []
    try:
        over = list((overhead_all or perception.find_phones)())
    except Exception as exc:                      # a failed overhead frame must not end the clean-up
        log(f"RESULT   clean-up: overhead frame failed ({exc})")
    for d in over:
        d._scan = "overhead"
    # (a) the wrist camera over the work area
    poses = CL.scan_poses(tool_of(arm).tool_length, cam_height_m=s.scan_cam_height_m, reach=s.scan_reach_m)
    flown, frames, refused, wrist = 0, 0, 0, []
    # (a0) the predicted places first: where the wrist camera saw each fallen phone, else the TCP's ground point at the loss
    pred_spots = []
    for dr in results.drops:
        spot = dr.get("seen_at") or ((dr["tcp_mm"][0] / 1000, dr["tcp_mm"][1] / 1000) if dr.get("tcp_mm") else None)
        if spot is not None and all(math.hypot(spot[0] - p[0], spot[1] - p[1]) > 0.08 for p in pred_spots):
            pred_spots.append(spot)
    pred_wrist = []
    if scan_frame is not None and pred_spots:
        z_pred = max(100.0, (s.scan_cam_height_m - tool_of(arm).tool_length) * 1000.0)
        for (x, y) in pred_spots:
            if not (CL.SCAN_MIN_RADIUS_M < math.hypot(x, y) <= s.scan_reach_m):
                continue
            c = fly(x * 1000, y * 1000, z_pred)
            if not codes_ok(c):
                refused += 1
                continue
            flown += 1
            if s.scan_settle_s > 0 and hasattr(arm, "run"):
                arm.run(s.scan_settle_s)
            try:
                found = list(scan_frame())
            except Exception as exc:
                log(f"RESULT   clean-up: wrist frame at the predicted spot ({x:.3f}, {y:.3f}) failed ({exc})")
                continue
            frames += 1
            for d in found:
                d._scan = "wrist"
            pred_wrist.extend(found)
            log(f"RESULT   clean-up: predicted spot ({x:.3f}, {y:.3f}): {len(found)} detection(s)")
    near_pred = lambda d: any(math.hypot(d.x - p[0], d.y - p[1]) <= 0.15 for p in pred_spots)   # noqa: E731
    skip_full = False
    if (s.cleanup_early_exit and pred_spots and s.expected_phones is not None and len(pred_spots) >= len(results.drops) - 0 and scan_frame is not None):
        prov = CL.strays_of(CL.merge_detections(pred_wrist + over, s.stray_merge_mm), results.setdowns,
                            lambda sd: stacks.get(sd["zone"], 0) * G.PHONE_SIZE[2], s.placed_mm, zones)
        prov = [d for d in prov if not CL.not_a_phone_why(d, zones)]
        accounted = (sum(1 for r in results if r.ok and not r.rejected) + _rejected_phones(results) + len(results.pad_full) + len(results.unit_routed))
        if len(prov) >= len(results.drops) and all(near_pred(d) for d in prov) and accounted + len(prov) >= s.expected_phones:
            skip_full = True
            log(f"RESULT   clean-up: every drop is accounted for at its predicted spot ({len(prov)} found, {accounted} placed or rejected, "
                f"{s.expected_phones} expected): the full scan is skipped")
    wrist.extend(pred_wrist)
    if scan_frame is None:
        log("RESULT   clean-up: no wrist scan hook on this perception, the overhead alone")
    else:
        for (x, y, z) in ([] if skip_full else poses):
            c = fly(x, y, z)
            if not codes_ok(c):
                refused += 1
                log(f"RESULT   clean-up: pose ({x:.0f}, {y:.0f}, {z:.0f}) refused (code {c}), skipped")
                continue
            flown += 1
            if s.scan_settle_s > 0 and hasattr(arm, "run"):
                arm.run(s.scan_settle_s)
            try:
                found = list(scan_frame())
            except Exception as exc:
                import traceback
                tb = traceback.extract_tb(exc.__traceback__)[-1]
                log(f"RESULT   clean-up: wrist frame at ({x:.0f}, {y:.0f}) failed ({exc}; {tb.filename.rsplit('/', 1)[-1]}:{tb.lineno})")
                continue
            frames += 1
            for d in found:
                d._scan = "wrist"
            wrist.extend(found)
            log(f"RESULT   clean-up: pose {flown} ({x:.0f}, {y:.0f}, {z:.0f}): {len(found)} detection(s)")
        if s.park_mm is not None:
            fly(*s.park_mm)
    # merge across poses and cameras, then subtract the deliberate placements
    merged = CL.merge_detections(wrist + over, s.stray_merge_mm)
    why_not = {}
    for d in list(merged):
        why = CL.not_a_phone_why(d, zones)
        if why:
            why_not[why] = why_not.get(why, 0) + 1
            merged.remove(d)
    if why_not:
        log(f"RESULT   clean-up: ignored {sum(why_not.values())} detection(s) that are not loose phones: {why_not}")
    n_wrist = sum(1 for d in merged if getattr(d, "_scan", "") == "wrist")
    thick = lambda sd: stacks.get(sd["zone"], 0) * G.PHONE_SIZE[2]   # noqa: E731
    strays = CL.strays_of(merged, results.setdowns, thick, s.placed_mm, zones)
    # A non-phone object the loop let go (its hold was not sound) is tried once more even if the scans did not offer it.
    for n in results.non_phone_strays:
        if all(math.hypot(d.x - n["x"], d.y - n["y"]) * 1000 > s.stray_merge_mm for d in strays):
            stub = copy.copy(n["det"])
            stub._scan = "stub"
            strays.append(stub)
    results.strays_found = len(strays)
    results.drops_found_predicted = sum(1 for d in strays if near_pred(d) and getattr(d, "_scan", "") != "stub")
    results.drops_found_full = sum(1 for d in strays if not near_pred(d) and getattr(d, "_scan", "") != "stub")
    if results.drops:
        log(f"RESULT clean-up: {len(results.drops)} drop(s), {len(pred_spots)} predicted spot(s) ({sum(1 for d in results.drops if d.get('seen_at'))} seen by the wrist at the loss, "
            f"the rest from the TCP ground point); strays found at a predicted spot {results.drops_found_predicted}, by the full scan {results.drops_found_full}"
            + ("; full scan skipped" if skip_full else ""))
    log(f"RESULT clean-up: {len(wrist)} wrist detections in {frames} frames, {len(over)} overhead, {len(merged)} after merging "
        f"({n_wrist} seen by the wrist, {len(merged) - n_wrist} by the overhead only), {len(merged) - len(strays)} are placements, {len(strays)} strays")
    for d in strays:
        log(f"RESULT   stray: {d.path} at ({d.x:.3f}, {d.y:.3f}) top {d.z_top * 1000:.0f} mm, seen by {getattr(d, '_scan', '?')}, brand {d.brand}")
    t_scan = now_s(arm) - t0
    # (d) every stray is picked like a pile phone, (e) what cannot be is for the operator
    operator = []
    sorted_n, phantoms = 0, 0
    left_at_stop = 0                              # issue #98: strays not tried after the pads-full stop (listed in its one item)
    ordered = sorted(strays, key=lambda d: (d.x, d.y))
    for i_d, d in enumerate(ordered):
        r = math.hypot(d.x, d.y)
        if r > s.stray_reach_m or r < CL.SCAN_MIN_RADIUS_M:
            operator.append(f"({d.x * 1000:.0f}, {d.y * 1000:.0f}) mm out of reach ({r * 1000:.0f} mm from the base)")
            continue
        brand = zone_of(d)
        if not pads_of(brand, zones):
            operator.append(f"({d.x * 1000:.0f}, {d.y * 1000:.0f}) mm no pad for {brand}")
            continue
        dest = pick_destination(brand, zones, stacks, s, results.reserved)   # issue #75: the same check as the pile's
        if not dest.ok and pads_full_stops(brand):
            # issue #98: the clean-up follows the pile's rule: the pass stops at the first stray of a full brand, no new pick.
            pads = pads_of(brand, zones)
            total = sum(stacks.get(p, 0) for p in pads)
            rest = ordered[i_d:]
            left: Dict[str, int] = {}
            for o in rest:
                b = zone_of(o)
                left[b] = left.get(b, 0) + 1
            left_at_stop = len(rest)
            results.pads_full_stop = {"brand": brand, "path": d.path, "x": d.x, "y": d.y, "pads": len(pads), "stack": total,
                                      "left": left_at_stop, "left_by_brand": left, "where": "clean-up"}
            operator.append(pads_full_item(brand, len(pads), total, s.max_stack, left, where="the clean-up's strays"))
            log(f"RESULT STOP: clean-up: pads full for {brand} ({len(pads)} pad(s), {total} phones, limit {s.max_stack} each) at the stray "
                f"({d.x:.3f}, {d.y:.3f}); {left_at_stop} stray(s) left {left}; no pick, nothing held")
            if not results.stop_reason:
                results.stop_reason, results.stop_code = pads_full_reason(brand), CODE_PADS_FULL
                log(f"RESULT stop reason: {results.stop_reason}")
            break
        if not dest.ok:
            total = sum(stacks.get(p, 0) for p in pads_of(brand, zones))
            results.pad_full.append({"path": d.path, "zone": brand, "x": d.x, "y": d.y, "stack": total})
            log(f"RESULT clean-up: pads full for {brand} ({total} phones, limit {s.max_stack} each): the stray at ({d.x:.3f}, {d.y:.3f}) "
                f"is left for the operator")
            continue
        model = dest.zone
        if results.record_halt and getattr(results, "record_lost", None) is not None:
            results.record_lost()                 # issue #140, FMEA U1: no new pick without its record; the strays left are listed
            operator += [f"({o.x * 1000:.0f}, {o.y * 1000:.0f}) mm not tried: the batch record failed" for o in ordered[i_d:]]
            break
        log(f"RESULT clean-up: re-picking {d.model or '?'} / {d.brand} at ({d.x:.3f}, {d.y:.3f})")
        res, stop = attempt(d, model, len(strays), cleanup=True)
        if stop:
            operator.append(f"({d.x * 1000:.0f}, {d.y * 1000:.0f}) mm controller error {res.error_code}")
            break
        if res.ok and res.rejected:
            pass                                  # carried to the reject area: counted there
        elif res.no_destination:
            pass                                  # issue #75: no pad below the cap, listed as pads full (results.pad_full)
        elif res.ok:
            sorted_n += 1
        elif res.non_phone_stray:
            results.nonphone_operator += 1
            operator.append(f"({d.x * 1000:.0f}, {d.y * 1000:.0f}) mm an object that is not a phone, the hold was not sound twice")
        elif res.skipped and "no detection at the hover" in res.note:
            # the scan saw something and the wrist, at the hover, found nothing in two looks: a false detection (drops20 of
            # 2026-12-19 listed two such wrist readings beside the station as operator items). A real phone lost this way
            # still shows as the shortfall against expected_phones below, as "not seen".
            phantoms += 1
            log(f"RESULT   clean-up: nothing at ({d.x:.3f}, {d.y:.3f}) under the wrist camera, a false detection (seen by {getattr(d, '_scan', '?')})")
        else:
            operator.append(f"({d.x * 1000:.0f}, {d.y * 1000:.0f}) mm not picked up: {res.note or 'dropped again'}")
    results.strays_sorted = sorted_n
    # a dropped phone never found again
    if s.expected_phones is not None:
        accounted = (sum(1 for r in results if r.ok and not r.rejected) + _rejected_phones(results) + len(operator)
                     + len(results.pad_full) + len(results.unit_routed) + max(0, left_at_stop - 1))   # the stop's item covers its strays
        extra_objects = sum(1 for e in results.rejected if e["kind"] == "non-phone") + results.nonphone_operator
        unseen = max(0, s.expected_phones + extra_objects - sum(1 for e in results.rejected if e["kind"] == "non-phone") - accounted)
    else:
        unseen = max(0, n_drops - results.strays_found)
    if unseen:
        operator.extend(["not seen"] * unseen)
    results.operator_items = operator
    results.cleanup_log = {"poses": len(poses), "flown": flown, "refused": refused, "frames": frames, "wrist_detections": len(wrist),
                           "overhead_detections": len(over), "merged": len(merged), "strays": results.strays_found,
                           "sorted": sorted_n, "false_detections": phantoms, "predicted_spots": len(pred_spots), "found_predicted": results.drops_found_predicted,
                           "found_full_scan": results.drops_found_full, "full_scan_skipped": skip_full, "operator": len(operator), "scan_s": t_scan, "total_s": now_s(arm) - t0}
    log(f"RESULT clean-up: {len(poses)} poses planned, {flown} flown ({refused} refused), {frames} frames, {len(wrist)} wrist and {len(over)} overhead detections, "
        f"{results.strays_found} strays, {sorted_n} re-sorted, {phantoms} false detections; scan {t_scan:.0f} s, clean-up {now_s(arm) - t0:.0f} s")
    if operator:
        log(f"RESULT operator: {len(operator)} phone(s) to collect by hand: " + "; ".join(operator))


def summarize(results: List[PickResult]) -> str:
    done = [r for r in results if r.ok]
    skipped = [r for r in results if r.skipped]
    attempted = [r for r in results if not r.skipped]
    cycles = [r.cycle_s for r in done]
    if not results:
        return "no picks"
    mean = sum(cycles) / len(cycles) if cycles else float("nan")
    detours = [r.detour_s for r in results if r.station_used]
    station = f"; station detours {len(detours)}" + (f", mean {sum(detours) / len(detours):.1f} s" if detours else "")
    skips = f"; {len(skipped)} skipped at the hover ({sum(r.cycle_s for r in skipped):.1f} s)" if skipped else ""
    stopped = [r for r in results if r.stopped]
    stop = f"; STOPPED on controller error {stopped[-1].error_code} (left standing)" if stopped else ""
    reason = getattr(results, "stop_reason", "") or (stopped[-1].stop_reason if stopped else "")
    stop += f"; stop reason: {reason}" if reason else ""
    n_ref = sum(1 for r in results if r.refused_code and not r.stopped)
    stop += f"; refused picks {n_ref}" if n_ref else ""
    n_drop = sum(1 for r in results if r.dropped)
    stop += f"; dropped {n_drop}" if n_drop else ""
    n_tilt = sum(1 for r in results if r.tilted)
    n_def = sum(1 for r in results if r.deferred_tilt)
    n_nudge = sum(1 for r in results if r.nudged)
    if n_tilt or n_def or n_nudge:
        stop += f"; tilted picks {n_tilt} ({sum(1 for r in results if r.tilted and r.ok)} OK)" + (f", deferred {n_def}" if n_def else "") + (f", nudged {n_nudge}" if n_nudge else "")
    return (f"{len(done)} of {len(attempted)} picks succeeded; mean cycle {mean:.1f} s"
            + (f" (min {min(cycles):.1f}, max {max(cycles):.1f}), {3600 / mean:.0f} phones/hour" if cycles else "")
            + (station if detours else "") + skips + stop)
