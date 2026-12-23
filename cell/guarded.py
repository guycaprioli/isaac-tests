"""Guarded moves with the six-axis F/T sensor (area 4, force set-down): a straight descent that
stops on contact, written only against cell.arm.Arm (set_position with wait=False, get_state,
set_state, get_position, set_ft_sensor_zero, get_ft_sensor_data), so it runs on the fake arm, the
Isaac arm and, unchanged, the real 850 with the UFACTORY sensor.

Policy (the owner, 2026-12-19): the force reading is a safety backstop, never the planned release
or grip trigger. The caller plans the end of the descent (the release height above the estimated
stack top, the computed grip height); the sensor only stops the arm early when the tool meets
something before that height. Contact = the tool-axis force (Fz in the sensor frame) differs from
its value at the start of the slow segment by more than `threshold_n`. The start value is the
carried load after the zero, so the rule is the same with a phone on the cup (set-down) or without
(pick), and does not depend on the sensor's sign convention.

The stop is the SDK's: set_state(4) (stop, drop the queued motion) then set_state(0) (ready for the
next command). On the real controller the stop latency, not the 200 Hz sensor, sets how far past
the contact the arm goes; in the sim it is one physics step (1/60 s, 0.42 mm at 25 mm/s).

Terminal outcome (issue #72, external review finding 3). Command acceptance (set_position returning 0) is never
arrival. Every guarded descent ends in exactly one Outcome, decided from live reads:

* ARRIVED: the controller reads not moving (sleeping/ready) and a live position read puts the TCP within
  `arrive_tol_mm` of the commanded point.
* CONTACT: |Fz - baseline| over the threshold on `confirm` consecutive fresh samples, the baseline valid (finite,
  from live samples after the zero), and the stop verified (below).
* TIMEOUT: neither within 2 x the nominal time + 3 s.
* LOST_FEEDBACK: a state or position read failed, or no finite force sample for `stale_s` while the line runs.
* STALLED: the controller says moving but the TCP has not moved `stall_mm` in `stall_s` (away from the target).
* INTERRUPTED: the controller reads paused or stopped (looked at before the force, so a person's stop wins over a
  contact), or reads not moving short of the target once it was seen moving or the start-up grace is over (the move was
  accepted but did not run to its end). An idle read before that is a late start, not an end.
* LOAD_LOST: the caller's `watch` (the holding signal in a put-down) said the load is gone or unknown.
* STOP_FAILED: set_state(4) or set_state(0) returned an error, or the arm did not come to rest after the stop
  (stop_arm: within 0.5 s the state reads not moving and the position stays within 0.1 mm for 50 ms, and the
  TCP is within stop_drift_mm of the last position read before the stop was sent).
* NO_BASELINE: the zero failed or no finite force sample came back before the descent: refused, nothing moved.
* REJECTED: the move command itself returned non-zero (`code`; the caller classifies it, cell.motion_outcome).

A stop that somebody else sent (Studio, the controller) is never cleared: stop_arm sends "ready" only when the arm was
last seen neither paused nor stopped (issue 204, FMEA W18). `stop_ok` False means no further move may be sent, whatever
the outcome is called (W20).

The compliant press after a contact runs only after a verified stop, and not when the force is already at the press limit
or cannot be read (W16); a failed stop skips it and the outcome is STOP_FAILED. Outcomes other than ARRIVED and CONTACT carry a non-SDK code (GUARD_CODES, negative, never auto-recovered)
for cell.motion_outcome.ControllerError.
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from typing import Callable, List, Optional

from cell.arm import CODE_OK, STATE_MOVING, STATE_PAUSED, STATE_STOPPED, tool_down_rpy


class Outcome:
    ARRIVED = "arrived"
    CONTACT = "contact"
    TIMEOUT = "timeout"
    LOST_FEEDBACK = "lost feedback"
    STALLED = "stalled"
    INTERRUPTED = "interrupted"
    STOP_FAILED = "stop failed"
    NO_BASELINE = "no baseline"
    REJECTED = "rejected"
    LOAD_LOST = "load lost"


OK_OUTCOMES = (Outcome.ARRIVED, Outcome.CONTACT)
# Not SDK codes: what a guard outcome is called when it stops the run (cell.motion_outcome.ControllerError). Negative,
# so cell.motion_outcome never treats them as a positive controller code that auto-recovery could clear.
GUARD_CODES = {Outcome.TIMEOUT: -901, Outcome.LOST_FEEDBACK: -902, Outcome.STALLED: -903, Outcome.INTERRUPTED: -904,
               Outcome.STOP_FAILED: -905, Outcome.NO_BASELINE: -906, Outcome.LOAD_LOST: -908}
CODE_GUARD_UNAVAILABLE = -907      # guards on, no F/T sensor answering (cell.sorting refuses the pick before any motion)
# get_state values in which the arm does not run and must not be made ready by us: paused, stopped, and the SDK's 5 and 6
HELD_STATES = (STATE_PAUSED, STATE_STOPPED, 5, 6)
# How far the arm may run on after a stop was asked for: 3 mm, or this many seconds of the commanded speed when that is
# more. The 0.1 s is a guess until the stop latency is measured on the bench (issue 38, FMEA W15).
STOP_DRIFT_MM, STOP_ALLOW_S = 3.0, 0.1
REST_S = 0.05                      # at rest: no more than `still_mm` in this long; idle: no moving read in this long
PRESS_ARRIVE_MM = 0.2              # a press that was never seen moving counts as done only this close to its depth
WATCH_EVERY_S = 0.05               # how often guarded_descent asks its `watch`


@dataclass
class GuardResult:
    outcome: str = ""                  # Outcome.*: the terminal outcome, the only thing that says the descent ended well
    tripped: bool = False              # the force backstop saw a contact (z_contact_mm set), whatever happened after
    z_end_mm: float = float("nan")     # the planned end of the descent (TCP z)
    z_stop_mm: float = float("nan")    # where the TCP reads at the end (live read; nan when it cannot be read)
    xyz_stop_mm: Optional[tuple] = None    # the full live TCP read at the end
    z_contact_mm: Optional[float] = None   # TCP z at the sample that tripped
    peak_n: float = 0.0                # largest |Fz - baseline| seen during the slow descent (and press)
    baseline_n: float = float("nan")   # Fz at the start of the slow descent (the carried load after the zero)
    last_fz_n: Optional[float] = None  # the last fresh force sample
    press_mm: float = 0.0              # how far the compliant press went past the contact
    stop_ok: Optional[bool] = None     # the stop's verification (None: no stop was needed)
    seen: Optional[tuple] = None       # (state, (x, y, z)) at the last poll: a stop counts its run-on from there
    samples: int = 0
    t_s: float = 0.0
    code: int = 0                      # the set_position code (0, or what the controller said)
    note: str = ""
    trace: List[tuple] = field(default_factory=list)   # (z_mm, fz_rel) per sample when trace=True

    @property
    def ok(self) -> bool:
        """ARRIVED or CONTACT: the only outcomes after which a release or a grip may follow."""
        return self.outcome in OK_OUTCOMES

    @property
    def reached(self) -> bool:
        """The descent verifiably ran to its planned end with no contact."""
        return self.outcome == Outcome.ARRIVED

    @property
    def guard_code(self) -> int:
        """The non-SDK code of a failed outcome (0 for ARRIVED, CONTACT; the move code for REJECTED)."""
        if self.outcome == Outcome.REJECTED:
            return self.code
        return GUARD_CODES.get(self.outcome, 0)

    @property
    def early_mm(self) -> float:
        """How far above the planned end the contact came (0 when it did not trip)."""
        if not self.tripped or self.z_contact_mm is None:
            return 0.0
        return self.z_contact_mm - self.z_end_mm


def tick(arm, dt: float) -> None:
    """Let time pass for `dt` on any backend: one physics step on the sim, the virtual clock on the
    fake arm (and on a dry-run RealArm's shadow), a sleep on hardware."""
    if hasattr(arm, "step_once"):
        arm.step_once()
    elif hasattr(arm, "advance"):
        arm.advance(dt)
    elif getattr(arm, "shadow", None) is not None:
        arm.shadow.advance(dt)
    else:
        time.sleep(dt)


def clock(arm) -> float:
    if getattr(arm, "sim_time", None) is not None and not getattr(arm, "wall_clock", False):
        return float(arm.sim_time)
    if hasattr(arm, "now"):
        return float(arm.now())
    return time.monotonic()


def fz(arm) -> Optional[float]:
    """The tool-axis force, or None when the read failed or is not a finite number."""
    try:
        c, ft = arm.get_ft_sensor_data()
    except Exception:
        return None
    if c != CODE_OK or not ft or len(ft) < 3:
        return None
    try:
        v = float(ft[2])
    except (TypeError, ValueError):
        return None
    return v if math.isfinite(v) else None


def _xyz(arm) -> Optional[tuple]:
    """The live TCP (x, y, z) mm, or None when the read failed or is not finite."""
    try:
        c, pos = arm.get_position()
    except Exception:
        return None
    if c != CODE_OK or not pos or len(pos) < 3:
        return None
    try:
        p = tuple(float(v) for v in pos[:3])
    except (TypeError, ValueError):
        return None
    return p if all(math.isfinite(v) for v in p) else None


def _z(arm) -> float:
    p = _xyz(arm)
    return p[2] if p is not None else float("nan")


def _state(arm) -> Optional[int]:
    """The controller state, or None when the read failed."""
    try:
        c, st = arm.get_state()
    except Exception:
        return None
    return st if c == CODE_OK and isinstance(st, int) else None


def stop_drift_mm(speed_mm_s: float) -> float:
    """The run-on allowed after a stop at this speed (STOP_DRIFT_MM, STOP_ALLOW_S)."""
    return max(STOP_DRIFT_MM, STOP_ALLOW_S * float(speed_mm_s))


@dataclass
class Stop:
    verified: bool                     # the arm is at rest, no further than allowed from where the stop was asked for
    held: bool = False                 # somebody else paused or stopped it: it was not made ready again

    @property
    def words(self) -> str:
        return ("stop verified" if self.verified else "stop NOT VERIFIED: press the stop button") + (
            "; it was paused or stopped by somebody else and is left stopped" if self.held else "")


def stop_arm(arm, seen: Optional[tuple] = None, drift_mm: float = STOP_DRIFT_MM, poll_s: float = 0.005,
             still_mm: float = 0.1, settle_s: float = 0.5) -> Stop:
    """The SDK stop, set_state(4), then set_state(0) for the next command, verified: the calls return 0, and within
    `settle_s` the controller reads not moving while the live position stays within `still_mm` for REST_S (the arm
    decelerates over a few ms on the controller, a physics step or two in the sim; a shorter look would take a run-on at
    the touch speed for rest), at most `drift_mm` from
    where it was before the stop was sent (an arm that runs on and only then halts did not stop).

    `seen` is the caller's last (state, xyz), so that the stop goes out with no read before it; without it both are read
    first. An arm last seen paused or stopped, or in no known state, gets the stop (it drops the queued motion) and no
    set_state(0): what we did not stop we do not make ready. A stop by somebody else that shows after our set_state(0)
    is kept too. One that lands between our two calls reads the same as ours and cannot be told apart."""
    st, p_sent = seen if seen is not None else (_state(arm), _xyz(arm))
    held = st in HELD_STATES
    ready = st is not None and not held
    try:
        if arm.set_state(4) != CODE_OK or (ready and arm.set_state(0) != CODE_OK):
            return Stop(False, held)
    except Exception:
        return Stop(False, held)
    p_rest, t_rest = _xyz(arm), clock(arm)
    if p_rest is None or p_sent is None:
        return Stop(False, held)
    t_end = clock(arm) + settle_s
    while True:
        tick(arm, poll_s)
        st, p = _state(arm), _xyz(arm)
        if st is None or p is None or math.dist(p, p_sent) > drift_mm:
            return Stop(False, held)
        if st == STATE_MOVING or math.dist(p, p_rest) > still_mm:
            p_rest, t_rest = p, clock(arm)
        still = clock(arm) - t_rest >= REST_S - 1e-9
        if still and not (ready and st in HELD_STATES):
            return Stop(True, held)
        if clock(arm) > t_end:
            return Stop(still, held or still)          # still here: at rest, but not ready although we asked for it


def stop_verified(arm, **kw) -> bool:
    """stop_arm, only whether it was verified."""
    return stop_arm(arm, **kw).verified


def arm_answers(arm) -> bool:
    """Whether the arm can take a further move: the state reads, it is not moving, paused or stopped, and the position
    reads."""
    st = _state(arm)
    return st is not None and st != STATE_MOVING and st not in HELD_STATES and _xyz(arm) is not None


def _run(arm, x, y, z_to, yaw, speed, acc, threshold_n, baseline, poll_s, res: GuardResult, trace: bool, confirm: int = 1,
         arrive_tol_mm: float = 2.0, need_arrival: bool = True, stale_s: float = 0.05, stall_mm: float = 0.2,
         stall_s: float = 0.3, start_grace_s: float = 0.3, watch: Optional[Callable[[], str]] = None) -> str:
    """One non-blocking line to z_to while polling. Returns an Outcome: CONTACT (the caller stops and verifies),
    ARRIVED, TIMEOUT, LOST_FEEDBACK, STALLED, INTERRUPTED, LOAD_LOST or REJECTED. An idle read counts as an end only
    after the arm was seen moving, or `start_grace_s` after the command, and only when it lasts REST_S. With need_arrival False (the press, which goes
    "up to" its depth) a line that was seen moving and then stands still short of its end is ARRIVED too."""
    roll, pitch, yw = tool_down_rpy(yaw)
    p0 = _xyz(arm)
    if p0 is None:
        return Outcome.LOST_FEEDBACK
    st = _state(arm)
    if st in HELD_STATES:                  # the SDK would keep the move until the pause ends, then run it unasked
        res.seen = (st, p0)
        res.note = "the arm is paused or stopped by somebody else: nothing sent"
        return Outcome.INTERRUPTED
    res.code = arm.set_position(x=x, y=y, z=z_to, roll=roll, pitch=pitch, yaw=yw, speed=speed, mvacc=acc, wait=False)
    if res.code != CODE_OK:
        return Outcome.REJECTED
    goal = (float(x), float(y), float(z_to))
    t_cmd = clock(arm)
    limit = t_cmd + 2.0 * math.dist(p0, goal) / max(speed, 1e-3) + 3.0
    last_f_t = last_w_t = t_cmd
    mark_p, mark_t = p0, t_cmd
    started = False
    idle_t = None                          # since when the controller has read idle
    over = 0
    why = ""
    while True:
        tick(arm, poll_s)
        t = clock(arm)
        f = fz(arm)
        res.samples += 1
        if watch is not None and t - last_w_t >= WATCH_EVERY_S:
            last_w_t = t
            why = watch()
        p = _xyz(arm)
        st = _state(arm)                   # last, so that nothing is read between it and a stop
        res.seen = (st, p if p is not None else (res.seen[1] if res.seen else p0))
        if st is None or p is None:
            res.note = "state read failed" if st is None else "position read failed"
            return Outcome.LOST_FEEDBACK
        if f is not None:
            last_f_t = t
            res.last_fz_n = f
            rel = abs(f - baseline)
            res.peak_n = max(res.peak_n, rel)
            if trace:
                res.trace.append((round(p[2], 2), round(f - baseline, 2)))
            over = over + 1 if rel > threshold_n else 0
        if st in HELD_STATES:
            res.note = f"controller {'paused' if st == STATE_PAUSED else 'stopped'} at z {p[2]:.1f} (goal {z_to:.1f})"
            return Outcome.INTERRUPTED
        if f is not None and over >= confirm:
            return Outcome.CONTACT
        if f is None and t - last_f_t > stale_s:
            res.note = f"no force sample for {t - last_f_t:.3f} s while moving"
            return Outcome.LOST_FEEDBACK
        if why:
            res.note = f"{why} at z {p[2]:.1f} (goal {z_to:.1f})"
            return Outcome.LOAD_LOST
        at_goal = math.dist(p, goal) <= arrive_tol_mm
        idle_t = None if st == STATE_MOVING else t if idle_t is None else idle_t
        if st == STATE_MOVING:
            started = True
            if math.dist(p, mark_p) > stall_mm or at_goal:      # settling at the goal is not a stall
                mark_p, mark_t = p, t
            elif t - mark_t > stall_s:
                res.note = f"moving for {t - mark_t:.2f} s with the TCP still at z {p[2]:.1f} (goal {z_to:.1f})"
                return Outcome.STALLED
        elif (started or t - t_cmd > start_grace_s) and t - idle_t >= REST_S - 1e-9:
            if at_goal or (started and not need_arrival):
                return Outcome.ARRIVED
            res.note = f"not moving at z {p[2]:.1f}, {math.dist(p, goal):.1f} mm from the goal"
            return Outcome.INTERRUPTED
        if t > limit:
            res.note = f"timeout at z {p[2]:.1f} (goal {z_to:.1f})"
            return Outcome.TIMEOUT


def guarded_descent(arm, x: float, y: float, z_end: float, yaw: float, speed: float = 25.0, acc: float = 500.0,
                    threshold_n: float = 3.0, press_mm: float = 0.0, press_max_n: float = 10.0,
                    settle_s: float = 0.1, poll_s: float = 0.005, zero: bool = True, trace: bool = False,
                    confirm: int = 2, arrive_tol_mm: float = 2.0, stale_s: float = 0.05, stall_mm: float = 0.2,
                    stall_s: float = 0.3, watch: Optional[Callable[[], str]] = None) -> GuardResult:
    """From where the tool is (already over (x, y), a little above the expected contact), straight
    down to `z_end` mm at `speed` mm/s, polling the F/T sensor; stop at once when |Fz - baseline|
    exceeds `threshold_n` on `confirm` consecutive samples (2: one stray sample does not stop it; it costs
    one sample period, 5 ms on the real sensor, one physics step in the sim). With `press_mm` > 0, after a trip and a
    verified stop go on down up to that far (never below z_end) while the force stays under `press_max_n` (a compliant
    press for a cup seal). `watch` is asked every WATCH_EVERY_S; a non-empty answer (why) stops the line as LOAD_LOST, or,
    when the stop shows somebody else's, INTERRUPTED. Returns a GuardResult whose `outcome` is the terminal Outcome (module docstring); the arm is
    left where it stopped."""
    res = GuardResult(z_end_mm=float(z_end))
    t0 = clock(arm)

    def done(outcome, note=""):
        res.outcome = outcome
        if note:
            res.note = (res.note + "; " if res.note else "") + note
        p = _xyz(arm)
        res.xyz_stop_mm = p
        res.z_stop_mm = p[2] if p is not None else float("nan")
        res.t_s = clock(arm) - t0
        return res

    if zero:
        try:
            cz = arm.set_ft_sensor_zero()
        except Exception:
            cz = None
        if cz != CODE_OK:
            return done(Outcome.NO_BASELINE, f"sensor zero returned {cz}: refused before any motion")
    n_settle = max(1, int(round(settle_s / max(poll_s, 1e-3))))
    vals = []
    t_end = clock(arm) + settle_s
    for _ in range(10 * n_settle):
        tick(arm, poll_s)
        f = fz(arm)
        if f is not None:
            vals.append(f)
        if clock(arm) >= t_end:
            break
    if not vals:
        return done(Outcome.NO_BASELINE, "no force sample before the descent: refused before any motion")
    vals = vals[-5:]
    res.baseline_n = sorted(vals)[len(vals) // 2]
    res.last_fz_n = vals[-1]
    kw = dict(arrive_tol_mm=arrive_tol_mm, stale_s=stale_s, stall_mm=stall_mm, stall_s=stall_s, watch=watch)
    out = _run(arm, x, y, z_end, yaw, speed, acc, threshold_n, res.baseline_n, poll_s, res, trace, confirm, **kw)
    if out == Outcome.REJECTED:
        return done(out, f"move code {res.code}")
    if out == Outcome.ARRIVED:
        return done(out)

    def stop():
        s = stop_arm(arm, res.seen, stop_drift_mm(speed), poll_s)
        res.stop_ok = s.verified
        return s

    if out == Outcome.CONTACT:
        res.z_contact_mm = res.seen[1][2]
        res.tripped = True
        s = stop()
        if not s.verified:
            return done(Outcome.STOP_FAILED, "the stop after the contact was not verified: no press")
        if s.held:
            return done(Outcome.INTERRUPTED, "paused or stopped by somebody else right after the contact: no press")
        if press_mm > 0:
            z_press = max(z_end, res.z_contact_mm - press_mm)
            at_contact, now = res.last_fz_n, fz(arm)
            t_end = clock(arm) + stale_s
            while now is None and clock(arm) < t_end:
                tick(arm, poll_s)
                now = fz(arm)
            if now is None:
                return done(Outcome.LOST_FEEDBACK, "no force sample after the stop: no press")
            res.last_fz_n = now
            res.peak_n = max(res.peak_n, abs(now - res.baseline_n))
            force = max(abs(at_contact - res.baseline_n), abs(now - res.baseline_n))
            if force >= press_max_n:
                return done(Outcome.CONTACT, f"{force:.1f} N at the contact, the press limit is {press_max_n:.1f}: no press")
            if z_press < res.z_contact_mm - 0.05:
                out2 = _run(arm, x, y, z_press, yaw, speed, acc, press_max_n, res.baseline_n, poll_s, res, trace,
                            need_arrival=False, **{**kw, "arrive_tol_mm": min(arrive_tol_mm, PRESS_ARRIVE_MM)})
                if out2 == Outcome.REJECTED:
                    return done(out2, f"press move code {res.code}")
                if out2 != Outcome.ARRIVED:
                    s = stop()
                    if out2 != Outcome.CONTACT:
                        return done(out2, "in the press" + ("" if s.verified else "; the stop was not verified"))
                    if not s.verified:
                        return done(Outcome.STOP_FAILED, "the stop at the press force was not verified")
                    if s.held:
                        return done(Outcome.INTERRUPTED, "paused or stopped by somebody else in the press")
                z_now = _z(arm)
                res.press_mm = max(0.0, res.z_contact_mm - z_now) if math.isfinite(z_now) else 0.0
        return done(Outcome.CONTACT)
    # TIMEOUT, LOST_FEEDBACK, STALLED, INTERRUPTED, LOAD_LOST: stop the line; a stop that fails after a timeout or an
    # interruption (where the arm still answered) makes it STOP_FAILED, the worse of the two. The others keep their name:
    # stop_ok says that the arm may still be moving.
    s = stop()
    if not s.verified and out in (Outcome.TIMEOUT, Outcome.INTERRUPTED):
        return done(Outcome.STOP_FAILED, f"{out}, then the stop was not verified")
    if s.held and out != Outcome.INTERRUPTED:
        return done(Outcome.INTERRUPTED, f"{out}, then paused or stopped by somebody else")
    return done(out, "" if s.verified else "the stop was not verified")
