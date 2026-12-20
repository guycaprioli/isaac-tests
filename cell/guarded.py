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
* INTERRUPTED: the controller reads paused or stopped before arrival, or reads not moving short of the target once
  the start-up grace is over (the move was accepted but did not run to its end).
* STOP_FAILED: set_state(4) or set_state(0) returned an error, or the arm did not come to rest after the stop
  (stop_verified: within 0.5 s the state reads not moving and two reads one poll apart agree within 0.1 mm, and the
  TCP is within 3 mm of where the stop was sent).
* NO_BASELINE: the zero failed or no finite force sample came back before the descent: refused, nothing moved.
* REJECTED: the move command itself returned non-zero (`code`; the caller classifies it, cell.motion_outcome).

The compliant press after a contact runs only after a verified stop; a failed stop skips it and the outcome is
STOP_FAILED. Outcomes other than ARRIVED and CONTACT carry a non-SDK code (GUARD_CODES, negative, never auto-recovered)
for cell.motion_outcome.ControllerError.
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from typing import List, Optional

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


OK_OUTCOMES = (Outcome.ARRIVED, Outcome.CONTACT)
# Not SDK codes: what a guard outcome is called when it stops the run (cell.motion_outcome.ControllerError). Negative,
# so cell.motion_outcome never treats them as a positive controller code that auto-recovery could clear.
GUARD_CODES = {Outcome.TIMEOUT: -901, Outcome.LOST_FEEDBACK: -902, Outcome.STALLED: -903, Outcome.INTERRUPTED: -904,
               Outcome.STOP_FAILED: -905, Outcome.NO_BASELINE: -906}
CODE_GUARD_UNAVAILABLE = -907      # guards on, no F/T sensor answering (cell.sorting refuses the pick before any motion)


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


def stop_verified(arm, poll_s: float = 0.005, still_mm: float = 0.1, settle_s: float = 0.5, drift_mm: float = 3.0) -> bool:
    """The SDK stop (set_state(4), then set_state(0) for the next command), verified: both calls return 0, and within
    `settle_s` the controller reads not moving while two live position reads one poll apart differ by at most
    `still_mm` (the arm decelerates over a few ms on the controller, a physics step or two in the sim), at most
    `drift_mm` from where the stop was sent (an arm that runs on and only then halts did not stop)."""
    try:
        if arm.set_state(4) != CODE_OK:
            return False
        if arm.set_state(0) != CODE_OK:
            return False
    except Exception:
        return False
    p_stop = _xyz(arm)
    if p_stop is None:
        return False
    t_end = clock(arm) + settle_s
    prev = p_stop
    while True:
        tick(arm, poll_s)
        st, p = _state(arm), _xyz(arm)
        if st is None or p is None:
            return False
        if math.dist(p, p_stop) > drift_mm:
            return False
        if st != STATE_MOVING and math.dist(p, prev) <= still_mm:
            return True
        if clock(arm) > t_end:
            return False
        prev = p


def arm_answers(arm) -> bool:
    """Whether the arm can take a further move: the state reads, it is not moving, and the position reads."""
    st = _state(arm)
    return st is not None and st not in (STATE_MOVING, STATE_PAUSED) and _xyz(arm) is not None


def _run(arm, x, y, z_to, yaw, speed, acc, threshold_n, baseline, poll_s, res: GuardResult, trace: bool, confirm: int = 1,
         arrive_tol_mm: float = 2.0, need_arrival: bool = True, stale_s: float = 0.05, stall_mm: float = 0.2,
         stall_s: float = 0.3, start_grace_s: float = 0.3) -> str:
    """One non-blocking line to z_to while polling. Returns an Outcome: CONTACT (the caller stops and verifies),
    ARRIVED, TIMEOUT, LOST_FEEDBACK, STALLED, INTERRUPTED or REJECTED. With need_arrival False (the press, which goes
    "up to" its depth) a not-moving read anywhere ends it as ARRIVED."""
    roll, pitch, yw = tool_down_rpy(yaw)
    p0 = _xyz(arm)
    if p0 is None:
        return Outcome.LOST_FEEDBACK
    res.code = arm.set_position(x=x, y=y, z=z_to, roll=roll, pitch=pitch, yaw=yw, speed=speed, mvacc=acc, wait=False)
    if res.code != CODE_OK:
        return Outcome.REJECTED
    goal = (float(x), float(y), float(z_to))
    t_cmd = clock(arm)
    limit = t_cmd + 2.0 * math.dist(p0, goal) / max(speed, 1e-3) + 3.0
    last_f_t = t_cmd
    mark_p, mark_t = p0, t_cmd
    started = False
    over = 0
    while True:
        tick(arm, poll_s)
        t = clock(arm)
        f = fz(arm)
        res.samples += 1
        st = _state(arm)
        p = _xyz(arm)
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
            if over >= confirm:
                return Outcome.CONTACT
        elif t - last_f_t > stale_s:
            res.note = f"no force sample for {t - last_f_t:.3f} s while moving"
            return Outcome.LOST_FEEDBACK
        at_goal = math.dist(p, goal) <= arrive_tol_mm
        if st == STATE_MOVING:
            started = True
            if math.dist(p, mark_p) > stall_mm or at_goal:      # settling at the goal is not a stall
                mark_p, mark_t = p, t
            elif t - mark_t > stall_s:
                res.note = f"moving for {t - mark_t:.2f} s with the TCP still at z {p[2]:.1f} (goal {z_to:.1f})"
                return Outcome.STALLED
        elif st in (STATE_PAUSED, STATE_STOPPED):
            res.note = f"controller {'paused' if st == STATE_PAUSED else 'stopped'} at z {p[2]:.1f} (goal {z_to:.1f})"
            return Outcome.INTERRUPTED
        else:
            if at_goal or not need_arrival:
                return Outcome.ARRIVED
            if started or t - t_cmd > start_grace_s:
                res.note = f"not moving at z {p[2]:.1f}, {math.dist(p, goal):.1f} mm from the goal"
                return Outcome.INTERRUPTED
        if t > limit:
            res.note = f"timeout at z {p[2]:.1f} (goal {z_to:.1f})"
            return Outcome.TIMEOUT


def guarded_descent(arm, x: float, y: float, z_end: float, yaw: float, speed: float = 25.0, acc: float = 500.0,
                    threshold_n: float = 3.0, press_mm: float = 0.0, press_max_n: float = 10.0,
                    settle_s: float = 0.1, poll_s: float = 0.005, zero: bool = True, trace: bool = False,
                    confirm: int = 2, arrive_tol_mm: float = 2.0, stale_s: float = 0.05, stall_mm: float = 0.2,
                    stall_s: float = 0.3) -> GuardResult:
    """From where the tool is (already over (x, y), a little above the expected contact), straight
    down to `z_end` mm at `speed` mm/s, polling the F/T sensor; stop at once when |Fz - baseline|
    exceeds `threshold_n` on `confirm` consecutive samples (2: one stray sample does not stop it; it costs
    one sample period, 5 ms on the real sensor, one physics step in the sim). With `press_mm` > 0, after a trip and a
    verified stop go on down up to that far (never below z_end) while the force stays under `press_max_n` (a compliant
    press for a cup seal). Returns a GuardResult whose `outcome` is the terminal Outcome (module docstring); the arm is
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
    kw = dict(arrive_tol_mm=arrive_tol_mm, stale_s=stale_s, stall_mm=stall_mm, stall_s=stall_s)
    out = _run(arm, x, y, z_end, yaw, speed, acc, threshold_n, res.baseline_n, poll_s, res, trace, confirm, **kw)
    if out == Outcome.REJECTED:
        return done(out, f"move code {res.code}")
    if out == Outcome.ARRIVED:
        return done(out)
    if out == Outcome.CONTACT:
        res.z_contact_mm = _z(arm)
        res.tripped = True
        res.stop_ok = stop_verified(arm, poll_s)
        if not res.stop_ok:
            return done(Outcome.STOP_FAILED, "the stop after the contact was not verified: no press")
        if press_mm > 0:
            z_press = max(z_end, res.z_contact_mm - press_mm)
            if z_press < res.z_contact_mm - 0.05:
                out2 = _run(arm, x, y, z_press, yaw, speed, acc, press_max_n, res.baseline_n, poll_s, res, trace,
                            need_arrival=False, **kw)
                if out2 == Outcome.REJECTED:
                    return done(out2, f"press move code {res.code}")
                if out2 not in (Outcome.ARRIVED, Outcome.CONTACT):
                    res.stop_ok = stop_verified(arm, poll_s)
                    return done(out2, "in the press")
                if out2 == Outcome.CONTACT:
                    res.stop_ok = stop_verified(arm, poll_s)
                    if not res.stop_ok:
                        return done(Outcome.STOP_FAILED, "the stop at the press force was not verified")
                z_now = _z(arm)
                res.press_mm = max(0.0, res.z_contact_mm - z_now) if math.isfinite(z_now) else 0.0
        return done(Outcome.CONTACT)
    # TIMEOUT, LOST_FEEDBACK, STALLED, INTERRUPTED: stop the line; a stop that fails after a timeout or an interruption
    # (where the arm still answered) makes it STOP_FAILED, the worse of the two.
    res.stop_ok = stop_verified(arm, poll_s)
    if not res.stop_ok and out in (Outcome.TIMEOUT, Outcome.INTERRUPTED):
        return done(Outcome.STOP_FAILED, f"{out}, then the stop was not verified")
    return done(out, "" if res.stop_ok else "the stop was not verified")
