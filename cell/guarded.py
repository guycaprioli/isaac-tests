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
"""
from __future__ import annotations

import time
from dataclasses import dataclass, field
from typing import List, Optional

from cell.arm import CODE_OK, STATE_MOVING, tool_down_rpy


@dataclass
class GuardResult:
    tripped: bool = False              # the force backstop stopped the descent before its end
    reached: bool = False              # the descent ran to its planned end with no trip
    z_end_mm: float = float("nan")     # the planned end of the descent (TCP z)
    z_stop_mm: float = float("nan")    # where the TCP stopped (after a trip: after the press, if any)
    z_contact_mm: Optional[float] = None   # TCP z at the sample that tripped
    peak_n: float = 0.0                # largest |Fz - baseline| seen during the slow descent (and press)
    baseline_n: float = 0.0            # Fz at the start of the slow descent (the carried load after the zero)
    press_mm: float = 0.0              # how far the compliant press went past the contact
    samples: int = 0
    t_s: float = 0.0
    code: int = 0                      # the set_position code (0, or what the controller said)
    note: str = ""
    trace: List[tuple] = field(default_factory=list)   # (z_mm, fz_rel) per sample when trace=True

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
    c, ft = arm.get_ft_sensor_data()
    if c != CODE_OK or not ft or len(ft) < 3:
        return None
    return float(ft[2])


def _z(arm) -> float:
    c, pos = arm.get_position()
    return float(pos[2]) if c == CODE_OK and pos else float("nan")


def _moving(arm) -> bool:
    c, st = arm.get_state()
    return c == CODE_OK and st == STATE_MOVING


def _stop(arm) -> None:
    arm.set_state(4)
    arm.set_state(0)


def _run(arm, x, y, z_to, yaw, speed, acc, threshold_n, baseline, poll_s, res: GuardResult, trace: bool, confirm: int = 1):
    """One non-blocking line to z_to while polling: returns 'trip', 'reached' or 'timeout'."""
    roll, pitch, yw = tool_down_rpy(yaw)
    z0 = _z(arm)
    res.code = arm.set_position(x=x, y=y, z=z_to, roll=roll, pitch=pitch, yaw=yw, speed=speed, mvacc=acc, wait=False)
    if res.code != CODE_OK:
        return "error"
    limit = clock(arm) + 2.0 * abs(z0 - z_to) / max(speed, 1e-3) + 3.0
    over = 0
    while True:
        tick(arm, poll_s)
        f = fz(arm)
        res.samples += 1
        if f is not None:
            rel = abs(f - baseline)
            res.peak_n = max(res.peak_n, rel)
            if trace:
                res.trace.append((round(_z(arm), 2), round(f - baseline, 2)))
            over = over + 1 if rel > threshold_n else 0
            if over >= confirm:
                return "trip"
        if not _moving(arm):
            return "reached"
        if clock(arm) > limit:
            return "timeout"


def guarded_descent(arm, x: float, y: float, z_end: float, yaw: float, speed: float = 25.0, acc: float = 500.0,
                    threshold_n: float = 3.0, press_mm: float = 0.0, press_max_n: float = 10.0,
                    settle_s: float = 0.1, poll_s: float = 0.005, zero: bool = True, trace: bool = False,
                    confirm: int = 2) -> GuardResult:
    """From where the tool is (already over (x, y), a little above the expected contact), straight
    down to `z_end` mm at `speed` mm/s, polling the F/T sensor; stop at once when |Fz - baseline|
    exceeds `threshold_n` on `confirm` consecutive samples (2: one stray sample does not stop it; it costs
    one sample period, 5 ms on the real sensor, one physics step in the sim). With `press_mm` > 0, after a trip go on down up to that far (never below
    z_end) while the force stays under `press_max_n` (a compliant press for a cup seal). Returns a
    GuardResult; the arm is left where it stopped."""
    res = GuardResult(z_end_mm=float(z_end))
    t0 = clock(arm)
    if zero:
        arm.set_ft_sensor_zero()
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
    vals = vals[-5:] or [0.0]
    res.baseline_n = sorted(vals)[len(vals) // 2]
    out = _run(arm, x, y, z_end, yaw, speed, acc, threshold_n, res.baseline_n, poll_s, res, trace, confirm)
    if out == "trip":
        res.z_contact_mm = _z(arm)
        _stop(arm)
        res.tripped = True
        if press_mm > 0:
            z_press = max(z_end, res.z_contact_mm - press_mm)
            if z_press < res.z_contact_mm - 0.05:
                out2 = _run(arm, x, y, z_press, yaw, speed, acc, press_max_n, res.baseline_n, poll_s, res, trace)
                if out2 in ("trip", "timeout"):
                    _stop(arm)
                res.press_mm = max(0.0, res.z_contact_mm - _z(arm))
    elif out == "reached":
        res.reached = True
    elif out == "timeout":
        _stop(arm)
        res.note = "timeout"
    else:
        res.note = f"move code {res.code}"
    res.z_stop_mm = _z(arm)
    res.t_s = clock(arm) - t0
    return res
