"""Speed profiles for the simulated arm's straight lines (cell/arm_sim.py): a trapezoid for one
line, and a chain of trapezoids for consecutive lines that run into one another without a stop,
the way the controller blends a `set_position(..., radius=r, wait=False)` into the next line
(PLAN-v2 area 4 step 2, the blended approach). No third-party imports.
"""
from __future__ import annotations

import math
from typing import Callable, List, Sequence, Tuple


def trapezoid(total: float, vmax: float, acc: float) -> Tuple[float, Callable[[float], float]]:
    """Duration and a progress function s(t) in [0, 1] for a distance `total` at most `vmax`
    fast with acceleration `acc`, from rest to rest (triangular when the distance is short)."""
    if total <= 1e-9:
        return 0.0, (lambda t: 1.0)
    t_acc = vmax / acc
    d_acc = 0.5 * acc * t_acc ** 2
    if 2 * d_acc >= total:                 # triangular
        t_acc = math.sqrt(total / acc)
        T = 2 * t_acc

        def s(t):
            t = max(0.0, min(T, t))
            if t < t_acc:
                return 0.5 * acc * t * t / total
            return (total - 0.5 * acc * (T - t) ** 2) / total
        return T, s
    t_flat = (total - 2 * d_acc) / vmax
    T = 2 * t_acc + t_flat

    def s(t):
        t = max(0.0, min(T, t))
        if t < t_acc:
            return 0.5 * acc * t * t / total
        if t < t_acc + t_flat:
            return (d_acc + vmax * (t - t_acc)) / total
        return (total - 0.5 * acc * (T - t) ** 2) / total
    return T, s


def multi_trapezoid(segments: Sequence[Tuple[float, float, float]]) -> Tuple[float, Callable[[float], float], List[float]]:
    """Consecutive line segments `(distance, vmax, acc)` run as one motion from rest to rest: the
    speed is continuous at every junction (the smaller of the two neighbours' vmax, and no more
    than the distance on either side allows at the given accelerations), each segment is a
    trapezoid between its entry and exit speeds, and only the last one brakes to zero. Returns
    `(T, arc_of_t, junction_speeds)`: the duration, the arc length travelled at time t (same unit
    as the distances, 0 at t <= 0, the total at t >= T) and the speed at the end of each segment
    (0 for the last). One segment is the plain trapezoid. Segments of zero length are dropped."""
    segs = [(float(d), float(v), float(a)) for d, v, a in segments if d > 1e-9]
    total = sum(d for d, _, _ in segs)
    if not segs:
        return 0.0, (lambda t: 0.0), []
    for d, v, a in segs:
        if v <= 0 or a <= 0:
            raise ValueError("speed and acceleration must be positive")
    n = len(segs)
    # backward pass: the fastest each junction may be crossed so the rest can still be done
    v_out = [0.0] * n
    for i in range(n - 2, -1, -1):
        d_next, v_next, a_next = segs[i + 1]
        v_out[i] = min(segs[i][1], v_next, math.sqrt(v_out[i + 1] ** 2 + 2.0 * a_next * d_next))
    # forward pass: the profile of each segment between its entry and exit speeds
    phases = []            # (t_start, duration, s_start, v_start, acc)
    t, s0, v_in = 0.0, 0.0, 0.0
    junction = []
    for i, (d, v, a) in enumerate(segs):
        vo = min(v_out[i], math.sqrt(v_in ** 2 + 2.0 * a * d))
        vp = min(v, math.sqrt((2.0 * a * d + v_in ** 2 + vo ** 2) / 2.0))
        vp = max(vp, v_in, vo)
        t_acc, d_acc = (vp - v_in) / a, (vp ** 2 - v_in ** 2) / (2.0 * a)
        t_dec, d_dec = (vp - vo) / a, (vp ** 2 - vo ** 2) / (2.0 * a)
        d_cru = max(0.0, d - d_acc - d_dec)
        t_cru = d_cru / vp if vp > 0 else 0.0
        for dur, v_start, acc in ((t_acc, v_in, a), (t_cru, vp, 0.0), (t_dec, vp, -a)):
            if dur > 0:
                phases.append((t, dur, s0, v_start, acc))
                s0 += v_start * dur + 0.5 * acc * dur * dur
                t += dur
        s0 = sum(dd for dd, _, _ in segs[:i + 1])      # pin the arc length at the segment's end (rounding)
        v_in = vo
        junction.append(vo)
    T = t

    def arc(tt):
        if tt <= 0.0:
            return 0.0
        if tt >= T:
            return total
        for (t_start, dur, s_start, v_start, acc) in phases:
            if tt < t_start + dur:
                tau = tt - t_start
                return s_start + v_start * tau + 0.5 * acc * tau * tau
        return total
    return T, arc, junction
