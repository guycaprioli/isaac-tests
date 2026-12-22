"""The correct-pad rate of a scenario run (issue #158, owner rule 2026-12-22: the yardstick is correct-pad placements per
phones in, not `picks_ok`).

A phone is *correct* when its final state is a brand pad of its own brand (`pad:apple-2` for an apple phone). Every
other end state is counted apart, and the classes add up to the phones in (`reconciles`):

- `wrong`:   on another brand's pad;
- `unknown`: on an unknown pad (handled, not correct);
- `reject`:  in the reject area; split into `reject_welded` (a phone of a welded unit, which belongs there) and
             `reject_lone` (a lone phone the unit check sent there: an operator item);
- `left`, `stray`, `held`, `fell` and any other state: as `cell.scenarios.classify_final` names them.

`binomial_ci` is the exact (Clopper-Pearson) 95 % interval of k in n. No numpy or scipy: CI and the CPU suite import it.
"""
from __future__ import annotations

import math
from collections import Counter
from typing import Dict, Iterable, Optional, Tuple

REJECT = "reject"
UNKNOWN_PREFIX = "unknown"


def brand_of_pad(name: str) -> str:
    """As cell.geometry.brand_of_pad: "apple-2" -> "apple"; a name with no pad number is its own."""
    base, sep, num = name.rpartition("-")
    return base if sep and num.isdigit() else name


def classify(state: str, brand: str, welded: bool = False) -> str:
    """The class of one phone's final state (see the module docstring)."""
    if state.startswith("pad:"):
        pad = brand_of_pad(state[4:])
        if pad == REJECT:
            return "reject_welded" if welded else "reject_lone"
        if pad.startswith(UNKNOWN_PREFIX):
            return "unknown"
        return "correct" if pad == brand else "wrong"
    return state or "other"


def tally(finals: Dict[str, dict], n_phones: Optional[int] = None, welded: Iterable[str] = ()) -> dict:
    """Counts per class for one run's `finals` (path -> {"state", "brand", ...}), plus `n` (the phones in: `n_phones`
    when given, else the phones in `finals`) and `reconciles` (the classes add up to n)."""
    weld = {w.rsplit("/", 1)[-1] for w in welded}
    c = Counter(classify(f.get("state", ""), f.get("brand", ""), p.rsplit("/", 1)[-1] in weld) for p, f in finals.items())
    out = dict(c)
    out["n"] = int(n_phones) if n_phones is not None else len(finals)
    out["counted"] = sum(c.values())
    out["reconciles"] = out["counted"] == out["n"]
    for k in ("correct", "wrong", "unknown", "reject_lone", "reject_welded", "left", "stray", "held", "fell"):
        out.setdefault(k, 0)
    return out


def tally_run(row: dict) -> dict:
    """`tally` of a results/scenarios/*.json row (keys finals, n_phones; welded names under summary when present)."""
    welded = (row.get("summary") or {}).get("welded") or row.get("welded") or ()
    return tally(row.get("finals") or {}, row.get("n_phones"), welded)


def _binom_cdf(k: int, n: int, p: float) -> float:
    """P(X <= k) for X ~ Binomial(n, p), summed in log space."""
    if k < 0:
        return 0.0
    if k >= n:
        return 1.0
    if p <= 0.0:
        return 1.0
    if p >= 1.0:
        return 0.0
    lp, lq = math.log(p), math.log1p(-p)
    terms = [math.lgamma(n + 1) - math.lgamma(i + 1) - math.lgamma(n - i + 1) + i * lp + (n - i) * lq for i in range(k + 1)]
    m = max(terms)
    return min(1.0, math.exp(m) * sum(math.exp(t - m) for t in terms))


def _solve(f, lo: float = 0.0, hi: float = 1.0, iters: int = 100) -> float:
    """The root of a decreasing f on [lo, hi] by bisection."""
    for _ in range(iters):
        mid = 0.5 * (lo + hi)
        if f(mid) > 0:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


def binomial_ci(k: int, n: int, level: float = 0.95) -> Tuple[float, float]:
    """The exact (Clopper-Pearson) two-sided interval for a proportion k of n."""
    if n <= 0:
        return (0.0, 1.0)
    a = (1.0 - level) / 2.0
    lower = 0.0 if k == 0 else _solve(lambda p: a - (1.0 - _binom_cdf(k - 1, n, p)))   # P(X >= k) rises with p
    upper = 1.0 if k == n else _solve(lambda p: _binom_cdf(k, n, p) - a)
    return (lower, upper)


def fmt(k: int, n: int) -> str:
    """'89/120 = 74.2 % [65.4, 81.7]'."""
    lo, hi = binomial_ci(k, n)
    pct = 100.0 * k / n if n else float("nan")
    return f"{k}/{n} = {pct:.1f} % [{100 * lo:.1f}, {100 * hi:.1f}]"
