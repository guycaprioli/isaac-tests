"""One capacity check for every place a phone can be sent (issue #75, external review finding 6).

The pick routing, the reclassification after the wrist look, the neighbour that came up instead, the station's answer,
the unit routed to the unknown pad and the clean-up re-pick all ask `destination_for`. It answers with a pad below its
cap, or the reject area below G.REJECT_CAPACITY, or an explicit "no destination" (Destination.zone None). It never
returns a full place.

The places and their caps:

* a brand's pads (apple-1, -2, -3; a plain one-pad layout has the brand's own name): SortSettings.max_stack each
  (0 or None: no cap), filled in order;
* the unknown pads: the brand-less fallback, the same cap each;
* the reject area: G.REJECT_CAPACITY flat set-downs (counted by `reject_used`, the loop's len(results.rejected)), only
  when the caller allows it (a held phone with nowhere else to go) and the area is in the layout and turned on.

A place's count is what lies there (stacks) plus what is reserved for phones in flight (`reserved`, zone -> slots).
The loop reserves before the lift (`reserve`): the phone's expected pad and a fallback (an unknown pad slot, else a
reject-area slot), so a reclassification after the lift that finds every pad of the new brand full still has a place
to go. A phone's own reservation counts as room for that phone (`others`). Reservations are released when the pick
ends, whatever the outcome (placed, abandoned, dropped, rejected, stopped).
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, List, Optional

from cell import geometry as G

PAD, FALLBACK, REJECT, NONE = "pad", "fallback", "reject", "none"


@dataclass(frozen=True)
class Destination:
    """Where a phone can go: zone None (kind "none") is the explicit no-destination answer."""
    zone: Optional[str]
    kind: str = NONE
    why: str = ""

    @property
    def ok(self) -> bool:
        return self.zone is not None


@dataclass
class Reservation:
    """The slots one phone in flight holds: its expected pad and a fallback (None when none could be reserved)."""
    brand: str
    primary: Optional[str] = None
    fallback: Optional[str] = None
    released: bool = False

    def zones(self) -> List[str]:
        return [z for z in (self.primary, self.fallback) if z is not None]

    def counts(self) -> Dict[str, int]:
        out: Dict[str, int] = {}
        if self.released:
            return out
        for z in dict.fromkeys(self.zones()):    # one slot per zone: a fallback equal to the primary is the same slot
            out[z] = out.get(z, 0) + 1
        return out


def _cap_of(settings) -> int:
    """The per-pad cap from a SortSettings (max_stack) or a plain number; 0 or None: no cap."""
    if settings is None:
        return 0
    if isinstance(settings, (int, float)):
        return int(settings)
    return int(getattr(settings, "max_stack", 0) or 0)


def _reject_on(settings, zones) -> bool:
    on = True if isinstance(settings, (int, float)) or settings is None else bool(getattr(settings, "reject_area", True))
    return on and bool(zones) and G.REJECT_ZONE in zones


def pads_of(brand, zones) -> List[str]:
    """The pads of a brand in fill order (apple-1, -2, -3); a plain layout has the one pad of the brand's name."""
    if not zones or brand is None:
        return []
    if brand in zones:
        return [brand]
    pads = [n for n in zones if n != brand and G.brand_of_pad(n) == brand]
    return sorted(pads, key=lambda n: int(n.rsplit("-", 1)[1]))


def limit_of(zone, settings) -> int:
    """The number of phones a zone takes: G.REJECT_CAPACITY for the reject area, the stack cap for a pad (0: no cap)."""
    return G.REJECT_CAPACITY if zone == G.REJECT_ZONE else _cap_of(settings)


def count_of(zone, stacks, reserved=None, reject_used: int = 0) -> int:
    """What a zone holds: its stack (the reject area: reject_used) plus the slots reserved there."""
    held = int(reject_used) if zone == G.REJECT_ZONE else int((stacks or {}).get(zone, 0) or 0)
    return held + int((reserved or {}).get(zone, 0) or 0)


def has_room(zone, stacks, settings, reserved=None, reject_used: int = 0) -> bool:
    """Whether one more phone fits on `zone` below its cap, counting the reserved slots."""
    lim = limit_of(zone, settings)
    return not lim or count_of(zone, stacks, reserved, reject_used) < lim


def others(reserved, own: Optional[Reservation]) -> Dict[str, int]:
    """`reserved` without the slots of `own` (a phone's own reservation is room for that phone)."""
    out = {k: int(v) for k, v in (reserved or {}).items()}
    if own is not None:
        for z, n in own.counts().items():
            out[z] = max(0, out.get(z, 0) - n)
    return out


def destination_for(brand, zones, stacks, settings, reserved=None, *, fallback: bool = True, allow_reject: bool = False,
                    reject_used: int = 0) -> Destination:
    """The place for a phone of `brand`: its first pad below the cap; else (fallback) the first unknown pad below the cap;
    else (allow_reject, the area in the layout and turned on) the reject area below G.REJECT_CAPACITY; else
    Destination(None, "none"). Never a full place. `reserved` holds the slots of other phones in flight (see `others`).
    A brand with no pad at all in `zones` is no destination either (the caller decides what that means)."""
    pads = pads_of(brand, zones)
    for p in pads:
        if has_room(p, stacks, settings, reserved):
            return Destination(p, PAD)
    cap = _cap_of(settings)
    why = (f"no pad for {brand}" if not pads else f"every pad of {brand} is full ({len(pads)} pad(s), limit {cap} each)")
    if fallback and brand != G.UNKNOWN_ZONE:
        for p in pads_of(G.UNKNOWN_ZONE, zones):
            if has_room(p, stacks, settings, reserved):
                return Destination(p, FALLBACK, why)
        if pads_of(G.UNKNOWN_ZONE, zones):
            why += f"; every unknown pad is full (limit {cap} each)"
    if allow_reject and _reject_on(settings, zones):
        if has_room(G.REJECT_ZONE, stacks, settings, reserved, reject_used):
            return Destination(G.REJECT_ZONE, REJECT, why)
        why += f"; the reject area is full ({G.REJECT_CAPACITY})"
    return Destination(None, NONE, why)


def reserve(brand, primary, zones, stacks, settings, reserved: Dict[str, int], *, reject_used: int = 0) -> Reservation:
    """Before the lift: hold `primary` (the pad the pick routes to; None when it has no room) and a fallback for a later
    reclassification: the primary itself when it is an unknown pad (or the reject area), else the first unknown pad
    with room, else a reject-area slot when the area is on, else none. Adds the held slots to `reserved`."""
    r = Reservation(brand)
    if primary is not None and has_room(primary, stacks, settings, reserved, reject_used):
        r.primary = primary
    if r.primary is not None and (r.primary == G.REJECT_ZONE or G.brand_of_pad(r.primary) == G.UNKNOWN_ZONE):
        r.fallback = r.primary
    else:
        busy = dict(reserved or {})
        if r.primary is not None:
            busy[r.primary] = busy.get(r.primary, 0) + 1
        d = destination_for(G.UNKNOWN_ZONE, zones, stacks, settings, busy, fallback=False, allow_reject=True,
                            reject_used=reject_used)
        r.fallback = d.zone
    for z, n in r.counts().items():
        reserved[z] = reserved.get(z, 0) + n
    return r


def release(r: Optional[Reservation], reserved: Dict[str, int]) -> None:
    """Give a reservation's slots back (idempotent)."""
    if r is None or r.released:
        return
    for z, n in r.counts().items():
        left = reserved.get(z, 0) - n
        if left > 0:
            reserved[z] = left
        else:
            reserved.pop(z, None)
    r.released = True
