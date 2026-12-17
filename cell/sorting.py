"""The sorting loop as a function, written only against cell.arm.Arm and
cell.perception.Perception, so it runs on the sim, the fake arm or the real 850."""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional

from cell import geometry as G


@dataclass
class PickResult:
    path: str
    model: str
    ok: bool
    cycle_s: float
    note: str = ""
    codes: List[int] = field(default_factory=list)


@dataclass
class SortSettings:
    hover_mm: float = 150.0
    approach_mm: float = 2.0           # cup tip above the face centre before suction
    retry_lower_mm: float = 1.5        # second try this much lower
    fast: tuple = (250.0, 2500.0)      # mm/s, mm/s^2 for transit
    slow: tuple = (80.0, 1000.0)       # for approach and set-down
    suction_timeout_s: float = 1.5
    place_clearance_m: float = 0.004
    land_tolerance_mm: float = 40.0
    max_picks: int = 60


def now_s(arm) -> float:
    """Simulated or wall time, whichever the arm offers."""
    return getattr(arm, "sim_time", None) if getattr(arm, "sim_time", None) is not None else __import__("time").time()


def pick_and_place(arm, det, zone, stack_height_m: float, s: SortSettings) -> PickResult:
    """One phone: hover, descend, grip (one retry), lift, carry, set down, release, retreat."""
    px, py, ptop = det.pick_point()
    zx, zy, zyaw = zone
    t0 = now_s(arm)
    codes = []
    codes.append(arm.move_to_pose_mm(px * 1000, py * 1000, s.hover_mm, yaw_deg=det.yaw_deg, speed=s.fast[0], mvacc=s.fast[1]))
    codes.append(arm.move_to_pose_mm(px * 1000, py * 1000, ptop * 1000 + s.approach_mm, yaw_deg=det.yaw_deg, speed=s.slow[0], mvacc=s.slow[1]))
    grip = arm.set_vacuum_gripper(True, wait=True, timeout=s.suction_timeout_s)
    if grip != 0:
        codes.append(arm.move_to_pose_mm(px * 1000, py * 1000, ptop * 1000 + s.approach_mm - s.retry_lower_mm,
                                         yaw_deg=det.yaw_deg, speed=s.slow[0], mvacc=s.slow[1]))
        grip = arm.set_vacuum_gripper(True, wait=True, timeout=s.suction_timeout_s)
    codes.append(grip)
    held = arm.gripped_object() if hasattr(arm, "gripped_object") else (det.path if grip == 0 else None)
    codes.append(arm.move_to_pose_mm(px * 1000, py * 1000, s.hover_mm, yaw_deg=det.yaw_deg, speed=s.slow[0], mvacc=s.slow[1]))
    if grip != 0 or (held is not None and held != det.path):
        arm.set_vacuum_gripper(False)
        return PickResult(det.path, det.model or "?", False, now_s(arm) - t0, f"no grip (code {grip}, held {held})", codes)
    place_z = stack_height_m + det.thickness + s.place_clearance_m
    codes.append(arm.move_to_pose_mm(zx * 1000, zy * 1000, s.hover_mm, yaw_deg=zyaw, speed=s.fast[0], mvacc=s.fast[1]))
    codes.append(arm.move_to_pose_mm(zx * 1000, zy * 1000, place_z * 1000, yaw_deg=zyaw, speed=s.slow[0], mvacc=s.slow[1]))
    codes.append(arm.set_vacuum_gripper(False))
    if hasattr(arm, "run"):
        arm.run(0.3)
    codes.append(arm.move_to_pose_mm(zx * 1000, zy * 1000, s.hover_mm, yaw_deg=zyaw, speed=s.fast[0], mvacc=s.fast[1]))
    ok = all(c == 0 for c in codes)
    return PickResult(det.path, det.model or "?", ok, now_s(arm) - t0, "" if ok else f"codes {codes}", codes)


def sort_pile(arm, perception, zones: Dict[str, tuple], settings: Optional[SortSettings] = None,
              log=print, stacks: Optional[Dict[str, int]] = None, thickness_default: float = 0.008) -> List[PickResult]:
    """Pick until perception offers nothing more or max_picks is reached. Verifies each
    placement through perception when it can see the phone afterwards."""
    s = settings or SortSettings()
    stacks = stacks if stacks is not None else {k: 0 for k in zones}
    results: List[PickResult] = []
    while len(results) < s.max_picks:
        order = perception.pick_order()
        if not order:
            break
        det = order[0]
        model = perception.classify(det) or "unknown"
        if model not in zones:
            log(f"RESULT skip {det.path}: no zone for model {model}")
            break
        zone = zones[model]
        res = pick_and_place(arm, det, zone, stacks.get(model, 0) * det.thickness, s)
        if res.ok:
            after = next((d for d in perception.find_phones() if d.path == det.path), None)
            if after is not None:
                err = math.hypot(after.x - zone[0], after.y - zone[1]) * 1000
                if err > s.land_tolerance_mm:
                    res.ok = False
                    res.note = f"landed {err:.0f} mm off the zone centre"
                else:
                    res.note = f"{err:.0f} mm off centre"
            if res.ok:
                stacks[model] = stacks.get(model, 0) + 1
        results.append(res)
        log(f"RESULT pick {len(results)}: {det.path} ({model}) -> {model}: {'OK' if res.ok else 'FAILED'}, "
            f"{res.cycle_s:.1f} s, {res.note}, stack {stacks.get(model, 0)}")
    return results


def summarize(results: List[PickResult]) -> str:
    done = [r for r in results if r.ok]
    cycles = [r.cycle_s for r in done]
    if not results:
        return "no picks"
    mean = sum(cycles) / len(cycles) if cycles else float("nan")
    return (f"{len(done)} of {len(results)} picks succeeded; mean cycle {mean:.1f} s"
            + (f" (min {min(cycles):.1f}, max {max(cycles):.1f}), {3600 / mean:.0f} phones/hour" if cycles else ""))
