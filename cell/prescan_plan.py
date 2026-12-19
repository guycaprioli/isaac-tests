"""The triggered wrist pre-scan (SortSettings.prescan_mode = "triggered"): scan once, pick from a plan, rescan on a trigger.

The per-round pre-scan (results/area-3-view-fusion.md) flies the wrist D405 over the mound before every pick: 7.4 s
of arm time per round. Here the arm scans once, the ranking that follows (free phones first, then by height) becomes
a pick plan kept across rounds, and before each pick a cheap check on the overhead frame the loop takes anyway says
whether the plan still holds. Only a trigger sends the arm back up:

    initial          no plan yet (the first round)
    target_changed   the planned target's patch no longer has its expected height, or its box moved or turned
    top_moved        the pile's highest point (outside the phones picked since the scan) moved by more than a phone
    area_changed     the overhead depth changed over a large area (outside the phones picked since the scan)
    pick_failed      a pick from the plan failed, lifted nothing, or found nothing at the hover (a skip as covered at the
                     hover is not a trigger: the pile did not change; the loop holds that phone and the plan goes on)
    unit_refused     the after-lift one-phone test refused a pair or stack (the unit went back into the pile)
    dropped          the phone was lost in transit (this branch's hold-lost signal: PickResult.dropped)
    plan_exhausted   no entry of the plan is left that the overhead still shows
    cap              prescan_cap picks were made on one scan (off by default)

Local first: when only the target's region changed (target_changed, pick_failed, or an area or top change that lies
within plan_local_radius_m of one place), one straight-down pose is flown over that place (prescan_poses with n = 1)
and its points replace the cloud there; otherwise the full three-pose scan.

The thresholds come from the D435 noise at 1.64 m (tests/test_prescan_plan.py measures them on synthetic frames
through cell.depth_noise): 11 mm per pixel, plus a ripple of half that amplitude smooth over 16 px (28 mm on the table).
The ripple, not the per-pixel noise, sets what a frame-to-frame comparison can see: the mean height of a phone's
footprint (about 3000 px) differs by 3.1 mm (std) between two frames of a still pile, not the 0.3 mm the per-pixel
noise alone would give; 40 mm cell means differ by 5.7 mm. Hence:

    plan_height_tol_mm   8   the target patch's mean may differ from its plan-time mean by this (2.6 std)
    plan_cell_mm        40   cells of the change map
    plan_cell_change_mm 15   a cell has changed when its mean moved by more than this (2.6 std of a 40 mm cell)
    plan_area_m2     0.008   five changed cells (a phone footprint, 150 x 70 mm, is 0.0105 m2) is a large-area change: on
                             30 still frame pairs at most 4 cells changed by noise; a three-phone heap landing gave 5 to 12
    plan_top_tol_mm     10   the highest 40 mm cell may move by this (a phone is 7 to 12 mm thick; 2.6 std)
    plan_match_mm       25   the planned target's box is the current detection within this (the loop's match_mm)
    plan_yaw_deg        20   and within this yaw (mod 180)
    plan_mask_margin_m 0.04  a picked phone's footprint grown by this is left out of the area and top checks
    plan_local_radius_m 0.10 a change within this of one place is local

Pure numpy, no stage: the frame comes in as the perception's last_capture (rgb, depth, camera model, key).
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Callable, Dict, List, Optional, Sequence, Tuple

import numpy as np

REASONS = ("initial", "target_changed", "top_moved", "area_changed", "pick_failed", "unit_refused", "dropped",
           "plan_exhausted", "cap")
REGION_RADIUS_M = 0.25          # the change map covers this much round the pile centre
PATCH_SHRINK_M = 0.006          # the target patch is the footprint less this all round (edge pixels: holes, walls)
MIN_PATCH_PX = 50               # fewer valid pixels than this in a patch: the patch says nothing
MIN_CELL_PX = 40                # and in a cell


def yaw_diff_deg(a: float, b: float) -> float:
    """Difference of two box yaws, mod 180 (a box turned half a turn is the same box)."""
    return abs((a - b + 90.0) % 180.0 - 90.0)


class HeightFrame:
    """One overhead frame as heights: every valid pixel's world (x, y, z) inside the square round the pile, and the
    mean height per cell of `cell_m` on that square (NaN where too few pixels)."""

    def __init__(self, depth: np.ndarray, model, centre, cell_m: float = 0.04, region_m: float = REGION_RADIUS_M,
                 stride: int = 1):
        d = np.asarray(depth, dtype=float)[::stride, ::stride]
        vv, uu = np.mgrid[0:depth.shape[0]:stride, 0:depth.shape[1]:stride]
        ok = np.isfinite(d) & (d > 0.05)
        w = np.asarray(model.pixels_to_world(uu[ok], vv[ok], d[ok]), dtype=float).reshape(-1, 3)
        self.centre, self.cell_m, self.region_m = (float(centre[0]), float(centre[1])), float(cell_m), float(region_m)
        x0, y0 = self.centre[0] - region_m, self.centre[1] - region_m
        keep = (w[:, 0] >= x0) & (w[:, 0] < x0 + 2 * region_m) & (w[:, 1] >= y0) & (w[:, 1] < y0 + 2 * region_m)
        self.pts = w[keep]
        self.n = int(math.ceil(2 * region_m / cell_m))
        ix = np.clip(((self.pts[:, 0] - x0) / cell_m).astype(int), 0, self.n - 1)
        iy = np.clip(((self.pts[:, 1] - y0) / cell_m).astype(int), 0, self.n - 1)
        k = iy * self.n + ix
        s = np.bincount(k, self.pts[:, 2], self.n * self.n)
        c = np.bincount(k, minlength=self.n * self.n)
        self.cells = np.where(c >= MIN_CELL_PX, s / np.maximum(c, 1), np.nan).reshape(self.n, self.n)
        # cell centres, and which cells lie in the pile region (a disc)
        g = (np.arange(self.n) + 0.5) * cell_m
        self.cx, self.cy = np.meshgrid(x0 + g, y0 + g)
        self.in_region = np.hypot(self.cx - self.centre[0], self.cy - self.centre[1]) <= region_m

    def patch_mean(self, x, y, yaw_deg, length, width, shrink: float = PATCH_SHRINK_M) -> Optional[float]:
        """Mean height of the pixels inside the rectangle (length x width at yaw, less `shrink`); None if too few."""
        inside = footprint_mask(self.pts[:, 0], self.pts[:, 1], x, y, yaw_deg, length / 2 - shrink, width / 2 - shrink)
        if inside.sum() < MIN_PATCH_PX:
            return None
        return float(self.pts[inside, 2].mean())

    def cells_in(self, x, y, yaw_deg, length, width, margin: float) -> np.ndarray:
        """Boolean map of the cells whose centre lies in the rectangle grown by `margin`, or within `margin` of it."""
        return footprint_mask(self.cx, self.cy, x, y, yaw_deg, length / 2 + margin, width / 2 + margin)


def footprint_mask(px, py, x, y, yaw_deg, half_l, half_w):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    dx, dy = np.asarray(px) - x, np.asarray(py) - y
    return (np.abs(c * dx + s * dy) <= half_l) & (np.abs(-s * dx + c * dy) <= half_w)


@dataclass
class PlanEntry:
    rank: int
    x: float
    y: float
    yaw_deg: float
    length: float
    width: float
    z_top: float                     # the detection's top at plan time
    h0: Optional[float]              # the overhead patch mean at plan time (the expected height)
    flagged: bool = False            # the cloud said something lies on it (RankedPerception)
    consumed: bool = False           # picked, or no longer eligible (the loop's ledger holds it, it went to a zone)

    @classmethod
    def of(cls, rank, det, frame: Optional[HeightFrame], flagged=False) -> "PlanEntry":
        h0 = frame.patch_mean(det.x, det.y, det.yaw_deg, det.length, det.width) if frame is not None else None
        return cls(rank, det.x, det.y, det.yaw_deg, det.length, det.width, det.z_top, h0, flagged)


@dataclass
class CheckOutcome:
    """What the cheap check found this round (logged, and used by the tests)."""
    area_m2: float = 0.0
    changed_cells: int = 0
    top_ref: Optional[float] = None
    top_now: Optional[float] = None
    target_dh: Optional[float] = None
    target_shift_mm: Optional[float] = None
    target_yaw_deg: Optional[float] = None
    reason: str = ""
    local_at: Optional[Tuple[float, float]] = None
    detail: str = ""


class TriggeredPrescan:
    """The scan-once controller sort_pile drives in prescan_mode "triggered".

    `scanner` is the wrist pre-scan: `scanner(reason=...)` flies the full scan; `scanner.local(x, y, reason=...)` one
    pose over (x, y) (a scanner without `local` flies the full scan instead). `settings` is the SortSettings (the
    plan_* thresholds and prescan_cap). `flagged(det)` says whether the last ranking's cloud flagged det (None: never).

    Per round sort_pile calls start_round() (flies a pending scan), then choose(order, offered, capture) which returns
    the detection to pick, or None when the cheap check set a trigger (then start_round() again and choose on the fresh
    order), and after the attempt after_pick(seen_at, result)."""

    def __init__(self, scanner, settings, centre, log: Callable[[str], None] = print,
                 flagged: Optional[Callable[[object], bool]] = None, sigma_m: float = 0.0,
                 preferred: Optional[Callable[[object], bool]] = None):
        self.scanner, self.s, self.centre, self.log = scanner, settings, (float(centre[0]), float(centre[1])), log
        self.flagged = flagged or (lambda d: False)
        self.sigma_m = sigma_m                   # the wrist cloud's height noise (RankedPerception.sigma_m)
        self.removed: List[PlanEntry] = []       # footprints of the phones that left the pile since the scan
        self.uncovered = 0                       # flagged entries freed by a pick (their cover left the pile)
        self.preferred = preferred or (lambda d: False)   # the loop's ledger: a neighbour found lying on a covered phone goes first
        self.covered_skips = {"fresh": 0, "older": 0}     # skips at the hover as covered, on a fresh plan or a plan a pick or more old
        self.pending: Optional[Tuple[str, Optional[Tuple[float, float]]]] = ("initial", None)
        self.plan: Optional[List[PlanEntry]] = None
        self.ref: Optional[HeightFrame] = None
        self.mask: Optional[np.ndarray] = None
        self.current: Optional[PlanEntry] = None
        self.picks_since_scan = 0
        self.scans = self.local_scans = self.picks = 0
        self.triggers: Dict[str, int] = {r: 0 for r in REASONS}
        self.local_by_reason: Dict[str, int] = {}
        self.stale_events = 0
        self.fresh_failures = 0          # failed picks that were the first pick of a fresh plan
        self.plan_failures = 0           # failed picks made later on a plan (a scan ago or more)
        self.stale_candidate: Optional[Tuple[float, float, int]] = None
        self.scan_log: List[dict] = []
        self.last_check: Optional[CheckOutcome] = None

    # --- settings with defaults (an older SortSettings without the fields still works) ---------------------------
    def _p(self, name, default):
        return getattr(self.s, name, default)

    # --- the scan -----------------------------------------------------------------------------------------------
    def start_round(self):
        """Fly the pending scan, if any; the plan is rebuilt by the next choose()."""
        if self.pending is None:
            return
        reason, at = self.pending
        self.pending = None
        local = at is not None and hasattr(self.scanner, "local")
        before = len(getattr(self.scanner, "per_round", []) or [])
        if local:
            self.scanner.local(at[0], at[1], reason=reason)
        else:
            try:
                self.scanner(reason=reason)
            except TypeError:                        # a plain callable
                self.scanner()
        pr = getattr(self.scanner, "per_round", None) or []
        arm_s = pr[-1]["sim_s"] if len(pr) > before else float("nan")
        self.scans += 1
        self.local_scans += int(local)
        self.triggers[reason] = self.triggers.get(reason, 0) + 1
        if local:
            self.local_by_reason[reason] = self.local_by_reason.get(reason, 0) + 1
        self.scan_log.append({"scan": self.scans, "reason": reason, "kind": "local" if local else "full",
                              "at": at if local else None, "picks_on_previous": self.picks_since_scan, "arm_s": arm_s})
        self.log(f"RESULT   prescan scan {self.scans}: reason {reason}, {'local at (%.3f, %.3f)' % at if local else 'full'}, "
                 f"after {self.picks_since_scan} pick(s) on the previous plan, {arm_s:.1f} s arm")
        self.plan, self.ref, self.mask, self.current = None, None, None, None
        self.picks_since_scan = 0

    def _trigger(self, reason: str, at: Optional[Tuple[float, float]], detail: str = ""):
        self.pending = (reason, at)
        self.log(f"RESULT   prescan plan: trigger {reason}{' (' + detail + ')' if detail else ''}; "
                 f"{'local rescan at (%.3f, %.3f)' % at if at is not None else 'full rescan'}")

    # --- the plan -----------------------------------------------------------------------------------------------
    def _frame(self, capture) -> Optional[HeightFrame]:
        if capture is None:
            return None
        depth, model = capture[1], capture[2]
        if depth is None or model is None:
            return None
        return HeightFrame(depth, model, self.centre, cell_m=self._p("plan_cell_mm", 40.0) / 1000.0)

    def build(self, order: Sequence, frame: Optional[HeightFrame]):
        flags = [bool(self.flagged(d)) for d in order]
        use = [(d, f) for d, f in zip(order, flags) if not f] + [(d, f) for d, f in zip(order, flags) if f]
        if use and all(f for _, f in use):       # every candidate flagged: the ranking as it is (the loop's fallback)
            use = [(d, False) for d, _ in use]
        self.plan = [PlanEntry.of(i, d, frame, f) for i, (d, f) in enumerate(use)]
        self.removed = []
        self.ref = frame
        self.mask = np.zeros_like(frame.cells, dtype=bool) if frame is not None else None
        if self.stale_candidate is not None:
            fx, fy, _ = self.stale_candidate
            first = self.plan[0] if self.plan else None
            if first is None or math.hypot(first.x - fx, first.y - fy) * 1000 > self._p("plan_match_mm", 25.0):
                self.stale_events += 1
                self.log(f"RESULT   prescan plan: stale, the failed pick at ({fx:.3f}, {fy:.3f}) was planned a scan ago; the fresh "
                         f"plan starts at {'nothing' if first is None else '(%.3f, %.3f)' % (first.x, first.y)}")
            self.stale_candidate = None
        self.log(f"RESULT   prescan plan: {len(self.plan)} entries ({sum(1 for e in self.plan if e.flagged)} flagged, pickable once a pick frees them) of {len(order)} candidates")

    def _match(self, e: PlanEntry, dets: Sequence):
        best, bd = None, 1e9
        for d in dets:
            dd = math.hypot(d.x - e.x, d.y - e.y)
            if dd < bd:
                best, bd = d, dd
        return (best, bd * 1000) if best is not None and bd * 1000 <= self._p("plan_match_mm", 25.0) else (None, None)

    def _overlaps_removed(self, e: PlanEntry) -> bool:
        from cell.perception import overlap_fraction
        return any(overlap_fraction(e, r) > 0.02 or overlap_fraction(r, e) > 0.02 for r in self.removed)

    def _freed(self, e: PlanEntry) -> bool:
        """A flagged entry becomes pickable when a phone that left the pile since the scan overlapped it and the cloud,
        with that phone's points taken out (after_pick), no longer shows anything on it."""
        from cell.topness import CLOUD_FLAG, cloud_under
        if not self._overlaps_removed(e):
            return False
        pts = getattr(self.scanner, "pts", None)
        c = cloud_under(e, pts, self.sigma_m) if pts is not None else None
        if c is not None and c >= CLOUD_FLAG:
            return False
        e.flagged = False
        self.uncovered += 1
        self.log(f"RESULT   prescan plan: ({e.x:.3f}, {e.y:.3f}) freed by a pick (cloud share above its face now "
                 f"{'?' if c is None else '%.2f' % c})")
        return True

    def _remove_from_cloud(self, seen_at):
        """Take the picked phone's own face out of the scan's cloud: the points inside its footprint (grown 5 mm) at
        the footprint's top level (within 5 mm of the 95th height percentile there). It was the free phone on top there."""
        pts = getattr(self.scanner, "pts", None)
        if pts is None or len(pts) == 0:
            return
        inside = footprint_mask(pts[:, 0], pts[:, 1], seen_at.x, seen_at.y, seen_at.yaw_deg, seen_at.length / 2 + 0.005, seen_at.width / 2 + 0.005)
        if inside.sum() < 10:
            return
        top = float(np.percentile(pts[inside, 2], 95))
        drop = inside & (pts[:, 2] >= top - 0.005)
        self.scanner.pts = pts[~drop]

    def check_pile(self, frame: HeightFrame) -> CheckOutcome:
        """The pile-wide part of the cheap check against the plan-time frame: the area of cells (outside the masked
        footprints) whose mean moved by more than plan_cell_change_mm, and the highest unmasked cell then and now."""
        out = CheckOutcome()
        if self.ref is None or frame is None or frame.cells.shape != self.ref.cells.shape:
            return out
        valid = frame.in_region & np.isfinite(frame.cells) & np.isfinite(self.ref.cells) & ~self.mask
        diff = np.where(valid, frame.cells - self.ref.cells, 0.0)
        changed = valid & (np.abs(diff) > self._p("plan_cell_change_mm", 15.0) / 1000.0)
        out.changed_cells = int(changed.sum())
        out.area_m2 = out.changed_cells * frame.cell_m ** 2
        if valid.any():
            ref_c = np.where(valid, self.ref.cells, -np.inf)
            now_c = np.where(valid, frame.cells, -np.inf)
            i_ref, i_now = np.unravel_index(np.argmax(ref_c), ref_c.shape), np.unravel_index(np.argmax(now_c), now_c.shape)
            out.top_ref, out.top_now = float(ref_c[i_ref]), float(now_c[i_now])
            top_ref_xy = (float(frame.cx[i_ref]), float(frame.cy[i_ref]))
            top_now_xy = (float(frame.cx[i_now]), float(frame.cy[i_now]))
        r_local = self._p("plan_local_radius_m", 0.10)
        if out.area_m2 >= self._p("plan_area_m2", 0.008):
            xs, ys = frame.cx[changed], frame.cy[changed]
            mx, my = float(xs.mean()), float(ys.mean())
            spread = float(np.hypot(xs - mx, ys - my).max())
            out.reason = "area_changed"
            out.local_at = (mx, my) if spread <= r_local else None
            out.detail = f"{out.changed_cells} cells, {out.area_m2:.4f} m2 changed, spread {spread * 1000:.0f} mm"
        elif out.top_ref is not None and abs(out.top_now - out.top_ref) * 1000 > self._p("plan_top_tol_mm", 10.0):
            out.reason = "top_moved"
            near = math.hypot(top_ref_xy[0] - top_now_xy[0], top_ref_xy[1] - top_now_xy[1]) <= r_local
            out.local_at = top_now_xy if near else None
            out.detail = f"top {out.top_ref * 1000:.0f} -> {out.top_now * 1000:.0f} mm"
        return out

    def choose(self, order: Sequence, offered: Sequence, capture) -> Optional[object]:
        """The detection to pick this round, or None when a trigger is pending (the caller then calls start_round()
        and chooses again on the fresh order). A fresh plan (just after a scan) is built from `order` and its first
        entry returned without a check: the frame it is checked against is this one."""
        if not order:
            return None
        frame = self._frame(capture)
        if self.plan is None:
            self.build(order, frame)
            e = self.plan[0]
            self.current = e
            m, _ = self._match(e, order)
            return m if m is not None else order[0]
        cap = int(self._p("prescan_cap", 0) or 0)
        if cap and self.picks_since_scan >= cap:
            self._trigger("cap", None, f"{self.picks_since_scan} picks on this scan")
            return None
        out = self.check_pile(frame) if (frame is not None and self.picks_since_scan > 0) else CheckOutcome()
        self.last_check = out
        if out.reason:
            self._trigger(out.reason, out.local_at, out.detail)
            return None
        tol = self._p("plan_height_tol_mm", 8.0) / 1000.0
        armed = self.picks_since_scan > 0            # no trigger before the plan's first pick: never two scans without a pick between
        pref = [d for d in order if self.preferred(d)]
        first = []
        for d in pref:                               # a phone the wrist found lying on a covered one: its plan entry first
            for e in self.plan:
                if not e.consumed and math.hypot(d.x - e.x, d.y - e.y) * 1000 <= self._p("plan_match_mm", 25.0):
                    e.flagged = False
                    first.append(e)
                    break
        for e in first + [e for e in self.plan if e not in first]:
            if e.consumed:
                continue
            if e.flagged and not self._freed(e):
                continue                             # something still lies on it, as far as the scan's cloud says
            m, dist = self._match(e, order)
            h = frame.patch_mean(e.x, e.y, e.yaw_deg, e.length, e.width) if frame is not None else None
            dh = None if (h is None or e.h0 is None) else h - e.h0
            if self._overlaps_removed(e):
                dh = None                            # a phone that lay on part of it has left: its patch was meant to change
            if m is None:
                if self._match(e, offered)[0] is not None:
                    e.consumed = True                # offered but filtered out by the loop (held, out of tries, in a zone)
                    continue
                if armed and dh is not None and abs(dh) > tol:
                    out.reason, out.target_dh = "target_changed", dh
                    self._trigger("target_changed", (e.x, e.y), f"planned phone at ({e.x:.3f}, {e.y:.3f}) not seen, its patch moved {dh * 1000:+.1f} mm")
                    return None
                continue                             # not detected this frame but its patch is unchanged: the next entry
            out.target_dh, out.target_shift_mm, out.target_yaw_deg = dh, dist, yaw_diff_deg(m.yaw_deg, e.yaw_deg)
            if armed and dh is not None and abs(dh) > tol:
                self._trigger("target_changed", (e.x, e.y), f"patch moved {dh * 1000:+.1f} mm")
                out.reason = "target_changed"
                return None
            if armed and out.target_yaw_deg > self._p("plan_yaw_deg", 20.0):
                self._trigger("target_changed", (e.x, e.y), f"box turned {out.target_yaw_deg:.0f} deg")
                out.reason = "target_changed"
                return None
            self.current = e
            return m
        if not armed:
            self.current = None
            return order[0]
        self._trigger("plan_exhausted", None, f"{sum(1 for e in self.plan if e.consumed)} of {len(self.plan)} entries used")
        return None

    def after_pick(self, seen_at, res):
        """Book the attempt: consume the entry, mask a phone that left the pile, and set the trigger a failure asks for."""
        self.picks += 1
        self.picks_since_scan += 1
        fresh = self.picks_since_scan == 1
        if self.current is not None:
            self.current.consumed = True
        note = getattr(res, "note", "") or ""
        placed = bool(res.ok) or "landed" in note
        left = placed or bool(getattr(res, "dropped", False)) or (bool(getattr(res, "unit_reason", "")) and not getattr(res, "unit_trip", False))
        if left:
            self.removed.append(PlanEntry(-1, seen_at.x, seen_at.y, seen_at.yaw_deg, seen_at.length, seen_at.width, seen_at.z_top, None))
            self._remove_from_cloud(seen_at)
        if left and self.ref is not None and self.mask is not None:
            self.mask |= self.ref.cells_in(seen_at.x, seen_at.y, seen_at.yaw_deg, seen_at.length, seen_at.width,
                                           self._p("plan_mask_margin_m", 0.04))
        if getattr(res, "unit_trip", False) or getattr(res, "unit_reason", ""):
            self._trigger("unit_refused", None, getattr(res, "unit_reason", ""))
        elif getattr(res, "dropped", False):
            self._trigger("dropped", None, getattr(res, "drop_segment", ""))
        elif not placed and res.skipped and "covered" in note:
            # The wrist saw something on it at the hover: a fact about that phone, not a change of the pile. The loop
            # holds it until the pile changes; the plan goes on with its next entry (no rescan).
            self.covered_skips["fresh" if fresh else "older"] += 1
            self.log(f"RESULT   prescan plan: covered at the hover ({'first pick of the plan' if fresh else 'plan %d pick(s) old' % (self.picks_since_scan - 1)}); next entry, no rescan")
        elif not placed:
            if fresh:
                self.fresh_failures += 1
            else:
                self.plan_failures += 1
                self.stale_candidate = (seen_at.x, seen_at.y, self.picks)
            self._trigger("pick_failed", (seen_at.x, seen_at.y), ("skipped: " if res.skipped else "") + note[:60])
        self.current = None

    # --- the account --------------------------------------------------------------------------------------------
    def stats(self, ok_picks: int) -> dict:
        arm_s = float(getattr(self.scanner, "sim_s", float("nan")))
        return {"mode": "triggered", "scans": self.scans, "local_scans": self.local_scans, "picks": self.picks,
                "picks_per_scan": self.picks / self.scans if self.scans else None, "prescan_arm_s": arm_s,
                "prescan_arm_s_per_good_pick": arm_s / ok_picks if ok_picks else None,
                "triggers": {k: v for k, v in self.triggers.items() if v}, "local_by_reason": dict(self.local_by_reason),
                "stale_events": self.stale_events, "fresh_failures": self.fresh_failures, "plan_failures": self.plan_failures,
                "freed_by_pick": self.uncovered, "covered_skips": dict(self.covered_skips)}

    def summary(self, ok_picks: int) -> str:
        st = self.stats(ok_picks)
        pps = "?" if st["picks_per_scan"] is None else f"{st['picks_per_scan']:.2f}"
        per = "?" if st["prescan_arm_s_per_good_pick"] is None else f"{st['prescan_arm_s_per_good_pick']:.1f}"
        return (f"prescan adaptive summary: mode triggered, {st['scans']} scans ({st['local_scans']} local), {st['picks']} picks, "
                f"{pps} picks per scan, pre-scan arm {st['prescan_arm_s']:.0f} s = {per} s per good pick ({ok_picks} good); "
                f"triggers {st['triggers']}; local by reason {st['local_by_reason']}; stale-plan events {st['stale_events']}; "
                f"failed picks on a fresh plan {st['fresh_failures']}, on an older plan {st['plan_failures']}; "
                f"flagged entries freed by a pick {st['freed_by_pick']}; covered skips at the hover {st['covered_skips']}")


def every_round_summary(scanner, picks: int, ok_picks: int) -> str:
    """The same summary line for prescan_mode "every_round" (one full scan per round, no plan)."""
    n = int(getattr(scanner, "rounds", 0))
    arm_s = float(getattr(scanner, "sim_s", 0.0))
    pps = f"{picks / n:.2f}" if n else "?"
    per = f"{arm_s / ok_picks:.1f}" if ok_picks else "?"
    return (f"prescan adaptive summary: mode every_round, {n} scans (0 local), {picks} picks, {pps} picks per scan, "
            f"pre-scan arm {arm_s:.0f} s = {per} s per good pick ({ok_picks} good); triggers {{'every_round': {n}}}")
