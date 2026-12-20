"""Post-run auditor (issue #52): deterministic checks on what a sorting run did to the phones, after it ends.

Nothing reviewed a run once it finished: pick 55 of the high40 recording (phones pressed into a stack) was found by
watching the replay. This module turns the run's records into one verdict per check, each against a threshold in
`AuditSettings`:

* penetration: phone into phone and phone into table at the set-down stop and after the release (oriented boxes from
  the sim poses and the phones' own sizes), plus the commanded interference at the stop (the held phone's true lowest
  point below the pad's true top, the scenario's `true_depth_mm`);
* displacement: where the released phone came to rest against the release point, how far the set-down moved the
  phones already on the pad, how far each phone moved between its release and the end of the run;
* topples: per pad, the loop's count against the phones physically on the pad's footprint, and pad phones on edge;
* force: peak tool-axis force per phase from the passively logged F/T sensor (a spike filter drops single-step
  solver spikes), and the three owner checks on the phone itself: the press at the pick (first contact to grip),
  the grip load during lift and carry (coaxial and shear as a fraction of the cup's capacity, with the phone's
  mass x acceleration as a cross-check) and the impact at release (peak force in the window after the cup opens
  and the phone's speed at touchdown);
* link-ceiling crossings (cell/link_watch.py CeilingCheck events, when one is installed), controller error codes,
  timeouts and set-down faults.

Pure Python and numpy: the records come from cell/audit_sim.py (the sim recorder, pxr) or from a log
(`records_from_log`, the subset a log carries), so the checks are unit-tested on synthetic states.

    report = audit_run(state, records, AuditSettings())
    for line in report.result_lines(): print(line)
    report.write_sidecar("logs/<run>.audit.json")
    open_issues(report, dry_run=True)
"""
from __future__ import annotations

import json
import math
import re
import subprocess
from dataclasses import asdict, dataclass, field, fields
from typing import Callable, Dict, Iterable, List, Optional, Sequence, Tuple

import numpy as np

GH = "/home/guy/.local/bin/gh"
ISSUE_LABEL = "run-audit"
SOFT_CODES = (100, 41)             # wait timeout, suction timeout: not controller errors (cell/sorting.py CODES_SOFT)
G = 9.81


# --- geometry -------------------------------------------------------------------------------------------------------
@dataclass
class Box:
    """An oriented box: centre (m, world), axes as rows (unit vectors, world), half extents along them (m)."""
    centre: Tuple[float, float, float]
    axes: Tuple[Tuple[float, float, float], ...]
    half: Tuple[float, float, float]

    @classmethod
    def from_pose(cls, centre, size, yaw_deg=0.0, tilt_deg=0.0, tilt_axis=0):
        """A box of full `size` (m) at `centre`, turned by yaw about z, then tilted about its own axis `tilt_axis`."""
        cy, sy = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
        Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1.0]])
        ct, st = math.cos(math.radians(tilt_deg)), math.sin(math.radians(tilt_deg))
        Rt = {0: np.array([[1, 0, 0], [0, ct, -st], [0, st, ct]]), 1: np.array([[ct, 0, st], [0, 1, 0], [-st, 0, ct]])}[tilt_axis]
        R = Rz @ Rt
        return cls(tuple(float(v) for v in centre), tuple(tuple(float(v) for v in R[:, i]) for i in range(3)),
                   tuple(float(s) / 2 for s in size))

    def arrays(self):
        return np.asarray(self.centre, float), np.asarray(self.axes, float), np.asarray(self.half, float)

    def corners(self) -> np.ndarray:
        c, A, h = self.arrays()
        signs = np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)], float)
        return c + (signs * h) @ A

    def thickness_axis(self) -> int:
        return int(np.argmin(self.half))

    def tilt_deg(self) -> float:
        """How far the box's thin axis is from vertical (0: lying flat, 90: on its edge)."""
        a = np.asarray(self.axes[self.thickness_axis()], float)
        return math.degrees(math.acos(min(1.0, abs(float(a[2])))))

    def to_json(self):
        return {"c": [round(v, 5) for v in self.centre], "axes": [[round(v, 5) for v in a] for a in self.axes],
                "half": [round(v, 5) for v in self.half]}

    @classmethod
    def from_json(cls, d):
        return cls(tuple(d["c"]), tuple(tuple(a) for a in d["axes"]), tuple(d["half"]))


def box_penetration(a: Box, b: Box) -> float:
    """Penetration depth (m) of two oriented boxes by the separating-axis test: the smallest overlap over the 15
    candidate axes, 0 when any axis separates them."""
    ca, Aa, ha = a.arrays()
    cb, Ab, hb = b.arrays()
    d = cb - ca
    axes = list(Aa) + list(Ab)
    for i in range(3):
        for j in range(3):
            v = np.cross(Aa[i], Ab[j])
            n = np.linalg.norm(v)
            if n > 1e-6:
                axes.append(v / n)
    best = math.inf
    for L in axes:
        ra = float(np.sum(ha * np.abs(Aa @ L)))
        rb = float(np.sum(hb * np.abs(Ab @ L)))
        ov = ra + rb - abs(float(d @ L))
        if ov <= 0:
            return 0.0
        best = min(best, ov)
    return best


def table_penetration(b: Box, table_z: float = 0.0) -> float:
    """How far (m) the box's lowest corner lies under the table top."""
    return max(0.0, table_z - float(b.corners()[:, 2].min()))


def in_pad(xy, pad, size) -> bool:
    """Is the point (x, y) m on the pad's footprint: pad = (x, y, yaw deg), size = (sx, sy) m."""
    px, py, yaw = pad
    c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    dx, dy = xy[0] - px, xy[1] - py
    u, v = dx * c + dy * s, -dx * s + dy * c
    return abs(u) <= size[0] / 2 and abs(v) <= size[1] / 2


# --- force traces ---------------------------------------------------------------------------------------------------
def filtered_peak(values: Sequence[float], min_steps: int = 2) -> float:
    """The largest level the signal held for at least `min_steps` consecutive samples (the max over windows of the
    window minimum): a one-step solver spike does not count, a press that lasts does. 0 for an empty trace."""
    v = [abs(float(x)) for x in values if x is not None and math.isfinite(float(x))]
    if not v:
        return 0.0
    k = max(1, int(min_steps))
    if len(v) < k:
        return min(v)
    return max(min(v[i:i + k]) for i in range(len(v) - k + 1))


# --- settings, checks, report ---------------------------------------------------------------------------------------
@dataclass
class AuditSettings:
    """Every threshold the auditor uses. A check trips when its worst value exceeds its threshold. Calibrated on
    tight_stack and high40 at seed 100 (results/area-10-run-audit.md): loud on the old 4 mm path's pressed and flung
    phones, quiet on the guarded runs."""
    phone_penetration_mm: float = 3.0      # oriented-box overlap of two phones (stop or after release)
    table_penetration_mm: float = 2.0      # a phone's lowest corner under the table top
    press_depth_mm: float = 3.0            # commanded interference at the stop: held phone's true low point under the pad's true top
    press_force_min_n: float = 15.0        # ... counted only with at least this set-down force (a phone pushed up in the cup reads deep at 9 N)
    release_offset_mm: float = 60.0        # the released phone's rest position from the release point (pad 220 x 130 mm: 65 mm is its short edge)
    neighbour_shift_mm: float = 15.0       # how far the set-down moved a phone already on the pad
    final_shift_mm: float = 25.0           # a placed phone's move between its release and the end of the run
    topple_tilt_deg: float = 30.0          # a phone on a pad more tilted than this is on its edge (a toppled stack)
    pad_shortfall: int = 1                 # phones the loop counted on a pad that are not on its footprint at the end
    force_spike_steps: int = 2             # a force level must hold this many sensor samples (sim steps) to count
    phase_force_n: Dict[str, float] = field(default_factory=lambda: {
        "setdown": 40.0, "setdown guarded": 40.0, "descend": 40.0, "descend blended": 40.0, "descend guarded": 40.0})
    phase_force_default_n: float = 80.0    # any other phase (transits, lift): inertia only, a contact here is a collision
    pick_press_n: float = 10.0             # owner check (a): peak tool-axis force from first contact to grip
    grip_load_frac: float = 0.8            # owner check (b): grip load as a fraction of the cup's coaxial or shear capacity
    grip_clear_m: float = 0.010            # the grip load counts once the phone is this far over where it was gripped
    cup_coaxial_n: float = 40.0            # cell/tools.py cup30 (SimArm defaults)
    cup_shear_n: float = 20.0
    release_impact_n: float = 30.0         # owner check (c): peak tool-axis force in the window after the cup opens
    touchdown_mm_s: float = 800.0          # owner check (c): the phone's speed at touchdown (800 mm/s ~ a 33 mm free fall; clean set-downs reach 590 old, 705 guarded)
    release_window_s: float = 0.5
    link_ceiling_crossings: int = 0        # any crossing trips
    controller_errors: int = 0
    timeouts: int = 0
    setdown_faults: int = 0


@dataclass
class Check:
    name: str
    unit: str
    threshold: float
    count: int = 0                         # picks (or pads) over the threshold
    worst: Optional[float] = None
    worst_pick: Optional[int] = None
    picks: List[int] = field(default_factory=list)
    measured: int = 0                      # how many values the check saw (0: no data, e.g. no F/T on a log-only audit)
    detail: List[str] = field(default_factory=list)

    @property
    def tripped(self) -> bool:
        return self.count > 0

    def see(self, value, pick=None, flag_fn=None, detail=""):
        if value is None:
            return False
        self.measured += 1
        v = float(value)
        if self.worst is None or v > self.worst:
            self.worst, self.worst_pick = v, pick
        over = v > self.threshold if flag_fn is None else flag_fn(v)
        if over:
            self.count += 1
            if pick is not None and pick not in self.picks:
                self.picks.append(pick)
            if detail:
                self.detail.append(detail)
        return over

    def line(self) -> str:
        w = "-" if self.worst is None else (f"{self.worst:.1f}" if isinstance(self.worst, float) else str(self.worst))
        state = "TRIP" if self.tripped else ("ok" if self.measured else "no data")
        picks = ",".join(str(p) for p in self.picks[:12]) + ("..." if len(self.picks) > 12 else "")
        return (f"RESULT audit:   {self.name}: {state}, {self.count} over {self.threshold:g} {self.unit}, worst {w} {self.unit}"
                f"{'' if self.worst_pick is None else f' (pick {self.worst_pick})'}, n {self.measured}" + (f", picks {picks}" if picks else ""))


@dataclass
class RunState:
    """The end of a run. phones: path -> Box at the end; pads: name -> (x, y, yaw deg); pad_size (m); pad_counts: the
    loop's own count per pad; marks / video_fps: the recording's per-pick frame marks (demo/phone-sort-<name>.json);
    ceiling_events: cell/link_watch CeilingCheck.events; log_path: where the run's log is."""
    run: str
    phones: Dict[str, Box] = field(default_factory=dict)
    pads: Dict[str, Tuple[float, float, float]] = field(default_factory=dict)
    pad_size: Tuple[float, float] = (0.20, 0.12)
    pad_counts: Dict[str, int] = field(default_factory=dict)
    marks: Dict[str, int] = field(default_factory=dict)
    video_fps: Optional[float] = None
    ceiling_events: List[dict] = field(default_factory=list)
    log_path: str = ""
    table_z: float = 0.0
    source: str = "sim"                    # "sim" (cell/audit_sim.py) or "log" (records_from_log: no geometry, no traces)
    stop_reason: str = ""                  # SortResults.stop_reason (issue #71; #98 pads full): why the run ended early, "" when it ran out
    stop_code: int = 0                     # SortResults.stop_code (CODE_PADS_FULL -915, CODE_NO_DESTINATION -914, a controller code)


@dataclass
class AuditReport:
    run: str
    checks: Dict[str, Check]
    per_pick: Dict[int, dict]
    settings: dict
    source: str = "sim"
    log_path: str = ""
    pad_detail: Dict[str, dict] = field(default_factory=dict)
    stop_reason: str = ""                  # the run's stop (RunState.stop_reason): reported, not a check (a stop is the loop's decision)
    stop_code: int = 0

    @property
    def tripped(self) -> List[Check]:
        return [c for c in self.checks.values() if c.tripped]

    def flagged_picks(self) -> List[int]:
        return sorted(p for p, r in self.per_pick.items() if r.get("flags"))

    def column(self) -> str:
        """The scenario-row cell: 'ok' or 'N flags: check(count) ...'."""
        t = self.tripped
        col = "ok" if not t else f"{len(t)} flags: " + " ".join(f"{c.name}({c.count})" for c in t)
        return col + (f"; stopped: {self.stop_reason}" if self.stop_reason else "")

    def result_lines(self) -> List[str]:
        t = self.tripped
        head = (f"RESULT audit: {self.run}: {'CLEAN' if not t else 'FLAGGED ' + ', '.join(c.name for c in t)}; "
                f"{len(self.per_pick)} picks audited, {len(self.flagged_picks())} flagged {self.flagged_picks()[:20]}; source {self.source}"
                + (f"; stopped: {self.stop_reason}" if self.stop_reason else ""))
        code = f" (code {self.stop_code})" if self.stop_code and f"code {self.stop_code}" not in self.stop_reason else ""   # pads full names its code already
        stop = [f"RESULT audit:   stop: {self.stop_reason}{code}; the run ended early, not a check"] if self.stop_reason else []
        return [head] + stop + [c.line() for c in self.checks.values()]

    def to_json(self) -> dict:
        return {"run": self.run, "format": "run-audit-v1", "source": self.source, "log": self.log_path,
                "clean": not self.tripped, "column": self.column(), "stop_reason": self.stop_reason, "stop_code": self.stop_code,
                "checks": {k: {"tripped": c.tripped, "count": c.count, "threshold": c.threshold, "unit": c.unit,
                               "worst": None if c.worst is None else round(c.worst, 3), "worst_pick": c.worst_pick,
                               "picks": c.picks, "measured": c.measured, "detail": c.detail[:20]} for k, c in self.checks.items()},
                "picks": [dict(pick=p, **r) for p, r in sorted(self.per_pick.items())],
                "pads": self.pad_detail, "settings": self.settings}

    def write_sidecar(self, path: str) -> str:
        with open(path, "w") as fh:
            json.dump(self.to_json(), fh, indent=1, default=str)
        return path


def _frame_times(pick: int, marks: Dict[str, int], fps: Optional[float]):
    """(start s, end s) of pick n in the recording: from the end mark of the previous marked pick to pick n's own."""
    if not marks or not fps or f"pick{pick}" not in marks:
        return None
    end = marks[f"pick{pick}"]
    prev = [v for k, v in marks.items() if re.fullmatch(r"pick\d+", k) and int(k[4:]) < pick]
    start = max(prev) if prev else 0
    return [round(start / fps, 2), round(end / fps, 2)]


def audit_run(state: RunState, records: Sequence[dict], settings: Optional[AuditSettings] = None) -> AuditReport:
    """Run every check over the per-pick records (see cell/audit_sim.py AuditRecorder.records for the keys; any key
    may be missing, a check without data says 'no data') and the end state."""
    s = settings or AuditSettings()
    mm = 1000.0
    C = {n: Check(n, u, t) for n, u, t in (
        ("phone_penetration", "mm", s.phone_penetration_mm), ("table_penetration", "mm", s.table_penetration_mm),
        ("press_depth", "mm", s.press_depth_mm), ("release_offset", "mm", s.release_offset_mm),
        ("neighbour_shift", "mm", s.neighbour_shift_mm), ("final_shift", "mm", s.final_shift_mm),
        ("topple", "phones", 0), ("setdown_force", "N", min(v for k, v in s.phase_force_n.items() if k.startswith("setdown"))),
        ("descend_force", "N", min(v for k, v in s.phase_force_n.items() if k.startswith("descend"))),
        ("transit_force", "N", s.phase_force_default_n), ("pick_press", "N", s.pick_press_n),
        ("grip_load", "frac", s.grip_load_frac), ("release_impact", "N", s.release_impact_n),
        ("touchdown_speed", "mm/s", s.touchdown_mm_s), ("link_ceiling", "crossings", s.link_ceiling_crossings),
        ("controller_error", "picks", s.controller_errors), ("timeout", "picks", s.timeouts), ("setdown_fault", "picks", s.setdown_faults))}
    per_pick: Dict[int, dict] = {}

    def flag(p, name, value):
        per_pick.setdefault(p, {"flags": [], "values": {}})
        if name not in per_pick[p]["flags"]:
            per_pick[p]["flags"].append(name)

    def val(p, name, value):
        if value is None:
            return
        per_pick.setdefault(p, {"flags": [], "values": {}})["values"][name] = round(float(value), 3)

    released_at: Dict[str, Tuple[int, np.ndarray]] = {}       # path -> (pick, centre right after its release)
    for r in records:
        p = int(r.get("pick", 0))
        per_pick.setdefault(p, {"flags": [], "values": {}})
        for k in ("pad", "held", "status", "fault"):
            if r.get(k) not in (None, ""):
                per_pick[p][k] = r[k]
        if r.get("sim_t") is not None:
            per_pick[p]["sim_t"] = round(float(r["sim_t"]), 2)
        held = r.get("held")
        # penetration at the stop and after the release (the held phone against the others, and against the table)
        for when in ("stop", "release"):
            boxes = r.get(f"{when}_boxes") or {}
            hb = boxes.get(held) if held else None
            if hb is None:
                continue
            others = [box_penetration(hb, b) for q, b in boxes.items() if q != held]
            worst = max(others) * mm if others else 0.0
            val(p, f"phone_penetration_{when}_mm", worst)
            if C["phone_penetration"].see(worst, p, detail=f"pick {p} {when}: {worst:.1f} mm into a phone on {r.get('pad')}"):
                flag(p, "phone_penetration", worst)
            tp = max([table_penetration(b, state.table_z) for b in boxes.values()] or [0.0]) * mm
            val(p, f"table_penetration_{when}_mm", tp)
            if C["table_penetration"].see(tp, p, detail=f"pick {p} {when}: a phone {tp:.1f} mm under the table"):
                flag(p, "table_penetration", tp)
        if r.get("press_depth_mm") is not None:
            v = float(r["press_depth_mm"])
            val(p, "press_depth_mm", v)
            f_sd = max([x for k, x in (r.get("phase_peaks_n") or {}).items() if k.startswith("setdown") and x is not None] or [math.inf])
            if C["press_depth"].see(max(0.0, v), p, flag_fn=lambda x: x > s.press_depth_mm and f_sd >= s.press_force_min_n, detail=f"pick {p}: held phone {v:.1f} mm below the {r.get('pad')} stack top at the stop"):
                flag(p, "press_depth", v)
        # displacement
        if r.get("release_offset_mm") is not None:
            v = float(r["release_offset_mm"])
            val(p, "release_offset_mm", v)
            if C["release_offset"].see(v, p, detail=f"pick {p}: phone came to rest {v:.0f} mm from the release point ({r.get('pad')})"):
                flag(p, "release_offset", v)
        before, after = r.get("before_boxes") or {}, r.get("release_boxes") or {}
        shifts = [float(np.linalg.norm(np.asarray(after[q].centre) - np.asarray(before[q].centre))) * mm
                  for q in before if q in after and q != held]
        if r.get("neighbour_shift_mm") is not None:
            shifts.append(float(r["neighbour_shift_mm"]))
        if shifts:
            v = max(shifts)
            val(p, "neighbour_shift_mm", v)
            if C["neighbour_shift"].see(v, p, detail=f"pick {p}: the set-down moved a phone on {r.get('pad')} by {v:.0f} mm"):
                flag(p, "neighbour_shift", v)
        if held and held in after:
            released_at[held] = (p, np.asarray(after[held].centre, float))
        # forces
        for ph, v in (r.get("phase_peaks_n") or {}).items():
            if v is None:
                continue
            thr = s.phase_force_n.get(ph, s.phase_force_default_n)
            name = "setdown_force" if ph.startswith("setdown") else "descend_force" if ph.startswith("descend") else "transit_force"
            val(p, f"force_{ph.replace(' ', '_')}_n", v)
            if C[name].see(v, p, flag_fn=lambda x, t=thr: x > t, detail=f"pick {p}: {v:.0f} N in phase {ph} (limit {thr:g})"):
                flag(p, name, v)
        if r.get("pick_press_n") is not None:
            v = float(r["pick_press_n"])
            val(p, "pick_press_n", v)
            if C["pick_press"].see(v, p, detail=f"pick {p}: {v:.1f} N pressing on the phone from contact to grip"):
                flag(p, "pick_press", v)
        coax, shear = r.get("grip_coaxial_n"), r.get("grip_shear_n")
        if coax is not None or shear is not None:
            fc = (float(coax or 0.0) / s.cup_coaxial_n) if s.cup_coaxial_n else 0.0
            fs = (float(shear or 0.0) / s.cup_shear_n) if s.cup_shear_n else 0.0
            val(p, "grip_coaxial_n", coax)
            val(p, "grip_shear_n", shear)
            val(p, "grip_coaxial_frac", fc)
            val(p, "grip_shear_frac", fs)
            val(p, "grip_accel_load_n", r.get("grip_accel_load_n"))
            v = max(fc, fs)
            if C["grip_load"].see(v, p, detail=f"pick {p}: grip load {coax or 0:.1f} N coaxial ({fc:.0%}), {shear or 0:.1f} N shear ({fs:.0%})"):
                flag(p, "grip_load", v)
        if r.get("release_impact_n") is not None:
            v = float(r["release_impact_n"])
            val(p, "release_impact_n", v)
            if C["release_impact"].see(v, p, detail=f"pick {p}: {v:.0f} N on the tool after the cup opened"):
                flag(p, "release_impact", v)
        if r.get("touchdown_mm_s") is not None:
            v = float(r["touchdown_mm_s"])
            val(p, "touchdown_mm_s", v)
            if C["touchdown_speed"].see(v, p, detail=f"pick {p}: phone hit at {v:.0f} mm/s"):
                flag(p, "touchdown_speed", v)
        # controller, timeouts, faults, ceiling
        ec = int(r.get("error_code") or 0)
        hard = [int(c) for c in (r.get("codes") or []) if c not in (0, None) and int(c) not in SOFT_CODES and int(c) > 0]
        if r.get("stopped") or ec or hard:
            C["controller_error"].see(1, p, flag_fn=lambda x: True, detail=f"pick {p}: controller error {ec or hard}")
            flag(p, "controller_error", ec or (hard[0] if hard else 1))
        n_to = int(r.get("timeouts") or 0)
        if n_to:
            C["timeout"].see(n_to, p, flag_fn=lambda x: x > s.timeouts, detail=f"pick {p}: {n_to} timeouts")
            if n_to > s.timeouts:
                flag(p, "timeout", n_to)
        if r.get("setdown_fault"):
            C["setdown_fault"].see(1, p, flag_fn=lambda x: True, detail=f"pick {p}: {str(r['setdown_fault'])[:160]}")
            flag(p, "setdown_fault", 1)
        for ev in r.get("ceiling_events") or []:
            C["link_ceiling"].see(1, p, flag_fn=lambda x: True, detail=f"pick {p}: {ev}")
            flag(p, "link_ceiling", 1)
        if r.get("log_lines"):
            per_pick[p]["log_lines"] = list(r["log_lines"])[:12]
    # the no-data checks still say how many picks they saw
    for name in ("controller_error", "timeout", "setdown_fault", "link_ceiling"):
        C[name].measured = max(C[name].measured, len(records))
    for ev in state.ceiling_events:                        # crossings outside a pick (the clean-up, the park)
        if not any(ev in (r.get("ceiling_events") or []) for r in records):
            C["link_ceiling"].see(1, None, flag_fn=lambda x: True, detail=str(ev))

    # end state: final shift since release, topples per pad
    pad_detail = {}
    if state.phones:
        for path, (p, c0) in released_at.items():
            b = state.phones.get(path)
            if b is None:
                continue
            later = [r for r in records if r.get("held") == path and int(r.get("pick", 0)) > p]
            if later:                                       # picked again (a stray re-sorted): not a drift
                continue
            v = float(np.linalg.norm(np.asarray(b.centre) - c0)) * mm
            val(p, "final_shift_mm", v)
            if C["final_shift"].see(v, p, detail=f"pick {p}: {path.rsplit('/', 1)[-1]} moved {v:.0f} mm after its release"):
                flag(p, "final_shift", v)
        for pad, xyyaw in state.pads.items():
            on = [q for q, b in state.phones.items() if in_pad(b.centre[:2], xyyaw, state.pad_size) and b.centre[2] < 0.3]
            edge = [q for q in on if state.phones[q].tilt_deg() > s.topple_tilt_deg]
            counted = int(state.pad_counts.get(pad, len(on)))
            short = counted - len(on)
            pad_detail[pad] = {"counted": counted, "on_pad": len(on), "on_edge": [q.rsplit('/', 1)[-1] for q in edge]}
            bad = len(edge) + (short if short >= s.pad_shortfall else 0)
            last = max([int(r.get("pick", 0)) for r in records if r.get("pad") == pad and str(r.get("status", "OK")).startswith("OK")]
                       or [0]) or None        # the last phone placed there
            C["topple"].see(bad, last, flag_fn=lambda x: x > 0,
                            detail=f"pad {pad}: loop counted {counted}, {len(on)} on the footprint, {len(edge)} on edge")
            if bad and last is not None:
                flag(last, "topple", bad)
    for p, r in per_pick.items():
        ft = _frame_times(p, state.marks, state.video_fps)
        if ft is not None:
            r["frame_s"] = ft
    return AuditReport(state.run, C, per_pick, asdict(s), source=state.source, log_path=state.log_path, pad_detail=pad_detail,
                       stop_reason=state.stop_reason or "", stop_code=int(state.stop_code or 0))


# --- raw records on disk (re-audit with other thresholds, no GPU) -----------------------------------------------------
def _enc(v):
    if isinstance(v, Box):
        return {"__box__": v.to_json()}
    if isinstance(v, dict):
        return {k: _enc(x) for k, x in v.items()}
    if isinstance(v, (list, tuple)):
        return [_enc(x) for x in v]
    if isinstance(v, np.generic):
        return v.item()
    return v


def _dec(v):
    if isinstance(v, dict):
        return Box.from_json(v["__box__"]) if "__box__" in v else {k: _dec(x) for k, x in v.items()}
    if isinstance(v, list):
        return [_dec(x) for x in v]
    return v


def save_records(path: str, state: RunState, records: Sequence[dict]) -> str:
    """state and records as JSON (boxes included) so `load_records` + `audit_run` can redo the audit later."""
    with open(path, "w") as fh:
        json.dump({"state": _enc({f.name: getattr(state, f.name) for f in fields(state)}), "records": _enc(list(records))}, fh, default=str)
    return path


def load_records(path: str) -> Tuple[RunState, List[dict]]:
    with open(path) as fh:
        d = json.load(fh)
    st = _dec(d["state"])
    st["pads"] = {k: tuple(v) for k, v in st.get("pads", {}).items()}
    st["pad_size"] = tuple(st.get("pad_size", (0.22, 0.13)))
    return RunState(**st), _dec(d["records"])


# --- records from a log (what an old run's log carries) -------------------------------------------------------------
PICK_RE = re.compile(r"RESULT pick (\d+): (\S+) .*?-> (.+?): (.+?), ([\d.]+) s")   # pick, path, pad (or "set back in the pile"), status


def records_from_log(path: str) -> List[dict]:
    """Per-pick records from a scenario or demo log: RESULT pick lines, the `RESULT   guard {...}` set-down truth
    (FT=1 runs: interference depth, peak force, offset after the release), set-down faults, timeouts, ceiling lines.
    No boxes and no traces: the geometry checks and the owner force checks need the sim recorder."""
    recs: List[dict] = []
    cur: dict = {"log_lines": []}
    for line in open(path, errors="replace"):
        line = line.rstrip("\n")
        i = line.find("RESULT")
        if i < 0:
            continue
        m = line[i:]
        if m.startswith("RESULT   guard {"):
            try:
                g = json.loads(m[len("RESULT   guard "):])
            except json.JSONDecodeError:
                continue
            if g.get("kind") == "setdown":
                cur["pad"], cur["held"] = g.get("pad"), g.get("held")
                d = g.get("true_depth_mm", g.get("depth_mm"))
                cur["press_depth_mm"] = d
                if g.get("peak_n") is not None:
                    cur.setdefault("phase_peaks_n", {})["setdown guarded" if g.get("guarded") else "setdown"] = g["peak_n"]
            elif g.get("kind") == "pick" and g.get("peak_n") is not None:
                cur.setdefault("phase_peaks_n", {})["descend guarded" if g.get("guarded") else "descend"] = g["peak_n"]
            elif g.get("kind") == "released":
                cur["release_offset_mm"] = g.get("offset_mm")
            elif g.get("kind") == "release_uncertain":      # issue #73: the grip read could not confirm the release
                cur["release_uncertain"] = True
                cur["log_lines"].append(m[:240])
            elif g.get("kind") == "no_destination":         # issue #75: a held phone with nowhere to go stopped the run
                cur["no_destination"] = g.get("why") or True
                cur["log_lines"].append(m[:240])
            continue
        if m.startswith("RESULT   set-down fault"):
            cur["setdown_fault"] = m[len("RESULT   set-down fault: "):]
            cur["log_lines"].append(m)
        elif m.startswith("RESULT ceiling: transit"):
            cur.setdefault("ceiling_events", []).append(m[len("RESULT ceiling: "):][:200])
            cur["log_lines"].append(m)
        elif m.startswith(("RESULT   early contact", "RESULT   implausible", "RESULT   dropped")):
            cur["log_lines"].append(m)
        elif m.startswith("RESULT   set-down wait timed out"):
            cur["log_lines"].append(m)
        pm = PICK_RE.match(m)
        if pm:
            st = pm.group(4)
            cur.update(pick=int(pm.group(1)), status=st, stopped=st == "STOPPED")
            cur.setdefault("pad", pm.group(3))
            cm = re.search(r"codes \[([-\d, ]*)\]", m)
            if cm:
                codes = [int(c) for c in cm.group(1).split(",") if c.strip()]
                cur["codes"] = codes
                cur["timeouts"] = sum(1 for c in codes if c in SOFT_CODES)
            em = re.search(r"error (?:code )?(\d+)", m)
            if st == "STOPPED" and em:
                cur["error_code"] = int(em.group(1))
            cur["log_lines"].append(m[:240])
            recs.append(cur)
            cur = {"log_lines": []}
    return recs


def state_from_log(path: str, run: Optional[str] = None) -> RunState:
    import os
    name = run or os.path.basename(path).rsplit(".log", 1)[0]
    reason, code = stop_from_log(path)
    return RunState(run=name, log_path=path, source="log", stop_reason=reason, stop_code=code)


STOP_RE = re.compile(r"RESULT stop reason: (.+)$")


def stop_from_log(path: str) -> Tuple[str, int]:
    """(stop_reason, code) from the loop's `RESULT stop reason: ...` line (cell/sorting.py stop_run; the first one is the
    run's, as SortResults keeps it), ("", 0) when the run was not stopped."""
    for line in open(path, errors="replace"):
        i = line.find("RESULT stop reason: ")
        if i < 0:
            continue
        m = STOP_RE.match(line[i:].rstrip("\n"))
        if m:
            reason = m.group(1).strip()
            c = re.search(r"code (-?\d+)", reason)
            return reason, int(c.group(1)) if c else 0
    return "", 0


def load_marks(json_path: str) -> Tuple[Dict[str, int], Optional[float]]:
    """(marks, video_fps) from a recording's JSON (demo/phone-sort-<name>.json)."""
    with open(json_path) as fh:
        d = json.load(fh)
    return d.get("marks") or {}, d.get("video_fps")


# --- GitHub issues --------------------------------------------------------------------------------------------------
def issue_title(report: AuditReport) -> str:
    return f"run-audit: {report.run}"


def issue_body(report: AuditReport, max_picks: int = 15) -> str:
    out = [f"Automatic post-run audit (cell/run_audit.py, issue #52) of **{report.run}** flagged "
           f"{len(report.tripped)} check(s); source {report.source}" + (f", log `{report.log_path}`" if report.log_path else "") + ".", "",
           "```"] + report.result_lines() + ["```", "", "| pick | flags | frame s (start, end) | values |", "|---|---|---|---|"]
    for p in report.flagged_picks()[:max_picks]:
        r = report.per_pick[p]
        vals = ", ".join(f"{k} {v}" for k, v in r["values"].items() if any(k.startswith(f.split('_')[0]) for f in r["flags"]))
        out.append(f"| {p} | {', '.join(r['flags'])} | {r.get('frame_s', '-')} | {vals[:200]} |")
    lines = [l for p in report.flagged_picks()[:max_picks] for l in report.per_pick[p].get("log_lines", [])][:30]
    if lines:
        out += ["", "Log lines of the flagged picks:", "```"] + lines + ["```"]
    out += ["", f"Sidecar: `logs/{report.run}.audit.json` (per-pick flags and frame times for the review page)."]
    return "\n".join(out)


def open_issues(report: AuditReport, dry_run: bool = False, gh: str = GH, repo: Optional[str] = None,
                runner: Callable = subprocess.run, log: Callable[[str], None] = print) -> Optional[dict]:
    """One GitHub issue per run labelled run-audit when any check tripped; deduplicated by the run name in the title
    (an open or closed issue with the same title gets no second one). Returns {"action": ..., "title", "number"/"body"}
    or None when the run is clean. dry_run: look nothing up, create nothing, return the would-be issue."""
    if not report.tripped:
        return None
    title, body = issue_title(report), issue_body(report)
    if dry_run:
        log(f"RESULT audit issue: dry run, would open '{title}' ({len(body)} chars)")
        return {"action": "dry_run", "title": title, "body": body}
    rp = ["--repo", repo] if repo else []
    q = runner([gh, "issue", "list", *rp, "--label", ISSUE_LABEL, "--state", "all", "--search", f'"{report.run}" in:title',
                "--json", "number,title", "--limit", "50"], capture_output=True, text=True)
    try:
        found = [i for i in json.loads(q.stdout or "[]") if i.get("title") == title]
    except json.JSONDecodeError:
        found = []
    if found:
        log(f"RESULT audit issue: #{found[0]['number']} already open for {report.run}; not duplicated")
        return {"action": "exists", "title": title, "number": found[0]["number"]}
    runner([gh, "label", "create", ISSUE_LABEL, *rp, "--color", "B60205", "--description", "flagged by the post-run auditor (cell/run_audit.py)",
            "--force"], capture_output=True, text=True)
    c = runner([gh, "issue", "create", *rp, "--title", title, "--label", ISSUE_LABEL, "--body", body], capture_output=True, text=True)
    url = (c.stdout or "").strip().splitlines()[-1] if (c.stdout or "").strip() else ""
    num = int(url.rsplit("/", 1)[-1]) if url.rsplit("/", 1)[-1].isdigit() else None
    log(f"RESULT audit issue: opened {url or '(gh failed: ' + (c.stderr or '').strip()[:120] + ')'}")
    return {"action": "created" if num else "failed", "title": title, "number": num, "url": url}
