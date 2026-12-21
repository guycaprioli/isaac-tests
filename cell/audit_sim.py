"""The sim side of the post-run auditor (issue #52): records what cell/run_audit.py checks, while a run goes.

AuditRecorder hangs off three passive hooks and steers nothing:
* SimArm.step_hook (one attribute test per physics step when unset): reads the six-axis F/T model every step
  (SimArm._ft_tool_raw, the flange joint's reaction, the sensor switched on but never zeroed or read by the loop,
  so the guards stay off when they are off), the held phone's pose during a carry and the released phone's pose
  for the release window;
* SortSettings.guard_hook (chained in front of any the script already set): snapshots the oriented boxes of the
  phones round the pad at the set-down plan, at the stop and after the release;
* the loop's log function: pick numbers, phase ends (the per-phase force peaks), set-down faults, ceiling lines.

    rec = AuditRecorder(sim, stage, phone_paths=lambda: [d.path for d in truth.find_phones()], pads=zones,
                        pad_size=G.DROP_ZONE_SIZE)
    rec.attach(settings)            # step hook, F/T on, guard hook chained
    log = rec.wrap_log(log)
    ... sort_pile(..., log=log) ...
    state, records = rec.finish(run_name, results)
    report = run_audit.audit_run(state, records, rec.settings)

pxr is imported here (it reads the stage); the checks themselves live in cell/run_audit.py.
"""
from __future__ import annotations

import math
import re
from typing import Callable, Dict, List, Optional

import numpy as np

from cell import run_audit as RA

PHASE_RE = re.compile(r"RESULT   phase (.+?) ([\d.]+) s$")


class AuditRecorder:
    def __init__(self, sim, stage, phone_paths: Callable[[], List[str]], pads: Dict[str, tuple], pad_size=(0.22, 0.13),
                 settings: Optional[RA.AuditSettings] = None, near_m: float = 0.25):
        self.sim, self.stage, self.phone_paths, self.pads, self.pad_size = sim, stage, phone_paths, dict(pads), tuple(pad_size)
        self.settings = settings or RA.AuditSettings()
        self.near_m = near_m
        self.records: List[dict] = []
        self.cur: dict = self._new()
        self.n_picks = 0
        self._seg: List[list] = []          # F/T samples since the last phase end (after the previous phase's last 3)
        self._tail = 0
        self._last_f = None
        self._n_ev = len(getattr(sim, "grip_events", []))
        self._press = None                  # pick press window: {"ref", "fz": []}
        self._carry = None                  # {"ref", "path", "mass", "f": [], "pos": []}
        self._rel = None                    # release window: {"t0", "ref", "f": [], "z": [], "path", "rec"}
        self._ref_empty = None              # F/T at the pick hover, empty cup
        self._plan = {}
        self._bbox = None
        self.steps = 0
        self.ft_ok = False
        self.failed = ""

    @staticmethod
    def _new():
        return {"log_lines": [], "phase_peaks_n": {}}

    # ----- wiring ----------------------------------------------------------------------------------------------------
    def attach(self, sort_settings=None):
        sim = self.sim
        if hasattr(sim, "set_ft_sensor_enable"):
            sim.set_ft_sensor_enable(1)     # the model's reading only; no zero, no guard: the loop's path is unchanged
            self.ft_ok = getattr(sim, "_ft_row", None) is not None
        sim.step_hook = self.on_step
        if sort_settings is not None:
            prev = sort_settings.guard_hook

            def chained(kind, info, _prev=prev):
                try:
                    self.on_guard(kind, info)
                except Exception as e:      # the loop's own hook wrapper would log it; keep the script's hook running
                    print(f"RESULT audit recorder: guard hook {kind} failed: {type(e).__name__}: {e}", flush=True)
                finally:
                    if _prev is not None:
                        _prev(kind, info)
            sort_settings.guard_hook = chained
        return self

    def detach(self):
        if getattr(self.sim, "step_hook", None) == self.on_step:
            self.sim.step_hook = None

    def wrap_log(self, log):
        def wrapped(m, _log=log):
            try:
                self.on_log(m)
            except Exception as e:          # an instrument never ends a run
                print(f"RESULT audit recorder: log hook failed: {type(e).__name__}: {e}", flush=True)
            return _log(m)
        return wrapped

    # ----- stage reads -----------------------------------------------------------------------------------------------
    def box(self, path) -> Optional[RA.Box]:
        from pxr import Usd, UsdGeom, Gf
        prim = self.stage.GetPrimAtPath(path)
        if not prim or not prim.IsValid():
            return None
        if self._bbox is None:
            self._bbox = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_], useExtentsHint=False)
        self._bbox.Clear()
        b = self._bbox.ComputeUntransformedBound(prim)
        rng = b.GetRange()
        if rng.IsEmpty():
            return None
        M = b.GetMatrix() * UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        lo, hi = rng.GetMin(), rng.GetMax()
        c = M.Transform((lo + hi) / 2)
        rows = [Gf.Vec3d(*[M[i][k] for k in range(3)]) for i in range(3)]
        half = tuple((hi[i] - lo[i]) / 2 * rows[i].GetLength() for i in range(3))
        axes = tuple(tuple(rows[i].GetNormalized()) for i in range(3))
        return RA.Box(tuple(c), axes, half)

    def centre(self, path):
        from pxr import Usd, UsdGeom
        prim = self.stage.GetPrimAtPath(path)
        if not prim or not prim.IsValid():
            return None
        t = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default()).ExtractTranslation()
        return np.array([t[0], t[1], t[2]], float)

    def mass(self, path) -> float:
        from pxr import UsdPhysics
        prim = self.stage.GetPrimAtPath(path)
        try:
            m = UsdPhysics.MassAPI(prim).GetMassAttr().Get()
            return float(m) if m else 0.175
        except Exception:
            return 0.175

    def boxes_near(self, x, y, extra=()):
        out = {}
        for p in list(self.phone_paths()) + [e for e in extra if e]:
            if p in out:
                continue
            b = self.box(p)
            if b is not None and (p in extra or math.hypot(b.centre[0] - x, b.centre[1] - y) < self.near_m):
                out[p] = b
        return out

    def all_boxes(self):
        return {p: b for p in self.phone_paths() for b in [self.box(p)] if b is not None}

    # ----- per step --------------------------------------------------------------------------------------------------
    def on_step(self, sim):
        try:
            self._on_step(sim)
        except Exception as e:              # an instrument never ends a run: report once, stop recording
            print(f"RESULT audit recorder: step hook failed ({type(e).__name__}: {e}); recorder off", flush=True)
            self.failed = f"{type(e).__name__}: {e}"
            sim.step_hook = None

    def _on_step(self, sim):
        self.steps += 1
        f = sim._ft_tool_raw() if self.ft_ok else None
        if f is not None:
            f = [float(v) for v in f]
            self._last_f = f
            self._seg.append(f)
            if self._press is not None:
                self._press["fz"].append(f[2] - self._press["ref"][2])
        ev = sim.grip_events
        while self._n_ev < len(ev):
            self._on_grip_event(ev[self._n_ev])
            self._n_ev += 1
        if self._carry is not None:
            if f is not None:
                self._carry["f"].append([a - b for a, b in zip(f, self._carry["ref"])])
            c = self.centre(self._carry["path"]) if self._carry["path"] else None
            if c is not None:
                self._carry["pos"].append(c)
        r = self._rel
        if r is not None:
            if f is not None:
                r["fz"].append(f[2] - r["ref"][2])
            c = self.centre(r["path"]) if r["path"] else None
            if c is not None:
                r["z"].append(c[2])
            if sim.sim_time - r["t0"] >= self.settings.release_window_s:
                self._close_release()

    def _on_grip_event(self, e):
        k = e.get("kind")
        if k in ("grip", "close"):
            if self._press is not None:
                key = "grip_attach_n" if self._press.get("attach") else "pick_press_n"
                if self.cur.get(key) is None:
                    self.cur[key] = round(RA.filtered_peak(self._press["fz"], self.settings.force_spike_steps), 2)
                self._press = None
            ok = e.get("code") in (0, None) and (e.get("object") or k == "close")
            if ok and self._carry is None:
                path = str(e.get("object")) if e.get("object") else None
                self._carry = {"ref": self._ref_empty or self._last_f, "path": path, "mass": self.mass(path) if path else 0.0,
                               "f": [], "pos": []}
        elif k in ("release", "open"):
            self._close_carry()
            if self._rel is not None:
                self._close_release()
            if self._last_f is not None or self.cur.get("held"):
                self._rel = {"t0": self.sim.sim_time, "ref": self._ref_empty or self._last_f or [0.0] * 6, "fz": [], "z": [],
                             "path": self.cur.get("held") or (self._carry or {}).get("path"), "rec": self.cur}

    def _close_carry(self):
        c, self._carry = self._carry, None
        if c is None or self.cur.get("grip_coaxial_n") is not None:
            return
        k = self.settings.force_spike_steps
        P = np.asarray(c["pos"], float)
        F = c["f"]
        if len(P) == len(F) and len(P):
            # From the moment the phone is clear (10 mm over where it was gripped): before that the cup still presses on
            # the pile (the cup's collider) and the flange reading is that contact, not the load the grip carries.
            # Also not once it is back down near that height (a unit set back into the pile, the cup pushed up by it).
            clear = P[:, 2] > P[0, 2] + self.settings.grip_clear_m
            up = np.nonzero(clear)[0]
            self.cur["grip_press_at_lift_n"] = round(RA.filtered_peak([v[2] for v in c["f"][:int(up[0]) if len(up) else None]], k), 2)
            F = [f for f, ok in zip(F, clear) if ok]
        if F and c["ref"] is not None:
            self.cur["grip_coaxial_n"] = round(RA.filtered_peak([v[2] for v in F], k), 2)
            self.cur["grip_shear_n"] = round(RA.filtered_peak([math.hypot(v[0], v[1]) for v in F], k), 2)
        if len(P) >= 5 and c["mass"]:
            dt = 1.0 / 60.0
            a = (P[2:] - 2 * P[1:-1] + P[:-2]) / dt ** 2
            a[:, 2] += RA.G
            load = c["mass"] * np.linalg.norm(a, axis=1)
            self.cur["grip_accel_load_n"] = round(RA.filtered_peak(load.tolist(), 3), 2)
            self.cur["phone_mass_kg"] = round(c["mass"], 3)

    def _close_release(self):
        r, self._rel = self._rel, None
        if r is None:
            return
        rec = r["rec"]
        rec["release_impact_n"] = round(RA.filtered_peak(r["fz"], self.settings.force_spike_steps), 2) if r["fz"] else None
        z = np.asarray(r["z"], float)
        if len(z) >= 2:
            v = np.diff(z) * 60.0
            rec["touchdown_mm_s"] = round(float(max(0.0, -v.min())) * 1000.0, 1)

    # ----- guard hook (set-down snapshots) ----------------------------------------------------------------------------
    def on_guard(self, kind, info):
        cur = self.cur
        if kind == "pick_plan":
            self._ref_empty = self._last_f
            self._press = {"ref": self._last_f or [0.0] * 6, "fz": []}
        elif kind == "pick":                # the descent has stopped on the phone: the press is first contact to here;
            if self._press is not None:     # the grasp after it (the cup sealing, the gripper joint snapping on) is grip_attach_n
                cur["pick_press_n"] = round(RA.filtered_peak(self._press["fz"], self.settings.force_spike_steps), 2)
                self._press = {"ref": self._press["ref"], "fz": [], "attach": True}
        elif kind == "setdown_plan":
            self._close_carry()             # the grip load is the lift and the carry; the set-down's contact is setdown_force
            held = info.get("held")
            cur["pad"], cur["held"] = info.get("pad"), held
            x, y = info["x_mm"] / 1000, info["y_mm"] / 1000
            cur["target_xy"] = (x, y)
            cur["before_boxes"] = self.boxes_near(x, y, extra=(held,))
            hb = cur["before_boxes"].get(held)
            c, tcp = self.sim.get_position()
            self._plan = {"carry_m": (tcp[2] / 1000 - float(hb.corners()[:, 2].min())) if (hb is not None and c == 0) else None}
        elif kind == "setdown":
            held = info.get("held") or cur.get("held")
            x, y = info["x_mm"] / 1000, info["y_mm"] / 1000
            cur["stop_boxes"] = self.boxes_near(x, y, extra=(held,))
            pad = self.pads.get(info.get("pad"))
            carry = self._plan.get("carry_m")
            if pad is not None and carry is not None and info.get("z_stop_mm") is not None and math.isfinite(info["z_stop_mm"]):
                tops = [float(b.corners()[:, 2].max()) for q, b in cur["before_boxes"].items()
                        if q != held and RA.in_pad(b.centre[:2], pad, self.pad_size)]
                top = max(tops) if tops else 0.0
                cur["press_depth_mm"] = round((top - (info["z_stop_mm"] / 1000 - carry)) * 1000, 2)
        elif kind == "released":
            held = info.get("held") or cur.get("held")
            x, y = info["x_mm"] / 1000, info["y_mm"] / 1000
            cur["release_boxes"] = self.boxes_near(x, y, extra=(held,))
            hb = cur["release_boxes"].get(held)
            if hb is not None:
                cur["release_offset_mm"] = round(math.hypot(hb.centre[0] - x, hb.centre[1] - y) * 1000, 1)
            cur["sim_t"] = self.sim.sim_time
        elif kind == "release_uncertain":   # issue #73: no "released" follows; the pick's record notes it, no geometry here
            cur["release_uncertain"] = True
        elif kind == "no_destination":      # issue #75: a held phone with no pad below the cap and no reject room: the run stops
            cur["no_destination"] = info.get("why") or True

    # ----- log hook ----------------------------------------------------------------------------------------------------
    def on_log(self, m: str):
        ph = PHASE_RE.match(m)
        if ph:
            self._phase_end(ph.group(1))
            return
        self._log_rest(m)

    def _phase_end(self, name):
        seg, self._seg = self._seg, self._seg[-3:]         # the last 3 samples of a phase are the next one's reference
        n0 = self._tail
        self._tail = len(self._seg)
        if len(seg) > n0:
            # the level the phase started at: the median of the previous phase's last samples (one spike cannot set it)
            ref = float(np.median([f[2] for f in seg[:n0]])) if n0 else seg[0][2]
            pk = RA.filtered_peak([f[2] - ref for f in seg[n0:]], self.settings.force_spike_steps)
            d = self.cur["phase_peaks_n"]
            d[name] = round(max(d.get(name, 0.0), pk), 2)

    def _log_rest(self, m):
        if m.startswith("RESULT   set-down fault"):
            self.cur["setdown_fault"] = m[len("RESULT   set-down fault: "):]
            self.cur["log_lines"].append(m[:240])
        elif m.startswith("RESULT ceiling: transit"):
            self.cur.setdefault("ceiling_events", []).append(m[len("RESULT ceiling: "):][:200])
            self.cur["log_lines"].append(m[:240])
        elif m.startswith(("RESULT   early contact", "RESULT   implausible", "RESULT   dropped", "RESULT   set-down at pad",
                           "RESULT   pick descent", "RESULT   set-down wait timed out")):
            self.cur["log_lines"].append(m[:240])
        pm = RA.PICK_RE.match(m)
        if pm:
            self._close_carry()
            self._phase_end("retreat")       # release and retreat belong to this pick, not to the next one's first transit
            self.n_picks = int(pm.group(1))
            self.cur.update(pick=self.n_picks, status=pm.group(4))
            self.cur.setdefault("pad", pm.group(3))
            self.cur["log_lines"].append(m[:240])
            self.records.append(self.cur)
            self.cur = self._new()
            self._press = None

    def checkpoint(self, run: str, log_path: str = ""):
        """(RunState, records) of the picks so far, nothing detached and no end state (no final shift, no topples):
        written when the clean-up pass starts, so a run that dies later (the GPU running out of memory) keeps its audit."""
        state = RA.RunState(run=run, pads=self.pads, pad_size=self.pad_size, log_path=log_path, source="sim-partial")
        return state, [dict(r) for r in self.records]

    # ----- end of run --------------------------------------------------------------------------------------------------
    def finish(self, run: str, results=None, marks=None, video_fps=None, log_path=""):
        """(RunState, records): merges each PickResult's codes and error into the pick's record (pick n = results[n-1]),
        reads every phone's final box, counts the loop's placements per pad."""
        if self._rel is not None:
            self._close_release()
        self.detach()
        recs = list(self.records)
        if results is not None:
            by = {int(r.get("pick", 0)): r for r in recs}
            counts: Dict[str, int] = {}
            for i, pr in enumerate(results):
                rec = by.get(i + 1)
                if rec is None:
                    rec = {"pick": i + 1, "log_lines": [], "phase_peaks_n": {}}
                    recs.append(rec)
                rec.update(codes=list(pr.codes), error_code=pr.error_code, stopped=pr.stopped, ok=pr.ok,
                           timeouts=sum(1 for c in pr.codes if c in RA.SOFT_CODES), fault=pr.note[:160] if not pr.ok else "")
                if pr.ok and not pr.skipped and pr.zone in self.pads:
                    counts[pr.zone] = counts.get(pr.zone, 0) + 1
        else:
            counts = {}
        cc = getattr(self.sim, "ceiling_check", None)
        state = RA.RunState(run=run, phones=self.all_boxes(), pads=self.pads, pad_size=self.pad_size, pad_counts=counts,
                            marks=marks or {}, video_fps=video_fps, ceiling_events=list(getattr(cc, "events", []) or []),
                            log_path=log_path, source="sim", stop_reason=str(getattr(results, "stop_reason", "") or ""),
                            stop_code=int(getattr(results, "stop_code", 0) or 0))
        return state, sorted(recs, key=lambda r: int(r.get("pick", 0)))
