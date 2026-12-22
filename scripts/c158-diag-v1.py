"""Issue #158 diagnosis: scenario-v1.py from the checkout WT with every loop line printed (VERBOSE=1), the wrist frame of every
after-lift look saved to DIAG_OUT (held-NN.npz: depth, tcp, camera matrix, the hover the refiner had), and a snapshot at the
physics step a carry loses its hold (`V DIAG hold lost ...`: the joint carry's start and end joints, the joints and TCP at the
loss, the held phone's centre, tilt and offset from the TCP, and the nearest other phones). Measurement only: nothing the loop
reads is changed. Env: WT (the checkout under test), DIAG_OUT, plus scenario-v1.py's knobs. Run under the GPU lock.
Derived from scripts/scenario-verbose-v1.py."""
import json
import math
import os
import runpy
import sys

import numpy as np

WT = os.environ["WT"]
OUTD = os.environ["DIAG_OUT"]
os.makedirs(OUTD, exist_ok=True)
os.environ["VERBOSE"] = "1"
sys.path.insert(0, WT)
import isaacsim  # noqa: E402

_SA = isaacsim.SimulationApp


class SimulationApp(_SA):
    """Applies the patches once Kit is up: cell.* imports pxr, which must not load before Kit."""

    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        _patch()


isaacsim.SimulationApp = SimulationApp
N = {"held": 0, "lost": 0}


def _phone_state(stage, path):
    from pxr import Usd, UsdGeom
    prim = stage.GetPrimAtPath(path)
    if not prim or not prim.IsValid():
        return None
    M = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    p = M.ExtractTranslation()
    z = (M[2][0], M[2][1], M[2][2])
    nz = math.sqrt(sum(v * v for v in z)) or 1.0
    tilt = math.degrees(math.acos(min(1.0, abs(z[2]) / nz)))
    return (float(p[0]), float(p[1]), float(p[2])), tilt


def _patch():
    import cell.perception_vision as PV
    from cell import arm_sim as AS

    _hu = PV.WristDepthRefiner.held_unit

    def held_unit(self, tcp_mm, data=None, table_z=0.0, min_lift_m=0.03, yaw_search_deg=15.0):
        data = self.capture() if data is None else data
        i = N["held"]
        N["held"] += 1
        hv = dict(self.last_hover or {})
        npts = hv.pop("neighbour_pts", None)
        out = _hu(self, tcp_mm, data=data, table_z=table_z, min_lift_m=min_lift_m, yaw_search_deg=yaw_search_deg)
        try:
            np.savez_compressed(f"{OUTD}/held-{i:03d}.npz", depth=np.asarray(data["distance_to_image_plane"], dtype=np.float32),
                                tcp=np.asarray(tcp_mm[:3], float), M=np.asarray(self.model.matrix(), float),
                                res=np.asarray((self.model.W, self.model.H)), fx=float(self.model.fx), fy=float(self.model.fy),
                                cx=float(self.model.cx), cy=float(self.model.cy),
                                hover=json.dumps(hv, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o)),
                                neighbour_pts=np.vstack(npts) if npts else np.zeros((0, 3)))
        except Exception as exc:                          # a measurement, never the run's end
            print(f"V DIAG held {i}: save failed {type(exc).__name__}: {exc}", flush=True)
        u = out
        print(f"V DIAG held {i}: tcp {[round(float(v), 1) for v in tcp_mm[:3]]} unit "
              + (json.dumps({k: (round(v, 4) if isinstance(v, float) else v) for k, v in vars(u).items()}, default=str) if u is not None else "None"), flush=True)
        return out

    PV.WristDepthRefiner.held_unit = held_unit

    _ssa = AS.SimArm.set_servo_angle
    _gc = AS.SimArm._gripper_closed

    def set_servo_angle(self, *a, **k):
        objs = []
        try:
            objs = [o for o in self._cup_objects() if o]
        except Exception:
            pass
        q1 = k.get("angle", a[1] if len(a) > 1 else None)
        self._diag = {"q0": [round(float(v), 1) for v in np.degrees(self._q())], "objs": objs, "armed": bool(objs and self.hold_watch),
                      "q1": [round(float(v), 1) for v in q1] if isinstance(q1, (list, tuple, np.ndarray)) else q1}
        if objs:
            try:
                st = _phone_state(self.stage, str(self._phone_prim_of(objs[0]).GetPath()) if self._phone_prim_of(objs[0]) else objs[0])
                tcp = self._tcp_pose_sdk()
                if st:
                    self._diag["offset_mm"] = [round(1000 * st[0][0] - tcp[0], 1), round(1000 * st[0][1] - tcp[1], 1), round(1000 * st[0][2] - tcp[2], 1)]
                    self._diag["tilt0"] = round(st[1], 1)
            except Exception as exc:                      # a measurement, never the run's end
                self._diag["err"] = f"{type(exc).__name__}: {exc}"
        try:
            return _ssa(self, *a, **k)
        finally:
            self._diag = None

    def _gripper_closed(self):
        closed = _gc(self)
        d = getattr(self, "_diag", None)
        if d and d.get("armed") and not closed:
            d["armed"] = False
            try:
                i = N["lost"]
                N["lost"] += 1
                tcp = self._tcp_pose_sdk()
                prim = self._phone_prim_of(d["objs"][0])
                path = str(prim.GetPath()) if prim else d["objs"][0]
                st = _phone_state(self.stage, path)
                near = []
                root = self.stage.GetPrimAtPath("/World/phones")
                if st and root:
                    for ch in root.GetChildren():
                        if str(ch.GetPath()) == path:
                            continue
                        s2 = _phone_state(self.stage, str(ch.GetPath()))
                        if s2:
                            dd = math.dist(st[0], s2[0])
                            near.append((round(dd * 1000), ch.GetName(), [round(1000 * v) for v in s2[0]]))
                near.sort()
                print(f"V DIAG hold lost {i}: q0 {d['q0']} q1 {d['q1']} q {[round(float(v), 1) for v in np.degrees(self._q())]} "
                      f"tcp {[round(v, 1) for v in tcp]} phone {path} at {[round(1000 * v) for v in st[0]] if st else None} "
                      f"tilt {round(st[1], 1) if st else None} (at the start {d.get('tilt0')}), offset at the start {d.get('offset_mm')} mm; "
                      f"nearest phones {near[:3]}", flush=True)
            except Exception as exc:
                print(f"V DIAG hold lost: snapshot failed {type(exc).__name__}: {exc}", flush=True)
        return closed

    AS.SimArm.set_servo_angle = set_servo_angle
    AS.SimArm._gripper_closed = _gripper_closed


sys.argv = [os.path.join(WT, "scenario-v1.py")]
runpy.run_path(os.path.join(WT, "scenario-v1.py"), run_name="__main__")
