"""scenario-v1.py with every loop log line printed (prefixed "V ") and the wrist capture of every held_phone and every
refine saved to npz in DIAG_OUT. Env: WT (the checkout), DIAG_OUT, plus scenario-v1.py's knobs. Run under the GPU lock."""
import os, sys, runpy, json, numpy as np
WT = os.environ["WT"]; OUTD = os.environ["DIAG_OUT"]; os.makedirs(OUTD, exist_ok=True)
sys.path.insert(0, WT)
import isaacsim
_SA = isaacsim.SimulationApp
class SimulationApp(_SA):
    """Applies the patches once Kit is up: cell.* imports pxr, which must not load before Kit."""
    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        _patch()
isaacsim.SimulationApp = SimulationApp
def _patch():
    global N
    if True:
        import cell.sorting as CS
        _sp = CS.sort_pile
        def sort_pile(*a, log=print, **k):
            def lg(m):
                if not m.startswith(("RESULT pick", "RESULT stop")):
                    print("V " + m, flush=True)
                log(m)
            return _sp(*a, log=lg, **k)
        CS.sort_pile = sort_pile
        import cell.perception_vision as PV
        _hp, _rf = PV.WristDepthRefiner.held_phone, PV.WristDepthRefiner.refine
        N = {"held": 0, "refine": 0}
        def held_phone(self, tcp_mm, thickness=PV.G.PHONE_SIZE[2], table_z=0.0, data=None):
            data = self.capture() if data is None else data
            i = N["held"]; N["held"] += 1
            np.savez_compressed(f"{OUTD}/held-{i:02d}.npz", depth=np.asarray(data["distance_to_image_plane"], dtype=np.float32),
                                rgb=np.asarray(data["rgb"])[:, :, :3], tcp=np.asarray(tcp_mm[:3], float), M=np.asarray(self.model.matrix(), float),
                                f=float(self.model.f), res=np.asarray(self.model.res if hasattr(self.model, "res") else (1280, 720)))
            return _hp(self, tcp_mm, thickness, table_z, data)
        def refine(self, det, table_z=0.0, data=None, split=None):
            data = self.capture() if data is None else data
            i = N["refine"]; N["refine"] += 1
            np.savez_compressed(f"{OUTD}/refine-{i:02d}.npz", depth=np.asarray(data["distance_to_image_plane"], dtype=np.float32),
                                rgb=np.asarray(data["rgb"])[:, :, :3], aim=np.asarray([det.x, det.y, det.z_top], float), M=np.asarray(self.model.matrix(), float))
            out = _rf(self, det, table_z, data, split)
            ls = {k: v for k, v in (self.last_split or {}).items() if k in ("applied", "reason", "oversize_face", "kept_size_mm", "kept_area_cm2", "neighbours", "coplanar", "candidates", "merged")}
            print(f"V DIAG refine {i}: aim_in ({float(np.load(f'{OUTD}/refine-{i:02d}.npz')['aim'][0]):.3f}) out ({out.x:.3f},{out.y:.3f}) ztop {out.z_top*1000:.1f} yaw {out.yaw_deg:.0f} split {json.dumps(ls, default=str)}", flush=True)
            return out
        PV.WristDepthRefiner.held_phone, PV.WristDepthRefiner.refine = held_phone, refine
sys.argv = [os.path.join(WT, "scenario-v1.py")]
runpy.run_path(os.path.join(WT, "scenario-v1.py"), run_name="__main__")
