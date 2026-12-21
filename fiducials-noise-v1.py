"""Issue #142: what the fiducial check reads on synthetic frames, to justify the 3 mm drift flag. CPU only.

    ~/env_mujoco/bin/python fiducials-noise-v1.py 2>&1 | tee logs/fiducials-noise-v1.log | grep RESULT

A good camera with 0 to 0.5 px of random shift per tag (40 seeds each): the reading's mean and worst case in mm at the
table, and how often it would flag. Then a camera shifted or tilted by known amounts: the reading and the status.
Synthetic renders (cell.fiducials.render_frame), D455 optics at 87 deg, camera height F.OVERHEAD_Z (1.2 m); the Isaac renders are in fiducials-v1.py."""
import os, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from cell import calibration as C, fiducials as F, geometry as G

K = F.overhead_K(87.0)


def check(T_true, cam, **kw):
    return F.check_frame(F.render_frame(T_true, K, **kw), K, F.nominal_pose(cam), cam)


def nudged(T, dx=0.0, dy=0.0, tilt=0.0):
    o = T.copy(); o[0, 3] += dx / 1000; o[1, 3] += dy / 1000; o[:3, :3] = T[:3, :3] @ C.rot_y(tilt); return o


for cam in ("cam1", "cam2"):
    T = F.nominal_pose(cam)
    for n in (0.0, 0.1, 0.3, 0.5):
        reps = [check(T, cam, noise_px=n, seed=s) for s in range(40)]
        v = np.array([r.table_mm for r in reps])
        print(f"RESULT h={F.OVERHEAD_Z:.2f} m {cam} good camera, {n:.1f} px random shift per tag: {v.mean():.2f} mm mean, {v.max():.2f} max at the table, "
              f"{sum(r.flagged for r in reps)} of 40 flagged at {F.DRIFT_MM:g} mm; reprojection {np.mean([r.reproj_rms_px for r in reps]):.2f} px", flush=True)
    for label, Tn in (("shifted 1 mm in x", nudged(T, 1.0)), ("shifted 2 mm in x", nudged(T, 2.0)), ("shifted 3 mm in x", nudged(T, 3.0)), ("shifted 5 mm in x", nudged(T, 5.0)),
                      ("shifted 5 mm in y", nudged(T, 0.0, 5.0)), ("tilted 0.05 deg", nudged(T, 0, 0, 0.05)), ("tilted 0.1 deg", nudged(T, 0, 0, 0.1)),
                      ("tilted 0.2 deg", nudged(T, 0, 0, 0.2)), ("shifted 5 mm and tilted 0.5 deg", nudged(T, 5.0, 0.0, 0.5))):
        reps = [check(Tn, cam, noise_px=0.1, seed=s) for s in range(10)]
        truth = F.table_deviation_mm(Tn, T, K)[0]
        v = np.array([r.table_mm for r in reps])
        stat = {}
        for r in reps:
            stat[r.status] = stat.get(r.status, 0) + 1
        print(f"RESULT h={F.OVERHEAD_Z:.2f} m {cam} {label}: true {truth:.1f} mm at the table, read {v.mean():.1f} (range {v.min():.1f} to {v.max():.1f}), status {stat}", flush=True)
