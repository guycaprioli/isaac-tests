#!/usr/bin/env python3
"""Issue #158 (FMEA S1): replay the after-lift wrist frames scripts/c158-diag-v1.py saved (held-NNN.npz) through
WristDepthRefiner.held_unit with the old face (UNIT_FACE_CONNECTED=0) and the connected face, and print per frame the
two measurements and verdicts. CPU only.

Usage: python3 scripts/c158-held-replay-v1.py DIAG_OUT_DIR [--all]     (--all prints frames whose verdict did not change)
"""
import glob
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from cell import unit_check as UC  # noqa: E402
from cell.perception_vision import CameraModel, WristDepthRefiner  # noqa: E402


def measure(z, connected):
    os.environ[UC.FACE_CONNECTED_ENV] = "1" if connected else "0"
    W, H = (int(v) for v in z["res"])
    model = CameraModel.from_intrinsics(float(z["fx"]), float(z["fy"]), float(z["cx"]), float(z["cy"]), z["M"], res=(W, H))
    depth = z["depth"].astype(float)
    r = WristDepthRefiner(None, None, None, model=model, source=lambda: {"distance_to_image_plane": depth})
    hv = json.loads(str(z["hover"]))
    npts = z["neighbour_pts"]
    hv["neighbour_pts"] = [npts] if len(npts) else []
    r.last_hover = hv
    return r.held_unit(tuple(float(v) for v in z["tcp"]))


def fmt(u):
    if u is None:
        return "none"
    return (f"{1000 * (u.length_m or 0):.0f} x {1000 * (u.width_m or 0):.0f} mm{' clipped' if u.clipped else ''}, "
            f"co {u.co_lifted}, stray {u.stray_face_pts}")


def main(argv):
    d = argv[0]
    show_all = "--all" in argv
    n = changed = trips_old = trips_new = 0
    lifted = {"n": 0, "old": 0, "new": 0}
    for p in sorted(glob.glob(os.path.join(d, "held-*.npz"))):
        z = np.load(p, allow_pickle=False)
        old, new = measure(z, False), measure(z, True)
        to, tn = UC.unit_trip(old), UC.unit_trip(new)
        n += 1
        trips_old += bool(to)
        trips_new += bool(tn)
        if bool(to) != bool(tn):
            changed += 1
        if float(z["tcp"][2]) > 100.0:                    # the after-lift look the unit check reads (the hover); lower: at the grip
            lifted["n"] += 1
            lifted["old"] += bool(to)
            lifted["new"] += bool(tn)
        if show_all or bool(to) != bool(tn) or to or tn:
            print(f"{os.path.basename(p)} tcp z {float(z['tcp'][2]):.0f}: old [{fmt(old)}] {to or 'one phone'}  |  new [{fmt(new)}] {tn or 'one phone'}")
    os.environ.pop(UC.FACE_CONNECTED_ENV, None)
    print(f"RESULT held replay {d}: {n} frames; refusals (extents and co-lift, thickness not in the frame) old {trips_old}, "
          f"connected face {trips_new}; verdict changed on {changed}; after the lift (TCP over 100 mm, the frames the unit check "
          f"reads): {lifted['n']} frames, refusals old {lifted['old']}, connected face {lifted['new']}")


if __name__ == "__main__":
    main(sys.argv[1:])
