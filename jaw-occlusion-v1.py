"""Issue #167: which parts of a 70 x 145 mm phone face the wrist D405 sees at the 150 mm hover past the sim's jaw tool
(cell/arm_sim.py: the 70 x 45 mm palm box and the two pads opened to the width plus 3 mm a side), for the camera on the
tool x (the jaw axis, G.WRIST_CAMERA_OFFSET, the default) or on the tool y; and how much of each long-edge pad slot
(cell/jaw_check.py) it sees. Pure ray geometry with the tool vertical; no simulator. Prints RESULT lines.
"""
import numpy as np, sys
sys.path.insert(0, ".")
from cell import tools as T
def boxes(spec, opening_mm, palm=True):
    L = spec.tool_length; ph = spec.pad_height
    palm_h = max(0.02, L - ph - 0.01)
    out = [((-0.035, 0.035), (-0.0225, 0.0225), (L - palm_h, L))] if palm else []     # (x, y, depth below the flange)
    h = opening_mm / 2000.0; t = spec.pad_thickness; w = spec.pad_width / 2
    out.append(((h, h + t), (-w, w), (L - ph, L)))
    out.append(((-h - t, -h), (-w, w), (L - ph, L)))
    return out
def hit(p0, p1, b):
    d = p1 - p0; t0, t1 = 0.0, 1.0
    for k in range(3):
        lo, hi = b[k]
        if abs(d[k]) < 1e-12:
            if p0[k] < lo or p0[k] > hi: return False
            continue
        a, c = (lo - p0[k]) / d[k], (hi - p0[k]) / d[k]
        a, c = min(a, c), max(a, c); t0, t1 = max(t0, a), min(t1, c)
        if t0 > t1: return False
    return True
for spec in (T.FINGERS, T.BIO):
  for palm in (True, False):
    for mount in ("x", "y"):
        for top in (0.010, 0.040):
            hover = 0.150; flange_z = hover + spec.tool_length       # TCP at the hover, tool vertical
            cam = np.array([0.06, 0.0, 0.0]) if mount == "x" else np.array([0.0, 0.06, 0.0])   # depth below flange = 0
            W, Lp = 0.070, 0.145
            bx = boxes(spec, W * 1000 + 6, palm)
            # phone: width across the jaw axis = tool x; long axis = tool y; face at depth flange_z - top
            xs, ys = np.meshgrid(np.linspace(-W/2, W/2, 36), np.linspace(-Lp/2, Lp/2, 73))
            vis = np.zeros(xs.shape, bool)
            for i in np.ndindex(xs.shape):
                p = np.array([xs[i], ys[i], flange_z - top])
                vis[i] = not any(hit(cam, p, b) for b in bx)
            # the pad slots: |y| <= 15 mm, x from W/2 + 1.5 to W/2 + 15 mm, at the table under the face edge
            slot = {}
            for side in (1, -1):
                sx, sy = np.meshgrid(side * np.linspace(W/2 + 0.0015, W/2 + 0.015, 10), np.linspace(-0.015, 0.015, 11))
                v = [not any(hit(cam, np.array([a, b_, flange_z - max(0.0, top - 0.009)]), bb) for bb in bx) for a, b_ in zip(sx.ravel(), sy.ravel())]
                slot[side] = np.mean(v)
            print(f"RESULT {spec.name} body {'shown' if palm else 'hidden'}, cam on tool {mount}, face {top*1000:.0f} mm: face visible {vis.mean()*100:.0f} %, across-axis visible span "
                  f"{(xs[vis].min()*1000 if vis.any() else float('nan')):.0f} to {(xs[vis].max()*1000 if vis.any() else float('nan')):.0f} mm; "
                  f"pad slot +x seen {slot[1]*100:.0f} %, -x {slot[-1]*100:.0f} %")
