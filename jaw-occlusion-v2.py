"""Issue #167: the wrist-view shading of jaw-occlusion-v1.py redone with the real camera pose and the vendor gripper
envelopes (figures from docs/vendor/README.md on fix/wrist-cam-tilt and issue #168; this script reads no CAD file).

Real mount (UFACTORY camera stand AD1100V1): the D405's left imager 51.5 mm radial from the flange axis, 9 mm lateral,
about 26 mm below the stand plate, looking along the tool axis. Vendor envelopes (overall bounding boxes from the STEP
files, fingers as modelled): xArm Gripper G2 with fingers 130.9 x 181.3 x 75.0 mm, BIO Gripper G2 177.0 x 65.4 x 195.0 mm.
ASSUMED here (the bounding boxes do not say which side is which): the tool axis is the 181.3 mm (G2) and 195.0 mm (BIO)
side, the jaw axis the 130.9 and 177.0 mm side; so the camera, 51.5 mm out, can only sit on the narrow side (75.0 and
65.4 mm: 14.0 and 18.8 mm outside the envelope face), across the jaw axis, which is the sim's WRIST_MOUNT=y. The jaws
turned across the phone then put the camera over one end of the phone.

The envelope is not solid: below the gripper body the two fingers stand at the ends of the jaw axis with the phone
between them. Where the solid body ends is not in the README, so each row is computed for the body solid down to a
given depth under its top face (100 mm to the whole envelope height): an upper bound at the full height. Ray geometry,
tool vertical, a 70 x 145 mm face at 10 or 40 mm, the TCP at the 150 mm hover and at the envelope's bottom. RESULT lines.
"""
import numpy as np

TOOLS = {"fingers (G2 AG1200)": dict(jaw=0.1309, narrow=0.0750, height=0.1813),
         "bio (BIO G2 AB1100)": dict(jaw=0.1770, narrow=0.0654, height=0.1950),
         # measured from the vendor STEP (main session, 2026-12-21; ~/vendor-cad/ufactory/renders/g2-views.png): the solid
         # body 64 mm across the jaw axis, 131 mm along it at its flared top, solid to 100 mm under the mounting face,
         # fingertips 174 mm under it. The BIO rows above are void: the real BIO is an L-shaped tool (see results).
         "fingers (G2 measured body)": dict(jaw=0.1310, narrow=0.0640, height=0.1740, bottoms=(0.100,))}
CAM_RADIAL, CAM_LATERAL, CAM_DEPTH = 0.0515, 0.009, 0.026
HOVER, W, L = 0.150, 0.070, 0.145


def hit(p0, p1, lo, hi):
    d = p1 - p0
    t0, t1 = 0.0, 1.0
    for k in range(3):
        if abs(d[k]) < 1e-12:
            if p0[k] < lo[k] or p0[k] > hi[k]:
                return False
            continue
        a, c = (lo[k] - p0[k]) / d[k], (hi[k] - p0[k]) / d[k]
        a, c = min(a, c), max(a, c)
        t0, t1 = max(t0, a), min(t1, c)
        if t0 > t1:
            return False
    return True


for name, g in TOOLS.items():
    for top in (0.010, 0.040):
        for bottom in g.get("bottoms", (0.100, 0.120, 0.140, 0.160, g["height"])):
            # frame: x the jaw axis (across the phone), y the narrow axis (along the phone), z depth under the gripper's top face
            cam = np.array([CAM_LATERAL, g["narrow"] / 2 + (CAM_RADIAL - g["narrow"] / 2), CAM_DEPTH])
            lo = np.array([-g["jaw"] / 2, -g["narrow"] / 2, 0.0])
            hi = np.array([g["jaw"] / 2, g["narrow"] / 2, bottom])
            face_depth = g["height"] + (HOVER - top)
            xs, ys = np.meshgrid(np.linspace(-W / 2, W / 2, 29), np.linspace(-L / 2, L / 2, 59))
            vis = np.array([not hit(cam, np.array([x, y, face_depth]), lo, hi) for x, y in zip(xs.ravel(), ys.ravel())]).reshape(xs.shape)
            seen_y = ys[vis]
            slots = []
            for side in (1, -1):        # the pad slots beside the long edges, |y| <= 15 mm, 1.5 to 15 mm out, at the support
                sx, sy = np.meshgrid(side * np.linspace(W / 2 + 0.0015, W / 2 + 0.015, 8), np.linspace(-0.015, 0.015, 9))
                v = [not hit(cam, np.array([a, b, face_depth + 0.009]), lo, hi) for a, b in zip(sx.ravel(), sy.ravel())]
                slots.append(100.0 * np.mean(v))
            centre = not hit(cam, np.array([0.0, 0.0, face_depth]), lo, hi)
            print(f"RESULT {name}: face {top * 1000:.0f} mm, body solid to {bottom * 1000:.0f} mm: face seen {100 * vis.mean():.0f} %, "
                  f"along the phone {1000 * seen_y.min() if vis.any() else float('nan'):.0f} to {1000 * seen_y.max() if vis.any() else float('nan'):.0f} mm "
                  f"(the camera's end +72), centre seen {'yes' if centre else 'no'}, pad slots seen {slots[0]:.0f} / {slots[1]:.0f} %")
