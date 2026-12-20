"""Pinhole framing search for the demo's showcase camera (demo-record-v1.py EYE / TARGET / HFOV).

Projects the points that must be visible (the arm's base column and reach envelope, the pile patch
and its heap, the six pads, the station) through a pinhole camera and searches eye, target and field
of view for the largest picture in which every point is inside the frame, above the caption bar and
outside the three insets (cell.geometry layout). Plain numpy, no GPU, no Isaac Sim.

  ~/env_mujoco/bin/python demo-frame-v1.py          prints RESULT frame EYE=... TARGET=... HFOV=...
"""
import math
import numpy as np
from cell import geometry as G

EYE_BOX = 1.05
W, H, BAR_H, INSET, MARGIN = 1920, 1080, 118, (480, 270), 14
INSETS = [(14, 16, 502, 322), (W - 502, 16, W - 14, 322), (14, H - BAR_H - 14 - INSET[1] - 4 - 32, 502, H - BAR_H - 14)]   # as demo-record-v1.compose draws them


def key_points():
    pts = []
    def rect(cx, cy, sx, sy, yaw, zs):
        c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
        for a in (-1, 1):
            for b in (-1, 1):
                for z in zs:
                    pts.append((cx + a * sx / 2 * c - b * sy / 2 * s, cy + a * sx / 2 * s + b * sy / 2 * c, z))
    rect(G.PILE_CENTRE[0], G.PILE_CENTRE[1], G.PILE_SIZE, G.PILE_SIZE, 0.0, (0.0, 0.06))
    for name, (x, y, yaw) in G.pad_layout().items():
        rect(x, y, G.zone_size(name)[0], G.zone_size(name)[1], yaw, (0.0, 0.03))
    rect(G.STATION[0], G.STATION[1], G.STATION_ENVELOPE[0], G.STATION_ENVELOPE[1], 0.0, (0.0, G.STATION_ENVELOPE[2]))
    for z in (0.0, 0.45, 0.80):                                  # the arm: base column, and the elbow's high point
        for a in range(0, 360, 45):
            pts.append((0.10 * math.cos(math.radians(a)), 0.10 * math.sin(math.radians(a)), z))
    pts.append((0.0, 0.0, 0.85))
    return np.array(pts)


def project(P, eye, target, hfov, up=(0, 0, 1)):
    eye, target = np.array(eye, float), np.array(target, float)
    f = target - eye; f /= np.linalg.norm(f)
    r = np.cross(f, up); r /= np.linalg.norm(r)
    u = np.cross(r, f)
    d = P - eye
    x, y, z = d @ r, d @ u, d @ f
    fpx = (W / 2) / math.tan(math.radians(hfov) / 2)
    return np.stack([W / 2 + fpx * x / z, H / 2 - fpx * y / z], 1), z


def ok(px, z):
    if (z <= 0.1).any():
        return False
    if (px[:, 0] < MARGIN).any() or (px[:, 0] > W - MARGIN).any() or (px[:, 1] < MARGIN).any() or (px[:, 1] > H - BAR_H - MARGIN).any():
        return False
    for x0, y0, x1, y1 in INSETS:
        if ((px[:, 0] > x0 - MARGIN) & (px[:, 0] < x1 + MARGIN) & (px[:, 1] > y0 - MARGIN) & (px[:, 1] < y1 + MARGIN)).any():
            return False
    return True


if __name__ == "__main__":
    P = key_points()
    rng = np.random.default_rng(1)
    best = None
    for _ in range(600000):
        az = rng.uniform(0, 360); el = rng.uniform(20, 70); dist = rng.uniform(1.0, 3.0)
        tgt = np.array([rng.uniform(-0.2, 0.2), rng.uniform(-0.3, 0.2), rng.uniform(0.0, 0.3)])
        hfov = rng.uniform(45, 85)
        eye = tgt + dist * np.array([math.cos(math.radians(el)) * math.cos(math.radians(az)),
                                     math.cos(math.radians(el)) * math.sin(math.radians(az)), math.sin(math.radians(el))])
        if not (abs(eye[0]) < EYE_BOX and abs(eye[1]) < EYE_BOX and 0.9 < eye[2] < 1.55):   # inside the column rectangle, below the top rails and the camera pipes
            continue
        px, z = project(P, eye, tgt, hfov)
        if not ok(px, z):
            continue
        score = (px[:, 0].max() - px[:, 0].min()) + 1.5 * (px[:, 1].max() - px[:, 1].min())
        if best is None or score > best[0]:
            best = (score, eye, tgt, hfov, az, el, dist)
    if best is None:
        print("RESULT frame: no framing found")
    else:
        s, eye, tgt, hfov, az, el, dist = best
        px, _ = project(P, eye, tgt, hfov)
        print(f"RESULT frame: EYE={eye[0]:.2f},{eye[1]:.2f},{eye[2]:.2f} TARGET={tgt[0]:.2f},{tgt[1]:.2f},{tgt[2]:.2f} HFOV={hfov:.0f}; "
              f"azimuth {az:.0f} deg, elevation {el:.0f} deg, {dist:.2f} m; points span x {px[:,0].min():.0f}..{px[:,0].max():.0f}, y {px[:,1].min():.0f}..{px[:,1].max():.0f} px")
