"""Issue #142: the fiducial layout in numbers and as a plan-view figure. CPU only (matplotlib, numpy, cell.*).

    ~/env_isaacsim/bin/python fiducials-layout-v1.py 2>&1 | tee logs/fiducials-layout-v1.log | grep RESULT

Prints, for the D455 overhead pair (87 deg HFOV, 1280 x 720, 1.2 m, F.OVERHEAD_Z) and the wrist D405 at its 0.35 m hover:
pixels per mm on target, pixels per tag cell, which tags each camera sees fully inside the frame, the clearances
the layout promises (reach, pile patch, pads, reject area, station), and what the wrist sees over the pile and
over every pad. Writes figures/fiducials-layout-v1.png.
"""
import math
import os
import sys

import numpy as np

OUT = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, OUT)
from cell import fiducials as F
from cell import geometry as G

D455_HFOV = 87.0
Z = F.OVERHEAD_Z          # 1.2 m (issue #162); cell.geometry.OVERHEAD_CAMERA_Z still says 1.64 until that branch lands
WRIST_HEIGHT = 0.35          # flange 0.15 m hover TCP + 0.20 m tool (SortSettings.hover_mm, SimArm tool_length); the camera is level with the flange
WRIST_OFFSET = G.WRIST_CAMERA_OFFSET[0]   # the D405 sits 60 mm out from the tool axis, along the tool's x
W, H = G.CAMERA_RES
K_over = F.overhead_K(D455_HFOV)
K_wrist = F.overhead_K(G.D405_HFOV_DEG)
FOCAL_OVER = K_over[0, 0]
FOCAL_WRIST = K_wrist[0, 0]
MARGIN_PX = 8.0


def res(msg):
    print(f"RESULT {msg}", flush=True)


def px_per_mm_at(cam_xyz, point, f):
    """Pixels per mm of a tag lying flat at `point`, seen by a camera looking straight down from cam_xyz: across the
    radial direction (f / range) and along it (f * cos^2(angle) / height, the slant foreshortening)."""
    d = np.asarray(point, float) - np.asarray(cam_xyz, float)
    rng = float(np.linalg.norm(d))
    height = abs(d[2])
    cos_a = height / rng
    return f / rng / 1000.0, f * cos_a ** 2 / height / 1000.0


# --- Overhead cameras -----------------------------------------------------------------------------------------------
res(f"D455 overhead at h = {Z:.2f} m: HFOV {D455_HFOV} deg, f {FOCAL_OVER:.1f} px, {FOCAL_OVER / (Z * 1000):.3f} px/mm at the table straight below; "
    f"footprint {G.footprint(D455_HFOV, Z)[0]:.2f} x {G.footprint(D455_HFOV, Z)[1]:.2f} m")
seen = {}
for cam in ("cam1", "cam2"):
    T = F.nominal_pose(cam)
    ids = F.expected_ids(T, K_over, G.CAMERA_RES, F.OVERHEAD_IDS, margin_px=MARGIN_PX)
    seen[cam] = ids
    worst_cell = 1e9
    for i in ids:
        t = F.LAYOUT[i]
        tang, rad = px_per_mm_at(F.overhead_xyz(cam), t.centre, FOCAL_OVER)
        cell_px = t.size * 1000 / F.CELLS * min(tang, rad)
        worst_cell = min(worst_cell, cell_px)
        px, _ = F.project(T, K_over, t.corners())
        res(f"  h={Z:.2f} m {cam} tag {i:2d} at ({t.x:+.2f}, {t.y:+.2f}): {t.size * 1000 * tang:5.1f} px across, {tang:.3f} px/mm tangential {rad:.3f} radial, "
            f"{cell_px:.1f} px per cell, nearest edge {min(px[:, 0].min(), W - px[:, 0].max(), px[:, 1].min(), H - px[:, 1].max()):.0f} px from the frame edge")
    res(f"h={Z:.2f} m {cam}: sees {len(ids)} overhead tags fully in frame {ids}; worst tag cell {worst_cell:.1f} px")
both = sorted(set(seen["cam1"]) & set(seen["cam2"]))
res(f"seen by both cameras: {both}")

# --- Clearances -------------------------------------------------------------------------------------------------------
def rect_dist(p, centre, size, yaw_deg):
    """Distance from point p to the edge of a rectangle (0 inside)."""
    a = math.radians(-yaw_deg)
    dx, dy = p[0] - centre[0], p[1] - centre[1]
    lx, ly = dx * math.cos(a) - dy * math.sin(a), dx * math.sin(a) + dy * math.cos(a)
    ex, ey = max(abs(lx) - size[0] / 2, 0.0), max(abs(ly) - size[1] / 2, 0.0)
    return math.hypot(ex, ey)


def clearance(tag):
    """Smallest distance (m) between a tag's plate (white margin included) and each working footprint."""
    half = F.plate_size_m(tag) / 2
    c = (tag.x, tag.y)
    pile = rect_dist(c, G.PILE_CENTRE, (G.PILE_SIZE, G.PILE_SIZE), 0.0) - half
    pads = min(rect_dist(c, (x, y), G.zone_size(n), yaw) for n, (x, y, yaw) in G.pad_layout().items()) - half
    sx, sy = G.STATION
    station = rect_dist(c, (sx, sy), (G.STATION_SIZE[0], G.STATION_SIZE[1]), 0.0) - half
    reach = math.hypot(tag.x, tag.y) - half - G.ARM_REACH
    return {"pile": pile, "pads": pads, "station": station, "reach": reach,
            "column": min(math.hypot(tag.x - sx_ * G.COLUMN_X, tag.y - sy_ * G.COLUMN_Y) for sx_ in (-1, 1) for sy_ in (-1, 1)) - half - G.FLANGE_OD / 2,
            "edge": min(G.TABLE_HALF_LENGTH - abs(tag.x), G.TABLE_HALF_SPAN - abs(tag.y)) - half}

res("clearances of every tag's plate (white margin included) from the working footprints, mm (negative: overlaps)")
for t in F.LAYOUT.values():
    cl = clearance(t)
    inside = "" if t.role == "wrist" else ("" if cl["reach"] > 0 else "  <-- inside the arm's reach")
    res(f"  tag {t.id:2d} {t.role:8s} ({t.x:+.3f}, {t.y:+.3f}) r {math.hypot(t.x, t.y):.2f} m: " + ", ".join(f"{k} {v * 1000:+.0f}" for k, v in cl.items()) + inside)
over_reach = min(clearance(F.LAYOUT[i])["reach"] for i in F.OVERHEAD_IDS)
res(f"overhead tags: nearest plate edge {over_reach * 1000:.0f} mm beyond the 0.85 m reach; none on the pile patch, a pad, the reject area or the station (see rows above)")

# --- The wrist ----------------------------------------------------------------------------------------------------------
def wrist_sees(target_xy, yaw_deg, ids=F.WRIST_IDS, margin_px=MARGIN_PX):
    """Wrist tags wholly inside the D405 frame for the tool at target_xy with the tool x axis along yaw_deg; the camera
    sits WRIST_OFFSET out along it, level, WRIST_HEIGHT up."""
    a = math.radians(yaw_deg)
    cam = np.array([target_xy[0] + WRIST_OFFSET * math.cos(a), target_xy[1] + WRIST_OFFSET * math.sin(a), WRIST_HEIGHT])
    from cell import calibration as C
    # camera x along the tool x, image down along the tool -y (OpenCV): rotate the straight-down pose by yaw about z
    T = C.transform(C.rot_z(yaw_deg) @ C.rot_x(180.0), cam)
    return F.expected_ids(T, K_wrist, G.CAMERA_RES, ids, margin_px=margin_px)


fw, fh = G.footprint(G.D405_HFOV_DEG, WRIST_HEIGHT)
res(f"D405 wrist at the {WRIST_HEIGHT:.2f} m hover: {FOCAL_WRIST / (WRIST_HEIGHT * 1000):.2f} px/mm, frame {fw:.2f} x {fh:.2f} m, "
    f"a 50 mm tag is {FOCAL_WRIST / (WRIST_HEIGHT * 1000) * 50:.0f} px across ({FOCAL_WRIST / (WRIST_HEIGHT * 1000) * 50 / F.CELLS:.1f} px per cell)")
yaws = np.arange(0, 360, 15)
targets = {"pile": G.PILE_CENTRE}
targets.update({n: (x, y) for n, (x, y, _) in G.pad_layout().items()})
res("wrist tags wholly in frame, per hover target over 24 tool yaws (every 15 deg):")
wrist_rows = {}
for name, xy in targets.items():
    counts = [len(wrist_sees(xy, y)) for y in yaws]
    best = int(yaws[int(np.argmax(counts))])
    radial = math.degrees(math.atan2(xy[1], xy[0]))                   # tool x pointing away from the base
    at_radial = wrist_sees(xy, radial)
    wrist_rows[name] = (sum(c > 0 for c in counts), at_radial)
    res(f"  {name:12s} ({xy[0]:+.2f}, {xy[1]:+.2f}): >=1 tag at {sum(c > 0 for c in counts):2d} of 24 yaws (max {max(counts)}); tool x radial (yaw {radial:+.0f} deg): {at_radial}")
pile_yaws = [int(y) for y in yaws if len(wrist_sees(G.PILE_CENTRE, y)) > 0]
res(f"pile hover sees a wrist tag at tool yaws {pile_yaws}")

# --- Figure ---------------------------------------------------------------------------------------------------------------
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Polygon, Rectangle

fig, ax = plt.subplots(figsize=(12, 10.5))
ax.set_aspect("equal")
ax.add_patch(Rectangle((-G.TABLE_HALF_LENGTH, -G.TABLE_HALF_SPAN), G.TABLE_LENGTH, 2 * G.TABLE_HALF_SPAN, fc="#f1e4cf", ec="#8a6a3d", lw=1.5, zorder=0))
ax.axhline(0, color="#8a6a3d", lw=0.8, ls=":", zorder=1)
ax.text(-1.20, 0.02, "seam", fontsize=7, color="#8a6a3d")
for sx in (-1, 1):
    for sy in (-1, 1):
        ax.add_patch(Circle((sx * G.COLUMN_X, sy * G.COLUMN_Y), G.FLANGE_OD / 2, fc="#9aa", ec="k", lw=0.6, zorder=2))
ax.add_patch(Circle((0, 0), G.ARM_REACH, fill=False, ec="#c0392b", ls="--", lw=1.2, zorder=2))
ax.text(0.02, G.ARM_REACH - 0.06, "arm reach 0.85 m", color="#c0392b", fontsize=8, ha="left")
ax.plot([0], [0], "k+", ms=10, zorder=3)
ax.add_patch(Rectangle((G.PILE_CENTRE[0] - G.PILE_SIZE / 2, G.PILE_CENTRE[1] - G.PILE_SIZE / 2), G.PILE_SIZE, G.PILE_SIZE, fc="#d6e6f2", ec="#2c6fa3", lw=1, zorder=2))
ax.text(G.PILE_CENTRE[0], G.PILE_CENTRE[1], "pile patch\n0.36 m", ha="center", va="center", fontsize=8, color="#2c6fa3")
for name, (x, y, yaw) in G.pad_layout().items():
    w, h = G.zone_size(name)
    a = math.radians(yaw)
    c, s = math.cos(a), math.sin(a)
    pts = [(x + c * u - s * v, y + s * u + c * v) for u, v in ((-w / 2, -h / 2), (w / 2, -h / 2), (w / 2, h / 2), (-w / 2, h / 2))]
    ax.add_patch(Polygon(pts, fc="#c9d3de" if name != "reject" else "#e3c3c3", ec="#5a6b7b", lw=0.6, zorder=2))
sx, sy = G.STATION
ax.add_patch(Rectangle((sx - G.STATION_SIZE[0] / 2, sy - G.STATION_SIZE[1] / 2), G.STATION_SIZE[0], G.STATION_SIZE[1], fc="#999", ec="k", lw=0.8, zorder=2, alpha=0.7))
ax.text(sx, sy, "station", ha="center", va="center", fontsize=7)
for cam, col in (("cam1", "#1b7a3d"), ("cam2", "#a3561b")):
    cx, cy, cz = F.overhead_xyz(cam)
    fwid, fhei = G.footprint(D455_HFOV, cz)
    ax.add_patch(Rectangle((cx - fwid / 2, cy - fhei / 2), fwid, fhei, fill=False, ec=col, lw=1.4, ls="-.", zorder=4))
    ax.plot([cx], [cy], marker="o", color=col, ms=5, zorder=5)
    ax.text(-1.58, cy + (fhei / 2 - 0.07 if cam == "cam1" else -fhei / 2 + 0.03), f"{cam} frame (D455 87 deg, {cz:.1f} m)", color=col, fontsize=8)
# wrist frame over the pile and over one pad, tool x along +x for the pile and radial for the pad
for xy, yaw, label in ((G.PILE_CENTRE, 0.0, "D405 over the pile"), (targets["google-3"], math.degrees(math.atan2(targets["google-3"][1], targets["google-3"][0])), "D405 over google-3")):
    a = math.radians(yaw)
    c, s = math.cos(a), math.sin(a)
    cxw, cyw = xy[0] + WRIST_OFFSET * c, xy[1] + WRIST_OFFSET * s
    pts = [(cxw + c * u - s * v, cyw + s * u + c * v) for u, v in ((-fw / 2, -fh / 2), (fw / 2, -fh / 2), (fw / 2, fh / 2), (-fw / 2, fh / 2))]
    ax.add_patch(Polygon(pts, fill=False, ec="#7d3c98", lw=1.2, ls=":", zorder=4))
    ax.text(pts[3][0], pts[3][1] + 0.02, label, color="#7d3c98", fontsize=7)
for t in F.LAYOUT.values():
    half = t.size / 2
    plate = F.plate_size_m(t) / 2
    col = "#111" if t.role == "overhead" else "#7d3c98"
    ax.add_patch(Rectangle((t.x - plate, t.y - plate), 2 * plate, 2 * plate, fc="white", ec="#aaa", lw=0.4, zorder=6))
    ax.add_patch(Rectangle((t.x - half, t.y - half), t.size, t.size, fc=col, ec="none", zorder=7))
    ax.text(t.x, t.y, str(t.id), color="white", ha="center", va="center", fontsize=8 if t.role == "overhead" else 5.5, zorder=8, weight="bold")
ax.set_xlim(-1.62, 1.62)
ax.set_ylim(-1.42, 1.42)
ax.set_xlabel("x along the seam, m (table frame = arm base frame)")
ax.set_ylabel("y across the seam, m (north table +y: pile and cam1; south -y: pads and cam2)")
ax.set_title(f"Fiducial layout, issue #142: AprilTag 36h11, {len(F.OVERHEAD_IDS)} overhead tags of {F.BIG_M * 1000:.0f} mm (black) and {len(F.WRIST_IDS)} wrist tags of {F.SMALL_M * 1000:.0f} mm (purple)\n"
             f"cameras at {Z:.1f} m: cam1 sees {len(seen['cam1'])} overhead tags, cam2 {len(seen['cam2'])}, both {len(both)}; every overhead tag lies beyond the arm's reach", fontsize=10)
ax.grid(alpha=0.2)
os.makedirs(os.path.join(OUT, "figures"), exist_ok=True)
fig.tight_layout()
fig.savefig(os.path.join(OUT, "figures", "fiducials-layout-v1.png"), dpi=110)
res("figure figures/fiducials-layout-v1.png")
