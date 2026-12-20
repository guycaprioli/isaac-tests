"""The cell's top-view layout (owner's decision, 2026-12-18): pile under cam1, pads under cam2,
the two D435 footprints overlapping a little in the middle of the table.

Prints RESULT lines (footprints at table height, the overlap band, what lies inside what, reach,
pad spacing) and draws layout-v1.png. No GPU, no Isaac Sim; matplotlib is in ~/env_isaacsim.

  ~/env_isaacsim/bin/python layout-v1.py
"""
import math
import os
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Polygon, Rectangle
from cell import geometry as G

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "layout-v1.png")


def corners(cx, cy, sx, sy, yaw=0.0):
    c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    return [(cx + a * sx / 2 * c - b * sy / 2 * s, cy + a * sx / 2 * s + b * sy / 2 * c) for a, b in ((1, 1), (-1, 1), (-1, -1), (1, -1))]


def gap(A, B):
    def seg(p, a, b):
        L2 = (b[0] - a[0]) ** 2 + (b[1] - a[1]) ** 2
        t = max(0.0, min(1.0, ((p[0] - a[0]) * (b[0] - a[0]) + (p[1] - a[1]) * (b[1] - a[1])) / L2))
        return math.hypot(p[0] - a[0] - t * (b[0] - a[0]), p[1] - a[1] - t * (b[1] - a[1]))
    return min(seg(p, Q[i], Q[(i + 1) % 4]) for P, Q in ((A, B), (B, A)) for p in P for i in range(4))


def footprint_rect(name):
    cx, cy, cz = G.OVERHEAD_CAMERAS[name]
    w, h = G.footprint(G.OVERHEAD_HFOV_DEG, cz)          # on the tabletop plane, z = 0
    return cx - w / 2, cx + w / 2, cy - h / 2, cy + h / 2


def inside(pts, fp):
    return all(fp[0] <= x <= fp[1] and fp[2] <= y <= fp[3] for x, y in pts)


def main():
    fp = {n: footprint_rect(n) for n in G.OVERHEAD_CAMERAS}
    for n, (x0, x1, y0, y1) in fp.items():
        print(f"RESULT footprint {n}: camera {G.OVERHEAD_CAMERAS[n]} m, table height, x {x0:+.3f}..{x1:+.3f}, y {y0:+.3f}..{y1:+.3f} ({x1 - x0:.3f} x {y1 - y0:.3f} m)")
    lo, hi = max(fp["cam1"][2], fp["cam2"][2]), min(fp["cam1"][3], fp["cam2"][3])
    print(f"RESULT overlap: y {lo:+.3f}..{hi:+.3f} m, a band {1000 * (hi - lo):.0f} mm wide across the seam; both span x {max(fp['cam1'][0], fp['cam2'][0]):+.3f}..{min(fp['cam1'][1], fp['cam2'][1]):+.3f}")
    pile = corners(*G.PILE_CENTRE, G.PILE_SIZE, G.PILE_SIZE)
    sp = G.PILE_SIZE / 2 + G.PHONE_SIZE[0] / 2      # a phone centred on the patch edge sticks out half its length
    pile_far = corners(*G.PILE_CENTRE, 2 * sp, 2 * sp)
    print(f"RESULT pile: {G.PILE_SIZE} m patch at {G.PILE_CENTRE} directly under {G.PILE_CAMERA}; inside {G.PILE_CAMERA}'s footprint: {inside(pile, fp[G.PILE_CAMERA])} "
          f"(with a phone's half length of spill: {inside(pile_far, fp[G.PILE_CAMERA])}); inside cam2's: {inside(pile, fp['cam2'])}; "
          f"near edge {G.PILE_CENTRE[1] - G.PILE_SIZE / 2:.3f} m from the base, farthest corner {max(math.hypot(x, y) for x, y in pile):.3f} m (reach {G.ARM_REACH})")
    all_zones = G.pad_layout()
    reject = all_zones.pop(G.REJECT_ZONE)
    pads = all_zones
    pad_c = {n: corners(x, y, *G.zone_size(n), yaw) for n, (x, y, yaw) in pads.items()}
    allin = all(inside(c, fp[G.DROP_CAMERA]) for c in pad_c.values())
    south = all(y < 0 for c in pad_c.values() for _, y in c)
    names = list(pads)
    gaps = [gap(pad_c[a], pad_c[b]) for i, a in enumerate(names) for b in names[i + 1:]]
    far = max(math.hypot(x, y) for c in pad_c.values() for x, y in c)
    near = min(math.hypot(x, y) for c in pad_c.values() for x, y in c)
    print(f"RESULT pads: {len(pads)} brand pads ({G.PADS_PER_BRAND} per brand), {sum(1 for n in names if 'unknown' not in n)} + 3 unknown, on two arcs: 12 at {G.OUTER_PAD_RADIUS} m (azimuth {G.OUTER_PAD_ARC_DEG[0]:.0f} to {G.OUTER_PAD_ARC_DEG[1]:.0f} deg) "
          f"and 6 at {G.INNER_PAD_RADIUS} m ({', '.join(f'{a:.0f}' for a in G.INNER_PAD_AZIMUTHS_DEG)} deg), each {G.PAD_SIZE[0]} x {G.PAD_SIZE[1]} m long side radial; "
          f"all fully inside {G.DROP_CAMERA}'s footprint: {allin}; all in y < 0: {south}; none inside cam1's: {not any(inside(c, fp['cam1']) for c in pad_c.values())}; "
          f"clearance between any two pads {1000 * min(gaps):.0f} mm min; corners {near:.3f} to {far:.3f} m from the base (tool-down reach 0.80)")
    for n, (x, y, yaw) in pads.items():
        print(f"RESULT pad {n}: ({x:+.3f}, {y:+.3f}) yaw {yaw:.1f} deg, azimuth {math.degrees(math.atan2(y, x)) % 360:.0f} deg")
    rj = corners(reject[0], reject[1], *G.REJECT_SIZE, reject[2])
    rj_gaps = {n: gap(rj, c) for n, c in pad_c.items()}
    st = corners(*G.STATION, G.STATION_SIZE[0], G.STATION_SIZE[1])
    st_gap = min(gap(st, c) for c in pad_c.values())
    print(f"RESULT station: ({G.STATION[0]:+.3f}, {G.STATION[1]:+.3f}) {math.hypot(*G.STATION):.2f} m from the base, inside cam2's footprint: {inside(st, fp['cam2'])}, "
          f"{1000 * st_gap:.0f} mm from the nearest pad, farthest corner {max(math.hypot(x, y) for x, y in st):.3f} m")
    col = [(sx * G.COLUMN_X, sy * G.COLUMN_Y) for sx in (-1, 1) for sy in (-1, 1)]
    cdist = min(math.hypot(x - cx, y - cy) for c in pad_c.values() for x, y in c for cx, cy in col)
    st_env = corners(*G.STATION, G.STATION_ENVELOPE[0], G.STATION_ENVELOPE[1])
    cd_rj = min(math.hypot(x - cx, y - cy) for x, y in rj for cx, cy in col)
    print(f"RESULT reject: ({reject[0]:+.3f}, {reject[1]:+.3f}) yaw {reject[2]:.0f} deg (long side along the arc), azimuth {math.degrees(math.atan2(reject[1], reject[0])) % 360:.0f} deg, "
          f"{G.REJECT_SIZE[0]} x {G.REJECT_SIZE[1]} m; inside {G.DROP_CAMERA}'s footprint: {inside(rj, fp[G.DROP_CAMERA])}; nearest pad {min(rj_gaps, key=rj_gaps.get)} {1000 * min(rj_gaps.values()):.0f} mm; "
          f"station envelope {1000 * gap(rj, st_env):.0f} mm, station box {1000 * gap(rj, st):.0f} mm; farthest corner {max(math.hypot(x, y) for x, y in rj):.3f} m from the base (tool-down reach 0.80); "
          f"nearest frame column {cd_rj:.2f} m; pile edge {1000 * gap(rj, pile):.0f} mm")
    print(f"RESULT frame columns: at (+-{G.COLUMN_X:.3f}, +-{G.COLUMN_Y:.3f}); nearest pad corner {cdist:.3f} m away")

    fig, ax = plt.subplots(figsize=(12, 7.2), dpi=110)
    for sy in (1, -1):
        ax.add_patch(Rectangle((-G.TABLE_HALF_LENGTH, 0 if sy > 0 else -G.TABLE_WIDTH), G.TABLE_LENGTH, G.TABLE_WIDTH, fc="#efe6d8" if sy > 0 else "#e4ecf2", ec="#8a7f70", lw=1.2, zorder=0))
    ax.text(-G.TABLE_HALF_LENGTH + 0.03, G.TABLE_WIDTH - 0.07, "north table: pick area", fontsize=10, color="#6b5f4f")
    ax.text(-G.TABLE_HALF_LENGTH + 0.03, -G.TABLE_WIDTH + 0.03, "south table: drop area", fontsize=10, color="#4f6070")
    ax.axhline(0, color="#8a7f70", lw=0.8, ls=":")
    for n, col_ in (("cam1", "#c0392b"), ("cam2", "#1f6fb5")):
        x0, x1, y0, y1 = fp[n]
        ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fc="none", ec=col_, lw=1.8, ls="--", zorder=2))
        cx, cy, _ = G.OVERHEAD_CAMERAS[n]
        ax.plot([cx], [cy], marker="o", color=col_, ms=6, zorder=5)
        ax.text(-1.17, cy + 0.03, f"{n}: D435 at y {cy:+.3f}, {G.OVERHEAD_CAMERA_Z} m up", color=col_, fontsize=9, zorder=5)
    ax.add_patch(Rectangle((-G.TABLE_HALF_LENGTH, lo), G.TABLE_LENGTH, hi - lo, fc="#8e44ad", alpha=0.10, ec="none", zorder=1))
    ax.text(1.17, 0.07, f"footprints overlap\ny {lo:+.2f} to {hi:+.2f} m ({1000 * (hi - lo):.0f} mm)", fontsize=9, color="#6c3483")
    ax.add_patch(Polygon(pile, fc="#f5cba7", ec="#b9770e", lw=1.5, alpha=0.8, zorder=3))
    ax.text(G.PILE_CENTRE[0], G.PILE_CENTRE[1] - 0.12, f"pile {G.PILE_SIZE} m", ha="center", va="center", fontsize=10, zorder=6)
    for n, c in pad_c.items():
        ax.add_patch(Polygon(c, fc="#a9cce3" if not n.startswith("unknown") else "#d2b4de", ec="#1b4f72", lw=1.0, zorder=3))
        x, y, yaw = pads[n]
        ax.text(x, y, n.replace("-", "\n"), ha="center", va="center", fontsize=5.5, color="#1b4f72", zorder=6)
    ax.add_patch(Polygon(rj, fc="#f1c0c0", ec="#922b21", lw=1.5, zorder=3))
    ax.text(reject[0], reject[1] + 0.15, "reject area (not a phone, not one phone)", ha="center", va="center", fontsize=8, color="#922b21", zorder=6)
    ax.add_patch(Polygon(st, fc="#566573", ec="#212f3d", lw=1.3, alpha=0.9, zorder=4))
    ax.text(G.STATION[0], G.STATION[1], "station", color="white", ha="center", va="center", fontsize=8, zorder=6)
    ax.add_patch(Circle((0, 0), G.ARM_REACH, fc="none", ec="#27ae60", lw=1.4, ls="-.", zorder=2))
    ax.add_patch(Circle((0, 0), 0.80, fc="none", ec="#27ae60", lw=1.0, ls=":", zorder=2))
    ax.text(0.30, -1.17, f"green: dash-dot reach {G.ARM_REACH:.2f} m, dotted tool-down 0.80 m", color="#1e8449", fontsize=8)
    ax.add_patch(Circle((0, 0), 0.20, fc="#d5d8dc", ec="#515a5a", lw=1.0, zorder=4))
    ax.text(0, 0, "arm base\n0.20 m keep-out", ha="center", va="center", fontsize=6.5, zorder=6)
    for x, y in col:
        ax.add_patch(Circle((x, y), 0.035, fc="#2c3e50", ec="none", zorder=5))
    ax.text(G.COLUMN_X, G.COLUMN_Y + 0.05, "frame column", ha="right", fontsize=8, color="#2c3e50")
    for sy in (1, -1):
        ax.plot([-G.CAMERA_PIPE_LENGTH / 2, G.CAMERA_PIPE_LENGTH / 2], [sy * G.CAMERA_PIPE_Y] * 2, color="#7f8c8d", lw=3, alpha=0.5, zorder=1)
    ax.set_xlim(-G.TABLE_HALF_LENGTH - 0.05, G.TABLE_HALF_LENGTH + 0.05)
    ax.set_ylim(-G.TABLE_WIDTH - 0.05, G.TABLE_WIDTH + 0.05)
    ax.set_aspect("equal")
    ax.set_xlabel("x along the seam (m)"); ax.set_ylabel("y across the seam (m)")
    ax.set_title("Cell layout, top view (2026-12-19): pile under cam1; 18 pads (three per brand), reject area and station under cam2", fontsize=11)
    fig.tight_layout()
    fig.savefig(OUT)
    print(f"RESULT figure: {OUT}")


if __name__ == "__main__":
    main()
