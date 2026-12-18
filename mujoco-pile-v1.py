"""PLAN-v2 Area 8 step 4: a MuJoCo second opinion on the pile physics and the suction cup.

CPU only (`~/env_mujoco`), no Isaac Sim, no GPU lock. Rebuilds just the parts of
the sorting cell whose numbers depend on the physics engine:

1. Piles. Phone boxes with the catalogue's sizes and masses (plus the eight
   stand-ins) dropped the way `cell.phones.random_pile` does: random xy in a
   square patch, random yaw, face up or down, each later phone 12 mm higher,
   3 cm up, friction 0.5, settled for two seconds. Reports the stacked
   fraction, the tilt distribution and the exposed-flat-area test (can a 20,
   30 or 40 mm disc land on the exposed top face clear of edges and of
   anything on top), counted the same way tool-v1.py counted on its geometric
   piles so the figures are comparable. Three configurations: the loop's
   0.36 m patch (cell.geometry.PILE_SIZE, 6 to 12 phones), tool-v1's 0.60 m
   patch, and phones-v2's 0.45 m patch with 16 phones.
2. The cup and the lift. A rigid cylinder cup pressed onto the top face at a
   chosen point, the seal checked geometrically (coaxial tilt under 40 deg,
   the cup disc on the face), then the phone welded to the cup and lifted
   and carried at the loop's accelerations (approach 1000 mm/s^2, transit
   2500 and 5000). The weld's constraint force is read every step and
   compared with what a vacuum cup can hold (pull-off p*A, shear mu*(p*A -
   pull), lip-peel torque p*A*R) and with SimArm's 40 N / 20 N placeholders;
   an exceedance releases the phone. Also a ringing sweep (how hard the cup
   must shake to lose the phone), the hang of off-centre picks, and where a
   released phone lands from the set-down height.

Usage: ~/env_mujoco/bin/python mujoco-pile-v1.py 2>&1 | tee mujoco-pile-v1.log | grep RESULT
Environment: N_PILES (default 300), SEED (7), MODELS (all | standins | catalogue),
QUICK=1 for a short run.
"""
import math
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import mujoco  # noqa: E402

from cell import phones as P  # noqa: E402

# --- settings shared with the Isaac side ----------------------------------------------
FRICTION = 0.5                 # PhysX default material in the Isaac scenes (0.5 / 0.5, no restitution)
DROP_M = 0.03                  # random_pile: phones start 3 cm up ...
STAGGER_M = 0.012              # ... and each later phone 12 mm higher
SETTLE_S = 2.0
DT = 0.002
NOSLIP = 3                     # MuJoCo's soft friction lets leaning phones creep a millimetre a second without it
REST_MM = 1.0                  # a phone that moved less than this over the last half second is at rest
RES = 0.002                    # raster cell for the disc test (tool-v1)
CUP_DIAMETERS = (0.020, 0.030, 0.040)
FLAT_DEG = 10.0                # Perception.pick_order's "flat enough for a vertical cup"
COAXIAL_DEG = 40.0             # seal: cup axis against the face normal
SHEAR_DEG = 20.0               # seal: lateral slip angle (friction cone of the cup lip)
CUP_RADIUS = 0.015             # SimArm cup_radius
VACUUM_KPA = (60.0, 80.0)      # the vacuum levels to size the weld's capacity
CUP_MU = 0.5                   # cup lip on glass or plastic
SIMARM_COAXIAL_N, SIMARM_SHEAR_N = 40.0, 20.0
BELLOWS_N_M = 1000.0           # the cup's axial compliance (a bellows cup compresses a few mm under a phone's weight)
LIP_BEND_N_M_RAD = (0.5, 1.0, 2.0, 5.0)   # bending stiffness of the lip and stalk: unknown for the real cup, swept
HANG_K_ROT = 1.0               # the bending stiffness the set-down drops assume
WELD_SOLREF = "0.002 1"        # a stiff weld (2 ms time constant) so the cup's motion reaches the phone up to 20 Hz
# the loop's (speed mm/s, acceleration mm/s^2) settings: SortSettings.slow, .fast and the FAST run
LIFT_PROFILES = {"approach 1000": (80.0, 1000.0), "transit 2500": (250.0, 2500.0), "transit 5000": (500.0, 5000.0)}
HOVER_M = 0.150
PLACE_CLEARANCE_M = 0.004

QUICK = os.environ.get("QUICK", "0") == "1"
SEED = int(os.environ.get("SEED", "7"))
N_PILES = int(os.environ.get("N_PILES", "40" if QUICK else "300"))


def phone_models(which=None):
    which = which or os.environ.get("MODELS", "all")
    if which == "standins":
        return list(P.MODELS)
    if which == "catalogue":
        from cell import catalogue
        return list(catalogue.CATALOGUE)
    return P.all_models()


# --- small geometry helpers -------------------------------------------------------------

def quat_mul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return (w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2, w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2, w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2)


def pose_quat(yaw_deg, face_up=True):
    """MuJoCo (w, x, y, z) for cell.phones.pose_rotation: yaw about z, face down flips about x first."""
    h = math.radians(yaw_deg) / 2
    qz = (math.cos(h), 0.0, 0.0, math.sin(h))
    if face_up:
        return qz
    return quat_mul(qz, (0.0, 1.0, 0.0, 0.0))


def convex_hull(points):
    """Counter-clockwise hull of 2D points (Andrew's monotone chain)."""
    pts = sorted(set((float(x), float(y)) for x, y in points))
    if len(pts) <= 2:
        return pts

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lower, upper = [], []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    for p in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return lower[:-1] + upper[:-1]


def polys_overlap(a, b):
    """Separating-axis test for two convex polygons (as tool-v1)."""
    for poly in (a, b):
        for i in range(len(poly)):
            (x0, y0), (x1, y1) = poly[i], poly[(i + 1) % len(poly)]
            nx, ny = y0 - y1, x1 - x0
            pa = [nx * px + ny * py for px, py in a]
            pb = [nx * px + ny * py for px, py in b]
            if max(pa) < min(pb) or max(pb) < min(pa):
                return False
    return True


def raster(poly, xs, ys):
    """Boolean mask of a counter-clockwise convex polygon on the grid (as tool-v1)."""
    X, Y = np.meshgrid(xs, ys)
    inside = np.ones_like(X, dtype=bool)
    n = len(poly)
    for i in range(n):
        (x0, y0), (x1, y1) = poly[i], poly[(i + 1) % n]
        inside &= ((x1 - x0) * (Y - y0) - (y1 - y0) * (X - x0)) >= 0
    return inside


def disc_fits(mask, radius_cells):
    """Does any disc of radius_cells fit entirely in mask? (erosion by a disc, as tool-v1)"""
    if radius_cells <= 0:
        return bool(mask.any())
    r = radius_cells
    if mask.shape[0] < 2 * r + 1 or mask.shape[1] < 2 * r + 1:
        return False
    yy, xx = np.mgrid[-r:r + 1, -r:r + 1]
    kernel = (xx ** 2 + yy ** 2) <= r * r
    from numpy.lib.stride_tricks import sliding_window_view
    pad = np.pad(mask, r, constant_values=False)
    win = sliding_window_view(pad, kernel.shape)
    return bool(np.any(np.all(win[..., kernel], axis=-1)))


def box_corners(size_m, pos, R):
    L, W, T = size_m
    out = []
    for sx in (-1, 1):
        for sy in (-1, 1):
            for sz in (-1, 1):
                out.append(np.asarray(pos) + R @ np.array([sx * L / 2, sy * W / 2, sz * T / 2]))
    return np.array(out)


# --- part 1: piles --------------------------------------------------------------------------

def random_pile_poses(n, patch_m, rng, models, centre=(0.0, 0.0), table_z=0.0):
    """The same draws, in the same order, as cell.phones.random_pile (model, seed, x, y, z, yaw, face)."""
    half = patch_m / 2
    out = []
    for i in range(n):
        model = models[int(rng.integers(0, len(models)))]
        rng.integers(0, 3)                                   # the texture seed draw, unused here
        x = centre[0] + float(rng.uniform(-half, half))
        y = centre[1] + float(rng.uniform(-half, half))
        z = table_z + model.size_m[2] / 2 + DROP_M + i * STAGGER_M
        yaw = float(rng.uniform(0.0, 360.0))
        face_up = bool(rng.uniform(0.0, 1.0) < 0.5)
        out.append((model, (x, y, z), yaw, face_up))
    return out


def pile_xml(pile):
    bodies = []
    for i, (m, pos, yaw, face_up) in enumerate(pile):
        L, W, T = m.size_m
        q = pose_quat(yaw, face_up)
        bodies.append(
            f'<body name="phone_{i}" pos="{pos[0]:.5f} {pos[1]:.5f} {pos[2]:.5f}" quat="{q[0]:.6f} {q[1]:.6f} {q[2]:.6f} {q[3]:.6f}">'
            f'<freejoint/><geom name="phone_{i}" type="box" size="{L / 2:.5f} {W / 2:.5f} {T / 2:.5f}" '
            f'mass="{m.mass_kg:.4f}" friction="{FRICTION} 0.005 0.0001" rgba="0.3 0.3 0.35 1"/></body>')
    return (f'<mujoco><option timestep="{DT}" gravity="0 0 -9.81" noslip_iterations="{NOSLIP}"/>'
            f'<worldbody><geom name="table" type="plane" size="2 2 0.1" friction="{FRICTION} 0.005 0.0001"/>'
            + "".join(bodies) + '</worldbody></mujoco>')


def settle(model, data, seconds=SETTLE_S):
    for _ in range(int(round(seconds / model.opt.timestep))):
        mujoco.mj_step(model, data)


def analyse_pile(model, data, pile):
    """Per-phone rest statistics and the tool-v1 disc test on the settled pile."""
    n = len(pile)
    table_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "table")
    geom_ids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, f"phone_{i}") for i in range(n)]
    body_ids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, f"phone_{i}") for i in range(n)]
    touching_table = set()
    for k in range(data.ncon):
        c = data.contact[k]
        if c.geom1 == table_id and c.geom2 in geom_ids:
            touching_table.add(geom_ids.index(c.geom2))
        elif c.geom2 == table_id and c.geom1 in geom_ids:
            touching_table.add(geom_ids.index(c.geom1))
    pos = [np.array(data.xpos[b]) for b in body_ids]
    R = [np.array(data.xmat[b]).reshape(3, 3) for b in body_ids]
    speed = [float(np.linalg.norm(data.cvel[b])) for b in body_ids]
    foot, top, tilt = [], [], []
    for i, (m, _, _, _) in enumerate(pile):
        corners = box_corners(m.size_m, pos[i], R[i])
        foot.append(convex_hull(corners[:, :2]))
        # the top face is whichever of the two large faces points up (the body z axis against world z)
        up = 1 if R[i][2, 2] >= 0 else -1
        L, W, T = m.size_m
        quad = [pos[i] + R[i] @ np.array([sx * L / 2, sy * W / 2, up * T / 2]) for sx in (-1, 1) for sy in (-1, 1)]
        top.append(convex_hull([p[:2] for p in quad]))
        tilt.append(math.degrees(math.acos(min(1.0, abs(R[i][2, 2])))))
    out = []
    for i, (m, _, _, _) in enumerate(pile):
        T = m.size_m[2]
        above = [j for j in range(n) if j != i and pos[j][2] > pos[i][2] + T / 2 and polys_overlap(foot[i], foot[j])]
        below = [j for j in range(n) if j != i and pos[j][2] < pos[i][2] - T / 2 and polys_overlap(foot[i], foot[j])]
        xs_ = [p[0] for p in top[i]]; ys_ = [p[1] for p in top[i]]
        margin = 0.004
        xs = np.arange(min(xs_) - margin, max(xs_) + margin, RES)
        ys = np.arange(min(ys_) - margin, max(ys_) + margin, RES)
        exposed = raster(top[i], xs, ys)
        full = int(exposed.sum())
        for j in above:
            exposed &= ~raster(foot[j], xs, ys)
        suction = {d: disc_fits(exposed, int(round(d / 2 / RES))) for d in CUP_DIAMETERS}
        out.append({"model": m.name, "tilt": tilt[i], "z": float(pos[i][2]), "on_table": i in touching_table,
                    "over_another": bool(below), "uncovered": not above,
                    "covered_frac": 1.0 - exposed.sum() / max(1, full), "suction": suction, "speed": speed[i]})
    return out


def run_piles(models, patch_m, n_range, n_piles, seed, label):
    rng = np.random.default_rng(seed)
    rows = []
    t0 = time.time()
    for _ in range(n_piles):
        n = int(rng.integers(n_range[0], n_range[1] + 1))
        pile = random_pile_poses(n, patch_m, rng, models)
        model = mujoco.MjModel.from_xml_string(pile_xml(pile))
        data = mujoco.MjData(model)
        settle(model, data, SETTLE_S - 0.5)
        before = data.xpos[1:1 + n].copy()
        settle(model, data, 0.5)
        moved = np.linalg.norm(data.xpos[1:1 + n] - before, axis=1) * 1000
        for row, mv in zip(analyse_pile(model, data, pile), moved):
            row["moved_mm"] = float(mv)
            rows.append(row)
    N = len(rows)
    tilts = np.array([r["tilt"] for r in rows])
    zs = np.array([r["z"] for r in rows]) * 1000
    unc = [r for r in rows if r["uncovered"]]
    stats = {
        "label": label, "piles": n_piles, "phones": N, "patch": patch_m, "wall_s": time.time() - t0,
        "stacked_no_table": np.mean([not r["on_table"] for r in rows]),
        "over_another": np.mean([r["over_another"] for r in rows]),
        "uncovered": len(unc) / N,
        "flat": float(np.mean(tilts < FLAT_DEG)), "tilt_median": float(np.median(tilts)),
        "tilt_p90": float(np.percentile(tilts, 90)), "tilt_max": float(tilts.max()),
        "on_edge": float(np.mean(tilts > 45)),
        "z_min": float(zs.min()), "z_max": float(zs.max()),
        "moving": float(np.mean([r["moved_mm"] > REST_MM for r in rows])),
        "land_all": {d: float(np.mean([r["suction"][d] for r in rows])) for d in CUP_DIAMETERS},
        "land_uncovered": {d: float(np.mean([r["suction"][d] for r in unc])) for d in CUP_DIAMETERS},
        "land_uncovered_flat": {d: float(np.mean([r["suction"][d] for r in unc if r["tilt"] < FLAT_DEG])) for d in CUP_DIAMETERS},
    }
    return stats, rows


def report_piles(s):
    print(f"RESULT piles [{s['label']}]: {s['piles']} piles, {s['phones']} phones, {s['patch']:.2f} m patch, "
          f"{s['wall_s']:.1f} s wall; moved more than {REST_MM:.0f} mm in the last 0.5 s of the {SETTLE_S:.0f} s settle: {100 * s['moving']:.1f} %")
    print(f"RESULT piles [{s['label']}]: resting on another phone (no table contact) {100 * s['stacked_no_table']:.0f} %, "
          f"lying over another phone (footprint overlap, tool-v1's level > 0) {100 * s['over_another']:.0f} %, "
          f"nothing on top {100 * s['uncovered']:.0f} %")
    print(f"RESULT piles [{s['label']}]: tilt flat (< {FLAT_DEG:.0f} deg) {100 * s['flat']:.0f} %, median {s['tilt_median']:.1f} deg, "
          f"90th pct {s['tilt_p90']:.1f} deg, max {s['tilt_max']:.0f} deg, on edge (> 45 deg) {100 * s['on_edge']:.1f} %; "
          f"centre heights {s['z_min']:.0f} to {s['z_max']:.0f} mm")
    for d in CUP_DIAMETERS:
        print(f"RESULT piles [{s['label']}]: suction cup {d * 1000:.0f} mm: can land on {100 * s['land_all'][d]:.0f} % of all phones now, "
              f"{100 * s['land_uncovered'][d]:.0f} % of the ones with nothing on top, "
              f"{100 * s['land_uncovered_flat'][d]:.0f} % of the uncovered flat ones")


# --- part 2: the cup and the lift ---------------------------------------------------------

def cup_capacity(kpa, radius=CUP_RADIUS, mu=CUP_MU):
    """(pull-off N, lip-peel torque N.m) of a flat cup of this radius at this vacuum; shear is mu*(pull-off - pull)."""
    area = math.pi * radius ** 2
    f = kpa * 1000.0 * area
    return f, f * radius


def cup_xml(m, offset_xy, dt=0.001, solref=WELD_SOLREF, tilt_deg=0.0, clearance_m=0.0):
    """One phone face up at the origin with a mocap cup pressed on its top at offset_xy, welded (inactive).

    With tilt_deg the phone hangs tilted about the cup point (the far end down, as an off-centre pick
    sags) and the whole thing sits with its lowest corner clearance_m above the table."""
    L, W, T = m.size_m
    cup_h = 0.006
    th = -math.radians(tilt_deg) if offset_xy[0] >= 0 else math.radians(tilt_deg)
    c, sn = math.cos(th), math.sin(th)
    R = np.array([[c, 0, sn], [0, 1, 0], [-sn, 0, c]])            # rotation about y
    contact_local = np.array([offset_xy[0], offset_xy[1], T / 2])  # the point under the cup, in the phone's frame
    centre = -R @ contact_local                                    # the phone centre with that point at the origin
    corners = box_corners(m.size_m, centre, R)
    lift = clearance_m - corners[:, 2].min()
    centre[2] += lift
    cup_z = lift + cup_h
    q = (math.cos(th / 2), 0.0, math.sin(th / 2), 0.0)
    return f"""<mujoco>
  <option timestep="{dt}" gravity="0 0 -9.81" noslip_iterations="{NOSLIP}"/>
  <worldbody>
    <geom name="table" type="plane" size="1 1 0.1" friction="{FRICTION} 0.005 0.0001"/>
    <body name="phone" pos="{centre[0]:.5f} {centre[1]:.5f} {centre[2]:.5f}" quat="{q[0]:.6f} {q[1]:.6f} {q[2]:.6f} {q[3]:.6f}">
      <freejoint/>
      <geom name="phone" type="box" size="{L / 2:.5f} {W / 2:.5f} {T / 2:.5f}" mass="{m.mass_kg:.4f}" friction="{FRICTION} 0.005 0.0001"/>
    </body>
    <body name="cup" mocap="true" pos="0 0 {cup_z:.5f}">
      <geom name="cup" type="cylinder" size="{CUP_RADIUS} {cup_h}" contype="0" conaffinity="0" rgba="0.1 0.1 0.1 1"/>
    </body>
  </worldbody>
  <equality>
    <weld name="grip" body1="cup" body2="phone" solref="{solref}"/>
  </equality>
</mujoco>"""


def hang_xml(m, offset_m, k_rot, k_lin):
    """A static cup with a compliant lip: a bellows (slide joint, k_lin N/m) and a bending hinge (k_rot N.m/rad)
    carrying the phone by a point offset_m along its length from the centre. No weld: the chain hangs from the world."""
    L, W, T = m.size_m
    return f"""<mujoco><option timestep="0.001" gravity="0 0 -9.81"/>
  <worldbody>
    <body name="lip" pos="0 0 0.1">
      <geom type="cylinder" size="{CUP_RADIUS} 0.003" mass="0.03" contype="0" conaffinity="0"/>
      <body name="bellows">
        <joint name="stretch" type="slide" axis="0 0 1" stiffness="{k_lin}" damping="{k_lin * 0.05}"/>
        <geom type="sphere" size="0.002" mass="0.002" contype="0" conaffinity="0"/>
        <body name="phone">
          <joint name="bend" type="hinge" axis="0 1 0" stiffness="{k_rot}" damping="{k_rot * 0.2}"/>
          <geom type="box" pos="{-offset_m:.5f} 0 {-T / 2:.5f}" size="{L / 2:.5f} {W / 2:.5f} {T / 2:.5f}" mass="{m.mass_kg:.4f}" contype="0" conaffinity="0"/>
        </body>
      </body>
    </body>
  </worldbody></mujoco>"""


def hang_run(m, offset_m, k_rot, k_lin=BELLOWS_N_M):
    """The static hang of a phone held offset_m off centre: (phone tilt deg, top-under-cup drop mm, far-end drop mm)."""
    model = mujoco.MjModel.from_xml_string(hang_xml(m, offset_m, k_rot, k_lin))
    data = mujoco.MjData(model)
    for _ in range(3000):
        mujoco.mj_step(model, data)
    b = model.body("phone").id
    R = np.array(data.xmat[b]).reshape(3, 3)
    p = np.array(data.xpos[b])                 # the body origin is the point under the cup
    L = m.size_m[0]
    far = p + R @ np.array([-offset_m - L / 2, 0, 0])
    tilt = math.degrees(math.acos(min(1.0, abs(R[2, 2]))))
    return tilt, (0.1 - p[2]) * 1000, (0.1 - far[2]) * 1000


def seal_ok(tilt_deg, offset_xy, m, radius=CUP_RADIUS):
    """SimArm-style seal: coaxial tilt under 40 deg and the cup disc on the face (lateral slip within the lip)."""
    L, W, _ = m.size_m
    on_face = abs(offset_xy[0]) + radius <= L / 2 and abs(offset_xy[1]) + radius <= W / 2
    return tilt_deg < COAXIAL_DEG and on_face


def trapezoid(d, v, a):
    """Position along a straight move of length d at speed v, acceleration a, as a function of time; returns (f, T)."""
    if d <= 0:
        return (lambda t: 0.0), 0.0
    t_acc = v / a
    if a * t_acc ** 2 > d:                     # triangle: never reaches v
        t_acc = math.sqrt(d / a)
        v = a * t_acc
    d_acc = 0.5 * a * t_acc ** 2
    t_cruise = (d - 2 * d_acc) / v
    T = 2 * t_acc + t_cruise

    def f(t):
        if t <= 0:
            return 0.0
        if t < t_acc:
            return 0.5 * a * t * t
        if t < t_acc + t_cruise:
            return d_acc + v * (t - t_acc)
        if t < T:
            tr = T - t
            return d - 0.5 * a * tr * tr
        return d
    return f, T


class WeldForce:
    """Reads the weld's constraint force each step (world-frame force on the phone, torque)."""

    def __init__(self, model, data, eq_name="grip"):
        self.eq = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_EQUALITY, eq_name)
        self.model, self.data = model, data

    def read(self):
        d = self.data
        rows = [k for k in range(d.nefc) if d.efc_type[k] == mujoco.mjtConstraint.mjCNSTR_EQUALITY and d.efc_id[k] == self.eq]
        if len(rows) != 6:
            return None
        f = np.array([d.efc_force[k] for k in rows])
        return f[:3], f[3:]


def lift_run(m, offset_xy, speed_mm_s, acc_mm_s2, capacities, solref=WELD_SOLREF, dt=0.001, settle_s=0.3):
    """Press, weld, lift to the hover, carry 0.5 m sideways, stop. Returns the peaks and which capacity (if any) let go first.

    capacities: {name: (pull_off_N, shear_N or callable(pull)->N, torque_Nm or None)}."""
    model = mujoco.MjModel.from_xml_string(cup_xml(m, offset_xy, dt, solref))
    data = mujoco.MjData(model)
    eq = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_EQUALITY, "grip")
    L, W, T = m.size_m
    v, a = speed_mm_s / 1000.0, acc_mm_s2 / 1000.0
    start = np.array(data.mocap_pos[0])
    reader = WeldForce(model, data)
    # static hold first: the sign of the vertical weld force when gravity alone pulls the phone away from the cup
    data.eq_active[eq] = 1
    for _ in range(int(settle_s / dt)):
        mujoco.mj_step(model, data)
    f0, _ = reader.read()
    sign = 1.0 if f0[2] >= 0 else -1.0       # 'pull' = positive after this
    static_pull = sign * f0[2]

    lift, T1 = trapezoid(HOVER_M - (T + 0.006), v, a)
    carry, T2 = trapezoid(0.5, v, a)
    total = T1 + T2 + 0.3
    peaks = {"pull": -1e9, "shear": 0.0, "torque": 0.0}
    lost = {name: None for name in capacities}
    t = 0.0
    held = {name: True for name in capacities}
    while t < total:
        dz = lift(t)
        dx = carry(t - T1) if t > T1 else 0.0
        data.mocap_pos[0] = start + np.array([dx, 0.0, dz])
        mujoco.mj_step(model, data)
        t += dt
        if data.eq_active[eq]:
            r = reader.read()
            if r is None:
                continue
            f, tau = r
            pull = sign * f[2]
            shear = float(np.hypot(f[0], f[1]))
            torque = float(np.linalg.norm(tau))
            peaks["pull"] = max(peaks["pull"], pull)
            peaks["shear"] = max(peaks["shear"], shear)
            peaks["torque"] = max(peaks["torque"], torque)
            for name, (pull_cap, shear_cap, torque_cap) in capacities.items():
                if not held[name]:
                    continue
                s_cap = shear_cap(pull) if callable(shear_cap) else shear_cap
                why = None
                if pull > pull_cap:
                    why = "pull-off"
                elif shear > s_cap:
                    why = "shear"
                elif torque_cap is not None and torque > torque_cap:
                    why = "peel"
                if why:
                    held[name] = False
                    lost[name] = (why, t)
    return {"peaks": peaks, "lost": lost, "static_pull": static_pull, "weight": m.mass_kg * 9.81}


def shake_threshold(m, direction, capacities, freq_hz=20.0, accels=(10, 20, 50, 75, 100, 150, 200, 300, 400, 600), dt=0.0005):
    """Lowest peak acceleration (m/s^2) of a sinusoidal cup shake at freq_hz that makes each capacity let go."""
    out = {name: None for name in capacities}
    for a_peak in accels:
        model = mujoco.MjModel.from_xml_string(cup_xml(m, (0.0, 0.0), dt))
        data = mujoco.MjData(model)
        eq = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_EQUALITY, "grip")
        reader = WeldForce(model, data)
        data.eq_active[eq] = 1
        for _ in range(int(0.2 / dt)):
            mujoco.mj_step(model, data)
        f0, _ = reader.read()
        sign = 1.0 if f0[2] >= 0 else -1.0
        z0 = float(data.mocap_pos[0][2])
        for k in range(int(0.5 / dt)):                       # lift 5 cm smoothly, then hold
            data.mocap_pos[0][2] = z0 + 0.05 * (0.5 - 0.5 * math.cos(math.pi * min(1.0, k * dt / 0.3)))
            mujoco.mj_step(model, data)
        start = np.array(data.mocap_pos[0])
        w = 2 * math.pi * freq_hz
        A = a_peak / (w * w)
        axis = np.array([0, 0, 1.0]) if direction == "vertical" else np.array([1.0, 0, 0])
        held = {name: True for name in capacities}
        t = 0.0
        while t < 0.5:
            # ramp the amplitude in over the first 0.1 s so the start is not a jerk
            ramp = min(1.0, t / 0.1)
            data.mocap_pos[0] = start + axis * (A * ramp * math.sin(w * t))
            mujoco.mj_step(model, data)
            t += dt
            r = reader.read()
            if r is None:
                continue
            f, tau = r
            pull = sign * f[2]
            shear = float(np.hypot(f[0], f[1]))
            for name, (pull_cap, shear_cap, torque_cap) in capacities.items():
                s_cap = shear_cap(pull) if callable(shear_cap) else shear_cap
                if held[name] and (pull > pull_cap or shear > s_cap):
                    held[name] = False
        for name in capacities:
            if out[name] is None and not held[name]:
                out[name] = a_peak
        if all(v is not None for v in out.values()):
            break
    return out


def drop_run(m, offset_xy, height_m, tilt_deg=0.0, dt=0.001):
    """Hold the phone on the cup (tilted by its hang) with its lowest corner height_m above the table, let go,
    settle; the landing error against the release pose."""
    model = mujoco.MjModel.from_xml_string(cup_xml(m, offset_xy, dt, tilt_deg=tilt_deg, clearance_m=height_m))
    data = mujoco.MjData(model)
    eq = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_EQUALITY, "grip")
    bid = model.body("phone").id
    data.eq_active[eq] = 1
    for _ in range(int(0.2 / dt)):
        mujoco.mj_step(model, data)
    p_rel = np.array(data.xpos[bid])
    R_rel = np.array(data.xmat[bid]).reshape(3, 3)
    yaw_rel = math.degrees(math.atan2(R_rel[1, 0], R_rel[0, 0]))
    data.eq_active[eq] = 0
    for _ in range(int(1.0 / dt)):
        mujoco.mj_step(model, data)
    p = np.array(data.xpos[bid])
    R = np.array(data.xmat[bid]).reshape(3, 3)
    yaw = math.degrees(math.atan2(R[1, 0], R[0, 0]))
    dyaw = (yaw - yaw_rel + 180) % 360 - 180
    return {"dxy_mm": float(np.hypot(*(p[:2] - p_rel[:2])) * 1000), "dyaw_deg": dyaw,
            "tilt_deg": math.degrees(math.acos(min(1.0, abs(R[2, 2]))))}


def capacities_for(kpa_list):
    caps = {}
    for kpa in kpa_list:
        f, tau = cup_capacity(kpa)
        caps[f"{kpa:.0f} kPa"] = (f, (lambda pull, f=f: CUP_MU * max(0.0, f - pull)), tau)
    caps["SimArm 40/20 N"] = (SIMARM_COAXIAL_N, SIMARM_SHEAR_N, None)
    return caps


def run_cup(models):
    caps = capacities_for(VACUUM_KPA)
    for kpa in VACUUM_KPA:
        f, tau = cup_capacity(kpa)
        print(f"RESULT cup: 30 mm cup ({math.pi * CUP_RADIUS ** 2 * 1e4:.2f} cm^2) at {kpa:.0f} kPa holds {f:.1f} N pull-off "
              f"({f / 9.81 * 1000:.0f} g), shear mu*{f:.1f} = {CUP_MU * f:.1f} N unloaded, lip-peel {tau:.2f} N.m; "
              f"SimArm placeholders 40 N / 20 N match about {40 / (math.pi * CUP_RADIUS ** 2) / 1000:.0f} kPa")
    heaviest = max(models, key=lambda m: m.mass_kg)
    lightest = min(models, key=lambda m: m.mass_kg)
    # lifts: every model, offsets along the length, the three profiles
    totals = {name: {c: 0 for c in caps} for name in LIFT_PROFILES}
    counts = {name: 0 for name in LIFT_PROFILES}
    peaks = {name: {"pull": 0.0, "shear": 0.0, "torque": 0.0} for name in LIFT_PROFILES}
    sealed = 0
    t0 = time.time()
    for m in models:
        L = m.size_m[0]
        max_off = L / 2 - CUP_RADIUS - 0.002
        for frac in (0.0, 1 / 3, 2 / 3, 1.0):
            off = (frac * max_off, 0.0)
            if not seal_ok(0.0, off, m):
                continue
            sealed += 1
            for name, (v, a) in LIFT_PROFILES.items():
                r = lift_run(m, off, v, a, caps)
                counts[name] += 1
                for c in caps:
                    totals[name][c] += int(r["lost"][c] is not None)
                for k in peaks[name]:
                    peaks[name][k] = max(peaks[name][k], r["peaks"][k])
    print(f"RESULT lift: {sealed} seal points ({len(models)} models x up to 4 offsets along the length), "
          f"{sum(counts.values())} lifts, {time.time() - t0:.0f} s wall")
    for name in LIFT_PROFILES:
        v, a = LIFT_PROFILES[name]
        pk = peaks[name]
        lost = ", ".join(f"{c}: {100 * totals[name][c] / max(1, counts[name]):.0f} %" for c in caps)
        print(f"RESULT lift [{name} mm/s^2, {v:.0f} mm/s]: peak pull {pk['pull']:.2f} N, shear {pk['shear']:.2f} N, "
              f"torque {pk['torque']:.3f} N.m over {counts[name]} lifts; lost ({lost})")
    # the hang: a compliant lip (bellows + bending) under the heaviest and the lightest phone, picked off centre
    for m in (heaviest, lightest):
        max_off = m.size_m[0] / 2 - CUP_RADIUS - 0.002
        for k_rot in LIP_BEND_N_M_RAD:
            parts = []
            for frac in (0.0, 0.5, 1.0):
                tilt, under, far = hang_run(m, frac * max_off, k_rot)
                parts.append(f"{frac * max_off * 1000:.0f} mm off: tilt {tilt:.1f} deg, far end {far:.1f} mm below the cup tip")
            print(f"RESULT hang [{m.name} {m.mass_kg * 1000:.0f} g, bellows {BELLOWS_N_M:.0f} N/m, lip bend {k_rot:.1f} N.m/rad]: "
                  f"under the cup {under:.1f} mm; " + "; ".join(parts))
    # the peel margin: how far off centre a cup can be before gravity's torque beats the lip
    for kpa in VACUUM_KPA:
        f, tau = cup_capacity(kpa)
        print(f"RESULT hang: at {kpa:.0f} kPa the lip-peel torque {tau:.2f} N.m allows the cup "
              f"{tau / (heaviest.mass_kg * 9.81) * 1000:.0f} mm off the centre of mass of the heaviest phone "
              f"({heaviest.mass_kg * 1000:.0f} g) before it peels; a 20 mm cup {cup_capacity(kpa, 0.010)[1] / (heaviest.mass_kg * 9.81) * 1000:.0f} mm")
    # ringing: how hard the cup must shake
    for m in (heaviest, lightest):
        for direction in ("vertical", "lateral"):
            for freq in (10.0, 20.0):
                th = shake_threshold(m, direction, caps, freq_hz=freq)
                s = ", ".join(f"{c}: {('> 600' if v is None else str(v))} m/s^2" for c, v in th.items())
                print(f"RESULT shake [{m.name} {m.mass_kg * 1000:.0f} g, {direction}, {freq:.0f} Hz]: lets go at ({s})")
    f60, _ = cup_capacity(60.0)
    print(f"RESULT shake: analytic thresholds for the heaviest phone, vertical: 60 kPa {f60 / heaviest.mass_kg - 9.81:.0f} m/s^2, "
          f"SimArm 40 N {40 / heaviest.mass_kg - 9.81:.0f} m/s^2; lateral: SimArm 20 N {20 / heaviest.mass_kg:.0f} m/s^2, "
          f"60 kPa friction {CUP_MU * (f60 - heaviest.mass_kg * 9.81) / heaviest.mass_kg:.0f} m/s^2")
    # the set-down drop: the phone released with its lowest corner at the clearance, level (centre pick) or
    # hanging at the tilt a lip of HANG_K_ROT gives a far-off-centre pick
    for h_mm in (4.0, 10.0, 20.0):
        rows = {"centre": [], "off-centre": []}
        for m in models:
            max_off = m.size_m[0] / 2 - CUP_RADIUS - 0.002
            rows["centre"].append(drop_run(m, (0.0, 0.0), h_mm / 1000.0))
            tilt, _, _ = hang_run(m, max_off, HANG_K_ROT)
            rows["off-centre"].append(drop_run(m, (max_off, 0.0), h_mm / 1000.0, tilt_deg=tilt))
        for kind, rs in rows.items():
            dxy = [r["dxy_mm"] for r in rs]; dyaw = [abs(r["dyaw_deg"]) for r in rs]; tilt = [r["tilt_deg"] for r in rs]
            print(f"RESULT drop [{kind} pick, lowest point {h_mm:.0f} mm up, {len(rs)} phones]: lands {np.mean(dxy):.2f} mm from the "
                  f"release point (max {max(dxy):.2f}), yaw change {np.mean(dyaw):.2f} deg (max {max(dyaw):.2f}), "
                  f"final tilt max {max(tilt):.2f} deg")


def main():
    models = phone_models()
    print(f"RESULT setup: mujoco {mujoco.__version__}, {len(models)} phone models, masses {min(m.mass_kg for m in models) * 1000:.0f} "
          f"to {max(m.mass_kg for m in models) * 1000:.0f} g, friction {FRICTION}, timestep {DT * 1000:.0f} ms, settle {SETTLE_S:.0f} s, seed {SEED}")
    configs = [("loop 0.36 m, 6-12", 0.36, (6, 12), N_PILES),
               ("tool-v1 0.60 m, 6-12", 0.60, (6, 12), N_PILES),
               ("phones-v2 0.45 m, 16", 0.45, (16, 16), max(20, N_PILES // 2))]
    for label, patch, n_range, n_piles in configs:
        stats, _ = run_piles(models, patch, n_range, n_piles, SEED, label)
        report_piles(stats)
    run_cup(models if not QUICK else [max(models, key=lambda m: m.mass_kg), min(models, key=lambda m: m.mass_kg)])
    print("RESULT done.")


if __name__ == "__main__":
    main()
