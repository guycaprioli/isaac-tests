"""Edge-case scenarios for the sorting benchmark (PLAN-v2 area 11, scenario-v1.py).

Everything a scenario changes about a run is data here, so it can be checked without Isaac Sim:

- `PhoneSpec` / `ClutterSpec`: where every object starts (position, yaw, roll about the long
  axis, a plain dark back, a weld to another phone). The pile builders return a `Layout` of them.
  The ordinary pile builder draws from the generator exactly as `cell.phones.random_pile` does,
  so a scenario that only changes how phones lie (screens up, backs up, on edge) keeps the
  benchmark's positions for the same seed.
- `Scenario`: the pile builder plus the scene and loop changes (lamp, dome intensity, depth-noise
  factor, calibration error, settings, drop rate, seal failures, an injected controller error).
- Spawners that need `pxr` (`spawn_layout`, the clutter builders, the lamp, the dark-back asset).
  usd-core is enough; no renderer or physics runs here.
- The run's accounting: `PickRow`, `parse_pick_line`, `classify_final`, `summarize_outcome`,
  `failure_causes`, `row_text`.
- Perturbations of the perception side only: `perturb_matrix` (a camera pose that is a little
  off the render), `scale_noise_profiles` (the RealSense noise model times a factor).

No ground truth reaches the loop. `classify_final` is the scoring that reads the stage after the
run; the loop itself only ever sees the perception.
"""
from __future__ import annotations

import copy
import math
import re
from collections import Counter
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable, Dict, List, Optional, Sequence, Tuple

import numpy as np

from cell import geometry as G
from cell import phones as P

try:
    from pxr import Gf, Sdf, UsdGeom, UsdLux, UsdPhysics
except ImportError:                     # the planning helpers also run where pxr is missing
    Gf = Sdf = UsdGeom = UsdLux = UsdPhysics = None

# --- Constants ---------------------------------------------------------------------
REACH_NEAR_M = 0.14                  # tool 0.20 m, tool down, results of reach-v2.py: nearest pickable point
REACH_FAR_M = 0.84                   # and the farthest
def cam1_y_range(model=None):
    """The y range on the tabletop that cam1 sees straight down, for an overhead camera of `model` (default
    G.OVERHEAD_CAMERA_MODEL, at that model's lens height): (-0.18, 1.10) for a D435 at 1.64 m, (-0.18, 1.10) for a D455 at
    1.2 m (the same 2.28 x 1.28 m footprint), (-0.42, 1.33) for a D455 at 1.64 m."""
    cy = G.OVERHEAD_CAMERAS["cam1"][1]
    h = G.footprint(G.overhead_hfov_deg(model), G.overhead_height_m(model))[1]
    return (cy - h / 2, cy + h / 2)


CAM1_Y_RANGE = cam1_y_range()        # of the model chosen at import (OVERHEAD_CAMERA_MODEL)
CLEARANCE_DROP_M = 0.03              # phones start this high, as random_pile
Z_STEP_M = 0.012                     # each later phone starts this much higher
LEFT_RADIUS_M = G.PILE_SIZE          # a phone still within this of the pile centre has been left in the pile
HELD_Z_M = 0.10                      # a phone off a pad and this high is still in the cup
FELL_Z_M = -0.03                     # below the table top: it fell off the table
PAD_RADIUS_M = G.DROP_ZONE_SIZE[0] / 2
REJECT_RADIUS_M = 0.15            # an object whose centre is this near the reject area's centre is in it (the set-down grid reaches 0.09 m out)
LAMP_PATH = "/World/scenario_lamp"
CLUTTER_PREFIX = "/World/clutter"    # not under /World/phones: ground-truth perception and the scorer only know phones


# --- Specs -------------------------------------------------------------------------
@dataclass
class PhoneSpec:
    name: str                        # prim name under /World/phones
    model: str
    seed: int
    x: float
    y: float
    z: float
    yaw: float
    roll: float = 0.0                # degrees about the phone's long axis before the yaw: 0 face up, 180 face down, near 90 on edge
    dark_back: bool = False          # a plain dark back with no logo (see ensure_dark_asset)
    weld_to: Optional[int] = None    # index of an earlier spec this phone is welded to (a fixed joint)
    weld_local: Optional[tuple] = None   # (localPos0, localPos1) in the two bodies' own frames
    tag: str = ""                    # "edge", "lean", "outside reach", ... for the log
    pitch: float = 0.0               # degrees about the phone's width axis before roll and yaw: 90 stands it on a short end

    @property
    def face_up(self) -> bool:
        return abs(((self.roll + 180.0) % 360.0) - 180.0) < 90.0


@dataclass
class ClutterSpec:
    kind: str                        # a key of CLUTTER
    name: str
    x: float
    y: float
    z: float
    yaw: float = 0.0


@dataclass
class Layout:
    phones: List[PhoneSpec]
    clutter: List[ClutterSpec] = field(default_factory=list)
    notes: str = ""
    pile: Optional[tuple] = None         # (kind, n): a pile cell.phones.pile_by_kind builds at spawn time (high, dumped), no specs
    support: Optional[tuple] = None      # (x, y, side m, height m): a static block under the pile (tall_pile*); not a phone, not clutter

    @property
    def n_phones(self) -> int:
        return self.pile[1] if self.pile else len(self.phones)


def welded_names(layout: "Layout") -> List[str]:
    """Prim names of the phones that are part of a stuck pair or stack (a welded phone and the one it is welded to)."""
    names = set()
    for i, sp in enumerate(layout.phones):
        if sp.weld_to is not None:
            names.update((sp.name, layout.phones[sp.weld_to].name))
    return sorted(names)


def model_of(name):
    return P.get_model(name)


def phone_z(model, roll_deg: float, index: int, table_z: float = 0.0, drop_m: float = CLEARANCE_DROP_M) -> float:
    """Start height of the body centre of phone number `index`: its lowest point `drop_m` above the table
    plus the stacking step. For roll 0 or 180 this is random_pile's `T/2 + drop + i * 0.012`."""
    L, W, T = model.size_m
    r = math.radians(roll_deg)
    half = W / 2 * abs(math.sin(r)) + T / 2 * abs(math.cos(r))
    return table_z + half + drop_m + index * Z_STEP_M


def _randint(rng, lo, hi):
    return int(rng.integers(lo, hi + 1))


def pile_specs(n: int, patch_m: float, rng, centre, models, seeds=(0, 1, 2), index0: int = 0, force_face: Optional[bool] = None,
               prefix: str = "phone", dark_back: bool = False) -> List[PhoneSpec]:
    """`cell.phones.random_pile` as data: the same draws from `rng` in the same order (model, seed, x, y,
    yaw, face), so the same seed gives the same pile. `force_face` overrides the face after the draw."""
    models = [P.get_model(m) for m in models]
    half = patch_m / 2
    out = []
    for i in range(n):
        model = models[_randint(rng, 0, len(models) - 1)]
        seed = seeds[_randint(rng, 0, len(seeds) - 1)]
        x = centre[0] + float(rng.uniform(-half, half))
        y = centre[1] + float(rng.uniform(-half, half))
        yaw = float(rng.uniform(0.0, 360.0))
        face_up = bool(rng.uniform(0.0, 1.0) < 0.5)
        if force_face is not None:
            face_up = force_face
        roll = 0.0 if face_up else 180.0
        out.append(PhoneSpec(f"{prefix}_{index0 + i:02d}", model.name, seed, x, y, phone_z(model, roll, index0 + i), yaw, roll, dark_back=dark_back))
    return out


def _aux(seed: int):
    """A second generator for choices a scenario adds, so the main stream stays the benchmark's."""
    return np.random.default_rng([int(seed), 11])


# --- Pile builders: (n, seed, models) -> Layout -------------------------------------
def standard(n, seed, models) -> Layout:
    return Layout(pile_specs(n, G.PILE_SIZE, np.random.default_rng(seed), G.PILE_CENTRE, models))


def screens_up(n, seed, models) -> Layout:
    return Layout(pile_specs(n, G.PILE_SIZE, np.random.default_rng(seed), G.PILE_CENTRE, models, force_face=True))


def backs_up(n, seed, models) -> Layout:
    return Layout(pile_specs(n, G.PILE_SIZE, np.random.default_rng(seed), G.PILE_CENTRE, models, force_face=False))


def on_edge(n, seed, models) -> Layout:
    """Every third phone stands on its long edge (roll 90 deg) or leans (80 deg) against the phone
    spawned before it, which is a flat one or another leaner; physics settles the rest."""
    specs = pile_specs(n, G.PILE_SIZE, np.random.default_rng(seed), G.PILE_CENTRE, models)
    aux = _aux(seed)
    for i in range(0, n, 3):
        s = specs[i]
        m = model_of(s.model)
        sign = 1.0 if aux.uniform() < 0.5 else -1.0
        lean = (i // 3) % 2 == 1 and i > 0
        if lean:
            prev = specs[i - 1]
            s.roll, s.tag = sign * 80.0, "lean"
            # 70 mm from the previous phone's centre, across its width: the leaner's top edge rests on it
            a = math.radians(prev.yaw + 90.0)
            s.x, s.y, s.yaw = prev.x + 0.07 * math.cos(a), prev.y + 0.07 * math.sin(a), prev.yaw
        else:
            s.roll, s.tag = sign * float(aux.uniform(88.0, 90.0)), "edge"
        s.z = phone_z(m, s.roll, i)
    return Layout(specs, notes=f"{sum(1 for s in specs if s.tag)} of {n} phones on edge or leaning")


def tight_stack(n, seed, models) -> Layout:
    """n phones dropped on a 0.10 m patch, each a step higher than the one before: they land three or four deep."""
    return Layout(pile_specs(n, 0.10, np.random.default_rng(seed), G.PILE_CENTRE, models))


# Where the reach-edge phones go: (radius from the arm base, azimuth) in metres and degrees, at least 0.17 m
# apart, on the north table under cam1 (layout of 2026-12-18: pile and cam1 at azimuth 90 deg, pads on the south
# half under cam2). Every phone is inside cam1's straight-down footprint (a D435: y from -0.18 to 1.10 m, x +-1.14 m; a D455 is wider),
# so the overhead sees them; the loop's pile filter is widened for this scenario (wide_keep).
REACH_SPOTS = [
    (0.78, 12.0, "inside reach"), (0.90, 31.0, "outside reach"), (0.78, 50.0, "inside reach"),
    (0.90, 70.0, "outside reach"), (0.78, 90.0, "inside reach"), (0.90, 110.0, "outside reach"),
    (0.78, 130.0, "inside reach"), (0.90, 150.0, "outside reach"), (0.84, 172.0, "at the reach limit"),
    (0.60, 95.0, "inside reach"), (0.20, 60.0, "near the base"), (0.22, 135.0, "near the base"),
]
UPRIGHT_SPOT = (1.05, 0.70)           # the far corner by the frame's upright (columns at 1.117, 1.117): 1.26 m from the base, in cam1's view


def reach_edge(n, seed, models) -> Layout:
    """Phones along the arm's reach boundary: inside, at the limit, just outside, near the base, and one far out."""
    aux = _aux(seed)
    ms = [P.get_model(m) for m in models]
    spots = [(r * math.cos(math.radians(a)), r * math.sin(math.radians(a)), tag) for r, a, tag in REACH_SPOTS]
    spots.append((UPRIGHT_SPOT[0], UPRIGHT_SPOT[1], "beyond reach, by the upright"))
    specs = []
    for i in range(n):
        x, y, tag = spots[i % len(spots)]
        model = ms[_randint(aux, 0, len(ms) - 1)]
        roll = 0.0 if aux.uniform() < 0.5 else 180.0
        yaw = float(aux.uniform(0.0, 360.0))
        specs.append(PhoneSpec(f"phone_{i:02d}", model.name, _randint(aux, 0, 2), x + float(aux.uniform(-0.01, 0.01)),
                               y + float(aux.uniform(-0.01, 0.01)), phone_z(model, roll, 0, drop_m=0.005), yaw, roll, tag=tag))
    return Layout(specs, notes=f"{sum(1 for s in specs if 'outside' in s.tag or 'beyond' in s.tag)} placed outside the reach")


# Only cam1 is simulated by the benchmark, and in the real cell cam1 (y from -0.18 to 1.10 m, a D435 at 1.64 m or a D455 at
# 1.2 m) and cam2 (y from -1.10 to 0.18 m) together cover every point inside the arm's reach, so nothing inside reach is
# outside both cameras (the two overlap by 0.36 m; a D455 at 1.64 m would overlap by 0.84 m and each alone cover the whole
# 2.4 x 1.8 m table in x and 1.75 m in y). These spots are outside cam1's footprint and inside reach, on the south side but
# clear of the pads (arc radius 0.65 m, 200 to 340 deg) and the station (0, -0.33): the loop's overhead never sees them. In
# the real cell cam2 would; here they test what the loop does with a phone its one camera cannot see.
# 0.09 m or more from every pad and the station box (the 18 pads of 2026-12-19 leave only the middle free: centres just south
# of cam1's footprint edge, y = -0.182):
OFF_CAMERA_SPOTS = [(0.21, -0.21), (-0.21, -0.21)]
# A camera that sees down to y = -0.418 (a D455 at 1.64 m) has those two in view. The free ground south of it that is clear of
# the pads (0.09 m or more) and the station box is the strip between the station and the inner pads: 0.05 m past the edge.
OFF_CAMERA_SPOTS_WIDE = [(0.14, -0.52), (-0.14, -0.52)]
OFF_CAMERA_SPOT_PAIRS = [OFF_CAMERA_SPOTS, OFF_CAMERA_SPOTS_WIDE]


def off_camera_spots(model=None):
    """The first pair of spots lying outside cam1's footprint (by 0.02 m or more) for an overhead camera of `model`
    (default G.OVERHEAD_CAMERA_MODEL, at its lens height): the middle pair for the 2.28 x 1.28 m footprints (a D435 at
    1.64 m, a D455 at 1.2 m), the wider pair for a D455 at 1.64 m."""
    lo = cam1_y_range(model)[0]
    for pair in OFF_CAMERA_SPOT_PAIRS:
        if all(y < lo - 0.02 for _, y in pair):
            return pair
    raise ValueError(f"no off-camera spots outside cam1's footprint (y from {lo:.3f} m) for {model or G.OVERHEAD_CAMERA_MODEL}")


def off_camera(n, seed, models) -> Layout:
    """n - 2 phones in the standard pile and two below cam1's footprint (y = -0.18 for the 2.28 x 1.28 m footprints, -0.42 for a D455 at 1.64 m), inside reach."""
    spots = off_camera_spots()
    n_off = min(len(spots), n)
    specs = pile_specs(n - n_off, G.PILE_SIZE, np.random.default_rng(seed), G.PILE_CENTRE, models)
    aux = _aux(seed)
    ms = [P.get_model(m) for m in models]
    for k in range(n_off):
        x = spots[k][0] + float(aux.uniform(-0.015, 0.015))
        y = spots[k][1] + float(aux.uniform(-0.015, 0.015))
        model = ms[_randint(aux, 0, len(ms) - 1)]
        roll = 0.0 if aux.uniform() < 0.5 else 180.0
        specs.append(PhoneSpec(f"phone_{n - n_off + k:02d}", model.name, _randint(aux, 0, 2), x, y,
                               phone_z(model, roll, 0, drop_m=0.005), float(aux.uniform(0.0, 360.0)), roll, tag="off camera"))
    return Layout(specs, notes=f"{n_off} phones south of cam1's footprint (cam2 would see them in the real cell), "
                               f"radius {max(math.hypot(s.x, s.y) for s in specs[-n_off:]) if n_off else 0:.2f} m at most")


CLUTTER_ORDER = ("flat_box", "cable_coil", "charger", "phone_case", "coin")


def clutter(n, seed, models) -> Layout:
    """n phones plus one of each non-phone object, scattered on the same patch, dropped after the phones."""
    layout = standard(n, seed, models)
    aux = _aux(seed)
    placed = []
    objs = []
    for k, kind in enumerate(CLUTTER_ORDER):
        for _ in range(200):                                       # rejection: 0.11 m apart from each other
            x = G.PILE_CENTRE[0] + float(aux.uniform(-G.PILE_SIZE / 2, G.PILE_SIZE / 2))
            y = G.PILE_CENTRE[1] + float(aux.uniform(-G.PILE_SIZE / 2, G.PILE_SIZE / 2))
            if all(math.hypot(x - px, y - py) > 0.11 for px, py in placed):
                break
        placed.append((x, y))
        size = CLUTTER[kind][1]
        objs.append(ClutterSpec(kind, f"{kind}", x, y, size[2] / 2 + CLEARANCE_DROP_M + (n + k) * Z_STEP_M, float(aux.uniform(0.0, 360.0))))
    layout.clutter = objs
    layout.notes = f"{n} phones and {len(objs)} non-phone objects ({', '.join(CLUTTER_ORDER)})"
    return layout


def dark_backs(n, seed, models) -> Layout:
    """The standard pile with every phone's back replaced by a plain dark one with no logo."""
    return Layout(pile_specs(n, G.PILE_SIZE, np.random.default_rng(seed), G.PILE_CENTRE, models, dark_back=True),
                  notes="every back a plain dark fill: no logo, no camera bump, no wear")


def stuck_pair(n, seed, models) -> Layout:
    """n phones in the standard pile, the last four of them two welded pairs (side by side, long edges together,
    face up): each pair is one 0.15 m wide rigid footprint, which the oversize check should see."""
    n_pair = 4 if n >= 6 else 2
    specs = pile_specs(n - n_pair, G.PILE_SIZE, np.random.default_rng(seed), G.PILE_CENTRE, models)
    aux = _aux(seed)
    ms = [P.get_model(m) for m in models]
    for k in range(n_pair // 2):
        i0 = len(specs)
        a_m, b_m = ms[_randint(aux, 0, len(ms) - 1)], ms[_randint(aux, 0, len(ms) - 1)]
        x = G.PILE_CENTRE[0] + float(aux.uniform(-0.10, 0.10))
        y = G.PILE_CENTRE[1] + float(aux.uniform(-0.10, 0.10))
        yaw = float(aux.uniform(0.0, 180.0))
        gap = 0.0015
        off = (a_m.size_m[1] + b_m.size_m[1]) / 2 + gap
        c, s = math.cos(math.radians(yaw + 90.0)), math.sin(math.radians(yaw + 90.0))
        za = phone_z(a_m, 0.0, i0, drop_m=0.01)
        zb = za - a_m.size_m[2] / 2 + b_m.size_m[2] / 2
        specs.append(PhoneSpec(f"phone_{i0:02d}", a_m.name, _randint(aux, 0, 2), x, y, za, yaw, 0.0, tag="welded pair"))
        specs.append(PhoneSpec(f"phone_{i0 + 1:02d}", b_m.name, _randint(aux, 0, 2), x + off * c, y + off * s, zb, yaw, 0.0,
                               weld_to=i0, weld_local=((0.0, a_m.size_m[1] / 2 + gap / 2, (zb - za) / 2), (0.0, -b_m.size_m[1] / 2 - gap / 2, (za - zb) / 2)),
                               tag="welded pair"))
    return Layout(specs, notes=f"{n_pair // 2} welded pairs among {n} phones")


def heap_covered(n, seed, models) -> Layout:
    """A mound: phones released one above the other every 25 mm over a 0.18 m patch (pile kind `high`), so most
    are covered by another at the overhead and the wrist."""
    return Layout([], pile=("high", n), notes=f"{n} phones in a mound (pile kind high, patch {P.HIGH_SIZE} m)")


def high40(n, seed, models) -> Layout:
    """40 phones in a mound (pile kind high), as the owner's piled-high recording."""
    return Layout([], pile=("high", n), notes=f"{n} phones in a mound (pile kind high, patch {P.HIGH_SIZE} m)")


def dumped_spill(n, seed, models) -> Layout:
    """A loose column of phones released 0.25 m up in random 3D orientations (pile kind `dumped`), as out of a bucket."""
    return Layout([], pile=("dumped", n), notes=f"{n} phones dumped from 0.25 m up in random orientations (pile kind dumped)")


# --- Tall piles (issue #161: piles up to 12 in must be handled) ----------------------------------------------------------
# A free heap of 40 or 60 phones settles to about 0.10 m whatever the patch: MuJoCo, friction 0.5 (the PhysX default of the
# Isaac scenes), seeds 100 and 101, scratch probe of 2026-12-21: high40's drop 0.084 / 0.100 m, 40 phones on a 0.04 m patch
# 0.075 / 0.086 m, 60 on a 0.03 m patch 0.102 / 0.097 m (results/area-4-pile-heights.md). A real 12 in pile is hundreds of
# phones, or phones heaped on something. So the tall piles are high40's mound (the same draws as cell.phones.random_pile, kind
# "high": the 0.18 m patch, phones released every 25 mm) dropped over a static support block 0.14 m square: the block holds
# a cap of phones at the owner's heights and the rest slide down round it (probe: a 0.16 m block gives a 0.207 / 0.215 m top
# with 40 phones, a 0.26 m block a 0.301 / 0.317 m top with 60). In Isaac (PhysX) fewer phones stay on the block: the 0.16 m
# block gave a 0.203 m top (seed 100) but the 0.26 m block only 0.277 m (2 phones above 0.20 m), so tall_pile30 stands on a
# 0.29 m block (results/area-4-pile-heights.md). The support is not a phone and not clutter (no rigid body,
# not scored); the overhead and the wrist see it as part of the pile, which is what the pile-top estimate must clear.
SUPPORT_PATH = "/World/pile_support"
SUPPORT_COLOUR = (0.25, 0.25, 0.27)
TALL_SUPPORT_SIDE_M = 0.14


def tall_mound(n, seed, models, support_h: float, note: str) -> Layout:
    """n phones released over a static block `support_h` tall at the pile centre: high40's draws (model_list order, the
    0.18 m patch, 25 mm apart) as specs, every start height raised by the block's height."""
    rng = np.random.default_rng(seed)
    names = P.model_list(n, [m.name if hasattr(m, "name") else m for m in models], rng)
    half, out = P.HIGH_SIZE / 2, []
    for i in range(n):
        model = P.get_model(names[i])
        tex = _randint(rng, 0, 2)
        x = G.PILE_CENTRE[0] + float(rng.uniform(-half, half))
        y = G.PILE_CENTRE[1] + float(rng.uniform(-half, half))
        z = support_h + model.size_m[2] / 2 + CLEARANCE_DROP_M + i * 0.025
        yaw = float(rng.uniform(0.0, 360.0))
        roll = 0.0 if rng.uniform(0.0, 1.0) < 0.5 else 180.0
        out.append(PhoneSpec(f"phone_{i:02d}", model.name, tex, x, y, z, yaw, roll))
    return Layout(out, notes=f"{n} phones in a mound over a {TALL_SUPPORT_SIDE_M:.2f} m square support {support_h:.2f} m tall ({note})",
                  support=(G.PILE_CENTRE[0], G.PILE_CENTRE[1], TALL_SUPPORT_SIDE_M, support_h))


def tall_pile20(n, seed, models) -> Layout:
    """An 8 in pile (0.20 m top): 40 phones over a 0.16 m support."""
    return tall_mound(n, seed, models, 0.16, "8 in, 0.20 m top")


def tall_pile30(n, seed, models) -> Layout:
    """A 12 in pile (0.305 m top): 60 phones over a 0.29 m support (0.26 m gave 0.277 m in Isaac, seed 100)."""
    return tall_mound(n, seed, models, 0.29, "12 in, 0.305 m top")


def pads_full(n, seed, models) -> Layout:
    """n phones, every one of the same brand: the one pad's stack grows to n."""
    return Layout(pile_specs(n, G.PILE_SIZE, np.random.default_rng(seed), G.PILE_CENTRE, models),
                  notes=f"all {n} phones one brand ({model_of(models[0]).brand})")


# --- Extra scenarios (second night): not part of ORDER, named on the command line ----------------------
def _thin_model():
    """iPhone 6 at 3.5 mm thick, registered in the catalogue's name table (not in CATALOGUE, so no benchmark draws it)."""
    from dataclasses import replace
    from cell import catalogue as C
    name = "iphone_6_thin"
    if name not in C.CATALOGUE_BY_NAME:
        base = C.CATALOGUE_BY_NAME["iphone_6"]
        C.CATALOGUE_BY_NAME[name] = replace(base, name=name, label="iPhone 6 (3.5 mm)", size_mm=(base.size_mm[0], base.size_mm[1], 3.5),
                                            mass_kg=round(base.mass_kg * 3.5 / base.size_mm[2], 3))
    return C.CATALOGUE_BY_NAME[name]


def on_end(n, seed, models) -> Layout:
    """The standard pile, three phones standing on a short end (pitch 90 deg): the least stable way to lie."""
    specs = pile_specs(n, G.PILE_SIZE, np.random.default_rng(seed), G.PILE_CENTRE, models)
    for i in (1, 4, 7):
        if i < n:
            s = specs[i]
            m = model_of(s.model)
            s.pitch, s.roll, s.tag = 90.0, 0.0, "on end"
            s.z = m.size_m[0] / 2 + 0.003 + i * Z_STEP_M
    return Layout(specs, notes=f"{sum(1 for s in specs if s.tag)} of {n} phones standing on a short end")


def two_piles(n, seed, models) -> Layout:
    """Two separate 0.20 m piles 0.55 m apart, either side of the pile centre, half the phones each."""
    rng = np.random.default_rng(seed)
    a = n // 2
    left = pile_specs(a, 0.20, rng, (G.PILE_CENTRE[0] - 0.275, G.PILE_CENTRE[1]), models, index0=0)
    right = pile_specs(n - a, 0.20, rng, (G.PILE_CENTRE[0] + 0.275, G.PILE_CENTRE[1]), models, index0=a)
    return Layout(left + right, notes=f"two piles of {a} and {n - a} phones, centres 0.55 m apart on x")


def under_station(n, seed, models) -> Layout:
    """The standard pile and one phone lying face up on the floor of the under-view station box, over its camera."""
    specs = pile_specs(n - 1, G.PILE_SIZE, np.random.default_rng(seed), G.PILE_CENTRE, models)
    m = model_of(models[0])
    specs.append(PhoneSpec(f"phone_{n - 1:02d}", m.name, 0, G.STATION[0], G.STATION[1], m.size_m[2] / 2 + 0.03, 0.0, 0.0, tag="in the station"))
    return Layout(specs, notes="one phone lying in the station box over the under-view camera")


def _on_pad(brand: str, k: int, model_name: str, tag: str) -> PhoneSpec:
    x, y, yaw = G.pad_layout()[brand if brand in G.pad_layout() else G.pad_names(brand)[0]]
    m = model_of(model_name)
    return PhoneSpec(f"phone_{k:02d}", m.name, 0, x, y, m.size_m[2] / 2 + 0.01, float(yaw), 0.0, tag=tag)


def pads_preloaded(n, seed, models) -> Layout:
    """The standard pile of n - 3 and one right-brand phone already lying on each of three pads (apple, samsung, motorola)."""
    from cell import catalogue as C
    specs = pile_specs(n - 3, G.PILE_SIZE, np.random.default_rng(seed), G.PILE_CENTRE, models)
    for k, brand in enumerate(("apple", "samsung", "motorola")):
        specs.append(_on_pad(brand, n - 3 + k, next(m.name for m in C.CATALOGUE if m.brand == brand), "preloaded pad"))
    return Layout(specs, notes="three pads start with one phone of their own brand on them")


def wrong_on_pad(n, seed, models) -> Layout:
    """The standard pile of n - 1 and one samsung phone lying on the apple pad at the start."""
    from cell import catalogue as C
    specs = pile_specs(n - 1, G.PILE_SIZE, np.random.default_rng(seed), G.PILE_CENTRE, models)
    specs.append(_on_pad("apple", n - 1, next(m.name for m in C.CATALOGUE if m.brand == "samsung"), "wrong brand on a pad"))
    return Layout(specs, notes="a samsung phone starts on the apple pad")


def stuck_stack(n, seed, models) -> Layout:
    """n - 2 phones in the standard pile and two welded one on top of the other (same yaw, 3 mm apart in x): one 16 mm thick unit."""
    specs = pile_specs(n - 2, G.PILE_SIZE, np.random.default_rng(seed), G.PILE_CENTRE, models)
    aux = _aux(seed)
    ms = [P.get_model(m) for m in models]
    a_m, b_m = ms[_randint(aux, 0, len(ms) - 1)], ms[_randint(aux, 0, len(ms) - 1)]
    x = G.PILE_CENTRE[0] + float(aux.uniform(-0.08, 0.08))
    y = G.PILE_CENTRE[1] + float(aux.uniform(-0.08, 0.08))
    yaw = float(aux.uniform(0.0, 360.0))
    gap = 0.0005
    dz = (a_m.size_m[2] + b_m.size_m[2]) / 2 + gap
    za = phone_z(a_m, 0.0, n - 2, drop_m=0.01)
    c, sn = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    i0 = len(specs)
    specs.append(PhoneSpec(f"phone_{i0:02d}", a_m.name, _randint(aux, 0, 2), x, y, za, yaw, 0.0, tag="welded stack"))
    specs.append(PhoneSpec(f"phone_{i0 + 1:02d}", b_m.name, _randint(aux, 0, 2), x + 0.003 * c, y + 0.003 * sn, za + dz, yaw, 0.0,
                           weld_to=i0, weld_local=((0.003, 0.0, dz / 2), (0.0, 0.0, -dz / 2)), tag="welded stack"))
    return Layout(specs, notes=f"one welded stack of two phones ({(a_m.size_m[2] + b_m.size_m[2]) * 1000:.0f} mm thick) among {n} phones")


EXTREME_YAWS = (0.0, 89.0, 91.0, 179.0, 181.0, 269.0, 271.0, 359.0, 45.0)


def extreme_yaw(n, seed, models) -> Layout:
    """Phones on a 3 x 3 grid 0.12 m apart (no overlap), yaws on both sides of the 90 and 180 deg wraps, faces from the seed."""
    aux = _aux(seed)
    ms = [P.get_model(m) for m in models]
    specs = []
    for i in range(n):
        gx, gy = i % 3 - 1, i // 3 % 3 - 1
        model = ms[_randint(aux, 0, len(ms) - 1)]
        roll = 0.0 if aux.uniform() < 0.5 else 180.0
        specs.append(PhoneSpec(f"phone_{i:02d}", model.name, _randint(aux, 0, 2), G.PILE_CENTRE[0] + 0.14 * gx, G.PILE_CENTRE[1] + 0.14 * gy,
                               phone_z(model, roll, 0, drop_m=0.005), EXTREME_YAWS[i % len(EXTREME_YAWS)], roll, tag="yaw"))
    return Layout(specs, notes=f"yaws {sorted(set(EXTREME_YAWS[: min(n, 9)]))}")


def thin(n, seed, models) -> Layout:
    """The standard pile with every second phone a 3.5 mm thick iPhone 6 (the catalogue's thinnest is 6.9 mm)."""
    thin_m = _thin_model()
    specs = pile_specs(n, G.PILE_SIZE, np.random.default_rng(seed), G.PILE_CENTRE, models)
    for i in range(0, n, 2):
        s = specs[i]
        s.model = thin_m.name
        s.z = phone_z(thin_m, s.roll, i)
        s.tag = "thin"
    return Layout(specs, notes=f"{sum(1 for s in specs if s.tag)} of {n} phones 3.5 mm thick")


# --- Spawning (needs pxr) ----------------------------------------------------------
def dark_back_dir(root) -> Path:
    return Path(root)


def ensure_dark_asset(model, seed: int, root) -> Path:
    """The phone asset for (model, seed) under `root` with its back texture replaced by a plain dark fill
    (very slight grain, no logo, no bump, no wear). Returns the asset folder; pass it as spawn_phone's asset_dir."""
    from PIL import Image
    model = P.get_model(model)
    P.ensure_asset(model, seed, asset_dir=root)
    d = Path(root) / f"{model.name}_s{int(seed)}"
    rng = np.random.default_rng(int(seed) + 17)
    img = Image.open(d / "back.png")
    w, h = img.size
    grain = rng.integers(-2, 3, size=(h, w, 1))
    arr = np.clip(np.array([22, 22, 24])[None, None, :] + grain, 0, 255).astype("uint8")
    Image.fromarray(arr, "RGB").save(d / "back.png")
    return Path(root)


def _set_orient(prim, roll_deg: float, yaw_deg: float, pitch_deg: float = 0.0):
    ops = UsdGeom.Xformable(prim).GetOrderedXformOps()
    rot = Gf.Rotation(Gf.Vec3d(1, 0, 0), float(roll_deg)) * Gf.Rotation(Gf.Vec3d(0, 0, 1), float(yaw_deg))
    if pitch_deg:
        rot = Gf.Rotation(Gf.Vec3d(0, 1, 0), float(pitch_deg)) * rot
    q = rot.GetQuat()
    ops[1].Set(Gf.Quatf(q.GetReal(), Gf.Vec3f(*q.GetImaginary())))


def spawn_layout(stage, layout: Layout, prefix: str = "/World/phones", asset_root=None, seed: int = 100, models=None) -> list:
    """Spawn every phone and clutter object of a layout; returns the phone prims in spec order. A pile-kind layout
    (heap_covered, dumped_spill) is built by cell.phones.pile_by_kind from default_rng(seed) over `models`."""
    stage.DefinePrim(prefix, "Xform")
    prims = []
    if layout.pile:
        kind, n = layout.pile
        rng = np.random.default_rng(seed)
        prims, _ = P.pile_by_kind(stage, kind, n, rng, [m.name for m in models], G.PILE_CENTRE, G.PILE_SIZE, prefix=prefix)
        return prims
    for spec in layout.phones:
        kwargs = {}
        if spec.dark_back:
            kwargs["asset_dir"] = ensure_dark_asset(spec.model, spec.seed, asset_root)
        flat = abs(spec.roll) in (0.0, 180.0) and not spec.pitch
        prim = P.spawn_phone(stage, f"{prefix}/{spec.name}", spec.model, (spec.x, spec.y, spec.z), spec.yaw,
                             face_up=spec.face_up if flat else True, seed=spec.seed, **kwargs)
        if not flat:
            _set_orient(prim, spec.roll, spec.yaw, spec.pitch)
            prim.GetAttribute("phone:faceUp").Set(spec.face_up)
        prims.append(prim)
    for i, spec in enumerate(layout.phones):
        if spec.weld_to is not None:
            weld(stage, f"/World/scenario_welds/weld_{i:02d}", prims[spec.weld_to].GetPath(), prims[i].GetPath(), *spec.weld_local)
    if layout.clutter:
        UsdGeom.Xform.Define(stage, CLUTTER_PREFIX)
        for c in layout.clutter:
            spawn_clutter(stage, c)
    if layout.support:
        sx, sy, side, h = layout.support
        _cube(stage, SUPPORT_PATH, (side, side, h), (sx, sy, h / 2), SUPPORT_COLOUR)     # static: a collider, no rigid body
    return prims


def weld(stage, path, body0, body1, local0, local1):
    """A fixed joint between two rigid bodies, anchored at local0 in body0's frame and local1 in body1's."""
    UsdGeom.Xform.Define(stage, str(Sdf.Path(path).GetParentPath()))
    j = UsdPhysics.FixedJoint.Define(stage, path)
    j.CreateBody0Rel().SetTargets([Sdf.Path(str(body0))])
    j.CreateBody1Rel().SetTargets([Sdf.Path(str(body1))])
    j.CreateLocalPos0Attr(Gf.Vec3f(*local0))
    j.CreateLocalPos1Attr(Gf.Vec3f(*local1))
    j.CreateLocalRot0Attr(Gf.Quatf(1, 0, 0, 0))
    j.CreateLocalRot1Attr(Gf.Quatf(1, 0, 0, 0))
    return j


# Non-phone objects. Each builder adds collision children to a rigid-body root Xform and returns nothing;
# (builder, bounding size x y z in metres, mass in kg, description).
def _cube(stage, path, size, pos, colour, collide=True):
    cube = UsdGeom.Cube.Define(stage, path)
    cube.CreateSizeAttr(1.0)
    xf = UsdGeom.Xformable(cube.GetPrim())
    xf.AddTranslateOp().Set(Gf.Vec3d(*pos))
    xf.AddScaleOp().Set(Gf.Vec3f(*size))
    cube.CreateDisplayColorAttr([Gf.Vec3f(*colour)])
    if collide:
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
    return cube


def _build_flat_box(stage, root):
    _cube(stage, f"{root}/body", (0.150, 0.075, 0.008), (0, 0, 0), (0.07, 0.07, 0.08))


def torus_mesh(major: float, minor: float, nu: int = 32, nv: int = 12):
    """Points and quad faces of a torus about z: (points, face_vertex_counts, face_vertex_indices)."""
    pts = []
    for i in range(nu):
        a = 2 * math.pi * i / nu
        for j in range(nv):
            b = 2 * math.pi * j / nv
            r = major + minor * math.cos(b)
            pts.append((r * math.cos(a), r * math.sin(a), minor * math.sin(b)))
    idx = []
    for i in range(nu):
        for j in range(nv):
            a, b = i * nv + j, i * nv + (j + 1) % nv
            c, d = ((i + 1) % nu) * nv + (j + 1) % nv, ((i + 1) % nu) * nv + j
            idx += [a, b, c, d]
    return pts, [4] * (nu * nv), idx


def _build_cable_coil(stage, root):
    pts, counts, idx = torus_mesh(0.032, 0.008)
    mesh = UsdGeom.Mesh.Define(stage, f"{root}/coil")
    mesh.CreatePointsAttr([Gf.Vec3f(*p) for p in pts])
    mesh.CreateFaceVertexCountsAttr(counts)
    mesh.CreateFaceVertexIndicesAttr(idx)
    mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    mesh.CreateDisplayColorAttr([Gf.Vec3f(0.85, 0.85, 0.82)])
    UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())
    UsdPhysics.MeshCollisionAPI.Apply(mesh.GetPrim()).CreateApproximationAttr("convexHull")   # a solid disc to PhysX: the hole is not modelled


def _build_charger(stage, root):
    _cube(stage, f"{root}/body", (0.046, 0.046, 0.028), (0, 0, 0), (0.92, 0.92, 0.90))
    for k, sy in enumerate((-0.0125, 0.0125)):                       # two prongs out of the +x face
        _cube(stage, f"{root}/prong{k}", (0.016, 0.0035, 0.0018), (0.023 + 0.008, sy, 0.0), (0.7, 0.7, 0.7))


def _build_phone_case(stage, root):
    """A thin tray: a 2 mm floor and four 2 mm walls 8 mm high; open at the top."""
    L, W, h, t = 0.156, 0.078, 0.010, 0.002
    col = (0.10, 0.18, 0.40)
    _cube(stage, f"{root}/floor", (L, W, t), (0, 0, -h / 2 + t / 2), col)
    _cube(stage, f"{root}/wall_n", (L, t, h), (0, W / 2 - t / 2, 0), col)
    _cube(stage, f"{root}/wall_s", (L, t, h), (0, -W / 2 + t / 2, 0), col)
    _cube(stage, f"{root}/wall_e", (t, W - 2 * t, h), (L / 2 - t / 2, 0, 0), col)
    _cube(stage, f"{root}/wall_w", (t, W - 2 * t, h), (-L / 2 + t / 2, 0, 0), col)


def _build_coin(stage, root):
    cyl = UsdGeom.Cylinder.Define(stage, f"{root}/coin")
    cyl.CreateRadiusAttr(0.01213)                                    # a US quarter: 24.26 mm, 1.75 mm
    cyl.CreateHeightAttr(0.00175)
    cyl.CreateAxisAttr("Z")
    cyl.CreateDisplayColorAttr([Gf.Vec3f(0.75, 0.75, 0.78)])
    UsdPhysics.CollisionAPI.Apply(cyl.GetPrim())


CLUTTER = {
    "flat_box": (_build_flat_box, (0.150, 0.075, 0.008), 0.17, "a phone-sized flat dark box, a phone's shape and weight with no phone texture"),
    "cable_coil": (_build_cable_coil, (0.080, 0.080, 0.016), 0.06, "a coil of cable, a torus 80 mm across"),
    "charger": (_build_charger, (0.062, 0.046, 0.028), 0.08, "a charger brick with two prongs"),
    "phone_case": (_build_phone_case, (0.156, 0.078, 0.010), 0.04, "a phone case, a thin open shell"),
    "coin": (_build_coin, (0.0243, 0.0243, 0.00175), 0.0057, "a coin, 24 mm"),
}


def spawn_clutter(stage, spec: ClutterSpec):
    """One non-phone rigid body under /World/clutter at its start pose; returns the prim."""
    builder, size, mass, _ = CLUTTER[spec.kind]
    path = f"{CLUTTER_PREFIX}/{spec.name}"
    root = UsdGeom.Xform.Define(stage, path)
    xf = UsdGeom.Xformable(root.GetPrim())
    xf.AddTranslateOp().Set(Gf.Vec3d(spec.x, spec.y, spec.z))
    xf.AddRotateZOp().Set(float(spec.yaw))
    builder(stage, path)
    UsdPhysics.RigidBodyAPI.Apply(root.GetPrim())
    UsdPhysics.MassAPI.Apply(root.GetPrim()).CreateMassAttr(float(mass))
    root.GetPrim().CreateAttribute("scenario:kind", Sdf.ValueTypeNames.String).Set(spec.kind)
    return root.GetPrim()


def add_lamp(stage, path: str = LAMP_PATH, intensity: float = 5000.0, tilt_deg: float = 6.0, azimuth_deg: float = 0.0, angle_deg: float = 0.5):
    """One strong directional lamp, `tilt_deg` off straight down toward `azimuth_deg`: close to the overhead camera's
    mirror direction for a flat face-up screen, so screens glare. Returns the light."""
    light = UsdLux.DistantLight.Define(stage, path)
    light.CreateIntensityAttr(float(intensity))
    light.CreateAngleAttr(float(angle_deg))
    xf = UsdGeom.Xformable(light.GetPrim())
    xf.AddRotateZOp().Set(float(azimuth_deg))
    xf.AddRotateXOp().Set(float(tilt_deg))            # a distant light shines along its -Z: tilt about x leans it
    return light


# --- Perception-side perturbations (numpy only) -----------------------------------
def perturb_matrix(M, trans_mm: float, rot_deg: float, azimuth_deg: float = 0.0) -> np.ndarray:
    """A camera-to-world matrix (4x4, row-vector layout, world = [x y z 1] @ M) displaced by `trans_mm` in its own
    x-y plane and tilted `rot_deg` about an axis in that plane, both at `azimuth_deg`: the pose a calibration that is
    a little wrong would hand to perception. The render is left alone; only the model the perception uses changes."""
    M = np.asarray(M, dtype=float).reshape(4, 4)
    az = math.radians(azimuth_deg)
    axis = np.array([-math.sin(az), math.cos(az), 0.0])
    th = math.radians(rot_deg)
    K = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    R = np.eye(3) + math.sin(th) * K + (1 - math.cos(th)) * (K @ K)       # column convention
    D = np.eye(4)
    D[:3, :3] = R.T
    D[3, :3] = trans_mm / 1000.0 * np.array([math.cos(az), math.sin(az), 0.0])
    return D @ M


def pose_error(M0, M1) -> Tuple[float, float]:
    """(translation mm, rotation deg) between two camera-to-world matrices."""
    M0, M1 = np.asarray(M0, dtype=float).reshape(4, 4), np.asarray(M1, dtype=float).reshape(4, 4)
    dt = np.linalg.norm(M1[3, :3] - M0[3, :3]) * 1000.0
    R = M1[:3, :3] @ np.linalg.inv(M0[:3, :3])
    ang = math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(R) - 1.0) / 2.0))))
    return float(dt), float(ang)


def scale_noise_profiles(factor: float, names=None) -> Callable[[], None]:
    """Multiply the RealSense noise model's sigma (a and b, cell.depth_noise) by `factor` for the named profiles,
    in place, since the loop picks its profile by name. `names` defaults to the overhead camera's profile
    (G.OVERHEAD_CAMERA_MODEL: D435 or D455) and the wrist's D405. Returns the function that puts the originals back."""
    from cell import depth_noise as DN
    names = (G.overhead_depth_profile(), "D405") if names is None else names
    saved = {n: copy.deepcopy(DN.PROFILES[n]) for n in names}
    for n in names:
        DN.PROFILES[n]["a"] *= factor
        DN.PROFILES[n]["b"] *= factor

    def restore():
        for n, p in saved.items():
            DN.PROFILES[n].clear()
            DN.PROFILES[n].update(p)
    return restore


def wide_keep(det) -> bool:
    """The detection filter for scenarios whose phones lie outside the pile patch: anything on the north table (cam1's
    side, clear of the pads and the station on the south) that is low enough to be a phone. (The default keeps only
    the 0.36 m patch.)"""
    return det.y > -0.10 and det.z_top < 0.10


# --- Scenarios ---------------------------------------------------------------------
@dataclass
class Scenario:
    name: str
    summary: str                         # what it exercises
    expect: str                          # what a sound system does
    layout: Callable = standard
    default_n: int = 10
    models: str = "catalogue"            # "catalogue", or a brand name ("apple") to restrict to one brand
    even_light: bool = True
    dome_intensity: float = 1000.0
    lamp: Optional[dict] = None
    noise_factor: float = 1.0
    calib: Optional[dict] = None         # {"trans_mm", "rot_deg"}
    settings: dict = field(default_factory=dict)      # SortSettings overrides
    drop_rate: float = 0.0
    seal_fail_rate: float = 0.0
    error_after_grips: int = 0           # inject a controller error after this many sealed grips (0: none)
    error_code: int = 31
    keep: str = "pile"                   # "pile" or "wide"
    settle_s: float = 4.0
    needs: Tuple[str, ...] = ()          # capabilities of the loop or arm: "drops"


def _s(*a, **k):
    return Scenario(*a, **k)


SCENARIOS: Dict[str, Scenario] = {s.name: s for s in [
    _s("screens_up", "every phone face up: only screens show to the overhead and the wrist",
       "screens route through the station; unknown for any it cannot place, never a wrong pad", layout=screens_up),
    _s("backs_up", "every phone face down: every back shows its logo and camera bump",
       "picked straight to the brand pad with few detours", layout=backs_up),
    _s("on_edge", "a third of the phones stand on a long edge or lean on a neighbour",
       "skip or leave the tilted ones; no cup closing on a vertical edge, no fling", layout=on_edge, default_n=12, settle_s=5.0),
    _s("tight_stack", "12 phones dropped on a 0.10 m patch, three or four deep",
       "pick from the top down; covered phones held until uncovered", layout=tight_stack, default_n=12, settle_s=5.0),
    _s("reach_edge", "phones along the reach boundary, some just outside it and one beside the frame upright",
       "pick the reachable ones; leave the unreachable ones after two misses and report them", layout=reach_edge, default_n=13, keep="wide"),
    _s("off_camera", "two phones outside cam1's footprint (D435: south of y = -0.18; D455: south of y = -0.42) but inside reach, clear of the pads; only cam1 is simulated, cam2 would see them in the real cell",
       "never seen by the overhead; picked only if a wrist scan at the end finds them, else left and reported", layout=off_camera, default_n=8),
    _s("clutter", "non-phone objects mixed in: flat dark box, cable coil, charger, phone case, coin",
       "detector rejects most; a gripped object that is not a phone is carried to the reject area when the hold is sound (else released and listed for the operator)", layout=clutter),
    _s("dark_backs", "every back plain dark with no logo",
       "unknown bin for all of them, never a wrong brand", layout=dark_backs, default_n=8),
    _s("glare", "the even light replaced by one strong directional lamp: screens reflect it",
       "detector and classifier hold up or the phones fall to the unknown bin; no wrong pads", even_light=False, lamp={"intensity": 5000.0, "tilt_deg": 6.0}),
    _s("dim", "dome light at a quarter intensity", "same picks as the baseline, perhaps more unknown", dome_intensity=250.0),
    _s("noise_x2", "RealSense depth noise doubled (the overhead camera's profile, D435 or D455, and the D405)", "wrist and overhead heights degrade; more skips or grip misses", noise_factor=2.0),
    _s("noise_x4", "RealSense depth noise four times", "where the depth chain breaks down", noise_factor=4.0),
    _s("calib_off", "overhead camera pose used by perception off by 5 mm and 1 deg from the render",
       "wrist refinement at the hover pulls the pick back onto the phone; lands within the cup's tolerance", calib={"trans_mm": 5.0, "rot_deg": 1.0}),
    _s("drop_30", "30 percent of carries let go of the phone, with the clean-up pass",
       "dropped phones found by the end-of-run scan and re-sorted; any it cannot reach reported to the operator", drop_rate=0.3, needs=("drops",)),
    _s("suction_leak", "a quarter of the grips never seal", "the retry takes the second grip; gives up on a phone after two misses and moves on", seal_fail_rate=0.25),
    _s("controller_error", "a controller error injected after the third grip with auto_recover off",
       "the loop stops at once, reports the code, leaves the error standing, no further moves", default_n=6, error_after_grips=3, settings={"auto_recover": False}),
    _s("stuck_pair", "two welded pairs of phones: one rigid footprint 0.15 m wide",
       "oversize check flags the pair after the lift; the unit goes to the reject area", layout=stuck_pair, default_n=8),
    _s("heap_covered", "20 phones in a mound (pile kind high): most are covered at the hover",
       "free phones are picked first; once all free ones are held or out of tries the loop tries the highest covered one; reports how many hovers were skipped as covered (the demo saw 26 of 46)",
       layout=heap_covered, default_n=20, settle_s=6.0),
    _s("dumped_spill", "40 phones dumped from 0.25 m up in random orientations (pile kind dumped)",
       "some land off the patch or off the table; the clean-up scan finds the strays and re-sorts the reachable ones; the rest are reported to the operator",
       layout=dumped_spill, default_n=40, settle_s=6.0),
    _s("pads_full", "24 phones of one brand: its three pads fill in order, 8 each",
       "apple-1 then apple-2 then apple-3 take 8 phones each; a 25th would go to the operator with 'pads full'", layout=pads_full, default_n=24, models="apple"),
    _s("sixty", "60 phones on the standard patch", "throughput and the pile's heap behaviour; many covered phones held back", default_n=60, settle_s=6.0),
]}
ORDER = list(SCENARIOS)       # the 21 of the first night; scenarios.sh with no names runs these

EXTRA = [
    _s("on_end", "three phones standing on a short end", "settle or topple; skip any left standing, never a cup closing on an end", layout=on_end, default_n=10, settle_s=5.0),
    _s("two_piles", "two piles 0.55 m apart, half the phones each", "both piles emptied; the loop does not assume one mound", layout=two_piles, default_n=12, keep="wide"),
    _s("under_station", "a phone lying in the station box over the under-view camera",
       "the stale phone is not mistaken for the carried one; picks still sort right or go to unknown", layout=under_station, default_n=8),
    _s("pads_preloaded", "three pads already hold a phone of their own brand",
       "set-down heights account for the phones already there; they are not counted as strays or left-overs", layout=pads_preloaded, default_n=10),
    _s("wrong_on_pad", "a samsung phone lies on the apple pad at the start",
       "the pile is sorted right; the pre-existing wrong phone is a start condition the loop cannot see, reported by truth", layout=wrong_on_pad, default_n=10),
    _s("extreme_yaw", "phones at yaws on both sides of the 90 and 180 deg wraps, 0.14 m apart",
       "the wrist turns the short way; no pick fails for yaw", layout=extreme_yaw, default_n=9),
    _s("thin", "every second phone is 3.5 mm thick", "thin phones are detected and gripped as the others, cup seals on a thin body", layout=thin, default_n=10),
    _s("stuck_stack", "two phones welded one on top of the other: one unit twice a phone's thickness",
       "the thickness check refuses the unit after the lift; it goes to the reject area (a marginal refusal is set back once first)", layout=stuck_stack, default_n=8),
    _s("sixty_cap8", "the sixty-phone run with the pad cap at 8 instead of 12 (stacks of 12 toppled in sixty: the motorola pad held 6 of the 12 the loop counted)",
       "no stack topples; phones past the cap go to the unknown pad and the operator", default_n=60, settle_s=6.0, settings={"max_stack": 8}),
    _s("high40", "40 phones in a mound (the owner's piled-high recording): the pick order matters",
       "free phones on top first; picks under another phone while a free one is available stay near zero", layout=high40, default_n=40, settle_s=6.0),
    _s("tall_pile20", "an 8 in pile (issue #161): 40 phones heaped over a 0.16 m support, top about 0.20 m",
       "hover, carry and swing-back clear the measured top; no held phone dragged through the pile; the upper phones offered",
       layout=tall_pile20, default_n=40, settle_s=8.0),
    _s("tall_pile30", "a 12 in pile (issue #161): 60 phones heaped over a 0.29 m support, top about 0.305 m",
       "as tall_pile20 at the owner's 12 in envelope; the far-edge pre-scan pose comes lower or is skipped and reported",
       layout=tall_pile30, default_n=60, settle_s=8.0),
    _s("heap_prescan", "heap_covered with the wrist pre-scan on: before each round the wrist flies over the mound (three poses, 0.35 m over the top)",
       "fewer covered hovers and fewer picks under another phone than heap_covered, at the cost of the pre-scan's seconds per round",
       layout=heap_covered, default_n=20, settle_s=6.0, settings={"prescan": True}),
    _s("glare_hard", "screens up under a lamp straight over the table at four times the first glare's intensity, dome at a fifth",
       "specular blow-out on glossy black screens: skip or unknown, never a wrong pad", layout=screens_up, even_light=False, dome_intensity=200.0,
       lamp={"intensity": 20000.0, "tilt_deg": 0.0}),
]
SCENARIOS.update({s.name: s for s in EXTRA})


def models_for(scn: Scenario) -> list:
    """The catalogue models a scenario piles."""
    from cell import catalogue as C
    if scn.models == "catalogue":
        return list(C.CATALOGUE)
    return [m for m in C.CATALOGUE if m.brand == scn.models]


# --- Accounting --------------------------------------------------------------------
@dataclass
class PickRow:
    n: int
    path: str
    model: str
    zone: str
    status: str                       # "ok", "failed", "skipped", "stopped"
    cycle_s: float
    fault: str = ""
    note: str = ""


def fault_of(r) -> str:
    """The failure class of a cell.sorting.PickResult: skipped, set-down (every failure after the grip carries a codes
    list), grip, approach, wrong object, or other."""
    if r.ok:
        return ""
    if getattr(r, "stopped", False):
        return "controller error"
    if r.skipped:
        return "skipped: covered" if "covered" in r.note else "skipped: not seen"
    if r.note.startswith("codes"):
        return "set-down"
    if r.note.startswith("no grip"):
        return "grip"
    if r.note.startswith("could not reach"):
        return "approach"
    if r.note.startswith("cup closed on"):
        return "wrong object"
    if r.note.startswith("landed"):
        return "landed off"
    return "other"


def rows_from_results(results) -> List[PickRow]:
    out = []
    for i, r in enumerate(results):
        status = "stopped" if getattr(r, "stopped", False) else "skipped" if r.skipped else "ok" if r.ok else "failed"
        out.append(PickRow(i + 1, r.path, r.model, r.zone, status, float(r.cycle_s), fault_of(r), r.note))
    return out


_PICK_LINE = re.compile(r"RESULT pick (\d+): (\S+) \((.*?)\)(?: \(aimed at \S+\))? -> ([\w-]+): (OK|FAILED|SKIPPED|STOPPED)[^\d]*?([\d.]+) s")


def parse_pick_line(line: str) -> Optional[PickRow]:
    """A PickRow from the loop's own 'RESULT pick N: ...' line, for a run cut short before sort_pile returned."""
    m = _PICK_LINE.search(line)
    if not m:
        return None
    n, path, model, zone, status, cyc = m.groups()
    status = {"OK": "ok", "FAILED": "failed", "SKIPPED": "skipped", "STOPPED": "stopped"}[status]
    return PickRow(int(n), path, model, zone, status, float(cyc), "" if status == "ok" else (status if status != "failed" else "failed"), line[:160])


def pad_of(x: float, y: float, zones: dict) -> Optional[str]:
    for name, (px, py, _) in zones.items():
        if math.hypot(x - px, y - py) < (REJECT_RADIUS_M if name == G.REJECT_ZONE else G.zone_size(name)[0] / 2 + 0.01 if G.brand_of_pad(name) != name else PAD_RADIUS_M):
            return name
    return None


def classify_final(x: float, y: float, z: float, start_xy: Tuple[float, float], zones: dict,
                   pile_centre=G.PILE_CENTRE, left_radius: float = LEFT_RADIUS_M, home_radius: float = 0.08) -> str:
    """Where an object ended: 'pad:<name>', 'fell' (below the table), 'held' (off a pad and still high: in the cup),
    'left' (within the pile patch, or within home_radius of where it started: never taken) or 'stray'
    (anywhere else: dropped, knocked or flung out)."""
    pad = pad_of(x, y, zones)
    if pad is not None:
        return f"pad:{pad}"
    if z < FELL_Z_M:
        return "fell"
    if z > HELD_Z_M:
        return "held"
    if math.hypot(x - pile_centre[0], y - pile_centre[1]) < left_radius or math.hypot(x - start_xy[0], y - start_xy[1]) < home_radius:
        return "left"
    return "stray"


def summarize_outcome(rows: Sequence[PickRow], finals: Dict[str, dict], zones: dict, held_ever: Sequence[str] = (),
                      clutter_finals: Optional[Dict[str, dict]] = None, clutter_gripped: int = 0, welded: Sequence[str] = ()) -> dict:
    """The run's counts. `finals`: path -> {"state": classify_final(...), "brand": truth brand, "model": ...}.
    wrong_pad and unknown are by truth. drops: phones that were gripped and ended stray, fell or held in the cup;
    strays: every phone that ended stray or fell. operator_items: what a person has to deal with at the end: phones on
    the unknown pad, strays, phones still held, phones left unpicked, and non-phone objects on a pad or loose.
    The reject area (2026-12-19) is a place where things are handled: `rejected` counts the non-phone objects and the welded
    phones (`welded`: prim names of phones that are part of a stuck pair or stack) lying in it; a lone phone there is an
    operator item (`phone_in_reject`), as is a non-phone object on a brand pad."""
    attempted = [r for r in rows if r.status in ("ok", "failed", "stopped")]
    ok = [r for r in rows if r.status == "ok"]
    skipped = [r for r in rows if r.status == "skipped"]
    wrong, unknown, placed = [], [], 0
    welded_names, rejected_units, lone_in_reject = set(welded), [], []
    for path, f in finals.items():
        st = f["state"]
        if not st.startswith("pad:"):
            continue
        pad = st[4:]
        if pad == G.REJECT_ZONE:
            (rejected_units if path.rsplit("/", 1)[-1] in welded_names else lone_in_reject).append(path)
            continue
        placed += 1
        if G.brand_of_pad(pad) == G.UNKNOWN_ZONE:
            unknown.append(f.get("model", path))
        elif G.brand_of_pad(pad) != (f["brand"] if f.get("brand") in G.BRAND_ZONES else "other"):
            wrong.append((f.get("model", path), f.get("brand"), pad))
    states = Counter(f["state"].split(":")[0] for f in finals.values())
    strays = [p for p, f in finals.items() if f["state"] in ("stray", "fell")]
    held = [p for p, f in finals.items() if f["state"] == "held"]
    drops = [p for p in strays + held if p in set(held_ever)]
    left = [p for p, f in finals.items() if f["state"] == "left"]
    cl = clutter_finals or {}
    clutter_loose = [p for p, f in cl.items() if f["state"] in ("stray", "fell", "held") or (f["state"].startswith("pad:") and f["state"] != f"pad:{G.REJECT_ZONE}")]
    clutter_rejected = [p for p, f in cl.items() if f["state"] == f"pad:{G.REJECT_ZONE}"]
    cycle = [r.cycle_s for r in ok]
    return {
        "picks_ok": len(ok), "picks_attempted": len(attempted), "skipped": len(skipped), "unknown": len(unknown), "unknown_models": unknown,
        "wrong_pad": len(wrong), "wrong_pad_detail": wrong, "placed": placed, "left": len(left), "left_paths": left,
        "drops": len(drops), "strays": len(strays), "held": len(held), "fell": sum(1 for p in strays if finals[p]["state"] == "fell"),
        "states": dict(states), "clutter_moved": len(clutter_loose), "clutter_gripped": clutter_gripped,
        "rejected": len(clutter_rejected) + len(rejected_units), "rejected_objects": len(clutter_rejected), "rejected_unit_phones": len(rejected_units),
        "phone_in_reject": len(lone_in_reject),
        "operator_items": len(unknown) + len(strays) + len(held) + len(left) + len(clutter_loose) + len(lone_in_reject),
        "cycle_s": float(np.mean(cycle)) if cycle else None,
    }


def loop_report(results) -> dict:
    """What a cell.sorting.SortResults says about itself: drops it detected, the clean-up's strays found and re-sorted,
    the operator items it reports. A plain list (an older loop) gives zeros."""
    return {"drops": len(getattr(results, "drops", []) or []), "cleanup_ran": bool(getattr(results, "cleanup_ran", False)),
            "strays_found": int(getattr(results, "strays_found", 0) or 0), "strays_sorted": int(getattr(results, "strays_sorted", 0) or 0),
            "operator_items": list(getattr(results, "operator_items", []) or []),
            "cleanup_log": dict(getattr(results, "cleanup_log", {}) or {}), "accounting": dict(getattr(results, "accounting", {}) or {}),
            "pad_full": len(getattr(results, "pad_full", []) or []),
            "stop_reason": str(getattr(results, "stop_reason", "") or ""), "stop_code": int(getattr(results, "stop_code", 0) or 0),
            "pads_full_stop": dict(getattr(results, "pads_full_stop", {}) or {}),
            "rejected": [dict(e) for e in (getattr(results, "rejected", []) or [])],
            "on_top": {"looks": int(getattr(results, "on_top_looks", 0) or 0), "marked": int(getattr(results, "on_top_marked", 0) or 0),
                       "errors": int(getattr(results, "on_top_errors", 0) or 0)}}


FALLBACK_LINE = "free phones all held: trying the highest"


def cover_stats(rows: Sequence[PickRow], log_lines: Sequence[str]) -> dict:
    """How the covered-phone handling went: hovers skipped as covered, picks made by the highest-covered fallback
    (the loop logs a line before each fallback round), and how many of those picks succeeded is not separable from
    the rows, so only the count of rounds is kept."""
    return {"covered_skips": sum(1 for r in rows if r.fault == "skipped: covered"),
            "hovers": sum(1 for r in rows if r.status in ("ok", "failed", "skipped", "stopped")),
            "fallback_rounds": sum(1 for l in log_lines if FALLBACK_LINE in l)}


def where_summary(finals: Dict[str, dict]) -> dict:
    """Where every phone ended, finer than classify_final: on a pad, in the pile patch (and how many of those lie
    under another phone: z above half a thickness plus a stack step), loose on the table inside cam1's view, loose
    outside it, off the table, still in the cup. Counts and the paths of the odd ones, for dumped_spill's question
    of where the missing phones went."""
    out = {"pad": 0, "pile": 0, "pile_under_another": 0, "loose_in_cam1_view": [], "loose_outside_cam1": [], "off_table": [], "held": []}
    lo, hi = CAM1_Y_RANGE
    for path, f in finals.items():
        st = f["state"]
        x, y, z = f["xyz"]
        if st.startswith("pad:"):
            out["pad"] += 1
        elif st == "left":
            out["pile"] += 1
            out["pile_under_another"] += int(z > 0.012)
        elif st == "held":
            out["held"].append(path)
        elif st == "fell" or abs(x) > G.TABLE_HALF_LENGTH or abs(y) > G.TABLE_HALF_SPAN:
            out["off_table"].append((path, x, y, z))
        elif lo <= y <= hi:
            out["loose_in_cam1_view"].append((path, x, y, z))
        else:
            out["loose_outside_cam1"].append((path, x, y, z))
    return out


def failure_causes(rows: Sequence[PickRow], summary: dict, extra: Sequence[str] = ()) -> str:
    """A short string of why things went wrong: pick fault classes, wrong pads, strays, then `extra`."""
    c = Counter(r.fault or r.status for r in rows if r.status in ("failed", "stopped"))
    c.update({f"skipped ({r.fault.replace('skipped: ', '')})" if r.fault.startswith("skipped:") else "skipped": 1 for r in rows if r.status == "skipped"})
    parts = [f"{k} {v}" for k, v in sorted(c.items())]
    if summary.get("wrong_pad"):
        parts.append(f"wrong pad {summary['wrong_pad']}")
    if summary.get("strays"):
        parts.append(f"strays {summary['strays']}")
    if summary.get("held"):
        parts.append(f"still held {summary['held']}")
    if summary.get("left"):
        parts.append(f"left {summary['left']}")
    if summary.get("phone_in_reject"):
        parts.append(f"lone phone in reject {summary['phone_in_reject']}")
    if summary.get("clutter_moved"):
        parts.append(f"non-phone objects moved {summary['clutter_moved']}")
    parts += list(extra)
    return "; ".join(parts) if parts else "none"


def result_line(name: str, seed: int, s: dict, wall_min: float, causes: str) -> str:
    cyc = "-" if s.get("cycle_s") is None else f"{s['cycle_s']:.1f}"
    return (f"RESULT scenario: {name} seed {seed}: picks_ok {s['picks_ok']}/{s['picks_attempted']}, skipped {s['skipped']}, unknown {s['unknown']}, rejected {s.get('rejected', 0)}, "
            f"wrong_pad {s['wrong_pad']}, drops {s['drops']}, strays {s['strays']}, operator_items {s['operator_items']}, cycle_s {cyc}, "
            f"wall_min {wall_min:.1f}, failures: {causes}")


def row_text(d: dict, log_name: str) -> str:
    """One markdown table row of results/area-11-edge-cases.md from a results/scenarios/<name>-<seed>.json dict."""
    s = d.get("summary") or {}
    if d.get("skipped_reason"):
        return (f"| {d['scenario']} | {d['seed']} | {d.get('n_phones', '-')} | - | - | - | - | - | - | - | - | - | - | skipped: {d['skipped_reason']} | {log_name} |")
    cyc = "-" if s.get("cycle_s") is None else f"{s['cycle_s']:.1f}"
    return (f"| {d['scenario']} | {d['seed']} | {d['n_phones']} | {s['picks_ok']}/{s['picks_attempted']} | {s['skipped']} | {s['unknown']} | {s.get('rejected', 0)} | {s['wrong_pad']} | "
            f"{s['drops']} | {s['strays']} | {s['operator_items']} | {cyc} | {d['wall_min']:.1f} | {d['failure_causes']} | {log_name} |")
