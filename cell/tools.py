"""End-effector models for the sorting cell: the UFACTORY tools as ``ToolSpec`` records,
plus the pure-geometry helpers the sim and the sorting loop share (PLAN-v2 area 8 step 5).

Four tools, by name in ``TOOLS``:

* ``cup30``: the single 30 mm cup on a 200 mm stalk that every run so far used (SimArm's
  default, unchanged: coaxial 40 N, shear 20 N, max grip distance 20 mm).
* ``vacuum5``: the xArm Vacuum Gripper, five cups on one pad with a built-in pump.
* ``fingers``: the xArm Gripper G2, two rigid jaws on prismatic joints.
* ``bio``: the BIO Gripper G2, two flexible fingers; the same jaw mechanism with wider,
  softer pads, less force and a compliance standing in for the fingers' flexibility.
* ``vacuum5_dp15``: the five-cup pad with the kit's DP-15 cups instead of DP-30 (a variant,
  not one of the four; see the overhang arithmetic below).

Published figures and where they come from (read 2026-12-18):

* xArm Vacuum Gripper: 122.5 x 91.6 x 75 mm, 610 g (620 g on the web page), max negative
  pressure -55 kPa (the manual says "78 %" vacuum, which is -79 kPa of 101; the web page's
  -55 kPa is the conservative figure used here), flow > 4 L/min, payload 5 kg, five cups,
  digital IO control, a low/normal pressure feedback bit. The kit ships DP-6, DP-15 and
  DP-30 suction cups (five of each) and five M5 sealing plugs for unused ports.
  Sources: docs.accessories.ufactory.cc/xArm_Vacuum_Gripper/4.Technical_Specifications.html
  and 1.Introduction.html; xArm Vacuum Gripper User Manual V1.6.1 (sections 2.1.1 and 4).
  ESTIMATED here, not published in text: the cup layout (the drawings show one cup in the
  middle and four round it; corner cups are placed on a 44 x 44 mm square, the smallest that
  clears a 30 mm centre cup) and the cup height below the body (20 mm), so the TCP sits
  95 mm under the flange.
* xArm Gripper G2 (AG1200): stroke 84 +-1 mm, gripping force 10 to 50 N, closing speed 15
  to 225 mm/s, 820 g (800 g on the store page), payload 5 kg, replaceable fingers, position
  feedback, RS-485 Modbus RTU; opening commanded in 0 to 840/850 pulses; length L about
  175.9 mm closed and 165.2 mm at 85 mm open (the fingers swing on links).
  Sources: docs.accessories.ufactory.cc/xArm_Gripper_G2/6.Technical_Specifications.html
  and 1.Introduction.html. ESTIMATED: the fingertip pad 20 mm wide, 25 mm tall, 10 mm
  thick (drawings only); TCP 172 mm under the flange (between the two published lengths);
  pad friction 0.5 on glass.
* BIO Gripper G2 (AB1200): stroke 80 mm, working range 71 to 150 mm with the default
  fingers, 4 to 83 mm with the fingers mounted reversed ("finger reverse range"), maximum
  gripping force 20 N, clamping force programmable 1 to 100 %, 790 g with its adapter,
  RS-485 Modbus RTU. Designed for well plates and tubes; the fingers are described as
  flexible and customisable. Sources: docs.accessories.ufactory.cc/Bio_Gripper_G2/
  6.technical_specifications.html and 1.introduction.html. A phone is 59 to 76 mm wide, so
  only the reversed mounting (4 to 83 mm) closes on one; the spec below uses it.
  ESTIMATED: the pads 30 mm wide, 40 mm tall, 8 mm thick, a 4 mm compliance, friction
  0.6, 160 mm from flange to fingertip.

Units: metres, newtons, kilograms; the opening of a jaw tool in millimetres where the SDK
works in millimetres, in pulses where the SDK does (``pulses_per_mm``).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import List, Optional, Sequence, Tuple


@dataclass(frozen=True)
class ToolSpec:
    name: str
    kind: str                       # "cup": surface-gripper cups; "jaws": two fingers on prismatic joints
    tool_length: float              # flange to TCP, m: the cup tips, or the bottom of the fingertip pads
    mass_kg: float
    # --- cups (kind "cup")
    cups: Tuple[Tuple[float, float], ...] = ((0.0, 0.0),)   # cup centres in the tool frame (x, y), m
    cup_radius: float = 0.015
    vacuum_kpa: float = 55.0
    lip_friction: float = 0.5
    coaxial_n: Optional[float] = None     # per-cup pull-off force; None = cup area x vacuum
    shear_n: Optional[float] = None       # per-cup shear; None = lip_friction x coaxial
    max_grip_distance: float = 0.02
    cup_height: float = 0.012             # cup (bellows) height below the body or stalk, m
    body_size: Tuple[float, ...] = ()     # pad body (x, y, z), m, hanging from the flange; () = a stalk
    body_collides: bool = False
    seal_check: bool = False              # a cup holds only if its whole disc lies on the phone's face
    # The stiff cup's tilt limit (issue #21, cell.tilt_pick, results/area-4-tilt-pick.md step 2): the angle between
    # the cup axis and the face normal up to which the cup seals as on a level face (A) and from which it does not
    # seal at all (B), cos^2 between. None: no tilt limit (the old sim). ESTIMATES (lip travel 2.5 / 5.5 mm on a
    # 30 mm cup) until the bench measures the real cup; replace both here (or dataclasses.replace on the spec).
    seal_full_deg: Optional[float] = None
    seal_none_deg: Optional[float] = None
    # --- jaws (kind "jaws")
    stroke_mm: float = 0.0                # largest opening between the pads
    min_opening_mm: float = 0.0           # smallest opening the mechanism reaches
    grip_force_n: float = 0.0
    pad_size: Tuple[float, ...] = ()      # (width across the jaw, height along the tool, thickness), m
    pad_friction: float = 0.5
    compliance_mm: float = 0.0            # how far a pad gives under the grip force (0 = rigid)
    hold_threshold_mm: float = 20.0       # an opening above this after a close means something is held
    side_clearance_mm: float = 3.0        # gap each side of the phone when the jaws open for it (3 mm: the 84 mm
                                          # and 83 mm strokes leave 4 mm a side on the widest catalogue phone, 76.1 mm)
    close_speed_mm_s: float = 100.0
    pulses_per_mm: float = 10.0           # SDK pulses per mm of opening (xArm gripper: 850 pulses = 85 mm)
    sources: Tuple[str, ...] = ()
    estimates: Tuple[str, ...] = ()

    # ----- derived --------------------------------------------------------------
    @property
    def cup_area_m2(self) -> float:
        return math.pi * self.cup_radius ** 2

    @property
    def coaxial_force(self) -> float:
        """Per-cup pull-off force, N (the surface gripper's coaxial limit)."""
        return float(self.coaxial_n) if self.coaxial_n is not None else self.cup_area_m2 * self.vacuum_kpa * 1000.0

    @property
    def shear_force(self) -> float:
        return float(self.shear_n) if self.shear_n is not None else self.lip_friction * self.coaxial_force

    @property
    def n_cups(self) -> int:
        return len(self.cups) if self.kind == "cup" else 0

    @property
    def pad_width(self) -> float:
        return self.pad_size[0] if self.pad_size else 0.0

    @property
    def pad_height(self) -> float:
        return self.pad_size[1] if len(self.pad_size) > 1 else 0.0

    @property
    def pad_thickness(self) -> float:
        return self.pad_size[2] if len(self.pad_size) > 2 else 0.0

    @property
    def open_pulses(self) -> float:
        return self.stroke_mm * self.pulses_per_mm

    @property
    def closed_pulses(self) -> float:
        return self.min_opening_mm * self.pulses_per_mm

    @property
    def jaw_stiffness(self) -> float:
        """Drive stiffness, N/m: the grip force over the compliance (a stiff 1e5 N/m when rigid)."""
        if self.compliance_mm <= 0:
            return 1.0e5
        return self.grip_force_n / (self.compliance_mm / 1000.0)


# ----- the specs ---------------------------------------------------------------
_VAC_SOURCES = ("docs.accessories.ufactory.cc/xArm_Vacuum_Gripper/4.Technical_Specifications.html",
                "docs.accessories.ufactory.cc/xArm_Vacuum_Gripper/1.Introduction.html",
                "xArm Vacuum Gripper User Manual V1.6.1, sections 2.1.1 and 4")
_VAC_ESTIMATES = ("cup layout: centre plus corners on a 44 x 44 mm square", "cup height 20 mm (TCP 95 mm under the flange)",
                  "pad body as a 92 x 92 x 75 mm box")
# The stiff-cup tilt limit (cell.tilt_pick): A 4.8 deg full seal, B 10.4 deg none; estimates until the bench.
from cell.tilt_pick import SEAL_FULL_DEG, SEAL_NONE_DEG, seal_fraction as _seal_fraction   # noqa: E402
_SEAL_ESTIMATE = ("tilt seal: full to 4.8 deg, none from 10.4 deg (lip travel 2.5 / 5.5 mm on a 30 mm cup), to be measured",)
VAC_CORNER = 0.022     # corner cup centres at (+-22, +-22) mm: a 31 mm diagonal just clears a DP-30 centre cup

CUP30 = ToolSpec(
    name="cup30", kind="cup", tool_length=0.20, mass_kg=0.25, cups=((0.0, 0.0),), cup_radius=0.015,
    coaxial_n=40.0, shear_n=20.0, cup_height=0.012, body_size=(), body_collides=False, seal_check=False,
    seal_full_deg=SEAL_FULL_DEG, seal_none_deg=SEAL_NONE_DEG,
    sources=("SimArm defaults; results/area-8-tools.md: 40 N and 20 N equal a 30 mm cup at 57 kPa",),
    estimates=("the stalk, cup and vacuum generator are a design, not a product",))

VACUUM5 = ToolSpec(
    name="vacuum5", kind="cup", tool_length=0.095, mass_kg=0.61,
    cups=((0.0, 0.0), (VAC_CORNER, VAC_CORNER), (-VAC_CORNER, VAC_CORNER), (-VAC_CORNER, -VAC_CORNER), (VAC_CORNER, -VAC_CORNER)),
    cup_radius=0.015, vacuum_kpa=55.0, lip_friction=0.5, cup_height=0.020,
    body_size=(0.092, 0.092, 0.075), body_collides=True, seal_check=True,
    seal_full_deg=SEAL_FULL_DEG, seal_none_deg=SEAL_NONE_DEG,
    sources=_VAC_SOURCES, estimates=_VAC_ESTIMATES + _SEAL_ESTIMATE)

VACUUM5_DP15 = ToolSpec(
    name="vacuum5_dp15", kind="cup", tool_length=0.095, mass_kg=0.61, cups=VACUUM5.cups,
    cup_radius=0.0075, vacuum_kpa=55.0, lip_friction=0.5, cup_height=0.020,
    body_size=(0.092, 0.092, 0.075), body_collides=True, seal_check=True,
    seal_full_deg=SEAL_FULL_DEG, seal_none_deg=SEAL_NONE_DEG,
    sources=_VAC_SOURCES, estimates=_VAC_ESTIMATES + ("DP-15 cups fitted on the same ports",) + _SEAL_ESTIMATE)

FINGERS = ToolSpec(
    name="fingers", kind="jaws", tool_length=0.172, mass_kg=0.82,
    stroke_mm=84.0, min_opening_mm=0.0, grip_force_n=50.0, pad_size=(0.020, 0.025, 0.010), pad_friction=0.5,
    compliance_mm=0.0, hold_threshold_mm=20.0, side_clearance_mm=3.0, close_speed_mm_s=100.0, pulses_per_mm=10.0,
    sources=("docs.accessories.ufactory.cc/xArm_Gripper_G2/6.Technical_Specifications.html",
             "docs.accessories.ufactory.cc/xArm_Gripper_G2/1.Introduction.html"),
    estimates=("fingertip pad 20 x 25 x 10 mm", "TCP 172 mm under the flange", "pad friction 0.5 on glass",
               "3 mm side clearance when opening for a phone"))

BIO = ToolSpec(
    name="bio", kind="jaws", tool_length=0.160, mass_kg=0.79,
    stroke_mm=83.0, min_opening_mm=4.0, grip_force_n=20.0, pad_size=(0.030, 0.040, 0.008), pad_friction=0.6,
    compliance_mm=4.0, hold_threshold_mm=20.0, side_clearance_mm=3.0, close_speed_mm_s=80.0, pulses_per_mm=10.0,
    sources=("docs.accessories.ufactory.cc/Bio_Gripper_G2/6.technical_specifications.html",
             "docs.accessories.ufactory.cc/Bio_Gripper_G2/1.introduction.html"),
    estimates=("fingers mounted reversed (4 to 83 mm range); the default 71 to 150 mm cannot close on a phone",
               "pads 30 x 40 x 8 mm, compliance 4 mm, friction 0.6", "TCP 160 mm under the flange"))

TOOLS = {t.name: t for t in (CUP30, VACUUM5, VACUUM5_DP15, FINGERS, BIO)}
BENCH_TOOLS = ("cup30", "vacuum5", "fingers", "bio")
DEFAULT_TOOL = CUP30

# The UFACTORY six-axis F/T sensor (docs/force-sensor-2026-12-19.md) mounts between the flange and
# the tool and lengthens the tool by its own height, which UFACTORY does not publish. Measure it
# flange to flange when the sensor arrives and add it to every tool_length above (and the TCP offset
# on the controller). Until then None: no tool here includes it, and the sim's sensor model
# (cell/arm_sim.py) sits at the flange.
FT_SENSOR_HEIGHT_M = None
FT_SENSOR_MASS_KG = 0.6        # including the adapter (published); not added to any tool mass yet


def cup_spec(tool_length: float = 0.20, cup_radius: float = 0.015, coaxial: float = 40.0, shear: float = 20.0,
             max_grip_distance: float = 0.02) -> ToolSpec:
    """SimArm's legacy single-cup arguments as a spec (what every existing script gets)."""
    return ToolSpec(name="cup30" if abs(cup_radius - 0.015) < 1e-9 else f"cup{round(cup_radius * 2000)}", kind="cup",
                    tool_length=float(tool_length), mass_kg=CUP30.mass_kg, cups=((0.0, 0.0),), cup_radius=float(cup_radius),
                    coaxial_n=float(coaxial), shear_n=float(shear), max_grip_distance=float(max_grip_distance),
                    cup_height=0.012, seal_full_deg=CUP30.seal_full_deg, seal_none_deg=CUP30.seal_none_deg,
                    sources=CUP30.sources, estimates=CUP30.estimates)


def has_tilt_limit(spec: ToolSpec) -> bool:
    """Whether the spec's cups have a tilt-limited seal (both angles set, a cup tool)."""
    return spec.kind == "cup" and spec.seal_full_deg is not None and spec.seal_none_deg is not None


def seal_fraction(spec: ToolSpec, residual_deg: float) -> float:
    """The share of the level-face pull-off left with the cup axis `residual_deg` off the face normal (1 with no limit)."""
    if not has_tilt_limit(spec):
        return 1.0
    return _seal_fraction(residual_deg, spec.seal_full_deg, spec.seal_none_deg)


# ----- pad geometry -----------------------------------------------------------------
def pad_footprint(spec: ToolSpec) -> Tuple[float, float, float, float]:
    """(x_min, x_max, y_min, y_max) in metres of the cups' discs in the tool frame."""
    r = spec.cup_radius
    xs = [c[0] for c in spec.cups]
    ys = [c[1] for c in spec.cups]
    return min(xs) - r, max(xs) + r, min(ys) - r, max(ys) + r


def cup_centres_on_phone(spec: ToolSpec, dx: float = 0.0, dy: float = 0.0, rel_yaw_deg: float = 0.0) -> List[Tuple[float, float]]:
    """Cup centres in the phone's frame (x along its length) when the tool centre sits
    (dx, dy) from the phone centre, in the phone's frame, and the tool's x axis is turned
    rel_yaw_deg from the phone's long axis."""
    c, s = math.cos(math.radians(rel_yaw_deg)), math.sin(math.radians(rel_yaw_deg))
    return [(dx + c * cx - s * cy, dy + s * cx + c * cy) for cx, cy in spec.cups]


def cups_sealed_on_face(spec: ToolSpec, length: float, width: float, dx: float = 0.0, dy: float = 0.0,
                        rel_yaw_deg: float = 0.0) -> List[bool]:
    """Which cups seal: the whole disc lies on the length x width face. Pure geometry; the
    sim applies the same rule to the cups the surface gripper reports attached."""
    r = spec.cup_radius
    out = []
    for x, y in cup_centres_on_phone(spec, dx, dy, rel_yaw_deg):
        out.append(abs(x) + r <= length / 2 + 1e-9 and abs(y) + r <= width / 2 + 1e-9)
    return out


def disc_on_face(x: float, y: float, r: float, length: float, width: float) -> bool:
    return abs(x) + r <= length / 2 + 1e-9 and abs(y) + r <= width / 2 + 1e-9


def pad_capacity_n(spec: ToolSpec, sealed: int) -> Tuple[float, float]:
    """(pull-off, shear) in N with `sealed` cups holding."""
    return sealed * spec.coaxial_force, sealed * spec.shear_force


# ----- jaw logic -----------------------------------------------------------------------
def jaw_open_mm(width_m: float, spec: ToolSpec) -> float:
    """Opening to approach a phone of this width: width plus the side clearance each side,
    no wider than the stroke."""
    want = width_m * 1000.0 + 2.0 * spec.side_clearance_mm
    return max(spec.min_opening_mm, min(spec.stroke_mm, want))


def jaw_fits(width_m: float, spec: ToolSpec, clearance_mm: Optional[float] = None) -> bool:
    """Can the jaws open wide enough to get round this width (with the clearance each side)?"""
    c = spec.side_clearance_mm if clearance_mm is None else clearance_mm
    return width_m * 1000.0 + 2.0 * c <= spec.stroke_mm + 1e-9


def jaw_holding(opening_mm: float, spec: ToolSpec) -> bool:
    """A close that stopped above the threshold has something between the pads; a phone is
    59 to 76 mm, nothing is min_opening. The threshold tells a phone from nothing and from a
    pad squashed to its compliance."""
    return opening_mm > spec.hold_threshold_mm


def jaw_grip_depth(thickness_m: float, spec: ToolSpec, bottom_clearance_m: float = 0.001, top_margin_m: float = 0.003) -> float:
    """How far below the phone's top face the pad bottoms (the TCP) go for the grip: the
    whole thickness less a clearance so the pads do not touch what the phone rests on, but
    never more than the pad height less a margin (the pad must still cover the phone)."""
    return max(0.0, min(thickness_m - bottom_clearance_m, spec.pad_height - top_margin_m))


def jaw_approach_z(z_top_m: float, thickness_m: float, spec: ToolSpec) -> float:
    """TCP height for the grip (m above the table), from the phone's top face height."""
    return z_top_m - jaw_grip_depth(thickness_m, spec)


def jaw_carry_offset(thickness_m: float, spec: ToolSpec) -> float:
    """TCP height above the held phone's bottom face while carried (m): the part of the
    thickness the pads do not cover."""
    return thickness_m - jaw_grip_depth(thickness_m, spec)


def pick_yaw_candidates(phone_yaw_deg: float, spec: ToolSpec) -> Tuple[float, ...]:
    """Tool yaws to try for the pick, best first. A cup does not care (the phone's own yaw
    first so the phone's orientation relative to the tool is known, then a quarter turn
    either way); jaws must close across the width, so the tool's x axis (the jaw axis)
    goes across the phone: a quarter turn from its long axis, either way."""
    if spec.kind == "jaws":
        return (phone_yaw_deg + 90.0, phone_yaw_deg - 90.0)
    return (phone_yaw_deg, phone_yaw_deg + 90.0, phone_yaw_deg - 90.0)


def friction_capacity_n(spec: ToolSpec, phone_friction: float = 0.5) -> float:
    """Vertical load two pads hold by friction at the grip force (N): 2 mu F, with the
    combined friction the average of pad and phone (PhysX's default combine mode)."""
    mu = 0.5 * (spec.pad_friction + phone_friction)
    return 2.0 * mu * spec.grip_force_n


def describe(spec: ToolSpec) -> str:
    if spec.kind == "cup":
        x0, x1, y0, y1 = pad_footprint(spec)
        return (f"{spec.name}: {spec.n_cups} cup(s) of {spec.cup_radius * 2000:.0f} mm, footprint {(x1 - x0) * 1000:.0f} x {(y1 - y0) * 1000:.0f} mm, "
                f"{spec.coaxial_force:.1f} N pull-off and {spec.shear_force:.1f} N shear per cup, TCP {spec.tool_length * 1000:.0f} mm, {spec.mass_kg * 1000:.0f} g")
    return (f"{spec.name}: jaws {spec.min_opening_mm:.0f} to {spec.stroke_mm:.0f} mm, {spec.grip_force_n:.0f} N, pads "
            f"{spec.pad_width * 1000:.0f} x {spec.pad_height * 1000:.0f} x {spec.pad_thickness * 1000:.0f} mm, compliance {spec.compliance_mm:.0f} mm, "
            f"TCP {spec.tool_length * 1000:.0f} mm, {spec.mass_kg * 1000:.0f} g")
