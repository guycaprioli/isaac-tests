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
from dataclasses import dataclass, field, replace
from typing import List, Optional, Sequence, Tuple

import numpy as np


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
    # The body in sections from its mounting face down, each (size x, size y, z from, z to), m; size y 0 = a disc of that
    # diameter. () = one box of body_size. With sections, body_size is the widest section by the full length.
    body_parts: Tuple[Tuple[float, float, float, float], ...] = ()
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
    # Finger mountings (issue #167): (name, smallest, largest opening between the pads, mm). A tool with more than one
    # (the BIO Gripper G2: default fingers 71 to 150 mm, reversed 4 to 83 mm) is set per lot (bio_mount_for_lot,
    # spec_with_mount); min_opening_mm and stroke_mm above are the mounting in use, named by `mount`. () for one fixed range.
    mounts: Tuple[Tuple[str, float, float], ...] = ()
    mount: str = ""
    # An off-axis TCP (issue #167, the real BIO Gripper G2): (x, y, z) m in the flange frame (x the jaw axis, z along the
    # tool, down). () = on the axis, (0, 0, tool_length). tool_length is then the TCP's depth under the flange.
    tcp_offset: Tuple[float, ...] = ()
    # Jaw-tool envelope for the pre-check and the sim (issue #167), in the TCP frame: x the jaw axis, y the tool's y,
    # z up from the pad bottoms. body_box (x0, x1, y0, y1, z0): the gripper body, nothing may stand inside it above z0;
    # () = the sim's 70 x 45 mm palm centred over the pads, its lower face the pad height plus 10 mm up.
    # finger_bar (y0, y1, z0): the finger bars beside the long edges beyond the pads (same slot across), from z0 up.
    body_box: Tuple[float, ...] = ()
    finger_bar: Tuple[float, ...] = ()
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
    def tcp_xyz(self) -> Tuple[float, float, float]:
        """The TCP in the flange frame (m): the off-axis offset, else on the axis at tool_length."""
        if self.tcp_offset:
            return (float(self.tcp_offset[0]), float(self.tcp_offset[1]), float(self.tcp_offset[2]))
        return (0.0, 0.0, float(self.tool_length))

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
    mounts=(("reversed", 4.0, 83.0), ("default", 71.0, 150.0)), mount="reversed",
    sources=("docs.accessories.ufactory.cc/Bio_Gripper_G2/6.technical_specifications.html",
             "docs.accessories.ufactory.cc/Bio_Gripper_G2/1.introduction.html"),
    estimates=("fingers mounted reversed (4 to 83 mm range); the default 71 to 150 mm cannot close on a phone",
               "pads 30 x 40 x 8 mm, compliance 4 mm, friction 0.6", "TCP 160 mm under the flange"))

# The BIO Gripper G2 as built (issue #167, 2026-12-21): the `bio` spec above is coaxial jaws on the tool axis, which the
# real tool is not (owner, 2026-12-21: it picks parallel to the table, the grips along the phone's sides). Verified from
# the vendor STEP (part AB1100) by the #168 session (results/area-3-tool-stack.md section 7, issue #168 comment
# 7916587176), in mm below the mounting face (the adapter plate) / sideways from the tool axis toward the fingers / width
# along the jaw axis: plate 0-5 / +-36.5 / 86; body 5.5-45.5 / -17 to +59 / 165; finger carriages 16-39 / +40 to +76 / 140;
# finger bars 19.5-50.5 / +59.5 to +157.5 / 2 x 18.5; pads 40.5-59.5 / +113.5 to +157.5 (44 long) / 13 thick. Pointing
# down, the fingers are horizontal, the pads grip a flat phone's long sides and the body lies beyond the phone's end,
# its underside 14 mm above the pad bottoms. TCP: the pads' bottom centre, 135.5 mm off the axis, 59.5 mm under the plate.
# In the TCP frame (z up from the pad bottoms, y along the tool's y, negative toward the body): body x +-82.5,
# y -152.5 to -76.5, from z 14 mm; finger bars y -76 to -22 beside the pads' slots, from z 9 mm. ESTIMATED: the
# reversed mounting keeping this geometry with the 4 to 83 mm range (the file's fingers are loose solids at one pose),
# pad friction 0.6 and the 4 mm compliance as in `bio`; the carriages folded into the body box.
BIO_L = ToolSpec(
    name="bio_l", kind="jaws", tool_length=0.0595, mass_kg=0.79,
    stroke_mm=83.0, min_opening_mm=4.0, grip_force_n=20.0, pad_size=(0.044, 0.019, 0.013), pad_friction=0.6,
    compliance_mm=4.0, hold_threshold_mm=20.0, side_clearance_mm=3.0, close_speed_mm_s=80.0, pulses_per_mm=10.0,
    mounts=(("reversed", 4.0, 83.0), ("default", 71.0, 150.0)), mount="reversed",
    tcp_offset=(0.0, 0.1355, 0.0595), body_box=(-0.0825, 0.0825, -0.1525, -0.0765, 0.014), finger_bar=(-0.076, -0.022, 0.009),
    sources=("docs.accessories.ufactory.cc/Bio_Gripper_G2/6.technical_specifications.html",
             "~/vendor-cad/ufactory/BIO-Gripper-G2-AB1100-20260512.STEP via results/area-3-tool-stack.md section 7 (#168)",
             "bio-gripper-g2-manual-v2.8.0.pdf installation figure"),
    estimates=("reversed mounting keeps the geometry (4 to 83 mm)", "pads 44 x 19 x 13 mm, friction 0.6, compliance 4 mm",
               "the finger carriages folded into the body box"))

TOOLS = {t.name: t for t in (CUP30, VACUUM5, VACUUM5_DP15, FINGERS, BIO, BIO_L)}
BENCH_TOOLS = ("cup30", "vacuum5", "fingers", "bio")
DEFAULT_TOOL = CUP30

# The UFACTORY six-axis F/T sensor (docs/force-sensor-2026-12-19.md) mounts between the flange and
# the tool and lengthens the tool by its own height. FROM THE VENDOR STEP, CONFIRM ON THE REAL SENSOR:
# FT-Sensor-AI1500-20260413.STEP (docs/vendor/README.md), robot mounting face (z 62.7, a 2 mm Ø30.5 pilot
# boss below it) to the tool mounting face (z 124.3, raised Ø61 disc with the Ø31.5 pilot hole) = 61.6 mm;
# 77.6 mm across. The manual (v2.7.0) has no dimensioned drawing. This one constant moves every tool on
# the "stand" stack (tool_length, the TCP offset, the wrist camera, the stand geometry) out by it; None
# leaves the sensor out. The legacy stack never takes it, and the sim's sensor model (cell/arm_sim.py)
# still sits at the flange.
FT_SENSOR_HEIGHT_M = 0.0616
FT_SENSOR_DIAMETER_M = 0.0776
FT_SENSOR_MASS_KG = 0.6        # including the adapter (published); not added to any tool mass yet


# ----- the tool stack (issue #168, results/area-3-tool-stack.md) -----------------------
# What sits between the flange face and the tool: flange -> F/T sensor (FT_SENSOR_HEIGHT_M) -> the UFACTORY xArm
# Camera Stand plate (3 mm; the D405 on its tab) -> the tool. Every catalogue tool_length above is flange to TCP for
# the tool bolted straight on the flange; on_stack() adds the stack. Two stacks, chosen with the STACK environment
# variable (one switch for a before/after):
#   legacy  every run before issue #168: the tool on the flange, the wrist camera a point 60 mm along flange x in the
#           flange plane, no stand geometry. THE DEFAULT, until the owner decides otherwise: the stand moves the TCP
#           3 mm (plus the F/T height) out, which shifts the flange against the ceiling and the pre-scan's TCP height,
#           loop paths that need their FMEA row first (results/area-3-tool-stack.md, "Default").
#   stand   the real cell's design: the stand plate (and the F/T sensor once its height is known) under every tool,
#           the D435 on the plate at cell.geometry.WRIST_CAMERA_OFFSET, the plate and the camera body as colliding
#           geometry under the flange.
STACK_ENV = "STACK"
DEFAULT_STACK = "legacy"
# The stand plate, from the CAD (scripts/step-holes-v1.py): 113 mm along the camera tab (flange x), 75 mm across, 3 mm
# thick; it reaches 75.5 mm past the flange axis on the camera side and 37.5 mm on the other, 37.5 mm either side across.
STAND_PLATE_M = 0.003
STAND_PLATE_SIZE_M = (0.113, 0.075, STAND_PLATE_M)
STAND_PLATE_CENTRE_X_M = (0.0755 - 0.0375) / 2          # 19 mm toward the camera tab
STAND_CAMERA_RADIAL_M = 0.0675                          # the two M3 holes, 45 mm apart (the D435's), from the flange axis

# Vendor CAD for the tools (2026-12-21, ~/vendor-cad/ufactory, docs/vendor/README.md; read with cadquery, results file
# section 7), used on the "stand" stack only (the legacy stack keeps the catalogue estimates every earlier run used):
# * xArm Vacuum Gripper AS1200 (Vacuum-Gripper-AS1200-20250930.STEP): mounting face (behind a 5 mm Ø31.5 pilot boss)
#   to the cup lips 126.5 mm (the estimate was 95); body 106 mm long in three sections (corrected 2026-12-22; it was one
#   75 x 91.6 mm box): a 75 mm disc 8 mm thick, a 46 x 73 mm neck to 80 mm, a 63.6 x 91.6 mm head to 106 mm (it widens
#   from 80 to 86, modelled as full width from 82), then 20.5 mm of cups; five
#   cups with 31 mm lips, the centre one on the mounting axis and four at (+-18.0, +-26.45) mm (the estimate was
#   +-22, +-22). The body's narrow side is put along flange x (the stand's tab) here: an assumption.
# * xArm Gripper G2 AG1200 with fingers (Gripper-G2-AG1200-20250710-with-fingers.STEP): mounting face to the fingertip
#   pads' ends 176.3 mm at the modelled 29 mm opening (the estimate was 172; the web page gives 175.9 closed, 165.2 at
#   85 mm; L = 121.606 + sqrt(55^2 - (0.5 d - 8.997)^2) mm, the manual's formula, agrees with the STEP); body shell up to
#   109.6 x 64.9 mm in section, ending 104 mm below the face; fingers alone from 136.3 mm. Pads (32 x 40 mm) and the
#   finger pose are #167's to change, not done here.
# * BIO Gripper G2 (STEP part AB1100): the fingers are perpendicular to the tool axis (pads 40.5 to 59.5 mm below the
#   mounting face, 113.5 to 157.5 mm off the axis), as the BIO manual's installation figure shows; the ``bio`` spec's
#   160 mm down-pointing jaw is the wrong shape. Re-modelled by #167 as ``bio_l`` (BIO_L above: off-axis TCP, body and
#   finger bars from these figures); on_stack moves its off-axis TCP out with the mount.
CAD_TOOLS = {
    "vacuum5": dict(tool_length=0.1265, cup_height=0.0205, body_size=(0.0636, 0.0916, 0.106),
                    body_parts=((0.075, 0.0, 0.0, 0.008), (0.046, 0.073, 0.008, 0.082), (0.0636, 0.0916, 0.082, 0.106)),
                    cups=((0.0, 0.0), (0.018, 0.02645), (-0.018, 0.02645), (-0.018, -0.02645), (0.018, -0.02645))),
    "fingers": dict(tool_length=0.1763),
}


@dataclass(frozen=True)
class ToolStack:
    """What lies between the flange face and the tool, and where the wrist camera sits on it.

    `camera_on_mount` is the wrist camera's depth origin (x, y, z) in metres in the flange frame from the face the stand sits on
    (the flange face, or the F/T sensor's tool face), `camera_yaw_deg` the turn of the image x axis from flange x about
    the tool axis. `ft_sensor_m` None leaves the sensor out (height unknown); `stand` builds the plate and the camera body."""
    name: str
    plate_m: float = 0.0
    ft_sensor_m: Optional[float] = None
    camera_on_mount: Tuple[float, float, float] = (0.06, 0.0, 0.0)
    camera_yaw_deg: float = 0.0
    stand: bool = False
    cad_tools: bool = False      # swap the catalogue estimates for the vendor-CAD values in CAD_TOOLS

    @property
    def ft_m(self) -> float:
        return float(self.ft_sensor_m) if self.ft_sensor_m is not None else 0.0

    @property
    def mount_m(self) -> float:
        """Flange face to the tool's own mounting face along the tool axis, m: what every tool_length gains."""
        return self.ft_m + self.plate_m

    @property
    def camera_offset(self) -> Tuple[float, float, float]:
        """The wrist camera's depth origin from the flange face (x, y, z), m, flange frame (z along the tool)."""
        x, y, z = self.camera_on_mount
        return (x, y, self.ft_m + z)

    def camera_rotation(self) -> np.ndarray:
        """R_flange_cam (3 x 3, columns the camera's x, y, z in the flange frame), OpenCV axes: z the optical axis
        (along the tool), x the image's rows direction to the right, y down the image."""
        c, s = math.cos(math.radians(self.camera_yaw_deg)), math.sin(math.radians(self.camera_yaw_deg))
        return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])

    def plate_box(self) -> Tuple[Tuple[float, float, float], Tuple[float, float, float]]:
        """The stand plate as (centre, size) in the flange frame, m; size (0, 0, 0) without a stand."""
        if not self.stand:
            return (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)
        return (STAND_PLATE_CENTRE_X_M, 0.0, self.ft_m + self.plate_m / 2), STAND_PLATE_SIZE_M

    def ft_cylinder(self) -> Tuple[float, float, float]:
        """The F/T sensor as (centre z, radius, height) in the flange frame, m; height 0 without a known sensor."""
        if not self.stand or self.ft_m <= 0.0:
            return 0.0, 0.0, 0.0
        return self.ft_m / 2, FT_SENSOR_DIAMETER_M / 2, self.ft_m

    def camera_body_box(self) -> Tuple[Tuple[float, float, float], Tuple[float, float, float]]:
        """The D435 body as (centre, size) in the flange frame, m: back on the plate's tool face, centred on its two
        holes; size (0, 0, 0) without a stand."""
        if not self.stand:
            return (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)
        from cell import geometry as G
        bw, bh, bd = G.D435_BODY_M
        return (STAND_CAMERA_RADIAL_M, 0.0, self.mount_m + bd / 2), (bh, bw, bd)


def _stand_stack(ft_sensor_m: Optional[float] = None) -> ToolStack:
    from cell import geometry as G
    return ToolStack(name="stand", plate_m=STAND_PLATE_M, ft_sensor_m=ft_sensor_m,
                     camera_on_mount=tuple(G.WRIST_CAMERA_OFFSET), camera_yaw_deg=G.WRIST_CAMERA_YAW_DEG, stand=True,
                     cad_tools=True)


def stacks(ft_sensor_m=...) -> dict:
    """The named stacks; `ft_sensor_m` (default: FT_SENSOR_HEIGHT_M as it is when called) goes into "stand" only."""
    from cell import geometry as G
    if ft_sensor_m is ...:
        ft_sensor_m = FT_SENSOR_HEIGHT_M
    legacy = ToolStack(name="legacy", camera_on_mount=tuple(G.WRIST_CAMERA_OFFSET_LEGACY),
                       camera_yaw_deg=G.WRIST_CAMERA_YAW_DEG_LEGACY)
    return {"legacy": legacy, "stand": _stand_stack(ft_sensor_m)}


def get_stack(name: Optional[str] = None) -> ToolStack:
    """The stack by name; None reads the STACK environment variable (default "legacy")."""
    import os
    key = (name if name is not None else os.environ.get(STACK_ENV, "") or DEFAULT_STACK).strip().lower()
    table = stacks()
    if key not in table:
        raise ValueError(f"tool stack {key!r}: expected one of {sorted(table)} (environment {STACK_ENV})")
    return table[key]


def on_stack(spec: ToolSpec, stack: Optional[ToolStack] = None) -> ToolSpec:
    """The spec with the stack's height added to its tool_length (flange face to TCP), and on a stack with cad_tools
    the vendor-CAD values (CAD_TOOLS) in place of the catalogue estimates; unchanged on "legacy"."""
    stack = get_stack() if stack is None else stack
    if stack.cad_tools and spec.name in CAD_TOOLS:
        spec = replace(spec, estimates=tuple(spec.estimates) + ("tool length and body from the vendor CAD (issue #168)",),
                       **CAD_TOOLS[spec.name])
    if stack.mount_m == 0.0:
        return spec
    if spec.tcp_offset:          # an off-axis TCP (issue #167, the real BIO) moves out with the stack too
        x, y, z = spec.tcp_xyz
        return replace(spec, tool_length=spec.tool_length + stack.mount_m, tcp_offset=(x, y, z + stack.mount_m))
    return replace(spec, tool_length=spec.tool_length + stack.mount_m)


def bare_tool_length(spec: ToolSpec, stack: Optional[ToolStack] = None) -> float:
    """The tool's own length (its mounting face to the TCP) of a spec already on `stack`."""
    stack = get_stack() if stack is None else stack
    return spec.tool_length - stack.mount_m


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


# ----- finger spacing per phone width (issue #167) ------------------------------------------
# The side clearance is the gap left each side of the phone as the opened pads come down. It has to cover how far the
# phone's long edge can sit from where the loop thinks it is, across the jaw axis. The terms (mm, one sigma, each an
# ESTIMATE with its source; the runs of #167 log the wrist width against the truth to check the first one):
CLEARANCE_TERMS_MM = (
    ("wrist width, half of its error (D405 at about 0.25 m, the 1st-99th percentile edges of a face sampled every "
     "3 px, about 1.3 mm a sample: one sample per edge)", 1.0),
    ("centre across the jaw axis (overhead within about 1 mm on an uncovered phone, wrist a few mm under the tool's "
     "shadow: cell/perception_vision.py WristDepthRefiner)", 1.5),
    ("yaw error of 3 deg over a pad half-width of 10 to 15 mm", 0.7),
    ("hand-eye calibration and TCP offset on the real arm (the sim: 0; the arm's repeatability is 0.02 mm)", 1.0),
)
WIDTH_WINDOW_MM = (55.0, 80.0)     # a face width inside this is a phone (catalogue 58.6 to 76.1 mm, 3.6 mm margin either side)
CATALOGUE_WIDTH_MM = (58.6, 76.1)  # cell/catalogue.py: iPhone 4 to LG G4


def clearance_budget_mm(terms=CLEARANCE_TERMS_MM, k_sigma: float = 1.5) -> Tuple[float, float]:
    """(root-sum-square x k_sigma, linear worst-case sum) of the clearance terms, mm. The side clearance must be at least
    the first; at the second every term lines up the wrong way at once."""
    vals = [float(v) for _, v in terms]
    return k_sigma * math.sqrt(sum(v * v for v in vals)), sum(vals)


def jaw_pick_width(overhead_width_m: float, wrist_width_m: Optional[float] = None, wrist_ok: bool = True,
                   window_mm: Tuple[float, float] = WIDTH_WINDOW_MM) -> Tuple[float, str]:
    """The width the jaws open for, and where it came from: the wrist face's width across its long axis when the wrist
    saw the face (`wrist_ok`) and that width is a phone's (inside `window_mm`); else the overhead box's. A face the
    tool's own shadow clips reads narrow and falls outside the window, as does one merged with a neighbour."""
    if wrist_ok and wrist_width_m is not None and math.isfinite(wrist_width_m):
        w = float(wrist_width_m) * 1000.0
        if window_mm[0] <= w <= window_mm[1]:
            return float(wrist_width_m), "wrist"
    return float(overhead_width_m), "overhead"


def jaw_width_check(read_mm: float, used_width_m: float, spec: ToolSpec, extra_tol_mm: float = 8.0) -> str:
    """What the opening read after the close says, against the width the jaws opened for: "nothing" (at or under the
    hold threshold), "extra" (wider than the width plus `extra_tol_mm`: a second phone or something else between the
    pads, or a phone held across a corner), "narrow" (less than the width less the compliance less `extra_tol_mm`: an
    edge-on phone or the pads on part of it), else "ok"."""
    if not jaw_holding(read_mm, spec):
        return "nothing"
    w = used_width_m * 1000.0
    if read_mm > w + extra_tol_mm:
        return "extra"
    if read_mm < w - spec.compliance_mm - extra_tol_mm:
        return "narrow"
    return "ok"


@dataclass(frozen=True)
class MountRow:
    """One finger mounting against a lot: the opening the widest phone needs, the closed width the narrowest needs, the
    margins at both ends (mm; negative: does not reach) and whether it serves the whole lot."""
    mount: str
    lo_mm: float
    hi_mm: float
    need_open_mm: float     # widest phone + 2 x the side clearance
    need_close_mm: float    # narrowest phone - the pads' compliance (the squeeze to reach the grip force)
    open_margin_mm: float   # hi - need_open
    close_margin_mm: float  # need_close - lo
    ok: bool

    @property
    def margin_mm(self) -> float:
        return min(self.open_margin_mm, self.close_margin_mm)


@dataclass(frozen=True)
class MountChoice:
    mount: Optional[str]          # the mounting with the larger margin that serves the lot; None: none does
    rows: Tuple[MountRow, ...]
    note: str


def bio_mount_for_lot(w_min_m: float, w_max_m: float, spec: ToolSpec, clearance_mm: Optional[float] = None) -> MountChoice:
    """The finger mounting for a lot whose phones run from w_min to w_max wide (m): one that opens past the widest phone
    plus the side clearance each side and closes past the narrowest by the pads' compliance. Of those, the one with
    the larger margin; none: the note says where to split the lot."""
    c = spec.side_clearance_mm if clearance_mm is None else float(clearance_mm)
    lo_w, hi_w = 1000.0 * float(w_min_m), 1000.0 * float(w_max_m)
    mounts = spec.mounts or ((spec.mount or "fixed", spec.min_opening_mm, spec.stroke_mm),)
    rows = []
    for name, lo, hi in mounts:
        need_open, need_close = hi_w + 2.0 * c, lo_w - spec.compliance_mm
        om, cm = hi - need_open, need_close - lo
        rows.append(MountRow(name, float(lo), float(hi), need_open, need_close, om, cm, om >= 0.0 and cm >= 0.0))
    good = [r for r in rows if r.ok]
    if good:
        best = max(good, key=lambda r: r.margin_mm)
        return MountChoice(best.mount, tuple(rows), f"{best.mount}: {lo_w:.1f} to {hi_w:.1f} mm fits {best.lo_mm:.0f} to "
                           f"{best.hi_mm:.0f} mm with {best.margin_mm:.1f} mm to spare")
    splits = []
    for r in rows:      # the widest phone each mounting still opens for, the narrowest it still closes on
        splits.append(f"{r.mount} serves {r.lo_mm + spec.compliance_mm:.0f} to {r.hi_mm - 2.0 * c:.0f} mm")
    return MountChoice(None, tuple(rows), f"no mounting serves {lo_w:.1f} to {hi_w:.1f} mm: split the lot ({'; '.join(splits)})")


def spec_with_mount(spec: ToolSpec, mount: str) -> ToolSpec:
    """The spec with its fingers on another mounting (the range that mounting gives)."""
    import dataclasses
    for name, lo, hi in spec.mounts:
        if name == mount:
            return dataclasses.replace(spec, min_opening_mm=float(lo), stroke_mm=float(hi), mount=name)
    raise ValueError(f"{spec.name} has no finger mounting {mount!r} (has {[m[0] for m in spec.mounts]})")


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
