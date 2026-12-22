"""Real camera frames for the sorting loop: RealSense cameras through pyrealsense2 (issue #135, with #110,
#111, #147 and #136; owner decision 2026-12-22, review Q4: the real loop takes its frames from pyrealsense2).

`RealFrames` implements the loop's `frames` contract beside the sim's `RigFrames`
(cell/perception_detector.py): a call returns `(rgb, depth_m, CameraModel, camera_name)`, and every frame
leaves `last_meta`, a dict the recorder (#140) saves with the frame (keys in `META_KEYS`, format `FORMAT`).

What a frame source does here, each with its FMEA row (docs/fmea-review-2026-12-20.md section V):
- finds each camera by the serial the cell profile gives it, never by device order; refuses a missing camera
  (V1), a connected RealSense the profile does not name, a device of another model (V2), a USB 2 link (V3), and
  frame times not on the host clock (V4);
- streams colour and depth at their own modes (the D455: colour 1280 x 800, depth 1280 x 720), reads the active
  modes back and refuses one that differs (V17); aligns depth to colour, crops both (the D455's 1280 x 800 to the
  detector's 1280 x 720) when the profile says so, and returns depth in metres with the device's own depth scale
  (a depth camera with none refuses, V16);
- refuses a stale frame (V5, #110): older than the end of the last motion the loop passes in with
  `motion_ended(t_ns)`, plus `settle_ms` (at least one frame period plus the exposure; the profile loader refuses
  less); the queue is drained and a new frame taken up to `stale_retries` times;
- refuses any frame before the first `motion_ended` since `open()` and between `motion_started()` and the next
  `motion_ended` (V15), so a loop that does not report its motions gets no frames; probe scripts construct with
  `require_motion_end=False` and every frame says so (`checks.motion_gate`);
- refuses a frozen frame (V6): a frame number not above the last one, or colour and depth equal to the last frame's;
- sets fixed manual exposure and gain per sensor from the profile, reads them back and refuses a mismatch (V7,
  V12, #111), and records the set values and each frame's metadata exposure and gain;
- records a light check per frame (saturated fraction, mean, a grey patch's mean) and refuses past the profile's
  limits (V8, #111; no limits by default, record only, until the bench measures them);
- applies the depth post-processing the profile chooses per camera, off by default (V10, #147), and records it;
- builds each `CameraModel` from `calib/table-frame-<serial>.json` (V9, #136) and refuses a missing file, a serial
  mismatch, an rms over 0.5 px, an image size not the stream's, or intrinsics more than 1 px off the device's;
  the wrist's file carries `T_flange_cam` (hand-eye) and its pose follows the flange pose read right after each
  frame (V11); the model has the stream's own resolution (the wrist D405 at 640 x 480);
- raises `FrameRefused` with the row's stop code. Whether that ends a run is the loop's: today cell/sorting.py
  swallows it at five `except Exception` sites (FMEA section V preamble; the real-cell runner #189 must make it a
  stop).

Clock. RealSense "global time" maps the camera's hardware clock onto the host's system clock (milliseconds since
the epoch), so `capture_time_ns` and the motion end time the loop passes in are both `time.time_ns()` time.
`capture_time_ns` is the older of the colour and depth frame times (the conservative one for the stale gate).

pyrealsense2 is imported only when a `RealSenseBackend` is made, so the CPU tests and CI never need it; `cell.
calibration` (OpenCV) is not imported either, so the module runs in ~/env_viam, where pyrealsense2 lives.
Versions: requirements-realsense-v1.txt.
"""
from __future__ import annotations

import collections
import copy
import hashlib
import json
import math
import os
import time
from dataclasses import dataclass, field
from typing import Callable, Dict, Iterable, List, Optional, Sequence, Tuple

import numpy as np

from cell.perception_vision import CameraModel

FORMAT = "frames-real-v1"
ROLES = ("overhead", "wrist", "station")
MAX_CALIB_RMS_PX = 0.5          # docs/camera-day.md section 7 check (d), issue #136
INTRINSICS_TOL_PX = 1.0         # calibration K against the device's live intrinsics
FILTER_ORDER = ("decimation", "spatial", "temporal", "hole_filling")    # Intel's recommended order
GLOBAL_TIME = "global_time"
REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEFAULT_CALIB_DIR = os.path.join(REPO, "calib")

#: OpenCV camera (x right, y down, z forward) in a USD camera frame (looks down -z, y up): the same matrix as
#: cell.calibration.T_USD_FROM_CV, repeated here so this module needs no OpenCV (tests check they agree).
T_USD_FROM_CV = np.diag([1.0, -1.0, -1.0, 1.0])

#: last_meta's keys. The recorder (#140) and the cell page (#188) read them; add, never rename or remove.
META_KEYS = ("format", "camera", "role", "serial", "model", "capture_time_ns", "colour_time_ns", "depth_time_ns",
             "time_domain", "host_time_ns", "latency_ms", "frame_number", "depth_frame_number", "colour", "depth",
             "filters", "intrinsics", "calibration_id", "depth_scale", "firmware", "usb", "mode", "light",
             "checks", "flange_pose")


# ---------------------------------------------------------------------------------------------------------------
# refusals
# ---------------------------------------------------------------------------------------------------------------

class FrameRefused(RuntimeError):
    """A refusal of the frame source, with the stop code of its FMEA row (section V). At start the runner does not
    start; during a run it is raised after the re-captures of V5, V6, V8 run out (V15 at once), and the loop must
    treat it as a stop (not yet: cell/sorting.py swallows it at five sites, #189)."""

    CODES = {
        "camera_missing": "V1", "camera_unexpected": "V2", "camera_model": "V2", "camera_serial": "V2",
        "usb_link": "V3", "time_domain": "V4", "frame_stale": "V5", "frame_frozen": "V6", "camera_settings": "V7",
        "frame_light": "V8", "calibration_missing": "V9", "calibration_serial": "V9", "calibration_rms": "V9",
        "calibration_size": "V9", "calibration_intrinsics": "V9", "calibration_kind": "V9", "frame_timeout": "V13",
        "motion_unknown": "V15", "depth_scale": "V16", "camera_mode": "V17",
    }

    def __init__(self, code: str, message: str, camera: Optional[str] = None):
        if code not in self.CODES:
            raise ValueError(f"unknown frame refusal code {code!r}")
        self.code, self.camera, self.row = code, camera, self.CODES[code]
        super().__init__(f"{code} ({self.row}){' ' + camera if camera else ''}: {message}")


# ---------------------------------------------------------------------------------------------------------------
# the cell profile's camera section
# ---------------------------------------------------------------------------------------------------------------

@dataclass
class SensorSettings:
    """Exposure in microseconds, gain in the device's units; None leaves the device's own (auto) setting, which is
    recorded as such. `white_balance` (kelvin, colour only) and `emitter` (depth only) likewise."""
    exposure_us: Optional[float] = None
    gain: Optional[float] = None
    white_balance: Optional[float] = None
    emitter: Optional[bool] = None

    @classmethod
    def from_dict(cls, d: Optional[dict], where: str) -> "SensorSettings":
        d = dict(d or {})
        unknown = set(d) - {"exposure_us", "gain", "white_balance", "emitter"}
        if unknown:
            raise ValueError(f"{where}: unknown settings {sorted(unknown)}")
        s = cls(**d)
        for k in ("exposure_us", "gain", "white_balance"):
            v = getattr(s, k)
            if v is not None and (not isinstance(v, (int, float)) or isinstance(v, bool) or v < 0):
                raise ValueError(f"{where}: {k} must be a non-negative number or null, not {v!r}")
        return s

    def as_dict(self) -> dict:
        return {"exposure_us": self.exposure_us, "gain": self.gain, "white_balance": self.white_balance,
                "emitter": self.emitter}


@dataclass
class CameraSpec:
    """One camera of the cell profile's `cameras` section (the format is in docs and in
    profiles/cell-profile-cameras-v1.json; #184 folds it into the one cell profile)."""
    name: str
    role: str
    serial: str
    model: str                                  # product name part, e.g. "D455": the device's name must contain it
    width: int                                  # the colour stream's mode (aligned depth comes out at this size)
    height: int
    fps: int
    depth: bool = True                          # False: colour only (the station D405)
    depth_width: Optional[int] = None           # the depth stream's mode; None: the colour mode (V17)
    depth_height: Optional[int] = None
    crop: Optional[Tuple[int, int]] = None      # centred crop of colour and aligned depth, (w, h)
    colour: SensorSettings = field(default_factory=SensorSettings)
    depth_settings: SensorSettings = field(default_factory=SensorSettings)
    filters: Dict[str, Optional[dict]] = field(default_factory=dict)
    calibration: Optional[str] = None           # a path; None: <calib_dir>/table-frame-<serial>.json; "device": intrinsics only
    min_usb: Optional[float] = None             # refuse a link below this USB version (3.0)
    settle_ms: Optional[float] = None           # a frame must be this much younger than the motion end; None: the
                                                # minimum (min_settle_ms), and the loader refuses less (V5)
    stale_retries: int = 3
    frozen_retries: int = 1
    light_retries: int = 1
    timeout_ms: int = 2000
    warmup_frames: int = 15                     # frames streamed and dropped at open (exposure settles)
    saturation_level: int = 250                 # a pixel is saturated when its brightest channel reaches this
    max_saturated_fraction: Optional[float] = None
    grey_patch: Optional[dict] = None           # {"box": [u0, v0, u1, v1], "mean": m, "tol": t} in output pixels

    def __post_init__(self):
        if self.settle_ms is None:
            self.settle_ms = self.min_settle_ms
        elif self.settle_ms < self.min_settle_ms - 1e-9:
            raise ValueError(f"camera {self.name}: settle_ms {self.settle_ms} is under one frame period plus the "
                             f"exposure ({self.min_settle_ms:.1f} ms at {self.fps} fps): a frame exposed across the "
                             "motion end would pass the stale gate (FMEA V5)")

    @property
    def out_size(self) -> Tuple[int, int]:
        return tuple(self.crop) if self.crop else (self.width, self.height)

    @property
    def depth_mode(self) -> Optional[Tuple[int, int]]:
        if not self.depth:
            return None
        return (self.depth_width or self.width, self.depth_height or self.height)

    @property
    def min_settle_ms(self) -> float:
        """One frame period (the clock mapping and the timestamp's place in the exposure) plus the longest manual
        exposure; with auto exposure, which cannot exceed a frame period, two frame periods."""
        period = 1000.0 / self.fps
        exp = [s.exposure_us for s in (self.colour, self.depth_settings if self.depth else None)
               if s is not None and s.exposure_us is not None]
        auto = self.colour.exposure_us is None or (self.depth and self.depth_settings.exposure_us is None)
        longest = max([e / 1000.0 for e in exp] + ([period] if auto else []))
        return period + longest

    @classmethod
    def from_dict(cls, name: str, d: dict) -> "CameraSpec":
        where = f"camera {name}"
        d = dict(d)
        known = {"role", "serial", "model", "width", "height", "fps", "depth", "depth_width", "depth_height", "crop",
                 "colour", "depth_settings",
                 "filters", "calibration", "min_usb", "settle_ms", "stale_retries", "frozen_retries", "light_retries",
                 "timeout_ms", "warmup_frames", "saturation_level", "max_saturated_fraction", "grey_patch", "note"}
        unknown = set(d) - known
        if unknown:
            raise ValueError(f"{where}: unknown keys {sorted(unknown)}")
        for k in ("role", "serial", "model", "width", "height", "fps"):
            if d.get(k) in (None, ""):
                raise ValueError(f"{where}: {k} is required")
        if d["role"] not in ROLES:
            raise ValueError(f"{where}: role {d['role']!r} is not one of {ROLES}")
        serial = str(d["serial"])
        if not serial.isdigit():
            raise ValueError(f"{where}: serial {serial!r} is not a RealSense serial (digits)")
        filters = dict(d.get("filters") or {})
        bad = set(filters) - set(FILTER_ORDER)
        if bad:
            raise ValueError(f"{where}: unknown filters {sorted(bad)} (known: {FILTER_ORDER})")
        for k, v in filters.items():
            if v not in (None, False) and not isinstance(v, dict):
                raise ValueError(f"{where}: filter {k} must be null, false or a dict of options")
        crop = d.get("crop")
        if crop is not None:
            crop = (int(crop[0]), int(crop[1]))
            if crop[0] > int(d["width"]) or crop[1] > int(d["height"]) or min(crop) <= 0:
                raise ValueError(f"{where}: crop {crop} does not fit {d['width']}x{d['height']}")
        dw, dh = d.get("depth_width"), d.get("depth_height")
        if (dw is None) != (dh is None):
            raise ValueError(f"{where}: give depth_width and depth_height together")
        if dw is not None and not d.get("depth", True):
            raise ValueError(f"{where}: a depth mode on a colour-only camera")
        spec = cls(name=name, role=d["role"], serial=serial, model=str(d["model"]), width=int(d["width"]),
                   height=int(d["height"]), fps=int(d["fps"]), depth=bool(d.get("depth", True)), crop=crop,
                   depth_width=None if dw is None else int(dw), depth_height=None if dh is None else int(dh),
                   colour=SensorSettings.from_dict(d.get("colour"), where + " colour"),
                   depth_settings=SensorSettings.from_dict(d.get("depth_settings"), where + " depth_settings"),
                   filters={k: (v or None) for k, v in filters.items()}, calibration=d.get("calibration"),
                   min_usb=None if d.get("min_usb") is None else float(d["min_usb"]),
                   settle_ms=None if d.get("settle_ms") is None else float(d["settle_ms"]), stale_retries=int(d.get("stale_retries", 3)),
                   frozen_retries=int(d.get("frozen_retries", 1)), light_retries=int(d.get("light_retries", 1)),
                   timeout_ms=int(d.get("timeout_ms", 2000)), warmup_frames=int(d.get("warmup_frames", 15)),
                   saturation_level=int(d.get("saturation_level", 250)),
                   max_saturated_fraction=d.get("max_saturated_fraction"), grey_patch=d.get("grey_patch"))
        if not spec.depth and any(spec.filters.values()):
            raise ValueError(f"{where}: depth filters on a colour-only camera")

        if spec.grey_patch is not None:
            g = spec.grey_patch
            if not (isinstance(g, dict) and len(g.get("box", ())) == 4 and "mean" in g and "tol" in g):
                raise ValueError(f"{where}: grey_patch needs box [u0, v0, u1, v1], mean and tol")
        return spec


@dataclass
class CameraProfile:
    cameras: Dict[str, CameraSpec]
    unexpected_devices: str = "refuse"      # "refuse" or "ignore" a connected RealSense the profile does not name
    calibration_dir: str = DEFAULT_CALIB_DIR
    source: Optional[str] = None
    sha256: Optional[str] = None

    def by_role(self, role: str) -> List[CameraSpec]:
        return [c for c in self.cameras.values() if c.role == role]


def load_profile(profile, base_dir: Optional[str] = None) -> CameraProfile:
    """The `cameras` section of a cell profile: a path to a JSON file, or the loaded dict. Serials must be unique;
    names are the frame names the loop uses (`camera_name` in the frames contract)."""
    source = sha = None
    if isinstance(profile, (str, os.PathLike)):
        source = os.path.abspath(str(profile))
        raw = open(source, "rb").read()
        sha = hashlib.sha256(raw).hexdigest()
        profile = json.loads(raw)
        base_dir = base_dir or os.path.dirname(source)
    data = profile.get("cameras_section", profile)
    cams = data.get("cameras")
    if not isinstance(cams, dict) or not cams:
        raise ValueError("cell profile: no cameras")
    specs = {name: CameraSpec.from_dict(name, d) for name, d in cams.items()}
    serials = [s.serial for s in specs.values()]
    dup = sorted({s for s in serials if serials.count(s) > 1})
    if dup:
        raise ValueError(f"cell profile: serial(s) {dup} named twice")
    unexpected = data.get("unexpected_devices", "refuse")
    if unexpected not in ("refuse", "ignore"):
        raise ValueError("cell profile: unexpected_devices must be 'refuse' or 'ignore'")
    cdir = data.get("calibration_dir", "calib")
    if not os.path.isabs(cdir):
        cdir = os.path.join(REPO, cdir)
    return CameraProfile(specs, unexpected, cdir, source, sha)


# ---------------------------------------------------------------------------------------------------------------
# calibration (#136)
# ---------------------------------------------------------------------------------------------------------------

def rpy_matrix(roll_deg: float, pitch_deg: float, yaw_deg: float) -> np.ndarray:
    """R = Rz(yaw) @ Ry(pitch) @ Rx(roll), the xArm convention of cell.calibration.rpy_to_matrix."""
    r, p, y = (math.radians(v) for v in (roll_deg, pitch_deg, yaw_deg))
    Rx = np.array([[1, 0, 0], [0, math.cos(r), -math.sin(r)], [0, math.sin(r), math.cos(r)]])
    Ry = np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])
    Rz = np.array([[math.cos(y), -math.sin(y), 0], [math.sin(y), math.cos(y), 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def flange_from_xarm_pose(pose) -> np.ndarray:
    """An xArm SDK pose [x, y, z (mm), roll, pitch, yaw (deg)] to T_base_flange in metres (as
    cell.calibration.matrix_from_xarm_pose)."""
    T = np.eye(4)
    T[:3, :3] = rpy_matrix(*[float(v) for v in pose[3:6]])
    T[:3, 3] = np.asarray(pose[:3], dtype=float) / 1000.0
    return T


def rowvec_from_T_base_cam(T_base_cam) -> np.ndarray:
    """T_base_cam (OpenCV camera frame, column vectors) to the USD camera-to-world in the row-vector layout that
    CameraModel takes (what calib-table-v1.py writes as camera_world_rowvec)."""
    return (np.asarray(T_base_cam, dtype=float) @ T_USD_FROM_CV).T


def distortion_px(K, dist, size) -> float:
    """The largest displacement (px) Brown-Conrady distortion `dist` (k1, k2, p1, p2, k3) makes at the image's
    corners and edge midpoints: what a pinhole CameraModel ignores (FMEA V14)."""
    k = list(np.asarray(dist if dist is not None else [], dtype=float).reshape(-1)) + [0.0] * 5
    k1, k2, p1, p2, k3 = k[:5]
    K = np.asarray(K, dtype=float)
    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    w, h = size
    worst = 0.0
    for u in (0.0, (w - 1) / 2, w - 1.0):
        for v in (0.0, (h - 1) / 2, h - 1.0):
            x, y = (u - cx) / fx, (v - cy) / fy
            r2 = x * x + y * y
            radial = 1 + k1 * r2 + k2 * r2 * r2 + k3 * r2 ** 3
            xd = x * radial + 2 * p1 * x * y + p2 * (r2 + 2 * x * x)
            yd = y * radial + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y
            worst = max(worst, math.hypot((xd - x) * fx, (yd - y) * fy))
    return float(worst)


@dataclass
class Calibration:
    kind: str                                   # "fixed" (T_base_cam), "wrist" (T_flange_cam) or "device" (intrinsics only)
    calibration_id: str
    K: np.ndarray
    dist: np.ndarray
    size: Tuple[int, int]
    rms_px: Optional[float]
    distortion_px: float
    T_base_cam: Optional[np.ndarray] = None
    T_flange_cam: Optional[np.ndarray] = None
    path: Optional[str] = None

    def model(self) -> CameraModel:
        """A CameraModel at the stream's resolution; a wrist model's pose is set per frame (`pose_for`)."""
        world = rowvec_from_T_base_cam(self.T_base_cam) if self.T_base_cam is not None else np.eye(4)
        return CameraModel.from_intrinsics(self.K[0, 0], self.K[1, 1], self.K[0, 2], self.K[1, 2], world,
                                           res=tuple(self.size))

    def rowvec_for_flange(self, T_base_flange) -> np.ndarray:
        return rowvec_from_T_base_cam(np.asarray(T_base_flange, dtype=float) @ self.T_flange_cam)

    def intrinsics(self) -> dict:
        return {"fx": float(self.K[0, 0]), "fy": float(self.K[1, 1]), "cx": float(self.K[0, 2]),
                "cy": float(self.K[1, 2]), "width": int(self.size[0]), "height": int(self.size[1]),
                "dist": [float(v) for v in np.asarray(self.dist).reshape(-1)], "distortion_px": self.distortion_px,
                "calibration_id": self.calibration_id, "kind": self.kind, "rms_px": self.rms_px}


def calibration_path(spec: CameraSpec, calib_dir: str) -> str:
    if spec.calibration and spec.calibration != "device":
        p = spec.calibration
        return p if os.path.isabs(p) else os.path.join(REPO, p)
    return os.path.join(calib_dir, f"table-frame-{spec.serial}.json")


def device_calibration(spec: CameraSpec, device_intrinsics: dict) -> Calibration:
    """Intrinsics only, from the device (crop applied), identity pose: the station camera (colour, no pose needed)
    and the probe script; never the loop's overhead or wrist camera."""
    K = crop_K(intrinsics_K(device_intrinsics), spec)
    dist = np.asarray(device_intrinsics.get("coeffs", [0.0] * 5), dtype=float)
    return Calibration("device", f"device-intrinsics-{spec.serial}", K, dist, spec.out_size, None,
                       distortion_px(K, dist, spec.out_size))


def intrinsics_K(d: dict) -> np.ndarray:
    return np.array([[float(d["fx"]), 0.0, float(d["ppx"])], [0.0, float(d["fy"]), float(d["ppy"])], [0, 0, 1.0]])


def crop_K(K: np.ndarray, spec: CameraSpec) -> np.ndarray:
    K = np.array(K, dtype=float)
    if spec.crop:
        K[0, 2] -= (spec.width - spec.crop[0]) // 2
        K[1, 2] -= (spec.height - spec.crop[1]) // 2
    return K


def load_calibration(spec: CameraSpec, calib_dir: str = DEFAULT_CALIB_DIR, device_intrinsics: Optional[dict] = None,
                     max_rms_px: float = MAX_CALIB_RMS_PX, tol_px: float = INTRINSICS_TOL_PX) -> Calibration:
    """The camera's calibration file (`calib/table-frame-<serial>.json`, written by calib-table-v1.py for a fixed
    camera; the wrist's carries T_flange_cam from arm day's hand-eye solve instead of T_base_cam). Refuses (V9) a
    missing file, a serial mismatch, an rms over `max_rms_px` or none recorded, an image size not the stream's
    output size, a file of the wrong kind for the role, and, given the device's live intrinsics, a K more than
    `tol_px` off them."""
    if spec.calibration == "device":
        if spec.role != "station":
            raise FrameRefused("calibration_kind", "intrinsics-only calibration is for the station camera only", spec.name)
        if device_intrinsics is None:
            raise FrameRefused("calibration_missing", "no device intrinsics for an intrinsics-only calibration", spec.name)
        return device_calibration(spec, device_intrinsics)
    path = calibration_path(spec, calib_dir)
    if not os.path.isfile(path):
        raise FrameRefused("calibration_missing", f"no calibration file {path}", spec.name)
    raw = open(path, "rb").read()
    data = json.loads(raw)
    cal_id = f"{os.path.basename(path)}@{hashlib.sha256(raw).hexdigest()[:12]}"
    if str(data.get("serial", "")) != spec.serial:
        raise FrameRefused("calibration_serial", f"{os.path.basename(path)} is for serial {data.get('serial')!r}, "
                           f"the camera is {spec.serial}", spec.name)
    rms = data.get("reproj_rms_px")
    if rms is None or not math.isfinite(float(rms)):
        raise FrameRefused("calibration_rms", f"{os.path.basename(path)} records no reprojection rms", spec.name)
    if float(rms) > max_rms_px:
        raise FrameRefused("calibration_rms", f"reprojection rms {float(rms):.3f} px over {max_rms_px} px", spec.name)
    size = tuple(int(v) for v in data.get("image_size", ()))
    if size != tuple(spec.out_size):
        raise FrameRefused("calibration_size", f"calibrated at {size}, the stream gives {spec.out_size}", spec.name)
    K = np.asarray(data["K"], dtype=float)
    dist = np.asarray(data.get("dist", [0.0] * 5), dtype=float)
    if device_intrinsics is not None:
        Kd = crop_K(intrinsics_K(device_intrinsics), spec)
        off = float(np.max(np.abs(np.array([K[0, 0] - Kd[0, 0], K[1, 1] - Kd[1, 1], K[0, 2] - Kd[0, 2], K[1, 2] - Kd[1, 2]]))))
        if off > tol_px:
            raise FrameRefused("calibration_intrinsics", f"K is {off:.2f} px off the device's intrinsics (tolerance "
                               f"{tol_px} px): another mode, crop or camera", spec.name)
    T_base = data.get("T_base_cam")
    T_flange = data.get("T_flange_cam")
    if spec.role == "wrist":
        if T_flange is None:
            raise FrameRefused("calibration_kind", f"{os.path.basename(path)} has no T_flange_cam (the wrist needs the "
                               "hand-eye result)", spec.name)
        kind = "wrist"
    else:
        if T_base is None:
            raise FrameRefused("calibration_kind", f"{os.path.basename(path)} has no T_base_cam", spec.name)
        kind = "fixed"
    return Calibration(kind, cal_id, K, dist, size, float(rms), distortion_px(K, dist, size),
                       None if T_base is None else np.asarray(T_base, dtype=float),
                       None if T_flange is None else np.asarray(T_flange, dtype=float), path)


# ---------------------------------------------------------------------------------------------------------------
# backends: the device layer (pyrealsense2, or a fake for tests)
# ---------------------------------------------------------------------------------------------------------------

@dataclass
class RawFrame:
    """One aligned frame as the backend delivers it, before crop and checks."""
    rgb: np.ndarray                         # (H, W, 3) uint8
    depth: Optional[np.ndarray]             # (H, W) uint16 aligned to colour, None for colour only
    frame_number: int
    depth_frame_number: Optional[int]
    colour_time_ns: int
    depth_time_ns: Optional[int]
    time_domain: str
    host_time_ns: int
    colour_meta: dict = field(default_factory=dict)   # exposure_us, gain from the frame metadata (None: not reported)
    depth_meta: dict = field(default_factory=dict)


class RealSenseBackend:
    """Devices and streams through pyrealsense2 (imported here, not at module import)."""

    def __init__(self):
        import pyrealsense2 as rs
        self.rs = rs
        self.ctx = rs.context()
        self.version = getattr(rs, "__version__", None)

    def devices(self) -> Dict[str, dict]:
        rs, out = self.rs, {}
        for d in self.ctx.query_devices():
            def info(key, default=None):
                return d.get_info(key) if d.supports(key) else default
            out[info(rs.camera_info.serial_number)] = {
                "name": info(rs.camera_info.name), "firmware": info(rs.camera_info.firmware_version),
                "usb": info(rs.camera_info.usb_type_descriptor), "port": info(rs.camera_info.physical_port),
                "product_line": info(rs.camera_info.product_line)}
        return out

    def open(self, spec: CameraSpec) -> "RealSenseStream":
        return RealSenseStream(self, spec)


class RealSenseStream:
    """One camera streaming colour (and depth aligned to colour) at the profile's mode, with manual exposure and
    gain set and read back, and the profile's depth filters."""

    def __init__(self, backend: RealSenseBackend, spec: CameraSpec):
        rs = self.rs = backend.rs
        self.spec = spec
        self.pipe = rs.pipeline(backend.ctx)
        cfg = rs.config()
        cfg.enable_device(spec.serial)
        cfg.enable_stream(rs.stream.color, spec.width, spec.height, rs.format.rgb8, spec.fps)
        if spec.depth:
            dw, dh = spec.depth_mode
            cfg.enable_stream(rs.stream.depth, dw, dh, rs.format.z16, spec.fps)
        try:
            self.profile = self.pipe.start(cfg)
        except RuntimeError as exc:
            depth = f" + depth {spec.depth_mode[0]}x{spec.depth_mode[1]}" if spec.depth else ""
            raise FrameRefused("camera_mode", f"cannot stream colour {spec.width}x{spec.height}{depth} at {spec.fps} "
                               f"fps: {exc}", spec.name)
        try:
            self._setup(backend)
        except Exception:
            self.close()                  # a refusal after the start must not leave the camera streaming
            raise

    def _setup(self, backend: RealSenseBackend):
        rs, spec = self.rs, self.spec
        dev = self.profile.get_device()
        self.device = dev

        def info(key):
            return dev.get_info(key) if dev.supports(key) else None
        cs = self.profile.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
        streams = {}
        for key, st in (("colour", rs.stream.color), ("depth", rs.stream.depth if spec.depth else None)):
            if st is not None:
                vp = self.profile.get_stream(st).as_video_stream_profile()
                streams[key] = [int(vp.width()), int(vp.height()), int(vp.fps())]
        self.colour_sensor = next(s for s in dev.query_sensors()
                                  if any(p.stream_type() == rs.stream.color for p in s.get_stream_profiles()))
        self.depth_sensor = dev.first_depth_sensor() if spec.depth else None
        shared = self.depth_sensor is not None and \
            self.colour_sensor.get_info(rs.camera_info.name) == self.depth_sensor.get_info(rs.camera_info.name)
        if not spec.depth:            # the D405's colour comes from its stereo module: one sensor either way
            shared = "stereo" in (self.colour_sensor.get_info(rs.camera_info.name) or "").lower()
        self.settings = self._apply_settings(shared)
        self.filters, self.filter_record = self._build_filters()
        self.align = rs.align(rs.stream.color) if spec.depth else None
        self.info = {
            "serial": info(rs.camera_info.serial_number), "name": info(rs.camera_info.name),
            "firmware": info(rs.camera_info.firmware_version), "usb": info(rs.camera_info.usb_type_descriptor),
            "port": info(rs.camera_info.physical_port),
            "depth_scale": float(self.depth_sensor.get_depth_scale()) if self.depth_sensor is not None else None,
            "intrinsics": {"width": cs.width, "height": cs.height, "fx": cs.fx, "fy": cs.fy, "ppx": cs.ppx, "ppy": cs.ppy,
                           "model": str(cs.model).split(".")[-1], "coeffs": [float(c) for c in cs.coeffs]},
            "settings": self.settings, "shared_sensor": bool(shared), "filters": self.filter_record,
            "sdk": backend.version, "streams": streams,
        }

    # --- exposure, gain, white balance, emitter (#111) ---
    def _set(self, sensor, option, value):
        rs = self.rs
        if not sensor.supports(option):
            raise FrameRefused("camera_settings", f"{sensor.get_info(rs.camera_info.name)} has no option {option}",
                               self.spec.name)
        rng = sensor.get_option_range(option)
        if not (rng.min <= value <= rng.max):
            raise FrameRefused("camera_settings", f"{option} {value} outside the device's range {rng.min}..{rng.max}",
                               self.spec.name)
        sensor.set_option(option, value)
        got = sensor.get_option(option)
        if abs(got - value) > max(rng.step, 1e-6):
            raise FrameRefused("camera_settings", f"{option} set {value}, reads back {got}", self.spec.name)
        return got

    def _apply_one(self, sensor, s: SensorSettings, exposure_unit_us: float, colour: bool) -> dict:
        rs, out = self.rs, {}
        manual = s.exposure_us is not None or s.gain is not None
        if sensor.supports(rs.option.enable_auto_exposure):
            if manual:
                self._set(sensor, rs.option.enable_auto_exposure, 0)
            out["auto_exposure"] = bool(sensor.get_option(rs.option.enable_auto_exposure))
        if s.exposure_us is not None:
            out["exposure_option"] = self._set(sensor, rs.option.exposure, round(s.exposure_us / exposure_unit_us))
        if s.gain is not None:
            out["gain_option"] = self._set(sensor, rs.option.gain, s.gain)
        if colour and s.white_balance is not None:
            self._set(sensor, rs.option.enable_auto_white_balance, 0)
            out["white_balance"] = self._set(sensor, rs.option.white_balance, s.white_balance)
        if colour and sensor.supports(rs.option.enable_auto_white_balance):
            out["auto_white_balance"] = bool(sensor.get_option(rs.option.enable_auto_white_balance))
        if not colour and s.emitter is not None and sensor.supports(rs.option.emitter_enabled):
            out["emitter"] = bool(self._set(sensor, rs.option.emitter_enabled, 1 if s.emitter else 0))
        elif not colour and sensor.supports(rs.option.emitter_enabled):
            out["emitter"] = bool(sensor.get_option(rs.option.emitter_enabled))
        for opt, key in ((rs.option.exposure, "exposure_read"), (rs.option.gain, "gain_read")):
            if sensor.supports(opt):
                out[key] = float(sensor.get_option(opt))
        out["exposure_unit_us"] = exposure_unit_us
        return out

    def _apply_settings(self, shared: bool) -> dict:
        rs, spec = self.rs, self.spec
        # A separate RGB sensor (UVC) counts exposure in 100 us steps; the stereo module (depth, and the D405's colour) in us.
        colour_unit = 1.0 if shared else 100.0
        if shared and spec.depth:
            a, b = spec.colour.as_dict(), spec.depth_settings.as_dict()
            for k in ("exposure_us", "gain"):
                if a[k] is not None and b[k] is not None and a[k] != b[k]:
                    raise FrameRefused("camera_settings", f"colour and depth share one sensor on this camera; the profile "
                                       f"asks {k} {a[k]} and {b[k]} (FMEA V12)", spec.name)
        out = {"colour": self._apply_one(self.colour_sensor, spec.colour, colour_unit, colour=True)}
        if self.depth_sensor is not None:
            ds = spec.depth_settings
            if shared:       # one sensor: the colour's values stand unless the depth block names them
                ds = SensorSettings(ds.exposure_us if ds.exposure_us is not None else spec.colour.exposure_us,
                                    ds.gain if ds.gain is not None else spec.colour.gain, None, ds.emitter)
            out["depth"] = self._apply_one(self.depth_sensor, ds, 1.0, colour=False)
        return out

    # --- depth post-processing (#147) ---
    def _build_filters(self):
        rs, chain, record = self.rs, [], {}
        makers = {"decimation": rs.decimation_filter, "spatial": rs.spatial_filter, "temporal": rs.temporal_filter,
                  "hole_filling": rs.hole_filling_filter}
        wanted = [k for k in FILTER_ORDER if self.spec.filters.get(k)]
        smooth = [k for k in wanted if k in ("spatial", "temporal")]      # these two run in disparity space
        for k in FILTER_ORDER:
            opts = self.spec.filters.get(k)
            if not opts:
                record[k] = None
                continue
            f = makers[k]()
            applied = {}
            supported = set(f.get_supported_options())      # a filter's supports() takes camera_info only
            for name, value in opts.items():
                opt = getattr(rs.option, name, None)
                if opt is None or opt not in supported:
                    raise FrameRefused("camera_settings", f"filter {k} has no option {name}", self.spec.name)
                f.set_option(opt, float(value))
                applied[name] = float(f.get_option(opt))
            record[k] = applied
            if smooth and k == smooth[0]:
                chain.append(("to_disparity", rs.disparity_transform(True)))
            chain.append((k, f))
            if smooth and k == smooth[-1]:
                chain.append(("to_depth", rs.disparity_transform(False)))
        return chain, record

    def _newest(self, timeout_ms: int):
        frames = None
        while True:                       # drain the queue: keep the newest frameset already waiting
            f = self.pipe.poll_for_frames()
            if not f:
                break
            frames = f
        if frames is None:
            ok, frames = self.pipe.try_wait_for_frames(timeout_ms)
            if not ok:
                raise FrameRefused("frame_timeout", f"no frame in {timeout_ms} ms", self.spec.name)
        return frames

    def grab(self, timeout_ms: int) -> RawFrame:
        frames = self._newest(timeout_ms)
        return self.process(frames, time.time_ns())

    def process(self, frames, host: int) -> RawFrame:
        """A frameset from the pipeline through the filters and the alignment to a RawFrame (separate from the
        acquisition so it can be exercised on software-device frames, tests/test_frames_real_rs.py)."""
        rs = self.rs
        for _, f in self.filters:
            frames = f.process(frames).as_frameset()
        if self.align is not None:
            frames = self.align.process(frames)
        c = frames.get_color_frame()
        d = frames.get_depth_frame() if self.spec.depth else None
        if not c or (self.spec.depth and not d):
            raise FrameRefused("frame_timeout", "frameset without colour or depth", self.spec.name)

        def meta(fr, unit_us):
            out = {}
            for key, md in (("exposure_us", rs.frame_metadata_value.actual_exposure),
                            ("gain", rs.frame_metadata_value.gain_level)):
                out[key] = float(fr.get_frame_metadata(md)) if fr.supports_frame_metadata(md) else None
            if out["exposure_us"] is not None:
                out["exposure_us"] *= unit_us
            return out
        cu = self.settings["colour"]["exposure_unit_us"]
        return RawFrame(
            rgb=np.asanyarray(c.get_data()).copy(),
            depth=np.asanyarray(d.get_data()).copy() if d else None,
            frame_number=int(c.get_frame_number()), depth_frame_number=int(d.get_frame_number()) if d else None,
            colour_time_ns=int(round(c.get_timestamp() * 1e6)),
            depth_time_ns=int(round(d.get_timestamp() * 1e6)) if d else None,
            time_domain=str(c.get_frame_timestamp_domain()).split(".")[-1], host_time_ns=host,
            colour_meta=meta(c, cu), depth_meta=meta(d, 1.0) if d else {})

    def close(self):
        try:
            self.pipe.stop()
        except RuntimeError:
            pass


class FakeBackend:
    """A device layer for tests (here so the recorder's and the cell page's tests can use it too). `devices`:
    serial -> info dict (name, firmware, usb, port); `streams`: serial -> a callable returning the next RawFrame
    (or raising FrameRefused), e.g. `fake_frame_source`; `info`: serial -> stream info overrides."""

    def __init__(self, devices: Dict[str, dict], streams: Dict[str, Callable[[], RawFrame]],
                 info: Optional[Dict[str, dict]] = None):
        self._devices, self._streams, self._info = devices, streams, info or {}
        self.opened: List[str] = []
        self.version = "fake"

    def devices(self) -> Dict[str, dict]:
        return {k: dict(v) for k, v in self._devices.items()}

    def open(self, spec: CameraSpec) -> "FakeStream":
        self.opened.append(spec.serial)
        return FakeStream(spec, self._devices[spec.serial], self._streams[spec.serial], self._info.get(spec.serial, {}))


class FakeStream:
    def __init__(self, spec, device, source, info):
        fx = fy = spec.width / (2 * math.tan(math.radians(87.0) / 2))
        settings = {"colour": {"auto_exposure": spec.colour.exposure_us is None, "exposure_unit_us": 100.0},
                    "depth": {"auto_exposure": spec.depth_settings.exposure_us is None, "exposure_unit_us": 1.0}}
        for block, s in (("colour", spec.colour), ("depth", spec.depth_settings)):
            if s.exposure_us is not None:
                settings[block]["exposure_read"] = float(s.exposure_us / settings[block]["exposure_unit_us"])
            if s.gain is not None:
                settings[block]["gain_read"] = float(s.gain)
        self.info = {"serial": spec.serial, "name": device.get("name"), "firmware": device.get("firmware"),
                     "usb": device.get("usb"), "port": device.get("port"), "depth_scale": 0.001 if spec.depth else None,
                     "intrinsics": {"width": spec.width, "height": spec.height, "fx": fx, "fy": fy,
                                    "ppx": (spec.width - 1) / 2, "ppy": (spec.height - 1) / 2,
                                    "model": "brown_conrady", "coeffs": [0.0] * 5},
                     "settings": settings, "shared_sensor": False,
                     "filters": {k: (spec.filters.get(k) or None) for k in FILTER_ORDER}, "sdk": "fake",
                     "streams": dict({"colour": [spec.width, spec.height, spec.fps]},
                                     **({"depth": [*spec.depth_mode, spec.fps]} if spec.depth else {}))}
        self.info.update(info)
        self.source, self.closed = source, False

    def grab(self, timeout_ms: int) -> RawFrame:
        return self.source()

    def close(self):
        self.closed = True


def fake_frame_source(width: int, height: int, t0_ns: Optional[int] = None, dt_ns: int = 33_333_333,
                      first_number: int = 1, depth_mm: int = 1200, seed: int = 0, colour: Tuple[int, int, int] = (120, 110, 100),
                      clock: Optional[Callable[[], int]] = None, depth: bool = True) -> Callable[[], RawFrame]:
    """A camera that delivers a new frame per call: frame numbers count up, times step by dt_ns from t0_ns (default
    now), the colour is `colour` with a little noise and the depth `depth_mm` with a little noise, so two frames are
    never equal. `clock` gives the host receipt time (default: capture time + 20 ms)."""
    rng = np.random.default_rng(seed)
    state = {"n": first_number, "t": time.time_ns() if t0_ns is None else t0_ns}

    def grab() -> RawFrame:
        n, t = state["n"], state["t"]
        state["n"], state["t"] = n + 1, t + dt_ns
        rgb = np.clip(np.asarray(colour, dtype=np.int16) + rng.integers(-3, 4, (height, width, 3)), 0, 255).astype(np.uint8)
        dep = (depth_mm + rng.integers(-2, 3, (height, width))).astype(np.uint16) if depth else None
        return RawFrame(rgb, dep, n, n if depth else None, t, t if depth else None, GLOBAL_TIME,
                        clock() if clock else t + 20_000_000, {"exposure_us": 10000.0, "gain": 64.0},
                        {"exposure_us": 8500.0, "gain": 16.0} if depth else {})
    return grab


# ---------------------------------------------------------------------------------------------------------------
# the frame source
# ---------------------------------------------------------------------------------------------------------------

def _usb_version(text) -> Optional[float]:
    try:
        return float(str(text).strip())
    except (TypeError, ValueError):
        return None


def check_devices(profile: CameraProfile, devices: Dict[str, dict], names: Optional[Iterable[str]] = None) -> None:
    """V1 and V2 at the rig level: every camera of `names` (default all) is connected, and no RealSense the profile
    does not name is (unless the profile says to ignore them)."""
    wanted = [profile.cameras[n] for n in (names or profile.cameras)]
    missing = [f"{c.name} ({c.serial})" for c in wanted if c.serial not in devices]
    if missing:
        raise FrameRefused("camera_missing", f"not connected: {', '.join(missing)}; connected: {sorted(devices) or 'none'}")
    known = {c.serial for c in profile.cameras.values()}
    extra = sorted(set(devices) - known)
    if extra and profile.unexpected_devices == "refuse":
        raise FrameRefused("camera_unexpected", f"connected but not in the cell profile: "
                           f"{[(s, devices[s].get('name')) for s in extra]}")


class RealFrames:
    """The frame source of one camera (see the module docstring). Call `open()` (or use it as a context manager)
    before the first frame; the loop calls `motion_ended(t_ns)` at the end of every motion that can change the
    scene, and calls the object for a frame. `capture()` gives the dict WristDepthRefiner's `source` takes."""

    def __init__(self, spec: CameraSpec, backend=None, calib_dir: str = DEFAULT_CALIB_DIR,
                 flange_pose: Optional[Callable[[], np.ndarray]] = None, clock_ns: Callable[[], int] = time.time_ns,
                 allow_uncalibrated: bool = False, devices: Optional[Dict[str, dict]] = None,
                 require_motion_end: bool = True):
        if spec.role == "wrist" and flange_pose is None and not allow_uncalibrated:
            raise ValueError(f"{spec.name}: a wrist camera needs flange_pose (a callable giving T_base_flange, m)")
        self.spec, self.name = spec, spec.name
        self._backend, self.calib_dir, self.flange_pose, self.clock_ns = backend, calib_dir, flange_pose, clock_ns
        self.allow_uncalibrated, self._devices = allow_uncalibrated, devices
        self.require_motion_end = bool(require_motion_end)     # False: probe scripts only (V15)
        self.moving = False
        self.stream = None
        self.calibration: Optional[Calibration] = None
        self.model: Optional[CameraModel] = None
        self.info: dict = {}
        self.not_before_ns: Optional[int] = None
        self.last_meta: Optional[dict] = None
        self._last_number: Optional[int] = None
        self._last_rgb = self._last_depth = None
        self.counts = {"frames": 0, "stale": 0, "frozen": 0, "light": 0, "timeout": 0}
        self.check_ms = collections.deque(maxlen=2000)   # per-frame time spent here beyond the backend's grab (ms)

    # --- start ---
    @property
    def backend(self):
        if self._backend is None:
            self._backend = RealSenseBackend()
        return self._backend

    def open(self) -> "RealFrames":
        spec = self.spec
        devices = self._devices if self._devices is not None else self.backend.devices()
        if spec.serial not in devices:
            raise FrameRefused("camera_missing", f"serial {spec.serial} not connected; connected: {sorted(devices) or 'none'}",
                               spec.name)
        dev = devices[spec.serial]
        if spec.model not in str(dev.get("name") or ""):
            raise FrameRefused("camera_model", f"serial {spec.serial} is a {dev.get('name')!r}, the profile says {spec.model}",
                               spec.name)
        if spec.min_usb is not None:
            usb = _usb_version(dev.get("usb"))
            if usb is None or usb < spec.min_usb:
                raise FrameRefused("usb_link", f"USB {dev.get('usb')} link, the profile needs {spec.min_usb} or better",
                                   spec.name)
        self.not_before_ns, self.moving = None, False      # V15: motions count from this open()
        self.stream = self.backend.open(spec)
        try:
            self.info = dict(self.stream.info)
            if str(self.info.get("serial")) != spec.serial:
                raise FrameRefused("camera_serial", f"opened serial {self.info.get('serial')}, asked for {spec.serial}",
                                   spec.name)
            self._check_mode()
            self._check_settings()
            if spec.depth and not (self.info.get("depth_scale") or 0) > 0:
                raise FrameRefused("depth_scale", f"the depth stream reports depth scale {self.info.get('depth_scale')!r}: "
                                   "depth units unknown", spec.name)
            dev_intr = self.info.get("intrinsics")
            try:
                self.calibration = load_calibration(spec, self.calib_dir, dev_intr)
            except FrameRefused as exc:
                if not (self.allow_uncalibrated and exc.code == "calibration_missing"):
                    raise
                self.calibration = device_calibration(spec, dev_intr)
            self.model = self.calibration.model()
            self._static = self._static_meta()
            for _ in range(max(0, spec.warmup_frames)):
                raw = self.stream.grab(spec.timeout_ms)
                self._check_time_domain(raw)
        except Exception:
            self.close()
            raise
        return self

    def _check_mode(self):
        spec, got = self.spec, self.info.get("streams")
        want = {"colour": [spec.width, spec.height, spec.fps]}
        if spec.depth:
            want["depth"] = [*spec.depth_mode, spec.fps]
        if got is None:
            raise FrameRefused("camera_mode", "the stream reports no active modes to check", self.name)
        for k, w in want.items():
            if list(got.get(k) or []) != w:
                raise FrameRefused("camera_mode", f"{k} stream runs at {got.get(k)} (w, h, fps), the profile asks {w}",
                                   self.name)

    def _check_settings(self):
        s = self.info.get("settings") or {}
        for block, want in (("colour", self.spec.colour), ("depth", self.spec.depth_settings)):
            if block == "depth" and not self.spec.depth:
                continue
            got = s.get(block) or {}
            if (want.exposure_us is not None or want.gain is not None) and got.get("auto_exposure"):
                raise FrameRefused("camera_settings", f"{block} auto-exposure still on after setting manual values", self.name)
            unit = got.get("exposure_unit_us", 1.0)
            if want.exposure_us is not None and got.get("exposure_read") is not None and \
                    abs(got["exposure_read"] * unit - want.exposure_us) > max(unit, 0.01 * want.exposure_us):
                raise FrameRefused("camera_settings", f"{block} exposure reads {got['exposure_read'] * unit:.0f} us, "
                                   f"the profile sets {want.exposure_us}", self.name)
            if want.gain is not None and got.get("gain_read") is not None and abs(got["gain_read"] - want.gain) > 1e-6:
                raise FrameRefused("camera_settings", f"{block} gain reads {got['gain_read']}, the profile sets {want.gain}",
                                   self.name)

    def _check_time_domain(self, raw: RawFrame):
        if raw.time_domain != GLOBAL_TIME:
            raise FrameRefused("time_domain", f"frame times are {raw.time_domain!r}, not {GLOBAL_TIME!r}: they cannot be "
                               "compared with the motion end on the host clock", self.name)

    def _static_meta(self) -> dict:
        info, spec = self.info, self.spec
        s = info.get("settings") or {}
        return {
            "model": info.get("name"), "firmware": info.get("firmware"),
            "usb": {"type": info.get("usb"), "port": info.get("port")},
            "depth_scale": info.get("depth_scale"),
            "mode": {"width": spec.width, "height": spec.height, "fps": spec.fps, "crop": list(spec.crop) if spec.crop else None,
                     "align": "color" if spec.depth else None, "depth": spec.depth, "sdk": info.get("sdk"),
                     "depth_width": spec.depth_mode[0] if spec.depth else None,
                     "depth_height": spec.depth_mode[1] if spec.depth else None,
                     "streams": copy.deepcopy(info.get("streams"))},
            "filters": dict(info.get("filters") or {k: None for k in FILTER_ORDER}),
            "intrinsics": dict(self.calibration.intrinsics(), device=info.get("intrinsics")),
            "calibration_id": self.calibration.calibration_id,
            "settings": s, "shared_sensor": info.get("shared_sensor"),
        }

    def close(self):
        if self.stream is not None:
            self.stream.close()
            self.stream = None

    def __enter__(self):
        return self.open()

    def __exit__(self, *exc):
        self.close()

    # --- the loop's side ---
    def motion_started(self) -> None:
        """A motion that can change the scene has started: no frame until the next `motion_ended` (V15)."""
        self.moving = True

    def motion_ended(self, t_ns: Optional[int] = None) -> None:
        """The end of a motion that can change the scene, on the host wall clock (`time.time_ns()`, the clock RealSense
        global time maps onto); default now. Frames captured before it plus `settle_ms` are refused (V5)."""
        self.not_before_ns = int(self.clock_ns() if t_ns is None else t_ns)
        self.moving = False

    def _refusal(self, raw: RawFrame) -> Optional[Tuple[str, str]]:
        """Why this frame cannot be used, or None: time domain, motion state, stale, frozen, light (in that order)."""
        if raw.time_domain != GLOBAL_TIME:
            return "time_domain", f"frame time domain {raw.time_domain!r}"
        if self.require_motion_end and self.moving:
            return "motion_unknown", "a motion started and has not ended (motion_started without motion_ended)"
        if self.require_motion_end and self.not_before_ns is None:
            return "motion_unknown", ("no motion end reported since open(): the loop must call motion_ended() after "
                                      "every motion, or the stale gate is off")
        cap = min(raw.colour_time_ns, raw.depth_time_ns) if raw.depth_time_ns is not None else raw.colour_time_ns
        if self.not_before_ns is not None:
            limit = self.not_before_ns + int(self.spec.settle_ms * 1e6)
            if cap < limit:
                return "frame_stale", f"captured {(limit - cap) / 1e6:.1f} ms before the last motion end + settle"
        if self._last_number is not None and raw.frame_number <= self._last_number:
            return "frame_frozen", f"frame number {raw.frame_number} after {self._last_number}"
        if self._last_rgb is not None and _same(raw.rgb, self._last_rgb) and \
                (raw.depth is None or self._last_depth is None or _same(raw.depth, self._last_depth)):
            return "frame_frozen", f"frame {raw.frame_number} has the same image as frame {self._last_number}"
        return None

    def _light(self, rgb: np.ndarray) -> dict:
        spec = self.spec
        sub = rgb[::2, ::2]
        sat = float(np.mean(sub.max(axis=2) >= spec.saturation_level))
        out = {"saturated_fraction": sat, "mean": float(sub.mean()), "saturation_level": spec.saturation_level,
               "max_saturated_fraction": spec.max_saturated_fraction, "grey_patch_mean": None}
        if spec.grey_patch is not None:
            u0, v0, u1, v1 = (int(v) for v in spec.grey_patch["box"])
            out["grey_patch_mean"] = float(rgb[v0:v1, u0:u1].mean())
        return out

    def _light_refusal(self, light: dict) -> Optional[str]:
        spec = self.spec
        if spec.max_saturated_fraction is not None and light["saturated_fraction"] > spec.max_saturated_fraction:
            return f"saturated fraction {light['saturated_fraction']:.4f} over {spec.max_saturated_fraction}"
        if spec.grey_patch is not None:
            m, tol = float(spec.grey_patch["mean"]), float(spec.grey_patch["tol"])
            if abs(light["grey_patch_mean"] - m) > tol:
                return f"grey patch mean {light['grey_patch_mean']:.1f}, expected {m} +- {tol}"
        return None

    def grab_checked(self):
        """The next usable frame: (RawFrame, light dict, checks dict, ms spent checking). Refused frames are counted and re-captured up to
        the spec's retries per kind; past them FrameRefused ends the call."""
        if self.stream is None:
            raise RuntimeError(f"{self.name}: open() the frame source first")
        spec = self.spec
        left = {"frame_stale": spec.stale_retries, "frame_frozen": spec.frozen_retries, "frame_light": spec.light_retries}
        checks = {"stale_retries": 0, "frozen_retries": 0, "light_retries": 0, "not_before_ns": self.not_before_ns,
                  "settle_ms": spec.settle_ms, "motion_gate": self.require_motion_end}
        spent = 0.0
        while True:
            try:
                raw = self.stream.grab(spec.timeout_ms)
            except FrameRefused as exc:
                if exc.code == "frame_timeout":
                    self.counts["timeout"] += 1
                raise
            t0 = time.perf_counter()
            why = self._refusal(raw)
            light = None
            if why is None:
                light = self._light(raw.rgb)
                lr = self._light_refusal(light)
                if lr:
                    why = ("frame_light", lr)
            spent += (time.perf_counter() - t0) * 1000.0
            if why is None:
                return raw, light, checks, spent
            code, msg = why
            if code in ("time_domain", "motion_unknown"):
                raise FrameRefused(code, msg, self.name)
            key = code.split("_")[1]
            self.counts[key] += 1
            checks[f"{key}_retries"] += 1
            if code == "frame_frozen":
                self._last_number = max(self._last_number or raw.frame_number, raw.frame_number)
            if left[code] <= 0:
                raise FrameRefused(code, f"{msg}; {checks[f'{key}_retries'] - 1} re-capture(s) failed", self.name)
            left[code] -= 1

    def __call__(self):
        raw, light, checks, spent = self.grab_checked()
        t0 = time.perf_counter()
        spec = self.spec
        rgb, depth = raw.rgb, raw.depth
        if spec.crop:
            x0, y0 = (spec.width - spec.crop[0]) // 2, (spec.height - spec.crop[1]) // 2
            rgb = rgb[y0:y0 + spec.crop[1], x0:x0 + spec.crop[0]]
            depth = depth[y0:y0 + spec.crop[1], x0:x0 + spec.crop[0]] if depth is not None else None
        rgb = np.ascontiguousarray(rgb)
        depth_m = None
        if depth is not None:
            depth_m = depth.astype(np.float64) * float(self.info["depth_scale"])     # checked > 0 at open (V16)
        flange = None
        if self.calibration.kind == "wrist":
            flange = np.asarray(self.flange_pose(), dtype=float)
            self.model._fixed = self.calibration.rowvec_for_flange(flange)
        self._last_number, self._last_rgb, self._last_depth = raw.frame_number, raw.rgb, raw.depth
        cap = min(raw.colour_time_ns, raw.depth_time_ns) if raw.depth_time_ns is not None else raw.colour_time_ns
        st = self._static
        settings = st["settings"]
        meta = {
            "format": FORMAT, "camera": self.name, "role": spec.role, "serial": spec.serial, "model": st["model"],
            "capture_time_ns": int(cap), "colour_time_ns": int(raw.colour_time_ns),
            "depth_time_ns": None if raw.depth_time_ns is None else int(raw.depth_time_ns),
            "time_domain": raw.time_domain, "host_time_ns": int(raw.host_time_ns),
            "latency_ms": (raw.host_time_ns - cap) / 1e6, "frame_number": int(raw.frame_number),
            "depth_frame_number": raw.depth_frame_number,
            "colour": dict(raw.colour_meta, set=copy.deepcopy(settings.get("colour"))),
            "depth": dict(raw.depth_meta, set=copy.deepcopy(settings.get("depth"))) if spec.depth else None,
            "filters": copy.deepcopy(st["filters"]), "intrinsics": copy.deepcopy(st["intrinsics"]),
            "calibration_id": st["calibration_id"], "depth_scale": st["depth_scale"], "firmware": st["firmware"],
            "usb": dict(st["usb"]), "mode": dict(st["mode"]), "light": light, "checks": checks,
            "flange_pose": None if flange is None else flange.tolist(),
        }
        self.last_meta = meta
        self.counts["frames"] += 1
        self.check_ms.append(spent + (time.perf_counter() - t0) * 1000.0)
        return rgb, depth_m, self.model, self.name

    def capture(self) -> dict:
        """One frame as the dict WristDepthRefiner's `source` returns ({"rgb", "distance_to_image_plane"})."""
        rgb, depth_m, _, _ = self()
        return {"rgb": rgb, "distance_to_image_plane": depth_m, "meta": self.last_meta}


def _same(a: np.ndarray, b: np.ndarray) -> bool:
    """Equal arrays, testing a sparse sample first (real frames differ in their noise, so this is cheap)."""
    if a.shape != b.shape:
        return False
    fa, fb = a.reshape(-1), b.reshape(-1)
    if not np.array_equal(fa[::997], fb[::997]):
        return False
    return bool(np.array_equal(fa, fb))


class CameraSet(dict):
    """The opened frame sources by name; `motion_started` and `motion_ended` reach them all."""

    def motion_started(self) -> None:
        for f in self.values():
            f.motion_started()

    def motion_ended(self, t_ns: Optional[int] = None) -> None:
        t = time.time_ns() if t_ns is None else t_ns
        for f in self.values():
            f.motion_ended(t)

    def close(self) -> None:
        for f in self.values():
            f.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()


def open_cameras(profile, backend=None, names: Optional[Sequence[str]] = None,
                 flange_pose: Optional[Callable[[], np.ndarray]] = None, **kw) -> CameraSet:
    """Open the profile's cameras (or `names`) after the rig-level V1 and V2 checks; on any refusal the ones already
    opened are closed again."""
    prof = profile if isinstance(profile, CameraProfile) else load_profile(profile)
    backend = backend or RealSenseBackend()
    devices = backend.devices()
    names = list(names or prof.cameras)
    check_devices(prof, devices, names)
    out = CameraSet()
    try:
        for n in names:
            spec = prof.cameras[n]
            out[n] = RealFrames(spec, backend, prof.calibration_dir, flange_pose if spec.role == "wrist" else None,
                                devices=devices, **kw).open()
    except Exception:
        out.close()
        raise
    return out
