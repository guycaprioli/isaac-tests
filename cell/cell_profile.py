"""The cell profile: one versioned file as the only configuration source for the real-cell runner (issue #184).

Owner decision 2026-12-22 (PLAN.md "One cell profile for the real runner"; docs/project-review-2026-12-21.md
7.12): the real runner reads one profile file (profiles/cell-v1.toml), refuses to start while any of the cell's
environment switches is set (cell/env_switches.py), and records the profile hash in every batch manifest and
in the start-of-shift checks. The sim keeps its switches and does not read this. (cell/profile.py is the arm's
speed profiles; this module is cell_profile.)

    from cell import cell_profile as CP
    prof = CP.load()                      # parse and validate; ProfileError on a malformed file
    CP.check_real_run(prof)               # RealRunRefused: switches set, unset fields, model files missing or changed
    prof.hash                             # == CP.profile_hash(prof): 16 hex characters of a sha256

The profile format:
- TOML, read with the standard library's tomllib. `format = "cell-profile-v1"`.
- A value not known yet is `{ unset = "who or what sets it" }`. The loader accepts it; `unset_fields()` lists it
  and `check_real_run` refuses while any is left. Where sources disagree the field stays unset and the sources
  go under a `candidates` key, which is data and is never read as a setting.
- `[cameras] file` names the camera file of PR #195 (cell/frames_real.py `load_profile` reads it, by role and
  serial). Its bytes are hashed into the profile hash, a missing file is an unset field, a placeholder serial
  (all zeros) is an unset field, and a camera file whose roles or overhead stream mode disagree with the
  profile's decisions is a ProfileError.

The hash: sha256 of the canonical JSON (sorted keys, no spaces) of {"profile": the parsed TOML, "files": {path:
sha256 of each referenced file's bytes, or None when missing}}, cut to 16 hex characters like cell/recorder.py
(PR #194, SHA_PREFIX). So comments, whitespace and key order do not change it; any value or a referenced file
does.

Wiring the other pieces (not imported here, so this module stands alone):
- Recorder (#140, PR #194, cell/recorder.py): `Recorder.open(..., settings=...)` writes `manifest["profile"] =
  settings_record(settings)`, shaped {"source", "hash", "settings"}. The one change it needs: put
  `cell_profile.manifest_record(prof)` there in place of `settings_record(settings)` (same three keys, plus
  "format", "files" and "unset"), and use `prof.hash` for each session's "profile_hash".
- Real frames (#135, PR #195, cell/frames_real.py): `frames_real.load_profile(prof.cameras_file)`; the profile
  hash already covers that file's bytes.
- Real-cell runner (#189): `prof = load(path); check_real_run(prof)` before anything moves or opens; take every
  setting from `prof.get("dotted.path")`, never from a code default or the environment.
No third-party imports.
"""
from __future__ import annotations

import hashlib
import json
import os
import re
import tomllib
from collections import Counter
from typing import Any, Dict, List, Mapping, Optional, Sequence, Tuple

from cell import env_switches

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEFAULT_PROFILE = os.path.join(HERE, "profiles", "cell-v1.toml")
FORMAT = "cell-profile-v1"
SHA_PREFIX = 16                         # hex characters kept, as cell/recorder.py (PR #194)
PLACEHOLDER_SERIAL = re.compile(r"^0{6,}\d{0,3}$")   # PR #195's stand-in serials: 000000000001 ...

NUM = (int, float)
# Every field the real runner needs, with its type. A field may instead hold an unset marker.
SCHEMA: Dict[str, Any] = {
    "format": str, "name": str,
    "tool.stack": str, "tool.active": str, "tool.cups": str,
    "tool.ft_sensor_height_m_vendor_step": NUM, "tool.ft_sensor_height_m_caliper": NUM, "tool.stand_plate_m": NUM,
    "limits.ceiling_z_m": NUM,
    "limits.floor_z_m.pile": NUM, "limits.floor_z_m.pads": NUM, "limits.floor_z_m.station": NUM,
    "limits.floor_z_m.reject": NUM,
    "limits.reduced_tcp_boundary_mm": (list, 6), "limits.reduced_max_tcp_speed_mm_s": NUM,
    "limits.reduced_max_joint_speed_deg_s": NUM, "limits.collision_sensitivity": int,
    "force.guard_required": bool, "force.ft_collision_threshold_n": NUM, "force.setdown_force_limit_n": NUM,
    "pads.size_m": (list, 2), "pads.max_stack": int, "pads.reject_size_m": (list, 2), "pads.reject_capacity": int,
    "pads.station_xy_m": (list, 2), "pads.survey": str, "pads.layout": dict,
    "cameras.file": str, "cameras.overhead_lens_z_m": NUM, "cameras.roles": list, "cameras.overhead_stream": dict,
    "cameras.wrist_model": str, "cameras.station_model": str, "cameras.station_depth": bool,
    "models.device": str,
    "models.detector.path": str, "models.detector.sha256": str, "models.detector.conf": NUM,
    "models.detector.imgsz": int,
    "models.classifier.run_dir": str, "models.classifier.sha256": str, "models.classifier.calibration_sha256": str,
    "models.classifier.threshold": NUM, "models.classifier.station_threshold": NUM,
    "speeds.approach_mm_s": NUM, "speeds.approach_last_mm": NUM, "speeds.joint_transit_deg_s": NUM,
    "speeds.carry_acc_cap_mm_s2": NUM, "speeds.approach_acc_mm_s2": NUM, "speeds.joint_transit_acc_deg_s2": NUM,
    "speeds.transit_tcp_mm_s": NUM, "speeds.transit_tcp_acc_mm_s2": NUM,
    "batch.phones": int, "batch.operator_clear_limit_s": NUM,
}
# Per-tool fields, for the active tool's table under [tool.tools.<name>].
TOOL_SCHEMA: Dict[str, Any] = {"own_length_m": NUM, "tcp_offset_mm": (list, 6), "tcp_touch_off_mm": (list, 6),
                               "payload_kg": NUM, "payload_cog_mm": (list, 3)}
TOP_LEVEL = {"format", "name", "tool", "limits", "force", "pads", "cameras", "models", "speeds", "batch"}
STACKS = ("stand", "legacy")


class ProfileError(ValueError):
    """The profile file is malformed: it cannot be used for anything."""


class RealRunRefused(RuntimeError):
    """A real run may not start; `reasons` lists every cause."""

    def __init__(self, reasons: Sequence[str]):
        self.reasons = list(reasons)
        super().__init__("real run refused:\n  " + "\n  ".join(self.reasons))


def is_unset(v: Any) -> bool:
    """The unset marker: a table whose only keys are `unset` (the reason, a string) and optionally `required`."""
    return isinstance(v, dict) and "unset" in v and set(v) <= {"unset", "required"} and isinstance(v["unset"], str)


def _get(d: Mapping, dotted: str, default=KeyError):
    cur: Any = d
    for part in dotted.split("."):
        if not isinstance(cur, Mapping) or part not in cur:
            if default is KeyError:
                raise KeyError(dotted)
            return default
        cur = cur[part]
    return cur


def _type_ok(v: Any, spec: Any) -> bool:
    if isinstance(spec, tuple) and spec and spec[0] is list:
        return isinstance(v, list) and len(v) == spec[1] and all(isinstance(x, NUM) and not isinstance(x, bool) for x in v)
    if spec is bool:
        return isinstance(v, bool)
    if isinstance(v, bool):
        return False
    return isinstance(v, spec)


def _sha256_file(path: str) -> Optional[str]:
    try:
        h = hashlib.sha256()
        with open(path, "rb") as fh:
            for chunk in iter(lambda: fh.read(1 << 20), b""):
                h.update(chunk)
        return h.hexdigest()
    except OSError:
        return None


class CellProfile:
    """A parsed, validated profile. `data` is the TOML as dicts; `files` the referenced files' sha256 (None: missing)."""

    def __init__(self, data: dict, source: str = "<dict>", root: str = HERE):
        self.data = data
        self.source = source
        self.root = root
        self.cameras: Optional[dict] = None          # the camera file's JSON, when present
        self.files: Dict[str, Optional[str]] = {}
        self._errors: List[str] = []
        self._camera_unset: List[Tuple[str, str]] = []
        self._validate()
        if self._errors:
            raise ProfileError(f"{source}: " + "; ".join(self._errors))

    # ----- access ------------------------------------------------------------------------------------------------
    def get(self, dotted: str, default=KeyError):
        """A setting by dotted path. Raises KeyError for a missing field and ProfileError for an unset one, so a
        caller can never read an unset marker as a value."""
        v = _get(self.data, dotted, default)
        if is_unset(v):
            raise ProfileError(f"{dotted} is unset: {v['unset']}")
        return v

    def path(self, rel: str) -> str:
        return rel if os.path.isabs(rel) else os.path.join(self.root, rel)

    @property
    def cameras_file(self) -> str:
        return self.path(self.data["cameras"]["file"])

    @property
    def active_tool(self) -> dict:
        return self.data["tool"]["tools"][self.data["tool"]["active"]]

    @property
    def hash(self) -> str:
        return profile_hash(self)

    # ----- validation --------------------------------------------------------------------------------------------
    def _validate(self):
        d, err = self.data, self._errors.append
        extra = set(d) - TOP_LEVEL
        if extra:
            err(f"unknown top-level keys {sorted(extra)}")
        if d.get("format") != FORMAT:
            err(f"format is {d.get('format')!r}, expected {FORMAT!r}")
        for dotted, spec in SCHEMA.items():
            v = _get(d, dotted, None)
            if v is None:
                err(f"{dotted} missing")
            elif is_unset(v):
                continue
            elif isinstance(v, dict) and "unset" in v:
                err(f"{dotted}: a malformed unset marker {v!r} (expected {{ unset = \"reason\" }})")
            elif not _type_ok(v, spec):
                err(f"{dotted}: {v!r} is not {spec}")
        tool = d.get("tool", {})
        if isinstance(tool.get("stack"), str) and tool["stack"] not in STACKS:
            err(f"tool.stack {tool['stack']!r} not one of {STACKS}")
        tools = tool.get("tools", {})
        active = tool.get("active")
        if not isinstance(tools, dict) or active not in tools:
            err(f"tool.tools has no table for the active tool {active!r}")
        else:
            for k, spec in TOOL_SCHEMA.items():
                v = tools[active].get(k)
                if v is None:
                    err(f"tool.tools.{active}.{k} missing")
                elif not is_unset(v) and not _type_ok(v, spec):
                    err(f"tool.tools.{active}.{k}: {v!r} is not {spec}")
        layout = _get(d, "pads.layout", {})
        if isinstance(layout, dict):
            for name, v in layout.items():
                if not _type_ok(v, (list, 3)):
                    err(f"pads.layout.{name}: {v!r} is not [x, y, yaw_deg]")
        for dotted in ("models.detector.sha256", "models.classifier.sha256", "models.classifier.calibration_sha256"):
            v = _get(d, dotted, None)
            if isinstance(v, str) and not re.fullmatch(r"[0-9a-f]{64}", v):
                err(f"{dotted}: not a 64-character sha256")
        if not self._errors:
            self._load_cameras()

    def _load_cameras(self):
        rel = self.data["cameras"]["file"]
        p = self.path(rel)
        sha = _sha256_file(p)
        self.files[rel] = sha
        if sha is None:
            self._camera_unset.append(("cameras.file", f"{rel} missing: the camera file arrives with PR #195 (#135)"))
            return
        try:
            with open(p, encoding="utf-8") as fh:
                cams = json.load(fh)
            section = cams.get("cameras_section", cams)["cameras"]
        except (OSError, ValueError, KeyError, TypeError, AttributeError) as exc:
            self._errors.append(f"cameras.file {rel}: not a camera file ({exc!r})")
            return
        self.cameras = cams
        c = self.data["cameras"]
        roles = Counter(str(v.get("role")) for v in section.values())
        if roles != Counter(c["roles"]):
            self._errors.append(f"cameras.file {rel}: roles {dict(roles)} differ from cameras.roles {c['roles']}")
        want = c["overhead_stream"]
        models = {"wrist": c["wrist_model"], "station": c["station_model"]}
        for name, cam in section.items():
            role = cam.get("role")
            if role == "overhead":
                got = {k: cam.get(k) for k in want}
                if got != want:
                    self._errors.append(f"cameras.file {rel}: {name} stream {got} differs from cameras.overhead_stream {want}")
            elif role in models and cam.get("model") != models[role]:
                self._errors.append(f"cameras.file {rel}: {name} is a {cam.get('model')}, the profile says {models[role]}")
            if role == "station" and bool(cam.get("depth", True)) != c["station_depth"]:
                self._errors.append(f"cameras.file {rel}: station depth {cam.get('depth', True)} differs from cameras.station_depth")
            serial = str(cam.get("serial", ""))
            if not serial or PLACEHOLDER_SERIAL.match(serial):
                self._camera_unset.append((f"cameras.{name}.serial",
                                           f"placeholder {serial!r} in {rel}: the delivered camera's serial, before bench day"))

    # ----- what is still unknown ---------------------------------------------------------------------------------
    def unset_fields(self, required_only: bool = True) -> List[Tuple[str, str]]:
        """(dotted path, who or what sets it) for every unset field, the camera file's placeholders included."""
        out: List[Tuple[str, str]] = []

        def walk(node, prefix):
            if is_unset(node):
                if node.get("required", True) or not required_only:
                    out.append((prefix, node["unset"]))
            elif isinstance(node, dict):
                for k, v in node.items():
                    if k != "candidates":
                        walk(v, f"{prefix}.{k}" if prefix else k)
        walk(self.data, "")
        return out + list(self._camera_unset)

    def set_fields(self) -> List[str]:
        """Dotted paths of every leaf that holds a value (candidates and table-valued leaves such as pads.layout
        entries counted one each)."""
        out: List[str] = []

        def walk(node, prefix):
            if is_unset(node):
                return
            if isinstance(node, dict):
                for k, v in node.items():
                    if k != "candidates":
                        walk(v, f"{prefix}.{k}" if prefix else k)
            else:
                out.append(prefix)
        walk(self.data, "")
        return out

    def model_problems(self) -> List[str]:
        """Model files that are missing or whose sha256 is not the profile's (only for set fields)."""
        out = []
        det = self.data["models"]["detector"]
        cl = self.data["models"]["classifier"]
        pairs = []
        if not is_unset(det["path"]) and not is_unset(det["sha256"]):
            pairs.append((det["path"], det["sha256"]))
        if not is_unset(cl["run_dir"]):
            if not is_unset(cl["sha256"]):
                pairs.append((os.path.join(cl["run_dir"], "brand-resnet18.pt"), cl["sha256"]))
            if not is_unset(cl["calibration_sha256"]):
                pairs.append((os.path.join(cl["run_dir"], "brand-calibration.json"), cl["calibration_sha256"]))
        for rel, want in pairs:
            got = _sha256_file(self.path(rel))
            if got is None:
                out.append(f"model file {rel} missing")
            elif got != want:
                out.append(f"model file {rel} sha256 {got[:SHA_PREFIX]}, the profile says {want[:SHA_PREFIX]}")
        return out


# ----- module functions ------------------------------------------------------------------------------------------
def load(path: str = DEFAULT_PROFILE, root: str = HERE) -> CellProfile:
    """Parse and validate a profile file. Relative paths inside it are taken from `root` (the repo)."""
    try:
        with open(path, "rb") as fh:
            data = tomllib.load(fh)
    except (OSError, tomllib.TOMLDecodeError) as exc:
        raise ProfileError(f"{path}: cannot read the profile ({exc})") from exc
    rel = os.path.relpath(path, root) if os.path.abspath(path).startswith(os.path.abspath(root) + os.sep) else path
    return CellProfile(data, rel, root)


def loads(text: str, root: str = HERE, source: str = "<string>") -> CellProfile:
    try:
        data = tomllib.loads(text)
    except tomllib.TOMLDecodeError as exc:
        raise ProfileError(f"{source}: {exc}") from exc
    return CellProfile(data, source, root)


def canonical(prof: CellProfile) -> bytes:
    return json.dumps({"profile": prof.data, "files": prof.files}, sort_keys=True, separators=(",", ":"),
                      ensure_ascii=False).encode("utf-8")


def profile_hash(prof: Optional[CellProfile] = None) -> str:
    """16 hex characters of the sha256 of the profile's canonical content and its referenced files' bytes
    (the default profile when none is given). Comments, whitespace and key order do not change it."""
    prof = load() if prof is None else prof
    return hashlib.sha256(canonical(prof)).hexdigest()[:SHA_PREFIX]


def manifest_record(prof: CellProfile) -> dict:
    """The batch manifest's "profile" entry: the {"source", "hash", "settings"} shape of cell/recorder.py's
    settings_record (PR #194), plus the format, the referenced files' hashes and the unset fields."""
    return {"source": prof.source, "format": prof.data.get("format"), "hash": profile_hash(prof),
            "settings": prof.data, "files": {k: (v[:SHA_PREFIX] if v else None) for k, v in prof.files.items()},
            "unset": [p for p, _ in prof.unset_fields()]}


def switches_set(environ: Optional[Mapping[str, str]] = None) -> List[str]:
    """The registered environment switches (cell/env_switches.py) present in the environment, sorted."""
    env = os.environ if environ is None else environ
    return sorted(name for name in env_switches.SWITCHES if name in env)


def check_environment(environ: Optional[Mapping[str, str]] = None) -> None:
    """Refuse (RealRunRefused) when any of the cell's environment switches is set, naming each."""
    found = switches_set(environ)
    if found:
        raise RealRunRefused([f"environment switch {n} is set ({env_switches.SWITCHES[n][0]}): unset it, the real "
                              f"run takes its settings from the cell profile only" for n in found])


def check_real_run(prof: CellProfile, environ: Optional[Mapping[str, str]] = None, check_models: bool = True) -> None:
    """Every reason a real run may not start, in one refusal: switches set, unset fields (camera placeholders
    included) and, with check_models, model files missing or not matching their sha256."""
    env = os.environ if environ is None else environ
    reasons = [f"environment switch {n} is set ({env_switches.SWITCHES[n][0]})" for n in switches_set(env)]
    reasons += [f"unset: {p} ({why})" for p, why in prof.unset_fields()]
    if check_models:
        reasons += prof.model_problems()
    if reasons:
        raise RealRunRefused(reasons)


if __name__ == "__main__":
    import sys
    p = load(sys.argv[1] if len(sys.argv) > 1 else DEFAULT_PROFILE)
    unset = p.unset_fields()
    print(f"RESULT cell profile: {p.source} hash {p.hash}; {len(p.set_fields())} fields set, {len(unset)} unset")
    for path, why in unset:
        print(f"  unset {path}: {why}")
    try:
        check_real_run(p)
        print("RESULT real run: allowed")
    except RealRunRefused as exc:
        print(f"RESULT real run: refused, {len(exc.reasons)} reasons")
