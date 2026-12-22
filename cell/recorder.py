"""The batch recorder: one folder per batch with its manifest, a record per pick and every frame (issues #140, #137).

Owner decisions of 2026-12-22 (PLAN.md): records gate the first real pick (project review Q6); a phone's identity is
`<batch>-<seq>`, one per pick, with the pick's frames in the record and no intake label (Q7); a batch is one loose pile
of 40 mixed phones (Q2); every colour and depth frame is kept indefinitely and this writer never prunes (Q13); until
the cell profile file lands (#184) the settings dict and its hash stand in for the profile hash. FMEA rows U1 to U10 of
docs/fmea-review-2026-12-20.md (section U; it was S until the review of 2026-12-22).

Layout, under the repo's git-ignored `data/real/` (the `capture-v1.py` convention: <root>/<date>/<name>/...):

    data/real/<date>/<batch>/
        manifest.json                 format cell-batch-v1: written `open` at the start, `closed` at every end
        state.json                    format cell-batch-state-v1: pad counts, uncertain pads, last stop, next seq
        log.txt                       the run's RESULT lines, each with a UTC time
        picks/<batch>-<seq>.json      format cell-pick-v1: one per pick, created exclusively, never overwritten
        frames/<batch>-<seq>/NN-<camera>.png         colour, 8-bit RGB
                             NN-<camera>-depth.png   depth, 16-bit PNG in the sensor's raw units (0 = no reading);
                                                     metres = value * depth_scale (in the JSON)
                             NN-<camera>.json        format cell-frame-v1: the frame source's `last_meta`

A batch id is `<yyyymmdd>-<nn>` (the next free number of that date), a pick id `<batch>-<seq>` with a 4-digit
sequence from 0001. The frames a pick's record lists are those taken since the previous pick's record: the overhead
look that chose the phone and every look during the pick. Frames after the last pick (the final look that found the
pile empty) stay under the next, unused sequence number and are counted in the manifest as `trailing_frames`.
Every frame file is created exclusively and numbered after the files already in its folder, so a resume that takes
that sequence number goes on at the next look number and never replaces a frame (FMEA U4, U9).

What the recorder never does inside the loop is raise: a failed write is logged and counted (`failed`), and
`cell.sorting.sort_pile` stops before the next pick with `CODE_RECORD_FAILED` (FMEA U1). `run_batch` is the real
path's entry: it refuses a threshold mismatch (U6) and a missing model file (U7), sets `expected_phones` from the
operator-entered count (U8) and finalises the manifest in `finally` on a normal end, a stop and an exception (U3).
"""
from __future__ import annotations

import dataclasses
import datetime as dt
import hashlib
import json
import math
import os
import subprocess
import time
from typing import Any, Callable, Dict, List, Optional, Sequence

import numpy as np

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEFAULT_ROOT = os.path.join(HERE, "data", "real")
FORMAT_MANIFEST = "cell-batch-v1"
FORMAT_PICK = "cell-pick-v1"
FORMAT_STATE = "cell-batch-state-v1"
FORMAT_FRAME = "cell-frame-v1"
SHA_PREFIX = 16                         # hex characters of a sha256 kept in records
DEPTH_MAX_RAW = 65535                   # a 16-bit depth PNG: 0..65.535 m at the D455's 1 mm unit, 0..6.5535 m at the D405's 0.1 mm
SIM_DEPTH_SCALE = 0.001                 # metres per raw unit for a source with no depth_scale (the sim, capture-v1)


class RecordRefused(RuntimeError):
    """A batch that cannot be recorded does not start (FMEA U2, U4, U7)."""


# ----- small helpers -----------------------------------------------------------------------------------------------
def utc_now() -> str:
    return dt.datetime.now(dt.timezone.utc).isoformat(timespec="milliseconds")


def jsonable(v: Any, depth: int = 0) -> Any:
    """A JSON-safe copy: numpy to Python, dataclasses to dicts, callables by name, non-finite floats to None."""
    if depth > 8:
        return repr(v)
    if v is None or isinstance(v, (bool, str, int)):
        return v
    if isinstance(v, float):
        return v if math.isfinite(v) else None
    if isinstance(v, np.generic):
        return jsonable(v.item(), depth + 1)
    if isinstance(v, np.ndarray):
        return jsonable(v.tolist(), depth + 1) if v.size <= 64 else f"<array {v.shape} {v.dtype}>"
    if dataclasses.is_dataclass(v) and not isinstance(v, type):
        return {f.name: jsonable(getattr(v, f.name), depth + 1) for f in dataclasses.fields(v)}
    if isinstance(v, dict):
        return {str(k): jsonable(x, depth + 1) for k, x in v.items()}
    if isinstance(v, (list, tuple, set)):
        return [jsonable(x, depth + 1) for x in v]
    if callable(v):
        fn = getattr(v, "func", v)                  # functools.partial: the function's name and its keywords
        name = getattr(fn, "__qualname__", None) or type(fn).__name__
        kw = getattr(v, "keywords", None)
        return f"<callable {getattr(fn, '__module__', '?')}.{name}{' ' + json.dumps(jsonable(kw), sort_keys=True) if kw else ''}>"
    return repr(v)


def canonical_hash(obj: Any) -> str:
    """sha256 prefix of the canonical JSON of obj (sorted keys, no spaces)."""
    blob = json.dumps(jsonable(obj), sort_keys=True, separators=(",", ":")).encode()
    return hashlib.sha256(blob).hexdigest()[:SHA_PREFIX]


_SHA_CACHE: Dict[tuple, str] = {}


def file_sha256(path: str) -> Optional[str]:
    """sha256 prefix of a file (cached by path, size and mtime), None when it is missing."""
    try:
        st = os.stat(path)
    except OSError:
        return None
    key = (os.path.abspath(path), st.st_size, st.st_mtime_ns)
    if key not in _SHA_CACHE:
        h = hashlib.sha256()
        with open(path, "rb") as fh:
            for chunk in iter(lambda: fh.read(1 << 20), b""):
                h.update(chunk)
        _SHA_CACHE[key] = h.hexdigest()[:SHA_PREFIX]
    return _SHA_CACHE[key]


def file_identity(path: Optional[str]) -> Optional[dict]:
    if not path:
        return None
    p = path if os.path.isabs(path) else os.path.join(HERE, path)
    sha = file_sha256(p)
    rel = os.path.relpath(p, HERE) if p.startswith(HERE + os.sep) else p
    if sha is None:
        return {"path": rel, "sha256": None, "missing": True}
    return {"path": rel, "sha256": sha, "bytes": os.path.getsize(p)}


def tree_state(repo: str = HERE) -> dict:
    """The tree's commit, branch and dirty flag (tracked files changed); None values when git is unavailable."""
    def git(*args):
        try:
            out = subprocess.run(["git", *args], cwd=repo, capture_output=True, text=True, timeout=10)
        except (OSError, subprocess.SubprocessError):
            return None
        return out.stdout.strip() if out.returncode == 0 else None
    commit = git("rev-parse", "HEAD")
    status = git("status", "--porcelain", "--untracked-files=no")
    return {"commit": commit, "branch": git("rev-parse", "--abbrev-ref", "HEAD"),
            "dirty": None if status is None else bool(status)}


def settings_record(settings: Any) -> dict:
    """The settings as a JSON-safe dict and its hash: the profile stand-in until #184."""
    d = jsonable(settings) if settings is not None else {}
    return {"source": "settings (cell profile file pending, #184)", "hash": canonical_hash(d), "settings": d}


def detector_classes(source: Any) -> Optional[List[str]]:
    """The detector's class list from a live box source (SubprocessBoxes.names, UltralyticsBoxes.model.names)."""
    if source is None:
        return None
    names = getattr(source, "names", None)
    if names is None and getattr(source, "model", None) is not None:
        names = getattr(source.model, "names", None)
    if isinstance(names, dict):
        names = [names[k] for k in sorted(names)]
    return [str(n) for n in names] if names else None


def model_identity(detector_weights: Optional[str] = None, detector_names: Optional[Sequence[str]] = None,
                   classifier: Any = None, classifier_dir: Optional[str] = None,
                   calibration_files: Sequence[str] = (), require: bool = False) -> dict:
    """sha256 prefixes of the detector and classifier weights and of the calibration files, with the class lists
    (issue #137, FMEA U7). `classifier` is a cell.brand.BrandClassifier (or anything with weights_path, cal and
    threshold); `classifier_dir` names a run folder instead. With `require`, a named file that is missing refuses."""
    out: Dict[str, Any] = {"detector": None, "classifier": None, "calibration_files": []}
    if detector_weights:
        det = file_identity(detector_weights)
        det["classes"] = list(detector_names) if detector_names else None
        out["detector"] = det
    if classifier is not None or classifier_dir:
        if classifier is not None:
            w = getattr(classifier, "weights_path", None)
            c = os.path.join(os.path.dirname(w), "brand-calibration.json") if w else None
            cal = dict(getattr(classifier, "cal", {}) or {})
        else:
            d = classifier_dir if os.path.isabs(classifier_dir) else os.path.join(HERE, classifier_dir)
            w, c = os.path.join(d, "brand-resnet18.pt"), os.path.join(d, "brand-calibration.json")
            try:
                with open(c) as fh:
                    cal = json.load(fh)
            except (OSError, ValueError):
                cal = {}
        out["classifier"] = {"weights": file_identity(w), "calibration": file_identity(c),
                             "classes": list(cal.get("brands", [])) or None,
                             "threshold_file": cal.get("threshold"), "temperature": cal.get("temperature"),
                             "threshold_live": getattr(classifier, "threshold", None) if classifier is not None else None}
    out["calibration_files"] = [file_identity(p) for p in calibration_files]
    if require:
        missing = [x["path"] for x in _identities(out) if x.get("missing")]
        if missing:
            raise RecordRefused(f"model or calibration file missing, its identity cannot be recorded: {missing}")
    return out


def _identities(models: dict) -> List[dict]:
    found = []
    if models.get("detector"):
        found.append(models["detector"])
    cl = models.get("classifier") or {}
    found += [x for x in (cl.get("weights"), cl.get("calibration")) if x]
    found += [x for x in models.get("calibration_files", []) if x]
    return found


def arm_identity(arm: Any) -> dict:
    """The backend, firmware and serial of the arm as far as it reports them; reads only, no lock needed."""
    if arm is None:
        return {"backend": None}
    out = {"backend": type(arm).__name__, "firmware": None, "serial": None, "device_type": None}
    api = None
    try:
        api = getattr(arm, "api", None)
    except Exception:
        api = None
    if api is not None:
        for key, attr in (("firmware", "version"), ("serial", "sn"), ("device_type", "device_type")):
            try:
                v = getattr(api, attr, None)
                out[key] = jsonable(v.strip() if isinstance(v, str) else v)
            except Exception:
                pass
        if not out["firmware"] and hasattr(api, "get_version"):
            try:
                code, ver = api.get_version()
                out["firmware"] = str(ver).strip() if code == 0 else None
            except Exception:
                pass
    for key in ("firmware", "serial"):
        if out[key] is None and getattr(arm, key, None) is not None:
            out[key] = jsonable(getattr(arm, key))
    return out


def depth_raw16(depth_m: np.ndarray, depth_scale: float = SIM_DEPTH_SCALE):
    """Depth in metres back to the sensor's raw 16-bit units (FMEA U10): round(depth_m / depth_scale), 0 where there
    is no reading. The frame source scaled z16 by depth_scale, so this gives the sensor's values back exactly (0.1 mm
    on a D405, 1 mm on a D455). Returns (image, clipped): readings past the 16-bit range are clipped and counted."""
    scale = float(depth_scale)
    if not (scale > 0 and math.isfinite(scale)):
        raise ValueError(f"depth_scale {depth_scale!r} is not a positive number")
    d = np.asarray(depth_m, dtype=np.float64)
    ok = np.isfinite(d) & (d > 0)
    raw = np.where(ok, np.round(d / scale), 0.0)
    clipped = int(np.count_nonzero(raw > DEPTH_MAX_RAW))
    return np.clip(raw, 0, DEPTH_MAX_RAW).astype(np.uint16), clipped


def depth_png16(depth_m: np.ndarray) -> np.ndarray:
    """Depth in metres to the 16-bit millimetre image capture-v1 writes (0 where there is no reading)."""
    return depth_raw16(depth_m, 0.001)[0]


def write_png(path: str, array: np.ndarray, exclusive: bool = False) -> int:
    """Write a PNG; `exclusive` refuses an existing file (FileExistsError) instead of replacing it."""
    from PIL import Image
    if exclusive:
        with open(path, "xb") as fh:
            Image.fromarray(array).save(fh, format="PNG", optimize=False, compress_level=3)
    else:
        Image.fromarray(array).save(path, optimize=False, compress_level=3)
    return os.path.getsize(path)


def _last_look(folder: str) -> int:
    """The highest look number among the `NN-<camera>...` files in a pick's frame folder (0 when none)."""
    best = 0
    try:
        for n in os.listdir(folder):
            head = n.split("-", 1)[0]
            if head.isdigit():
                best = max(best, int(head))
    except OSError:
        pass
    return best


def _write_json(path: str, obj: Any, exclusive: bool = False) -> int:
    """Write JSON atomically (temp file and rename); `exclusive` refuses an existing file."""
    blob = json.dumps(jsonable(obj), indent=1, sort_keys=False).encode()
    if exclusive:
        with open(path, "xb") as fh:
            fh.write(blob)
        return len(blob)
    tmp = f"{path}.tmp{os.getpid()}"
    with open(tmp, "wb") as fh:
        fh.write(blob)
    os.replace(tmp, path)
    return len(blob)


def camera_meta(model: Any, name: str) -> dict:
    """What a sim frame source gives in place of last_meta: the camera model's intrinsics."""
    intr = {k: jsonable(getattr(model, a, None)) for k, a in (("width", "W"), ("height", "H"), ("fx", "fx"),
                                                               ("fy", "fy"), ("cx", "cx"), ("cy", "cy"))}
    return {"source": "sim", "camera": name, "serial": None, "intrinsics": intr, "depth_scale": 0.001}


# ----- the recorder ------------------------------------------------------------------------------------------------
class Recorder:
    """One batch folder. Use `Recorder.open(...)`; see the module docstring for the layout."""

    def __init__(self, folder: str, batch: str, kind: str, input_count: int, log: Callable[[str], None] = print):
        self.folder, self.batch, self.kind, self.input_count, self.log = folder, batch, kind, int(input_count), log
        self.manifest: Dict[str, Any] = {}
        self.stacks: Dict[str, int] = {}
        self.pads_uncertain: Dict[str, int] = {}
        self.next_seq = 1
        self.failures: List[str] = []
        self.session = 0
        self.open_pick: Optional[dict] = None
        self.pending_frames: List[dict] = []
        self.look = 0
        self.picks: List[dict] = []                 # the compact tally of every pick record (all sessions)
        self.operator_items: List[dict] = []
        self.cameras: Dict[str, dict] = {}
        self.bytes = {"frames": 0, "records": 0}
        self.frames_written = 0
        self.last_stop: dict = {}
        self.last_frames: Dict[str, dict] = {}      # per camera: the last frame saved (the state file's live view)
        self.finished = False

    # ----- opening -------------------------------------------------------------------------------------------------
    @classmethod
    def open(cls, root: str = DEFAULT_ROOT, *, input_count: Optional[int], batch: Optional[str] = None,
             date: Optional[str] = None, kind: str = "batch", resume: bool = False,
             confirm: Optional[Callable[[dict], Any]] = None, operator: str = "", lot: str = "",
             settings: Any = None, models: Optional[dict] = None, cameras: Optional[dict] = None,
             arm: Any = None, extra: Optional[dict] = None, repo: str = HERE,
             log: Callable[[str], None] = print) -> "Recorder":
        """Start a batch (or resume one inside its folder). Refuses (RecordRefused, FMEA U2 and U4): no operator-entered
        input count of at least 1 for a batch; a folder that fails a probe write; an existing batch without `resume`;
        resuming a closed batch or one with no state file; a resume the operator does not confirm. `confirm(state)` is
        shown the state file and returns True, or a dict {"confirmed": bool, "removed_from_cup": [text, ...]} whose
        removals become operator items (owner, Phase 2 Q23)."""
        if kind == "batch" and not resume:              # a resume takes the count from the batch's manifest
            if input_count is None or isinstance(input_count, bool) or int(input_count) < 1:
                raise RecordRefused(f"no operator-entered phone count for the batch (got {input_count!r}): the batch cannot reconcile")
        date = date or dt.date.today().isoformat()
        day = os.path.join(root, date)
        try:
            os.makedirs(day, exist_ok=True)
            probe = os.path.join(day, f".probe-{os.getpid()}")
            with open(probe, "wb") as fh:
                fh.write(b"ok")
            os.remove(probe)
        except OSError as exc:
            raise RecordRefused(f"the record folder {day} is not writable ({exc})") from exc
        if not resume:                                   # FMEA U3: a batch left open (a killed process) is shown at the next start
            for other in sorted(os.listdir(day)):
                mp = os.path.join(day, other, "manifest.json")
                try:
                    with open(mp) as fh:
                        if json.load(fh).get("status") == "open":
                            log(f"RESULT recorder: warning: batch {other} was never closed (the process ended without finalising it); "
                                f"resume it to close it, its picks and frames are kept")
                except (OSError, ValueError):
                    continue
        if batch is None:
            if resume:
                raise RecordRefused("resume needs the batch id")
            stem = date.replace("-", "")
            n = 1
            while os.path.exists(os.path.join(day, f"{stem}-{n:02d}")):
                n += 1
            batch = f"{stem}-{n:02d}"
        folder = os.path.join(day, batch)
        rec = cls(folder, batch, kind, input_count or 0, log)
        if resume:
            rec._resume(confirm)
        else:
            if os.path.exists(folder):
                raise RecordRefused(f"batch {batch} already has a folder ({folder}); resume it or start a new batch")
            os.makedirs(os.path.join(folder, "picks"))
            os.makedirs(os.path.join(folder, "frames"))
            rec.manifest = {
                "format": FORMAT_MANIFEST, "batch": batch, "kind": kind, "date": date, "status": "open",
                "tree": tree_state(repo), "profile": settings_record(settings), "models": models or {},
                "cameras": dict(cameras or {}), "arm": arm_identity(arm), "input_count": rec.input_count,
                "operator": operator, "lot": lot, "start": utc_now(), "end": None, "end_kind": None,
                "stop_reason": "", "stop_code": 0, "sessions": [], "operator_items": [],
                "pad_counts": {"loop": {}, "uncertain": {}, "operator": None}, "reconciliation": None,
                "picks": 0, "frames": 0, "trailing_frames": 0, "bytes": dict(rec.bytes), "record_failures": [],
                "files": {"picks": "picks/", "frames": "frames/", "state": "state.json", "log": "log.txt"},
                "extra": extra or {}}
            rec.cameras = dict(rec.manifest["cameras"])
        rec.session = len(rec.manifest["sessions"]) + 1
        rec.manifest["sessions"].append({"session": rec.session, "start": utc_now(), "end": None, "end_kind": None,
                                         "stop_reason": "", "stop_code": 0, "first_seq": rec.next_seq, "last_seq": None,
                                         "tree": tree_state(repo) if resume else rec.manifest["tree"],
                                         "profile_hash": settings_record(settings)["hash"] if resume else rec.manifest["profile"]["hash"]})
        if resume:
            if settings is not None and settings_record(settings)["hash"] != rec.manifest["profile"]["hash"]:
                rec.log(f"RESULT recorder: resumed with other settings (hash {settings_record(settings)['hash']}, the batch started with "
                        f"{rec.manifest['profile']['hash']}); both are in the manifest's sessions")
            if models:
                rec.manifest.setdefault("models_by_session", {})[str(rec.session)] = models
        rec._write_manifest()
        rec.write_state()
        rec.log(f"RESULT recorder: batch {batch} {'resumed (session ' + str(rec.session) + ')' if resume else 'opened'} at {folder}; "
                f"phones in {rec.input_count}, next pick {rec.pick_id(rec.next_seq)}")
        return rec

    def _resume(self, confirm):
        man_p, st_p = os.path.join(self.folder, "manifest.json"), os.path.join(self.folder, "state.json")
        try:
            with open(man_p) as fh:
                man = json.load(fh)
            with open(st_p) as fh:
                state = json.load(fh)
        except (OSError, ValueError) as exc:
            raise RecordRefused(f"batch {self.batch}: no readable manifest and state file to resume from ({exc})") from exc
        if man.get("status") == "closed" and man.get("end_kind") == "normal":
            raise RecordRefused(f"batch {self.batch} ended normally at {man.get('end')}; start a new batch")
        self.log(f"RESULT recorder: batch {self.batch} state: pads {state.get('pad_counts')}, uncertain {state.get('pads_uncertain')}, "
                 f"last stop {state.get('last_stop')}, next pick {self.pick_id(int(state.get('next_seq', 1)))}")
        answer = confirm(state) if confirm is not None else False
        removed: List[str] = []
        if isinstance(answer, dict):
            ok, removed = bool(answer.get("confirmed")), list(answer.get("removed_from_cup") or [])
        else:
            ok = bool(answer)
        if not ok:
            raise RecordRefused(f"batch {self.batch}: the operator did not confirm the state file; no start")
        self.manifest = man
        self.manifest["status"] = "open"
        self.input_count = int(man.get("input_count") or 0)
        self.stacks = {k: int(v) for k, v in (state.get("pad_counts") or {}).items()}
        self.pads_uncertain = {k: int(v) for k, v in (state.get("pads_uncertain") or {}).items()}
        self.next_seq = int(state.get("next_seq", 1))
        self.last_stop = dict(state.get("last_stop") or {})
        self.last_frames = dict(state.get("last_frames") or {})
        self.picks = list(state.get("picks") or [])
        self.operator_items = list(man.get("operator_items") or [])
        self.cameras = dict(man.get("cameras") or {})
        self.bytes = dict(man.get("bytes") or self.bytes)
        self.frames_written = int(man.get("frames") or 0)
        self.session = len(man.get("sessions", []))
        for text in removed:
            self.add_operator_item(text, kind="removed from cup")

    # ----- ids and paths -------------------------------------------------------------------------------------------
    def pick_id(self, seq: int) -> str:
        return f"{self.batch}-{seq:04d}"

    def rel(self, path: str) -> str:
        return os.path.relpath(path, self.folder)

    @property
    def failed(self) -> str:
        """The first write failure, '' when every write succeeded (FMEA U1: the loop stops before the next pick)."""
        return self.failures[0] if self.failures else ""

    def _fail(self, what: str, exc: BaseException):
        msg = f"{what}: {type(exc).__name__}: {exc}"
        self.failures.append(msg)
        try:
            self.log(f"RESULT recorder: WRITE FAILED {msg}")
        except Exception:
            pass

    # ----- the log -------------------------------------------------------------------------------------------------
    def log_line(self, line: str):
        try:
            with open(os.path.join(self.folder, "log.txt"), "a") as fh:
                fh.write(f"{utc_now()} {line}\n")
        except OSError as exc:
            if not self.failures:
                self._fail("log line", exc)

    def tee(self, log: Callable[[str], None]) -> Callable[[str], None]:
        """A log function that writes each line to log.txt (with the UTC time) and passes it on."""
        def out(line):
            self.log_line(str(line))
            log(line)
        return out

    # ----- frames --------------------------------------------------------------------------------------------------
    def frame(self, rgb, depth_m, camera: str, meta: Optional[dict] = None) -> Optional[dict]:
        """Save one look (colour PNG, 16-bit raw depth PNG, the meta JSON) under the next pick's folder. The look
        number goes on after the files already there (an earlier session's look under the same pick, FMEA U4) and every
        file is created exclusively: a frame is never replaced (U9). Never raises."""
        pid = self.pick_id(self.next_seq)
        folder = os.path.join(self.folder, "frames", pid)
        try:
            os.makedirs(folder, exist_ok=True)
            self.look = max(self.look, _last_look(folder)) + 1
            base = os.path.join(folder, f"{self.look:02d}-{camera}")
            m = dict(meta or {})
            n = 0
            entry = {"camera": camera, "look": self.look, "session": self.session}
            if rgb is not None:
                n += write_png(base + ".png", np.ascontiguousarray(np.asarray(rgb)[..., :3]).astype(np.uint8), exclusive=True)
                entry["colour"] = self.rel(base + ".png")
            scale, clipped = m.get("depth_scale"), 0
            if depth_m is not None:
                scale = float(scale) if isinstance(scale, (int, float)) and not isinstance(scale, bool) and scale > 0 else SIM_DEPTH_SCALE
                img, clipped = depth_raw16(depth_m, scale)
                n += write_png(base + "-depth.png", img, exclusive=True)
                entry["depth"] = self.rel(base + "-depth.png")
            doc = {"format": FORMAT_FRAME, "pick": pid, "camera": camera, "look": self.look, "session": self.session,
                   "saved": utc_now(), "depth_unit": "raw", "depth_scale": scale if depth_m is not None else None,
                   "depth_clipped": clipped, "aligned_to": "colour", "meta": m}
            n += _write_json(base + ".json", doc, exclusive=True)
            entry["meta"] = self.rel(base + ".json")
            entry["serial"] = m.get("serial")
            entry["capture_time_ns"] = m.get("capture_time_ns")
            entry["bytes"] = n
            self.bytes["frames"] += n
            self.frames_written += 1
            self.pending_frames.append(entry)
            self.last_frames[camera] = {"pick": pid, "look": self.look, "meta": entry["meta"], "colour": entry.get("colour"),
                                        "serial": m.get("serial"), "capture_time_ns": m.get("capture_time_ns"),
                                        "saved": doc["saved"]}
            serial = m.get("serial")
            if camera not in self.cameras or (serial and not self.cameras[camera].get("serial")):
                self.cameras[camera] = {"serial": serial, "source": m.get("source", "camera"),
                                        "firmware": m.get("firmware"), "usb": m.get("usb")}
            return entry
        except Exception as exc:              # never inside the loop: counted, and the loop stops before the next pick
            self._fail(f"frame {pid} look {self.look} {camera}", exc)
            return None

    def _earlier_frames(self, pid: str) -> List[str]:
        """Frame JSON files under `pid` that this session's pending list does not hold: the looks an earlier session
        left there at its stop (U4). The pick record lists them so none is orphaned."""
        folder = os.path.join(self.folder, "frames", pid)
        mine = {f.get("meta") for f in self.pending_frames}
        try:
            names = sorted(os.listdir(folder))
        except OSError:
            return []
        return [self.rel(os.path.join(folder, n)) for n in names
                if n.endswith(".json") and self.rel(os.path.join(folder, n)) not in mine]

    # ----- picks ---------------------------------------------------------------------------------------------------
    def begin_pick(self, det, zone: str = "", cleanup: bool = False, candidates: int = 0):
        self.open_pick = {"seq": self.next_seq, "det": jsonable(det), "zone": zone, "cleanup": bool(cleanup),
                          "candidates": int(candidates), "start": utc_now(), "t0": time.time()}

    def record_pick(self, res, stacks: Optional[Dict[str, int]] = None, results=None, outcome: Optional[str] = None) -> Optional[str]:
        """Write the pick's record (exclusive create) and the state file; returns the pick id. Never raises."""
        from cell.sorting import _outcome_of
        op = self.open_pick or {"seq": self.next_seq, "det": None, "zone": "", "cleanup": False, "candidates": 0,
                                "start": None, "t0": time.time()}
        seq = op["seq"]
        pid = self.pick_id(seq)
        if stacks is not None:
            self.stacks = dict(stacks)
        if results is not None and getattr(results, "pads_uncertain", None) is not None:
            self.pads_uncertain = dict(results.pads_uncertain)
        out = outcome or (_outcome_of(res) if res is not None else "unknown")
        zone = (getattr(res, "zone", "") or op["zone"]) if res is not None else op["zone"]
        rec = {"format": FORMAT_PICK, "id": pid, "batch": self.batch, "seq": seq, "session": self.session,
               "outcome": out, "target": {"zone": op["zone"], "pad": zone if out == "placed" else None,
                                          "stack_after": self.stacks.get(zone) if out == "placed" else None},
               "detection": op["det"], "candidates": op["candidates"], "cleanup": op["cleanup"],
               "time": {"start": op["start"], "end": utc_now(), "wall_s": round(time.time() - op["t0"], 3),
                        "cycle_s": getattr(res, "cycle_s", None)},
               "result": jsonable(res) if res is not None else None,
               "frames": list(self.pending_frames), "frame_bytes": sum(f.get("bytes", 0) for f in self.pending_frames),
               "frames_earlier_sessions": self._earlier_frames(pid)}
        try:
            n = _write_json(os.path.join(self.folder, "picks", f"{pid}.json"), rec, exclusive=True)
            self.bytes["records"] += n
        except Exception as exc:
            self._fail(f"pick record {pid}", exc)
        self.picks.append({"seq": seq, "outcome": out, "zone": zone, "rejected": getattr(res, "rejected", "") if res else "",
                           "phones": getattr(res, "phones", 1) if res else 1})
        self.pending_frames, self.look, self.open_pick = [], 0, None
        self.next_seq = seq + 1
        if results is not None and getattr(results, "stop_reason", ""):
            self.last_stop = {"reason": results.stop_reason, "code": int(results.stop_code or 0), "at": utc_now(), "pick": pid}
        self.write_state()
        return pid

    def add_operator_item(self, text: str, kind: str = "loop", pick: Optional[str] = None):
        self.operator_items.append({"text": str(text), "kind": kind, "pick": pick, "session": self.session, "at": utc_now()})

    # ----- state and manifest --------------------------------------------------------------------------------------
    def running(self) -> dict:
        """The batch so far, for a live view (the cell page, #188): written into the state file after every pick, as
        the manifest is rewritten only at the start, a resume and the end."""
        outcomes: Dict[str, int] = {}
        for p in self.picks:
            outcomes[p["outcome"]] = outcomes.get(p["outcome"], 0) + 1
        so_far = reconcile_records(self.input_count, self.picks, self.operator_items) if self.input_count else None
        return {"picks": len(self.picks), "frames": self.frames_written, "bytes": dict(self.bytes), "outcomes": outcomes,
                "on_brand_pads": so_far["on_brand_pads"] if so_far else None, "unknown": so_far["unknown"] if so_far else None,
                "reject": so_far["reject"] if so_far else None, "operator_items": so_far["operator_items"] if so_far else None,
                "left": so_far["difference"] if so_far else None, "record_failures": len(self.failures)}

    def write_state(self):
        st = {"format": FORMAT_STATE, "batch": self.batch, "updated": utc_now(), "next_seq": self.next_seq,
              "next_pick": self.pick_id(self.next_seq), "pad_counts": self.stacks, "pads_uncertain": self.pads_uncertain,
              "last_stop": self.last_stop, "session": self.session, "picks": self.picks,
              "running": self.running(), "last_frames": self.last_frames}
        try:
            _write_json(os.path.join(self.folder, "state.json"), st)
        except Exception as exc:
            self._fail("state file", exc)

    def _write_manifest(self):
        self.manifest["cameras"] = self.cameras
        self.manifest["operator_items"] = self.operator_items
        self.manifest["picks"] = len(self.picks)
        self.manifest["frames"] = self.frames_written
        self.manifest["bytes"] = dict(self.bytes)
        self.manifest["record_failures"] = list(self.failures)
        try:
            _write_json(os.path.join(self.folder, "manifest.json"), self.manifest)
        except Exception as exc:
            self._fail("manifest", exc)

    def accounted_before(self) -> int:
        """Phones the earlier sessions of this batch accounted for (placed, rejected phones, operator items that are
        phones): a resumed session's expected_phones is the rest."""
        r = reconcile_records(self.input_count, self.picks, self.operator_items)
        return self.input_count - r["difference"] if r else 0

    def finish(self, results=None, *, exception: Optional[BaseException] = None, pad_audit: Optional[dict] = None,
               end_kind: Optional[str] = None, stop_reason: str = "", stop_code: int = 0) -> dict:
        """Finalise the manifest: end time, how it ended, stop reason and code, operator items, pad counts and the
        reconciliation. Called on every end (run_batch's finally); never raises."""
        try:
            if self.open_pick is not None:        # the pick in flight at an exception: a record of its own
                self.record_pick(None, outcome="in flight at the exception" if exception is not None else "in flight at the end")
            stop_code = int(stop_code or 0)
            if results is not None:
                stop_reason, stop_code = getattr(results, "stop_reason", "") or "", int(getattr(results, "stop_code", 0) or 0)
                for text in getattr(results, "operator_items", []) or []:
                    self.add_operator_item(text, kind="loop")
                self.stacks = dict(getattr(results, "_rec_stacks", None) or self.stacks)
                self.pads_uncertain = dict(getattr(results, "pads_uncertain", None) or self.pads_uncertain)
            if exception is not None:
                from cell.sorting import stop_code_of
                kind = "stopped" if isinstance(exception, (KeyboardInterrupt, SystemExit)) else "exception"
                stop_reason = stop_reason or (f"operator interrupt ({type(exception).__name__})" if kind == "stopped"
                                              else f"exception: {type(exception).__name__}: {exception}")
                stop_code = stop_code or stop_code_of(exception)      # FMEA U3: every stop counted by its cause
            else:
                kind = end_kind or ("stopped" if stop_reason else "normal")
            if stop_reason:
                self.last_stop = {"reason": stop_reason, "code": stop_code, "at": utc_now()}
            pad_kinds = {p: pad_kind(p) for p in self.stacks}
            rec = reconcile_records(self.input_count, self.picks, self.operator_items, pad_audit=pad_audit,
                                    loop_accounting=getattr(results, "accounting", None) if results is not None else None,
                                    complete=exception is None)
            end = utc_now()
            sess = self.manifest["sessions"][-1]
            sess.update({"end": end, "end_kind": kind, "stop_reason": stop_reason, "stop_code": stop_code,
                         "last_seq": self.next_seq - 1 if self.next_seq - 1 >= sess["first_seq"] else None})
            self.manifest.update({"status": "closed", "end": end, "end_kind": kind, "stop_reason": stop_reason, "stop_code": stop_code,
                                  "pad_counts": {"loop": self.stacks, "kind": pad_kinds, "uncertain": self.pads_uncertain,
                                                 "operator": pad_audit},
                                  "reconciliation": rec, "trailing_frames": len(self.pending_frames)})
            self.write_state()
            self._write_manifest()
            self.finished = True
            if rec is not None:
                self.log(f"RESULT recorder: batch {self.batch} closed ({kind}{': ' + stop_reason if stop_reason else ''}); "
                         f"{len(self.picks)} pick records, {self.frames_written} frames, {self.bytes['frames'] + self.bytes['records']} bytes; "
                         f"reconciliation {rec['line']}")
            return self.manifest
        except Exception as exc:                  # finalising must not hide the run's own end
            self._fail("finish", exc)
            return self.manifest


def pad_kind(pad: str) -> str:
    """brand, unknown or reject for a pad or zone name (apple-2, unknown-1, reject, or a plain model name: brand)."""
    from cell import geometry as G
    b = G.brand_of_pad(pad)
    if b == G.UNKNOWN_ZONE:
        return "unknown"
    if b == G.REJECT_ZONE:
        return "reject"
    return "brand"


def reconcile_records(input_count: int, picks: Sequence[dict], operator_items: Sequence[dict],
                      pad_audit: Optional[dict] = None, loop_accounting: Optional[dict] = None,
                      complete: bool = True) -> Optional[dict]:
    """The batch balance of the interim finish line: phones in = correct + unknown + wrong + reject + operator items.

    From the pick records: phones placed on brand pads (correct + wrong) and on unknown pads, rejected phones (a refused
    unit counts at least two, a phone with no destination one; a non-phone object none). Operator items that are
    phones: every item but the loop's non-phone ones. `pad_audit`, the operator's end-of-batch count per pad
    {pad: {"count": n, "wrong": k}}, splits correct from wrong and replaces the loop's counts where given. The
    difference is phones in minus everything counted; 0 reconciles. Mirrors cell.sorting._accounting (one session,
    no audit: difference == unaccounted - over)."""
    if input_count is None:
        return None
    placed = [p for p in picks if p.get("outcome") == "placed"]
    brand = sum(1 for p in placed if pad_kind(p.get("zone") or "") == "brand")
    unknown = sum(1 for p in placed if pad_kind(p.get("zone") or "") == "unknown")
    rej = [p for p in picks if p.get("outcome") == "rejected"]
    reject_phones = sum(max(2, int(p.get("phones") or 2)) if p.get("rejected") == "unit" else
                        (1 if p.get("rejected") == "no-destination" else 0) for p in rej)
    reject_objects = sum(1 for p in rej if p.get("rejected") == "non-phone")
    nonphone_op = sum(1 for o in operator_items if "not a phone" in o.get("text", ""))
    op_phones = len(operator_items) - nonphone_op
    correct = wrong = None
    audited = bool(pad_audit)
    if audited:
        a_brand = {p: v for p, v in pad_audit.items() if pad_kind(p) == "brand"}
        a_unknown = {p: v for p, v in pad_audit.items() if pad_kind(p) == "unknown"}
        wrong = sum(int(v.get("wrong", 0)) for v in a_brand.values())
        correct = sum(int(v.get("count", 0)) for v in a_brand.values()) - wrong
        if a_unknown:
            unknown = sum(int(v.get("count", 0)) for v in a_unknown.values())
        on_brand = correct + wrong
    else:
        on_brand = brand
    counted = on_brand + unknown + reject_phones + op_phones
    diff = int(input_count) - counted
    line = (f"in {input_count} = " + (f"correct {correct} + wrong {wrong}" if audited else f"brand pads {on_brand} (correct/wrong not audited)")
            + f" + unknown {unknown} + reject {reject_phones} + operator {op_phones}; difference {diff}"
            + ("" if complete else " (the run ended by an exception: the loop's operator list is missing)"))
    out = {"in": int(input_count), "correct": correct, "wrong": wrong, "on_brand_pads": on_brand, "unknown": unknown,
           "reject": reject_phones, "reject_objects": reject_objects, "operator_items": op_phones,
           "operator_items_non_phone": nonphone_op, "difference": diff, "reconciles": diff == 0, "audited": audited,
           "complete": complete, "line": line,
           "loop_brand_pads": brand}
    if loop_accounting:
        out["loop_accounting"] = jsonable(loop_accounting)
    return out


class RecordedFrames:
    """Wraps a frame source with the loop's frames contract (a call returns (rgb, depth_m, CameraModel, camera_name),
    cell.perception_detector.RigFrames, cell.frames_real) and saves every frame through the recorder. The source's
    `last_meta` (cell.frames_real) is saved as it is; a sim source without one gives the camera model's intrinsics.
    Every other attribute passes through to the source."""

    def __init__(self, source, recorder: Recorder):
        self._source, self._recorder = source, recorder
        self._n = 0

    def __call__(self, *args, **kwargs):
        out = self._source(*args, **kwargs)
        rgb, depth, model, name = out
        self._n += 1
        meta = getattr(self._source, "last_meta", None)
        meta = dict(meta) if isinstance(meta, dict) else camera_meta(model, name)
        if meta.get("source") == "sim":
            meta.setdefault("capture_time_ns", time.time_ns())      # host time: the sim has no sensor clock
            meta.setdefault("frame_number", self._n)
            meta.setdefault("depth_noise", getattr(self._source, "depth_noise", None))
        self._recorder.frame(rgb, depth, name, meta)
        return out

    def capture(self) -> dict:
        """One recorded frame as the dict WristDepthRefiner's `source` takes, the shape of
        cell.frames_real.RealFrames.capture. Defined here so the wrist hover frames are recorded too: through
        `__getattr__` the source's own `capture` would call the unwrapped source (FMEA U9, review 2026-12-22 F7)."""
        rgb, depth, _, _ = self()
        return {"rgb": rgb, "distance_to_image_plane": depth, "meta": getattr(self._source, "last_meta", None)}

    def __getattr__(self, name):
        return getattr(self._source, name)

    def __setattr__(self, name, value):
        if name.startswith("_"):
            object.__setattr__(self, name, value)
        else:
            setattr(self._source, name, value)


# ----- the real path's entry ---------------------------------------------------------------------------------------
def run_batch(arm, perception, zones, settings, recorder: Recorder, *, classifier=None, zone_of=None,
              zone_threshold: Optional[float] = None, pad_audit: Optional[Callable[[], Optional[dict]]] = None,
              log: Callable[[str], None] = print, **sort_kwargs):
    """One batch on the real path through the recorder (issue #140): refuses a threshold mismatch before any motion
    (FMEA U6), runs cell.sorting.sort_pile with expected_phones from the operator-entered count (U8) and the
    recorder's pad counts, and finalises the manifest on a normal end, a stop and an exception (U3). `pad_audit()`,
    called at a non-exception end, returns the operator's end-of-batch pad count or None. Returns sort_pile's results."""
    from cell import sorting as SRT
    brand_routed = settings.station or (zone_of is not None and SRT.zone_threshold_of(zone_of) is not None) or zone_threshold is not None
    if classifier is not None:
        SRT.check_thresholds(settings, classifier, zone_of=zone_of, zone_threshold=zone_threshold)
    elif brand_routed:
        raise SRT.ThresholdMismatch("brand routing or the station is on but no classifier was given: the thresholds have no source")
    remaining = recorder.input_count - recorder.accounted_before()
    s = dataclasses.replace(settings, expected_phones=max(0, remaining))
    stacks = recorder.stacks if recorder.stacks else {k: 0 for k in zones}
    tee = recorder.tee(log)
    recorder.log = tee                        # the recorder's own lines (a failed write) go to the run's log and log.txt
    try:
        results = SRT.sort_pile(arm, perception, zones, s, log=tee, stacks=stacks, zone_of=zone_of, recorder=recorder, **sort_kwargs)
        results._rec_stacks = stacks
    except BaseException as exc:
        recorder.stacks = dict(stacks)
        recorder.finish(None, exception=exc)
        raise
    audit = None
    try:
        if pad_audit is not None:
            try:
                audit = pad_audit()
            except Exception as exc:          # an audit prompt that fails leaves the balance unaudited
                tee(f"RESULT recorder: pad audit failed ({type(exc).__name__}: {exc}); reconciliation unaudited")
    finally:
        recorder.finish(results, pad_audit=audit)
    return results
