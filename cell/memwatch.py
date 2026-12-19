"""Memory watch for long runs (area 3, the GPU memory leak in scenario-v1.py; results/area-9-gpu-leak.md).

MemWatch.sample() returns one dict and one `RESULT memory: ...` line: GPU memory (nvidia-smi, this pid's
compute context and the whole card), torch's allocator (allocated, reserved) when torch is imported, the
count of live torch tensors (CUDA and CPU), render products on the stage (prims under /Render), the stage's
prim count, the process RSS and the count of Python objects the collector tracks. MemWatch.snapshot()
compares Python object counts by type, and tracemalloc's top allocation sites, with the previous snapshot,
and returns the lines of what grew most.

Every probe is optional: a probe that fails reads None and never stops the run. Only `track` objects
(name -> object) add counters of their own: the length of every list, dict, deque or set attribute and the
bytes of every numpy array attribute, one level deep, so a cache that keeps one frame per look shows up as a
growing length.
"""
from __future__ import annotations

import functools
import gc
import os
import subprocess
import sys
import time
from collections import Counter
from typing import Callable, Dict, List, Optional


def gpu_mb_nvidia_smi(pid: Optional[int] = None) -> Dict[str, Optional[int]]:
    """{'pid_mb': this process's compute memory (None when nvidia-smi does not list it), 'card_mb': the card's use}."""
    pid = os.getpid() if pid is None else pid
    out = {"pid_mb": None, "card_mb": None}
    try:
        r = subprocess.run(["nvidia-smi", "--query-compute-apps=pid,used_memory", "--format=csv,noheader,nounits"],
                           capture_output=True, text=True, timeout=10).stdout
        for line in r.strip().splitlines():
            p, mb = [t.strip() for t in line.split(",")[:2]]
            if p.isdigit() and int(p) == pid and mb.isdigit():
                out["pid_mb"] = int(mb)
        r = subprocess.run(["nvidia-smi", "--query-gpu=memory.used", "--format=csv,noheader,nounits"],
                           capture_output=True, text=True, timeout=10).stdout
        out["card_mb"] = int(r.strip().splitlines()[0])
    except Exception:
        pass
    return out


def card_total_mb() -> Optional[int]:
    """The card's total memory in MiB (nvidia-smi), None when it cannot be read."""
    try:
        r = subprocess.run(["nvidia-smi", "--query-gpu=memory.total", "--format=csv,noheader,nounits"],
                           capture_output=True, text=True, timeout=10).stdout
        return int(r.strip().splitlines()[0])
    except Exception:
        return None


class RunningSwitch:
    """When cell.build.CameraRig's "auto" mode stops pausing its render products (issue 4, results/area-9-gpu-leak.md).

    Paused render products cost about 110 MiB of GPU memory per capture that the renderer never gives back; render
    products left running are flat but make the simulation about 2.5 times slower. "auto" pauses (fast) until this
    process holds `threshold_mb` of GPU memory, then leaves them running for the rest of the run. The threshold is
    CAMERA_RIG_RUNNING_ABOVE_MIB, else `fraction` (CAMERA_RIG_RUNNING_FRACTION, default 0.5) of the card. due() is
    False whenever a probe fails, so a machine without nvidia-smi keeps pausing."""

    def __init__(self, threshold_mb: Optional[float] = None, fraction: Optional[float] = None,
                 probe: Callable = gpu_mb_nvidia_smi, total_probe: Callable = card_total_mb):
        self.probe = probe
        if threshold_mb is None and os.environ.get("CAMERA_RIG_RUNNING_ABOVE_MIB"):
            threshold_mb = float(os.environ["CAMERA_RIG_RUNNING_ABOVE_MIB"])
        if threshold_mb is None:
            frac = float(os.environ.get("CAMERA_RIG_RUNNING_FRACTION", "0.5")) if fraction is None else fraction
            total = total_probe()
            threshold_mb = None if total is None else frac * total
        self.threshold_mb = threshold_mb
        self.last_mb: Optional[int] = None

    def due(self) -> bool:
        if self.threshold_mb is None:
            return False
        try:
            self.last_mb = self.probe().get("pid_mb")
        except Exception:
            self.last_mb = None
        return self.last_mb is not None and self.last_mb >= self.threshold_mb


def rss_mb() -> Optional[float]:
    try:
        with open("/proc/self/status") as fh:
            for line in fh:
                if line.startswith("VmRSS:"):
                    return int(line.split()[1]) / 1024.0
    except Exception:
        return None
    return None


def torch_stats() -> Dict[str, Optional[float]]:
    """torch's CUDA allocator (MiB) and live tensors, only when torch is already imported (never imports it)."""
    torch = sys.modules.get("torch")
    out = {"torch_alloc_mb": None, "torch_reserved_mb": None, "tensors_cuda": None, "tensors_cpu": None}
    if torch is None:
        return out
    try:
        if torch.cuda.is_available() and torch.cuda.is_initialized():
            out["torch_alloc_mb"] = torch.cuda.memory_allocated() / 2 ** 20
            out["torch_reserved_mb"] = torch.cuda.memory_reserved() / 2 ** 20
    except Exception:
        pass
    n_cuda = n_cpu = 0
    try:
        for o in gc.get_objects():
            try:
                if isinstance(o, torch.Tensor):
                    if o.is_cuda:
                        n_cuda += 1
                    else:
                        n_cpu += 1
            except Exception:
                continue
        out["tensors_cuda"], out["tensors_cpu"] = n_cuda, n_cpu
    except Exception:
        pass
    return out


def stage_stats(stage) -> Dict[str, Optional[int]]:
    """Render products (prims under /Render whose type is RenderProduct) and all prims on the stage."""
    out = {"render_products": None, "prims": None}
    if stage is None:
        return out
    try:
        n_rp = n = 0
        for p in stage.TraverseAll():
            n += 1
            if p.GetTypeName() == "RenderProduct":
                n_rp += 1
        out["render_products"], out["prims"] = n_rp, n
    except Exception:
        pass
    return out


def container_sizes(obj, prefix: str = "") -> Dict[str, int]:
    """Lengths of list/dict/set/deque attributes and bytes of numpy array attributes of one object, one level deep."""
    out = {}
    try:
        items = vars(obj).items()
    except TypeError:
        return out
    for k, v in items:
        name = f"{prefix}{k}"
        if isinstance(v, (list, dict, set, tuple)) or type(v).__name__ == "deque":
            out[name] = len(v)
        elif type(v).__name__ == "ndarray":
            out[name + ".bytes"] = int(v.nbytes)
    return out


def type_counts() -> Counter:
    return Counter(type(o).__name__ for o in gc.get_objects())


class MemWatch:
    def __init__(self, stage=None, track: Optional[Dict[str, object]] = None, every: int = 10, tracemalloc_frames: int = 0,
                 gpu_probe: Callable = gpu_mb_nvidia_smi, log: Callable = print, counters: Optional[Callable[[], dict]] = None):
        self.stage, self.track, self.every, self.log = stage, dict(track or {}), every, log
        self.counters = counters              # a callable returning extra counters for the line (camera captures, looks)
        self.gpu_probe = gpu_probe
        self.samples: List[dict] = []
        self._types: Optional[Counter] = None
        self._sizes: Optional[Dict[str, int]] = None
        self._tm = None
        self.t0 = time.time()
        if tracemalloc_frames:
            import tracemalloc
            if not tracemalloc.is_tracing():
                tracemalloc.start(tracemalloc_frames)
            self._tm = tracemalloc.take_snapshot()

    def sizes(self) -> Dict[str, int]:
        out = {}
        for name, obj in self.track.items():
            out.update(container_sizes(obj, prefix=f"{name}."))
        return out

    def sample(self, label: str = "") -> dict:
        s = {"label": label, "n": len(self.samples), "wall_s": round(time.time() - self.t0, 1)}
        s.update(self.gpu_probe())
        s.update(torch_stats())
        s.update(stage_stats(self.stage))
        s["rss_mb"] = rss_mb()
        s["py_objects"] = len(gc.get_objects())
        extra = {}
        if self.counters is not None:
            try:
                extra = dict(self.counters())
            except Exception:
                extra = {}
        s.update(extra)
        self.samples.append(s)
        fmt = lambda v: "?" if v is None else (f"{v:.0f}" if isinstance(v, float) else str(v))   # noqa: E731
        self.log(f"RESULT memory: {label} t {s['wall_s']:.0f} s; gpu pid {fmt(s['pid_mb'])} MiB card {fmt(s['card_mb'])} MiB; "
                 f"torch alloc {fmt(s['torch_alloc_mb'])} reserved {fmt(s['torch_reserved_mb'])} MiB, tensors cuda {fmt(s['tensors_cuda'])} "
                 f"cpu {fmt(s['tensors_cpu'])}; render products {fmt(s['render_products'])}, prims {fmt(s['prims'])}; "
                 f"rss {fmt(s['rss_mb'])} MiB; py objects {s['py_objects']}" + "".join(f"; {k} {fmt(v)}" for k, v in extra.items()))
        if self.every and len(self.samples) % self.every == 0:
            for line in self.snapshot():
                self.log(line)
        return s

    # --- attribution: GPU memory change across each call of chosen methods ----------------------
    def attribute(self, obj, methods, prefix: str):
        """Wrap obj.<method> for each name: every call measures this pid's GPU memory before and after and adds the
        change to self.attrib[prefix.method] = [calls, MiB]. Inclusive: a wrapped call inside another counts in both.
        Slow (two nvidia-smi calls per call): a diagnostic run only."""
        for m in methods:
            fn = getattr(obj, m, None)
            if fn is not None and callable(fn):
                setattr(obj, m, self.wrap(fn, f"{prefix}.{m}"))

    def wrap(self, fn, key: str):
        """fn wrapped to add its calls' GPU memory change to self.attrib[key]."""
        if not hasattr(self, "attrib"):
            self.attrib = {}
        self.attrib.setdefault(key, [0, 0])

        @functools.wraps(fn)                 # keeps the signature: cell.sorting inspects hooks for their keywords
        def wrapped(*a, **k):
            g0 = self.gpu_probe().get("pid_mb")
            try:
                return fn(*a, **k)
            finally:
                g1 = self.gpu_probe().get("pid_mb")
                rec = self.attrib[key]
                rec[0] += 1
                if g0 is not None and g1 is not None:
                    rec[1] += g1 - g0
        return wrapped

    def attrib_line(self) -> str:
        rows = sorted(getattr(self, "attrib", {}).items(), key=lambda kv: -abs(kv[1][1]))
        return "RESULT memory attribution: " + ", ".join(f"{k} {v[1]:+d} MiB in {v[0]} calls" for k, v in rows if v[0])

    def snapshot(self, top: int = 8) -> List[str]:
        """What grew since the last snapshot: object types, tracked containers, tracemalloc sites."""
        lines = []
        if getattr(self, "attrib", None):
            lines.append(self.attrib_line())
        tc = type_counts()
        if self._types is not None:
            grew = sorted(((tc[k] - self._types.get(k, 0), k) for k in tc), reverse=True)[:top]
            lines.append("RESULT memory growth types: " + ", ".join(f"{k} +{d}" for d, k in grew if d > 0))
        self._types = tc
        sz = self.sizes()
        if self._sizes is not None:
            grew = sorted(((v - self._sizes.get(k, 0), k) for k, v in sz.items()), reverse=True)[:top]
            lines.append("RESULT memory growth tracked: " + ", ".join(f"{k} +{d} (now {sz[k]})" for d, k in grew if d > 0))
        self._sizes = sz
        if self._tm is not None:
            import tracemalloc
            snap = tracemalloc.take_snapshot()
            stats = snap.compare_to(self._tm, "lineno")[:top]
            lines.append("RESULT memory growth tracemalloc: " + "; ".join(
                f"{st.traceback[0].filename.rsplit('/', 2)[-1]}:{st.traceback[0].lineno} {st.size_diff / 2 ** 20:+.1f} MiB ({st.count_diff:+d})" for st in stats))
            self._tm = snap
        return lines
