"""cell.memwatch: the memory line, the growth report of tracked containers, probes that fail read None."""
import numpy as np

from cell import memwatch as M


class _Prim:
    def __init__(self, t):
        self._t = t

    def GetTypeName(self):
        return self._t


class _Stage:
    def __init__(self, types):
        self.types = types

    def TraverseAll(self):
        return [_Prim(t) for t in self.types]


class _Cache:
    def __init__(self):
        self.frames = []
        self.arr = np.zeros(10)


def _watch(**kw):
    lines = []
    w = M.MemWatch(gpu_probe=lambda: {"pid_mb": 100, "card_mb": 200}, log=lines.append, **kw)
    return w, lines


def test_sample_line_and_counts():
    w, lines = _watch(stage=_Stage(["Xform", "RenderProduct", "RenderProduct", "Mesh"]), every=0,
                      counters=lambda: {"captures": 7})
    s = w.sample("pick 1")
    assert s["render_products"] == 2 and s["prims"] == 4 and s["pid_mb"] == 100 and s["captures"] == 7
    assert lines[0].startswith("RESULT memory: pick 1") and "render products 2" in lines[0] and "captures 7" in lines[0]


def test_growth_of_a_tracked_container_is_reported():
    c = _Cache()
    w, lines = _watch(track={"cache": c}, every=2)
    w.sample("a"); w.sample("b")              # the first snapshot: the baseline
    c.frames.extend([1, 2, 3])
    w.sample("c"); w.sample("d")
    grew = [l for l in lines if l.startswith("RESULT memory growth tracked")]
    assert grew and "cache.frames +3 (now 3)" in grew[-1]


def test_failing_probes_read_none():
    class Bad:
        def TraverseAll(self):
            raise RuntimeError("no stage")
    w, lines = _watch(stage=Bad(), every=0, counters=lambda: 1 / 0)
    s = w.sample("x")
    assert s["render_products"] is None and "render products ?" in lines[0]


def test_container_sizes_one_level():
    c = _Cache()
    c.frames.append(np.zeros(5))
    assert M.container_sizes(c, "c.") == {"c.frames": 1, "c.arr.bytes": 80}


def test_attribution_adds_each_calls_change():
    level = {"mb": 100}
    lines = []
    w = M.MemWatch(gpu_probe=lambda: {"pid_mb": level["mb"], "card_mb": None}, log=lines.append, every=0)

    class Obj:
        def grow(self, n):
            level["mb"] += n
            return n
    o = Obj()
    w.attribute(o, ["grow", "missing"], "obj")
    assert o.grow(30) == 30 and o.grow(20) == 20
    f = w.wrap(lambda: None, "noop")
    f()
    assert w.attrib == {"obj.grow": [2, 50], "noop": [1, 0]}
    assert w.attrib_line().startswith("RESULT memory attribution: obj.grow +50 MiB in 2 calls")


def test_wrap_keeps_the_signature():
    import inspect
    w, _ = _watch(every=0)

    def refine(det, wrist_split=None):
        return det
    assert "wrist_split" in inspect.signature(w.wrap(refine, "r")).parameters


def test_running_switch_threshold_from_fraction(monkeypatch):
    monkeypatch.delenv("CAMERA_RIG_RUNNING_ABOVE_MIB", raising=False)
    monkeypatch.delenv("CAMERA_RIG_RUNNING_FRACTION", raising=False)
    used = {"pid_mb": 3000}
    sw = M.RunningSwitch(probe=lambda: dict(used), total_probe=lambda: 16000)
    assert sw.threshold_mb == 8000
    assert not sw.due() and sw.last_mb == 3000
    used["pid_mb"] = 8000
    assert sw.due()


def test_running_switch_env_and_failures(monkeypatch):
    monkeypatch.setenv("CAMERA_RIG_RUNNING_ABOVE_MIB", "500")
    sw = M.RunningSwitch(probe=lambda: {"pid_mb": 600}, total_probe=lambda: None)
    assert sw.threshold_mb == 500 and sw.due()
    monkeypatch.delenv("CAMERA_RIG_RUNNING_ABOVE_MIB")
    assert not M.RunningSwitch(probe=lambda: {"pid_mb": 10 ** 6}, total_probe=lambda: None).due()   # no card total: keep pausing
    assert not M.RunningSwitch(threshold_mb=1, probe=lambda: {"pid_mb": None}).due()                # pid not listed

    def boom():
        raise RuntimeError("no nvidia-smi")
    assert not M.RunningSwitch(threshold_mb=1, probe=boom).due()
