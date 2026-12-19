"""The audit's silent fallbacks (results/audit-2026-12-18.md G, H, I) keep their fallback and say what they swallowed."""
import importlib
import logging
import os
import sys
import types

import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


def test_attach_ik_oracle_keeps_the_reason(monkeypatch, caplog):
    pytest.importorskip("pxr")
    from cell.arm_sim import SimArm

    class Boom:
        def __init__(self, *a, **k):
            raise OSError("no route to host")
    wrapper = types.ModuleType("xarm.wrapper")
    wrapper.XArmAPI = Boom
    monkeypatch.setitem(sys.modules, "xarm", types.ModuleType("xarm"))
    monkeypatch.setitem(sys.modules, "xarm.wrapper", wrapper)
    arm = object.__new__(SimArm)
    arm.tool_length = 0.2
    with caplog.at_level(logging.WARNING, logger="cell.arm_sim"):
        assert arm.attach_ik_oracle("10.0.0.9") is False
    assert arm.oracle is None and "no route to host" in arm.ik_oracle_error
    assert any("no route to host" in r.getMessage() for r in caplog.records)


def test_tune_drives_failure_is_logged(monkeypatch, caplog):
    pytest.importorskip("pxr")
    from cell.arm_sim import SimArm
    from cell.arm_fake import FakeArm
    monkeypatch.setattr(FakeArm, "connect", lambda self, port=None, **kw: None)
    arm = object.__new__(SimArm)
    arm.arm = object()

    def bad():
        raise RuntimeError("physics not running")
    arm.tune_drives = bad
    with caplog.at_level(logging.WARNING, logger="cell.arm_sim"):
        arm.connect()
    assert any("physics not running" in r.getMessage() for r in caplog.records)


def test_connect_tunes_the_drives_once_the_articulation_exists(monkeypatch, caplog):
    """Audit G follow-up (results/area-4-drives.md): the constructor's auto-connect runs before self.arm exists and
    must neither warn nor count as tuned; the explicit connect() afterwards must call tune_drives."""
    pytest.importorskip("pxr")
    from cell.arm_sim import SimArm
    from cell.arm_fake import FakeArm
    monkeypatch.setattr(FakeArm, "connect", lambda self, port=None, **kw: None)
    arm = object.__new__(SimArm)
    calls = []
    arm.tune_drives = lambda: calls.append(1)
    with caplog.at_level(logging.WARNING, logger="cell.arm_sim"):
        arm.connect()                                  # constructor-time: no articulation yet
    assert calls == [] and not arm.drives_tuned and not caplog.records
    arm.arm = object()
    arm.connect()
    assert calls == [1] and arm.drives_tuned


def test_tune_drives_sets_efforts_and_floors_stiffness():
    pytest.importorskip("pxr")
    from cell.arm_sim import SimArm

    class Wrap:
        def __init__(self, a): self.a = np.asarray(a, float)
        def numpy(self): return self.a

    class Art:
        num_dofs = 6
        def __init__(self): self.eff = None; self.gains = None
        def set_dof_max_efforts(self, e): self.eff = e
        def get_dof_gains(self): return Wrap([[5000, 5000, 3000, 3000, 189, 75]]), Wrap([[1.0] * 6])
        def set_dof_gains(self, stiffnesses, dampings): self.gains = (stiffnesses, dampings)
    arm = object.__new__(SimArm)
    arm.arm = Art()
    k, d = arm.tune_drives()
    assert (arm.arm.eff == 1000.0).all() and arm.arm.eff.shape == (1, 6)
    assert k[4] == SimArm.MIN_STIFFNESS and k[5] == SimArm.MIN_STIFFNESS and k[0] == 5000
    assert np.allclose(arm.arm.gains[1][0], k * SimArm.DRIVE_DAMPING_OVER_STIFFNESS)


def test_perception_cloud_catalogue_fallback_warns(monkeypatch, caplog):
    import cell.perception_cloud as PC
    import cell
    broken = types.ModuleType("cell.catalogue")

    def __getattr__(name):
        raise ImportError("catalogue needs USD")
    broken.__getattr__ = __getattr__                      # from cell import catalogue -> attribute access on the module
    monkeypatch.setitem(sys.modules, "cell.catalogue", broken)
    monkeypatch.setattr(cell, "catalogue", broken, raising=False)
    try:
        with caplog.at_level(logging.WARNING, logger="cell.perception_cloud"):
            importlib.reload(PC)
        assert any("catalogue size limits not read" in r.getMessage() for r in caplog.records)
        assert PC.PHONE_MAX_LENGTH == pytest.approx(0.1609)
    finally:
        monkeypatch.undo()
        importlib.reload(PC)


def test_oversize_check_skip_and_brand_lookup_warn_once(monkeypatch, caplog):
    import cell.perception as P
    import cell.perception_detector as PD
    from tests.test_perception_detector import FixedBoxes, loose_box, overhead_camera, render, Phone
    monkeypatch.setattr(PD, "_WARNED_OVERSIZE", False)
    cam = overhead_camera()
    depth, rgb, masks = render(cam, [Phone(0.5, 0.15, 0.0085, 30.0)], 0.0)

    class NoPose(type(cam)):
        def position(self):
            raise RuntimeError("camera model has no pose")
    cam.__class__ = NoPose
    per = PD.DetectorPerception(FixedBoxes([loose_box(masks[0])]))
    with caplog.at_level(logging.WARNING, logger="cell.perception_detector"):
        per.find_phones_in(rgb, depth, cam, "t")
        per.find_phones_in(rgb, depth, cam, "t")
    msgs = [r.getMessage() for r in caplog.records if "oversize" in r.getMessage()]
    assert len(msgs) == 1 and "no pose" in msgs[0]

    import builtins
    real_import = builtins.__import__

    def fake_import(name, globals=None, locals=None, fromlist=(), level=0):
        if name == "cell" and fromlist and "catalogue" in fromlist:
            raise ImportError("no usd")
        return real_import(name, globals, locals, fromlist, level)
    monkeypatch.setattr(P, "_WARNED_BRAND_LOOKUP", False)
    monkeypatch.setattr(builtins, "__import__", fake_import)
    with caplog.at_level(logging.WARNING, logger="cell.perception"):
        assert P.brand_of_model("zz-not-a-phone") is None
        assert P.brand_of_model("zz-not-a-phone") is None
    msgs = [r.getMessage() for r in caplog.records if "brand_of_model" in r.getMessage()]
    assert len(msgs) == 1 and "no usd" in msgs[0]
