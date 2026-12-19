"""cell.link_watch: forward kinematics on a synthetic 2-joint chain, the ceiling check and the phase classifier."""
import math

import numpy as np
import pytest

from cell import link_watch as LW


def chain():
    # base at origin; joint1 about Y at the base top (z=0), link1 is a 1 m arm along +z; joint2 about Y at its tip, link2 0.5 m along +z
    j1 = LW.Joint("j1", "base", "l1", LW.rt(), LW.rt(), (0, 1, 0), 0)
    j2 = LW.Joint("j2", "l1", "l2", LW.rt(None, (0, 0, 1.0)), LW.rt(), (0, 1, 0), 1)
    fk = LW.ChainFK("base", LW.rt(), [j1, j2])
    fk.parts["l1"] = ("l1", np.array([[0, 0, 0.0], [0, 0, 1.0]]))
    fk.parts["l2"] = ("l2", np.array([[0, 0, 0.0], [0, 0, 0.5]]))
    return fk


def test_straight_up_and_folded():
    fk = chain()
    assert fk.part_tops([0, 0])["l2"][0] == pytest.approx(1.5)
    assert fk.part_tops([0, math.pi])["l2"][0] == pytest.approx(1.0)       # folded down: the highest point of l2 is its base at the joint
    assert fk.part_tops([math.pi / 2, 0])["l2"][0] == pytest.approx(0.0, abs=1e-9)   # lying along x


def test_path_max_finds_the_top_of_the_path():
    z, part, frac, _ = chain().path_max([0, math.pi], [0, 0])
    assert z == pytest.approx(1.5) and part == "l2" and frac == pytest.approx(1.0)


def test_ceiling_check_counts_crossings_and_phases():
    logs = []
    chk = LW.CeilingCheck(chain(), 1.2, log=logs.append, label_fn=lambda: "carry")
    chk([90, 0], [90, 90])                    # stays low: lying along x
    assert chk.crossings == 0 and not [l for l in logs if "would take" in l]
    chk([0, 180], [0, 0])                     # ends straight up, 1.5 m
    assert chk.checked == 2 and chk.crossings == 1 and len([l for l in logs if "would take" in l]) == 1 and any("carry" in l for l in logs)
    assert chk.by_label["carry"] == pytest.approx(1.5)
    assert "1 would cross" in chk.summary()


def test_ceiling_raises_when_asked():
    chk = LW.CeilingCheck(chain(), 1.2, log=lambda m: None, raise_on_cross=True, label_fn=lambda: "x")
    with pytest.raises(LW.CeilingCrossing):
        chk([0, 0], [0, 0])


def test_install_ceiling_skips_a_backend_without_fk():
    logs = []
    assert LW.install_ceiling(object(), 1.2, log=logs.append) is None and "not checked" in logs[0]


def test_classify_frames_phases():
    f = lambda *names: [(n, "x.py", "") for n in names]
    assert LW.classify_frames(f("top_face_visibility")) == "visibility check"
    assert LW.classify_frames(f("descend", "_pick_and_place", "sort_pile")) == "pick"
    assert LW.classify_frames(f("foo")) == "other"


def test_near_camera():
    d, c = LW.near_camera(0.55, 0.45)
    assert d < 0.01 and c == (0.55, 0.457)
