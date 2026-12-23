"""cell.correct_rate: the correct-pad counter of issue #158 and its exact binomial interval."""
import pytest

from cell import correct_rate as CR


def test_classes_add_up_to_the_phones_in():
    finals = {
        "/World/phones/phone_00": {"state": "pad:apple-2", "brand": "apple"},
        "/World/phones/phone_01": {"state": "pad:google-1", "brand": "motorola"},
        "/World/phones/phone_02": {"state": "pad:unknown-1", "brand": "samsung"},
        "/World/phones/phone_03": {"state": "pad:reject", "brand": "google"},
        "/World/phones/phone_04": {"state": "pad:reject", "brand": "other"},
        "/World/phones/phone_05": {"state": "stray", "brand": "google"},
        "/World/phones/phone_06": {"state": "left", "brand": "apple"},
        "/World/phones/phone_07": {"state": "pad:apple", "brand": "apple"},      # a legacy layout pad name
    }
    t = CR.tally(finals, 8, welded=["phone_04"])
    assert (t["correct"], t["wrong"], t["unknown"], t["reject_lone"], t["reject_welded"], t["stray"], t["left"]) == (2, 1, 1, 1, 1, 1, 1)
    assert t["reconciles"] and t["n"] == 8


def test_a_run_that_lost_a_phone_does_not_reconcile():
    t = CR.tally({"/World/phones/phone_00": {"state": "pad:apple-1", "brand": "apple"}}, 2)
    assert not t["reconciles"] and t["counted"] == 1 and t["n"] == 2


@pytest.mark.parametrize("k,n,lo,hi", [
    (89, 120, 0.654, 0.817),       # the review's 69778c2 high40 count
    (112, 120, 0.873, 0.971),
    (224, 240, 0.894, 0.961),      # the interim finish line
    (0, 10, 0.0, 0.308),
    (10, 10, 0.692, 1.0),
])
def test_clopper_pearson_interval(k, n, lo, hi):
    a, b = CR.binomial_ci(k, n)
    assert a == pytest.approx(lo, abs=0.001) and b == pytest.approx(hi, abs=0.001)


def test_fmt():
    assert CR.fmt(48, 60) == "48/60 = 80.0 % [67.7, 89.2]"
