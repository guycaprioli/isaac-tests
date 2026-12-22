"""docs/loop-map-2026-12-22.md quotes the loop's settings and stop codes: they must stay the code's."""
import ast
import os
import re

from cell import arm as A
from cell import guarded as GD
from cell import pile_top as PT
from cell import sorting as SO

DOC = os.path.join(os.path.dirname(__file__), "..", "docs", "loop-map-2026-12-22.md")


def _section(n):
    text = open(DOC, encoding="utf-8").read()
    return text.split(f"\n## {n}. ")[1].split("\n## ")[0]


def test_the_numbers_are_the_loops_defaults():
    rows = re.findall(r"^\| `(\w+)` \| ([^|]+) \|", _section(3), re.M)
    assert len(rows) >= 20
    s = SO.SortSettings()
    wrong = {k: (v.strip(), getattr(s, k)) for k, v in rows if ast.literal_eval(v.strip()) != getattr(s, k)}
    assert not wrong, f"the map says / the code has: {wrong}"


def test_the_stop_codes_are_the_loops():
    said = {int(c) for c in re.findall(r"^\| (-9\d\d) \|", _section(4), re.M)}
    have = {v for m in (SO, PT) for k, v in vars(m).items() if k.startswith("CODE_") and isinstance(v, int) and -920 < v <= -907}
    have |= {A.CODE_CEILING, A.CODE_FLOOR, GD.CODE_GUARD_UNAVAILABLE}
    assert said == have
