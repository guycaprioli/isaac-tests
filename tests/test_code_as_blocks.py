"""docs/code-as-blocks-2026-12-23.md shows numbers as `150 mm [hover_mm]`: each must equal the one in the code."""
import os
import re
import tomllib

import pytest

from cell.sorting import SortSettings

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DOC = open(os.path.join(ROOT, "docs", "code-as-blocks-2026-12-23.md"), encoding="utf-8").read()
ONE, LOOP = DOC.split("## Program 2.")
TAG = re.compile(r"(\d+(?:\.\d+)?)[^\[\]\d]*\[([a-z_]+)\]")


def tags(part):
    return sorted({(name, float(v)) for block in re.findall(r"```blocks\n(.*?)```", part, re.S) for v, name in TAG.findall(block)})


@pytest.mark.parametrize("name,shown", tags(ONE))
def test_one_phone_numbers(name, shown):
    with open(os.path.join(ROOT, "profiles", "pick-one-v1.toml"), "rb") as f:
        assert tomllib.load(f)["numbers"][name]["value"] == shown


@pytest.mark.parametrize("name,shown", tags(LOOP))
def test_loop_numbers(name, shown):
    v = getattr(SortSettings(), name)
    v = v[0] if isinstance(v, tuple) else v
    assert v * (1000 if name.endswith("_m") else 1) == pytest.approx(shown)


def test_every_tag_is_checked():
    in_blocks = "".join(re.findall(r"```blocks\n(.*?)```", DOC, re.S))
    assert len(re.findall(r"\[[a-z_]+\]", in_blocks)) == len(TAG.findall(in_blocks)) >= 40
