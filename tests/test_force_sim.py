"""The F/T sensor model and the guarded descent in Isaac (force-sensor-v1.py). Skipped unless
ISAAC_SIM_TESTS=1 and Isaac Sim imports; run it under the GPU lock:
    ISAAC_SIM_TESTS=1 scripts/with-gpu-lock.sh force-test python -m pytest -q tests/test_force_sim.py
Or point FORCE_SIM_LOG at a log force-sensor-v1.py already wrote to check that log instead."""
import os
import re
import subprocess
import sys

import pytest

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def _log():
    path = os.environ.get("FORCE_SIM_LOG")
    if path:
        return open(path).read()
    if os.environ.get("ISAAC_SIM_TESTS") != "1":
        pytest.skip("Isaac Sim tests off (ISAAC_SIM_TESTS=1 to run, under the GPU lock)")
    pytest.importorskip("isaacsim")
    out = subprocess.run([sys.executable, os.path.join(HERE, "force-sensor-v1.py")], cwd=HERE, env={**os.environ, "HEADLESS": "1"},
                         capture_output=True, text=True, timeout=1500)
    return out.stdout + out.stderr


@pytest.fixture(scope="module")
def log():
    return _log()


def test_static_load_reads_its_weight_within_the_resolution(log):
    m = re.search(r"RESULT static load: grip code 0, .*?\(\|change\| - m g = ([+-][\d.]+) N\)", log)
    assert m, "no static-load line with a sealed grip"
    assert abs(float(m.group(1))) <= 0.4 + 1e-6


def test_guarded_descent_stops_within_2_mm_of_the_block_top(log):
    m = re.search(r"RESULT block: tripped True, .*?stop - top ([+-][\d.]+) mm", log)
    assert m, "the bare-cup descent onto the block did not trip"
    assert abs(float(m.group(1))) <= 2.0
