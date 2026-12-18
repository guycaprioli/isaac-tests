"""ViamArm's pose conversion (needs viam-sdk; skipped where it is not installed)."""
import math
import pytest

viam = pytest.importorskip("viam.spatialmath")   # the Isaac venv has an unrelated empty "viam" namespace package
from cell.arm_viam import rpy_to_orientation_vector, orientation_vector_to_rpy


@pytest.mark.parametrize("rpy", [(180, 0, 0), (180, 0, 37), (-170, 10, -120), (90, -30, 45), (0, 0, 0)])
def test_rpy_round_trip(rpy):
    ov = rpy_to_orientation_vector(*rpy)
    back = orientation_vector_to_rpy(ov.o_x, ov.o_y, ov.o_z, math.degrees(ov.theta))
    for a, b in zip(rpy, back):
        assert abs((a - b + 180) % 360 - 180) < 1e-6


def test_tool_down_points_minus_z():
    ov = rpy_to_orientation_vector(180, 0, 25)
    assert abs(ov.o_z + 1) < 1e-9 and abs(ov.o_x) < 1e-9 and abs(ov.o_y) < 1e-9
