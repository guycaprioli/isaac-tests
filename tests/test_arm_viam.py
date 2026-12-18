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


def test_world_state_merges_live_boxes(monkeypatch):
    """Live obstacles off: the declared cell only. On: a transit refreshes the boxes from the cloud
    (stubbed here) and they are appended to the same WorldState; a failed fetch keeps the old boxes."""
    import numpy as np
    from cell.arm_viam import ViamArm
    from cell import obstacles as O
    arm = ViamArm()
    static = len(arm.world_state().obstacles[0].geometries)
    assert static == arm.n_obstacles and static > 2
    assert arm.live_obstacles is False
    pts = np.vstack([np.column_stack([np.random.uniform(-1, 1, 20000), np.random.uniform(-1, 1, 20000), np.zeros(20000)]),
                     np.column_stack([np.random.uniform(0.35, 0.55, 3000), np.random.uniform(-0.40, -0.20, 3000), np.full(3000, 0.18)])])

    async def fake_fetch():
        return pts, (0.45, -0.55), 0.012
    monkeypatch.setattr(arm, "_fetch_cloud", fake_fetch)
    boxes = arm.refresh_live_obstacles()
    assert len(boxes) == 1 and abs(boxes[0].z_top - 0.18) < 1e-6
    ws = arm.world_state()
    assert len(ws.obstacles[0].geometries) == static + 1
    assert ws.obstacles[0].geometries[-1].label == "live0"
    assert arm.live_log[-1]["error"] is None and arm.live_log[-1]["n_boxes"] == 1 and arm.live_log[-1]["fetch_ms"] == 12.0

    async def broken():
        raise RuntimeError("last frame is 9.0 s old")
    monkeypatch.setattr(arm, "_fetch_cloud", broken)
    assert len(arm.refresh_live_obstacles()) == 1                  # the previous boxes stay
    assert arm.live_log[-1]["error"] and "9.0 s old" in arm.live_log[-1]["error"]
    assert "2 refreshes, 1 failed" in arm.live_summary()
    # the pile region is excluded by default: a block there is not an obstacle
    pile = np.column_stack([np.random.uniform(0.45, 0.55, 3000), np.random.uniform(0.10, 0.20, 3000), np.full(3000, 0.05)])

    async def pile_fetch():
        return pile, (0.0, -0.6), 0.01
    monkeypatch.setattr(arm, "_fetch_cloud", pile_fetch)
    assert arm.refresh_live_obstacles() == []
    assert len(arm.world_state().obstacles[0].geometries) == static
    arm._loop.call_soon_threadsafe(arm._loop.stop)


def _fresh_arm(monkeypatch):
    import cell.arm_viam as AV
    monkeypatch.setattr(AV, "_WARNED", set())
    arm = AV.ViamArm()
    return arm


def test_motion_present_and_the_swallowed_errors_are_logged_once(monkeypatch, caplog):
    import logging
    from cell.arm import CODE_HAS_ERROR
    arm = _fresh_arm(monkeypatch)
    try:
        assert arm.motion_present() is False
        class StubArm:
            def is_moving(self):
                return None
        arm._arm = StubArm()                                  # connected() is True

        def boom(command, timeout=10.0):
            raise RuntimeError("module said no")
        monkeypatch.setattr(arm, "_cmd", boom)
        monkeypatch.setattr(arm, "_do", lambda *a, **k: False)
        with caplog.at_level(logging.WARNING, logger="cell.arm_viam"):
            assert arm.get_err_warn_code() == (CODE_HAS_ERROR, [0, 0])
            assert arm.get_err_warn_code() == (CODE_HAS_ERROR, [0, 0])
            assert arm.clean_error() == CODE_HAS_ERROR
            assert arm.get_vacuum_gripper()[0] == CODE_HAS_ERROR
            assert arm.get_gripper_position()[0] == CODE_HAS_ERROR
            assert arm.get_state()[0] == 0                    # CODE_OK, state inferred from is_moving
        msgs = [r.getMessage() for r in caplog.records]
        assert sum("get_err_warn_code" in m for m in msgs) == 1       # once per method
        for name in ("clean_error", "get_vacuum_gripper", "get_gripper_position", "get_state"):
            assert any(name in m and "module said no" in m for m in msgs), name
    finally:
        arm._arm = None
        arm._loop.call_soon_threadsafe(arm._loop.stop)


def test_live_refresh_failure_warns_once_and_unrefreshed_planned_moves_are_counted(monkeypatch, caplog):
    import logging
    arm = _fresh_arm(monkeypatch)
    try:
        async def broken():
            raise RuntimeError("camera client has no get_point_cloud")
        monkeypatch.setattr(arm, "_fetch_cloud", broken)
        with caplog.at_level(logging.WARNING, logger="cell.arm_viam"):
            arm.refresh_live_obstacles()
            arm.refresh_live_obstacles()
        warns = [r for r in caplog.records if "live obstacle refresh failed" in r.getMessage()]
        assert len(warns) == 1 and "no get_point_cloud" in warns[0].getMessage()

        class FakeMotion:
            def move(self, *a, **k):
                return None
        arm._motion = FakeMotion()
        arm.live_obstacles = True
        arm.plan_transits = True
        arm.refresh_live_obstacles = lambda: arm.live_boxes        # the transit's refresh is not the point here
        for _ in range(3):
            arm._move_coro(arm._pose_from_tcp([300, 0, 200, 180, 0, 0]), linear=True)
        assert arm.n_unrefreshed == 3
        assert "3 planned moves ran with no successful refresh" in arm.live_summary()
    finally:
        arm._loop.call_soon_threadsafe(arm._loop.stop)
