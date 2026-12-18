"""The mirror's replay buffer (cell/replay.py, used by MirrorArm._step) driven with a
fake clock: a `wall` time the controller is sampled at and a `sim` time the model
is stepped at. MirrorArm itself needs Isaac, so only the buffer is tested here.
Run in the Isaac venv:
    source ~/env_isaacsim/bin/activate && python -m pytest tests/test_arm_mirror.py -q

What the buffer does, as measured here and kept identical through the refactor:
the sample pushed on the step that anchors the replay clock is due at once
(`due == now`), so the buffer is drained on that same step and the ramp sample
and the interpolation branch are never reached while the controller is polled
every step. The live behaviour is therefore: follow the controller's latest
report, rate-limited to MAX_STEP_DEG per frame, with idle reports dropped and
wrap-around unwrapped. The interpolation and backlog paths are exercised below
by pushing several samples before the first apply.
"""
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from cell.replay import ReplayBuffer  # noqa: E402

MAX_STEP_DEG = 1.0        # MirrorArm.MAX_STEP_DEG
SIM_DT = 1 / 60           # one physics frame of simulated time


class FakeCell:
    """A controller that reports `angles` and a simulation that steps SIM_DT per frame while
    wall time advances `wall_dt` (wall_dt > SIM_DT means the sim runs slower than real time)."""

    def __init__(self, start, wall_dt=SIM_DT, wall0=1000.0):
        self.buf = ReplayBuffer(MAX_STEP_DEG)
        self.buf.reset(np.asarray(start, dtype=float))   # connect(): the model was teleported here
        self.wall, self.sim, self.wall_dt = wall0, 0.0, wall_dt
        self.applied = []

    def step(self, report):
        """One MirrorArm._step: poll (may be None), push, apply, then the physics advances."""
        if report is not None:
            self.buf.push(self.wall, self.sim, report)
        a = self.buf.applied(self.sim, MAX_STEP_DEG)
        if a is not None:
            self.applied.append(a.copy())
        self.wall += self.wall_dt
        self.sim += SIM_DT
        return a


def q6(j1, *rest):
    out = np.zeros(6)
    out[0] = j1
    for i, v in enumerate(rest, start=1):
        out[i] = v
    return out


def test_idle_reports_are_dropped():
    cell = FakeCell(q6(10.0))
    for _ in range(50):
        assert cell.step(q6(10.0)) is None
        assert not cell.buf.pending
        assert cell.buf.backlog_s(cell.sim) == 0.0
    assert cell.applied == []
    # Below the motion threshold counts as idle too (encoder noise).
    assert cell.step(q6(10.015)) is None
    assert cell.step(q6(9.99)) is None


def test_first_report_with_no_model_pose_is_applied_as_is():
    buf = ReplayBuffer(MAX_STEP_DEG)
    buf.push(5.0, 0.0, q6(37.0, -12.0))
    a = buf.applied(0.0)
    assert np.allclose(a, q6(37.0, -12.0))
    assert buf.last_step_deg == 0.0
    assert not buf.pending


def test_jump_arrives_as_capped_steps():
    cell = FakeCell(q6(0.0))
    target = q6(4.0, -2.5, 0.3)
    steps = []
    for _ in range(10):
        a = cell.step(target)
        if a is not None:
            steps.append(a)
    deltas = np.diff(np.vstack([q6(0.0)] + steps), axis=0)
    assert np.all(np.abs(deltas) <= MAX_STEP_DEG + 1e-12)
    assert np.allclose(steps[-1], target)
    # Joint 1 needs four frames of 1 deg; the smaller joints move in proportion each frame and
    # settle sooner (joint 3 in one frame), so each frame is a clip, not a shuffle of joints.
    assert len(steps) == 4
    assert steps[0][0] == pytest.approx(1.0) and steps[0][1] == pytest.approx(-1.0) and steps[0][2] == pytest.approx(0.3)
    assert steps[2][1] == pytest.approx(-2.5)
    assert cell.buf.last_step_deg <= MAX_STEP_DEG
    assert not cell.buf.pending          # drained: the next motion starts fresh


def test_max_step_cap_can_be_passed_per_call():
    buf = ReplayBuffer(MAX_STEP_DEG)
    buf.reset(q6(0.0))
    buf.push(0.0, 0.0, q6(10.0))
    a = buf.applied(0.0, max_step_deg=2.5)
    assert a[0] == pytest.approx(2.5)
    assert buf.last_step_deg == pytest.approx(2.5)


def test_slow_sweep_is_followed_without_overstep_when_sim_is_slow():
    # Controller sweeps 10 deg/s of wall time; the sim runs at half real time. The applied
    # target never changes by more than the cap per frame and never falls behind the report.
    cell = FakeCell(q6(0.0), wall_dt=2 * SIM_DT)
    wall0 = cell.wall
    lag = []
    for _ in range(120):
        report = q6(10.0 * (cell.wall - wall0))
        a = cell.step(report)
        if a is not None:
            lag.append(report[0] - a[0])
    assert len(lag) == 119
    assert max(abs(l) for l in lag) < 1e-9             # tracks the latest report exactly
    deltas = np.diff([a[0] for a in cell.applied])
    assert np.all(np.abs(deltas) <= MAX_STEP_DEG + 1e-12)
    assert np.all(deltas > 0)                           # monotone, no dithering
    assert not cell.buf.pending                         # the buffer is empty after every step


def test_fast_sweep_is_rate_limited_then_catches_up():
    # 300 deg/s is five times the cap: the target climbs 1 deg/frame while the controller runs,
    # then keeps climbing at the cap until it meets the controller's final angle.
    cell = FakeCell(q6(0.0))
    wall0 = cell.wall
    final = 20.0
    for _ in range(100):
        report = q6(min(final, 300.0 * (cell.wall - wall0)))
        cell.step(report)
    j1 = np.array([a[0] for a in cell.applied])
    assert np.all(np.diff(j1) <= MAX_STEP_DEG + 1e-12)
    assert j1[-1] == pytest.approx(final)
    assert int(np.argmax(j1 >= final - 1e-9)) == 19    # 20 deg at 1 deg per frame: frame index 19
    assert cell.buf.last_step_deg <= MAX_STEP_DEG


def test_missed_poll_does_not_break_the_replay():
    cell = FakeCell(q6(0.0))
    cell.step(q6(3.0))
    assert cell.step(None) is None                      # nothing new, nothing to apply
    a = cell.step(q6(3.0))
    assert a[0] == pytest.approx(2.0)
    cell.step(q6(3.0))
    assert cell.applied[-1][0] == pytest.approx(3.0)


def test_unwrap_across_minus_180_is_a_small_step():
    # The model sits at +179.5; the controller crosses to -179.5 and reports that. Unwrapped,
    # the target is +180.5: one degree on, not a 359 deg swing the other way.
    cell = FakeCell(q6(179.5))
    a = cell.step(q6(-179.5))
    assert a[0] == pytest.approx(180.5)
    assert abs(a[0] - 179.5) <= MAX_STEP_DEG + 1e-12
    # Keep going round: -178.0 is +182.0 in the model's unwrapped frame, reached in two capped
    # steps (1.0 then 0.5); the third report is idle and applies nothing.
    for _ in range(3):
        cell.step(q6(-178.0))
    assert cell.applied[-1][0] == pytest.approx(182.0)
    assert len(cell.applied) == 3
    assert np.all(np.abs(np.diff([x[0] for x in cell.applied])) <= MAX_STEP_DEG + 1e-12)


def test_unwrap_across_plus_180_the_other_way():
    cell = FakeCell(q6(-179.0))
    a = cell.step(q6(179.5))                            # really -180.5: 1.5 deg on, clipped to 1.0
    assert a[0] == pytest.approx(-180.0)
    a = cell.step(q6(179.5))
    assert a[0] == pytest.approx(-180.5)


def test_unwrap_uses_the_last_sample_when_the_buffer_holds_one():
    buf = ReplayBuffer(MAX_STEP_DEG)
    buf.reset(q6(0.0))
    buf.push(0.0, 0.0, q6(179.0))                       # buffered, not yet applied
    buf.push(0.1, 0.0, q6(-179.0))                      # relative to the 179 sample: 181
    assert buf.samples[-1][1][0] == pytest.approx(181.0)


def test_backlog_reports_wall_time_still_to_replay():
    buf = ReplayBuffer(MAX_STEP_DEG)
    buf.reset(q6(0.0))
    assert buf.backlog_s(0.0) == 0.0                    # nothing anchored
    buf.push(100.0, 0.0, q6(0.5))                       # anchors at wall 100, sim 0
    assert buf.backlog_s(0.0) == pytest.approx(0.0)     # the newest sample is due right now
    buf.push(100.5, 0.0, q6(1.0))
    buf.push(101.0, 0.0, q6(1.5))
    assert buf.backlog_s(0.0) == pytest.approx(1.0)     # a second of controller motion is queued
    assert buf.backlog_s(0.4) == pytest.approx(0.6)     # the replay clock has advanced 0.4 s of sim time
    assert buf.backlog_s(5.0) == 0.0                    # never negative
    assert buf.pending
    buf.applied(0.0)
    assert buf.pending                                  # the later samples are still queued
    buf.applied(1.0)
    assert not buf.pending and buf.backlog_s(1.0) == 0.0


def test_queued_samples_are_interpolated_at_simulation_pace():
    # Three reports a second of wall time apart queued before the sim consumes them: the
    # applied angle at sim time t is the controller's angle at wall time origin + t.
    buf = ReplayBuffer(max_step_deg=100.0)              # the cap out of the way
    buf.reset(q6(0.0))
    buf.push(10.0, 0.0, q6(1.0))
    buf.push(11.0, 0.0, q6(5.0))
    buf.push(12.0, 0.0, q6(9.0))
    assert buf.applied(0.0)[0] == pytest.approx(1.0)
    assert buf.applied(0.25)[0] == pytest.approx(2.0)
    assert buf.applied(0.5)[0] == pytest.approx(3.0)
    assert buf.applied(1.0)[0] == pytest.approx(5.0)
    assert buf.applied(1.75)[0] == pytest.approx(8.0)
    assert buf.pending
    assert buf.applied(2.0)[0] == pytest.approx(9.0)
    assert not buf.pending                              # drained on reaching the last sample
    assert buf.applied(3.0) is None


def test_ramp_sample_starts_a_batch_from_the_model_pose():
    buf = ReplayBuffer(MAX_STEP_DEG)
    buf.reset(q6(2.0))
    buf.push(50.0, 7.0, q6(6.0))
    assert buf.origin == (50.0, 7.0)
    assert len(buf.samples) == 2
    (t0, a0), (t1, a1) = buf.samples
    assert t0 == pytest.approx(50.0 - buf.ramp_s) and a0[0] == 2.0
    assert t1 == 50.0 and a1[0] == 6.0
    assert buf.due(7.0) == 50.0                         # the anchor step's own sample is due at once
    buf.applied(7.0)
    assert not buf.pending


def test_reset_forgets_everything():
    buf = ReplayBuffer(MAX_STEP_DEG)
    buf.push(0.0, 0.0, q6(1.0))
    buf.push(1.0, 0.0, q6(2.0))
    buf.reset(q6(9.0))
    assert buf.samples == [] and buf.origin is None
    assert buf.last_applied[0] == 9.0 and buf.last_step_deg == 0.0
    buf.reset()
    assert buf.last_applied is None


def test_mirror_set_vacuum_gripper_logs_the_controller_failure(monkeypatch, caplog):
    import logging
    pytest.importorskip("pxr")
    from cell.arm_mirror import MirrorArm
    from cell.arm_sim import SimArm
    arm = object.__new__(MirrorArm)

    class BadApi:
        def set_vacuum_gripper(self, on, wait=False):
            raise ConnectionError("controller unreachable")
    arm.api = BadApi()
    monkeypatch.setattr(SimArm, "set_vacuum_gripper", lambda self, on, **kw: 0)
    with caplog.at_level(logging.WARNING, logger="cell.arm_mirror"):
        assert arm.set_vacuum_gripper(True) == 0                 # return value unchanged
    assert any("controller unreachable" in r.getMessage() for r in caplog.records)
