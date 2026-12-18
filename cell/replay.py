"""ReplayBuffer: the mirror's joint-angle replay, with no Isaac in it.

Isaac steps slower than real time, so a controller's live angles cannot be copied
straight into the model: it would lag, then slam to catch up and fling whatever
the cup holds. Instead every step records (wall time, angles) and applies the
sample whose wall time matches the elapsed *simulated* time, a faithful replay at
simulation pace. Only motion is recorded, each batch ramps from where the model
is, bracketing samples are interpolated, and the per-frame target change is
capped.

``MirrorArm._step`` owns the clock and the drives; this class owns the buffer so
the logic can be tested with a fake clock. Angles are degrees, times seconds.
"""
from __future__ import annotations

from typing import List, Optional, Tuple

import numpy as np


class ReplayBuffer:
    def __init__(self, max_step_deg: float = 1.0, min_change_deg: float = 0.02, ramp_s: float = 0.05):
        self.max_step_deg = max_step_deg      # per applied frame: 1 deg at 60 fps is 60 deg/s, never a jump
        self.min_change_deg = min_change_deg  # a report within this of the last one is idle, not motion
        self.ramp_s = ramp_s                  # the ramp sample sits this far before a batch's first sample
        self.samples: List[Tuple[float, np.ndarray]] = []
        self.origin: Optional[Tuple[float, float]] = None   # (wall time, sim time) the replay clock is anchored to
        self.last_applied: Optional[np.ndarray] = None
        self.last_step_deg = 0.0              # largest joint change of the last applied() call, before any clip

    def reset(self, last_applied: Optional[np.ndarray] = None) -> None:
        """Forget every sample; the next motion starts from last_applied (None: from the first report)."""
        self.samples = []
        self.origin = None
        self.last_applied = None if last_applied is None else np.asarray(last_applied, dtype=float)
        self.last_step_deg = 0.0

    def push(self, wall_time: float, sim_time: float, angles) -> None:
        """Record the controller's report at wall_time, taken while the simulation stood at sim_time."""
        q = np.asarray(angles, dtype=float)
        ref = self.samples[-1][1] if self.samples else self.last_applied
        if ref is not None:          # unwrap: a report crossing +-180 must not become a 360 deg jump
            q = ref + (q - ref + 180.0) % 360.0 - 180.0
        # Only motion is recorded: a sample that repeats the last angles is dropped, so idle
        # time costs nothing; when the buffer is empty the replay clock re-anchors to now.
        if not self.samples:
            if self.last_applied is None or np.max(np.abs(q - self.last_applied)) > self.min_change_deg:
                self.origin = (wall_time, sim_time)
                if self.last_applied is not None:   # ramp from where the model is, no jump
                    self.samples.append((wall_time - self.ramp_s, self.last_applied.copy()))
                self.samples.append((wall_time, q))
        elif np.max(np.abs(q - self.samples[-1][1])) > self.min_change_deg:
            self.samples.append((wall_time, q))

    def due(self, sim_time: float) -> Optional[float]:
        """The wall time the replay has reached at sim_time; None before the first anchor."""
        if self.origin is None:
            return None
        return self.origin[0] + (sim_time - self.origin[1])

    def applied(self, sim_time: float, max_step_deg: Optional[float] = None) -> Optional[np.ndarray]:
        """The angles to ask the drives for at sim_time, or None when there is nothing to replay.
        Advances the buffer: consumed samples are dropped and a drained buffer is cleared."""
        if not self.samples or self.origin is None:
            return None
        cap = self.max_step_deg if max_step_deg is None else max_step_deg
        due = self.due(sim_time)
        while len(self.samples) > 1 and self.samples[1][0] <= due:
            self.samples.pop(0)
        # Interpolate between the bracketing samples: the drive then sees a small target
        # change every frame instead of a 4 deg jump every few frames, which would hammer
        # whatever hangs on the cup.
        if len(self.samples) > 1 and self.samples[1][0] > self.samples[0][0]:
            (t0, q0), (t1, q1) = self.samples[0], self.samples[1]
            f = min(1.0, max(0.0, (due - t0) / (t1 - t0)))
            applied = q0 + (q1 - q0) * f
        else:
            applied = self.samples[0][1]
        if self.last_applied is not None:
            # Hard rate limit on what the drives are asked to do, in degrees per frame.
            delta = np.clip(applied - self.last_applied, -cap, cap)
            applied = self.last_applied + delta
            self.last_step_deg = float(np.max(np.abs(delta)))
        else:
            self.last_step_deg = 0.0
        self.last_applied = applied
        if len(self.samples) == 1 and self.samples[0][0] <= due:
            self.samples.clear()            # drained: the next motion starts fresh
        return applied

    @property
    def pending(self) -> bool:
        return bool(self.samples)

    def backlog_s(self, sim_time: float) -> float:
        """How far the replay is behind the newest sample, in seconds of wall time."""
        if self.origin is None or not self.samples:
            return 0.0
        return max(0.0, self.samples[-1][0] - self.due(sim_time))
