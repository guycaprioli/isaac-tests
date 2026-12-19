# Area 4: the "tune_drives skipped" warning (2026-12-19)

## Finding

The warning `tune_drives skipped (AttributeError: 'SimArm' object has no attribute 'arm')` is a
false alarm. The drives are tuned in every run; only the constructor-time attempt is skipped.

Cause (`cell/arm_sim.py`): `SimArm.__init__` calls `super().__init__()` (`FakeArm`) first, and
`FakeArm.__init__` auto-connects, which calls the overridden `SimArm.connect()`. That runs
`self.tune_drives()`, which reads `self.arm`, but `self.arm = articulation` is only set a few lines
later in `SimArm.__init__`. So the first, constructor-time `connect()` always fails with the
AttributeError. Every script then calls `sim.connect()` explicitly (sort-bench-v1, sort-v4/v5,
sort-brand-v1/v2, demo-record-v1, vision-v1, setdown-v1, sim-arm-v1, calib-v4), and that second
call finds `self.arm` and tunes. Before 2c5253d (2026-12-18, audit item G) the first failure was
swallowed by `except Exception: pass`, which is why nobody saw it; the warning only made it visible.

Proof, not inference: new line `RESULT drives:` in sort-bench-v1.py prints the live gains after the
explicit connect. Tuned run (`logs/sort-bench-drives-tuned.log`): stiffness [8792, 11621, 13658, 28893,
2000, 2000] N.m/rad, damping [176, 232, 273, 578, 40, 40], max effort 1000 on all six.

## Commit range

- `tune_drives` and the `connect()` hook: 5ccf4e8 (2026-12-17). Stiffness floor on joints 5 and 6:
  c21a671 (2026-12-17). Warning added: 2c5253d (2026-12-18). The constructor-time failure has
  existed since 5ccf4e8, and has been harmless since then.
- Results produced with untuned drives: none found. No committed script builds a SimArm and skips
  `sim.connect()`. Committed logs containing the warning (demo-record-v1*.log, sort-bench-layout.log,
  results/logs/sort-bench-v1-drop-run*.log, demo-record-dump40.log, tonight's demo-record-scn-*.log)
  all come from scripts that connect explicitly afterwards.
- `arm_mirror.py` (the real-controller mirror) has its own `connect()` and does not use this path.

## Fix

`SimArm.connect()` now returns quietly when `self.arm` does not exist yet (constructor-time
connect), sets `self.drives_tuned = True` after a successful tune, and still warns if tuning
fails once the articulation exists. Tests (`tests/test_audit_fallbacks.py`, Isaac env, 6 pass):
constructor-time connect neither tunes nor warns; the explicit connect calls `tune_drives`;
`tune_drives` sets max effort 1000, floors joints 5 and 6 at 2000 and sets damping to 0.02 x
stiffness; the old failure-is-logged test still passes. The warning will no longer appear in
normal runs.

## Measurement (GPU lock, `HEADLESS=1 ZONES=brand PHONE_SET=catalogue LAYOUTS=1 N_PHONES=8 SEED0=300`, ground truth)

The code was already tuning, so "before" is the current behaviour and the comparison that matters is
tuned versus the asset's own drives (`DRIVES=untuned` in sort-bench-v1.py replaces tune_drives
with a no-op; the printed gains confirm: stiffness joints 5, 6 = 189, 75; damping 0.1 to 11.6).

| | tuned (current) | untuned (asset defaults) |
|---|---|---|
| picks | 8 of 8 succeeded | 2 of 12 attempts succeeded, 4 phones left in the pile |
| mean cycle | 11.9 s (10.3 to 13.2), 302 phones/hour | 14.7 s over the 2 good picks |
| descend / lift / set-down | 1.84 / 1.83 / 1.70 s | 3.80 s (12) / 1.87 / 3.30 s (4) |
| transit pad / pile | 2.80 / 2.60 s | 2.54 / 1.62 s |
| placement offset | 3 to 4 mm off centre | 1 to 2 mm (2 placed only) |
| failures | none | "could not reach the pick pose" 38 to 74 mm (code 100), two 28 to 31 s timeouts |
| seals | 8 sealed, 0 empty | 4 sealed, 2 empty releases |

Logs: `logs/sort-bench-drives-tuned.log`, `logs/sort-bench-drives-untuned.log` (grep RESULT). One layout,
one seed: the untuned collapse is large enough that it does not need more seeds, the offsets are
not comparable (n = 2).

## Consequence

Untuned drives change the motion enormously (arm cannot reach pick poses, most picks fail), so the
tuning matters a lot, and every benchmark number so far already carries the tuned drives, because
the explicit connect() always tuned them. Nothing needs re-running. Hand-over: done, nothing open;
`RESULT drives:` can be added to other scripts if wanted.
