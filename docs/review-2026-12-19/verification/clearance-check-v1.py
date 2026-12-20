"""Offline regression examples for isaac-tests commit 14ce60e, never connected to a belt.
Run from the project root with the CPU test environment. Uses the project's FakeArm.
The scene and detector outputs are controlled inputs, not measurements of miss rates.
"""
from dataclasses import replace
from pathlib import Path
import sys
from unittest.mock import Mock

if not Path('cell/arm_fake.py').is_file():
    raise SystemExit('Run from the isaac-tests repository root.')
sys.path.insert(0, str(Path.cwd()))
from cell import geometry
from cell.arm_fake import FakeArm
from cell.perception import Detection
from cell.sorting import SortSettings, sort_pile


def trial(name, present, seen, covered=False, count=None, failed_scan=False):
    arm = FakeArm()
    arm.motion_enable(True)
    arm.set_mode(0)
    arm.set_state(0)
    phone = Detection('cam1:box1', 'bravo', 0.5, 0, 0.008, 0.004, 0, True)
    frames = Mock()
    frames.pick_order.return_value = frames.find_phones.return_value = [phone] if seen else []
    frames.classify.return_value = 'bravo'
    def refine(d):
        return replace(d, wrist_seen=True, covered=covered)
    def failed_frame():
        raise RuntimeError("mock camera unavailable")
    trace = []
    r = sort_pile(arm, frames, geometry.drop_zones(), SortSettings(
        final_looks=2, match_mm=25.0, auto_recover=False, expected_phones=count,
        cleanup_always=failed_scan),
        overhead_all=failed_frame if failed_scan else None,
        scan_frame=failed_frame if failed_scan else None,
        log=trace.append, refine=refine)
    observations = (len(r), sum(x.ok for x in r), r.cleanup_ran, r.operator_items, r.accounting)
    print(name, 'phone present (fixture)', present, 'pick_order calls', frames.pick_order.call_count)
    print('   returns, successes, cleanup, operator list, accounting =', observations)
    print('  ', trace[-1])
    if covered:
        assert len(r) == 1 and r[0].skipped and 'covered' in r[0].note
    if failed_scan:
        print('   scan frames received', r.cleanup_log['frames'], 'of', r.cleanup_log['flown'])
        assert r.cleanup_log['frames'] == 0 and r.cleanup_log['flown'] > 0
        assert any('overhead frame failed' in line for line in trace)
    return observations

empty = trial('Clear scene', False, False)
miss = trial('Phone undetected twice', True, False)
blocked = trial('Phone offered but wrist says covered', True, True, True)
assert empty == miss == (0, 0, False, [], {})
assert blocked == (1, 0, False, [], {})
known = trial('Undetected with expected count set to one', True, False, count=1)
assert known[:4] == (0, 0, True, ['not seen'])
failed = trial('No offers and forced cleanup with failed cameras', True, False, failed_scan=True)
assert failed == (0, 0, True, [], {})
print('The loop returned in all five cases. None of these outputs certifies clearance.')
