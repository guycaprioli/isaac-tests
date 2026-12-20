"""Vacuum, release, wrist detection and pad capacity for isaac-tests 14ce60e.

From the project root, run python -m pytest -q ../verification/cases/test_grip_routing_v1.py
Offline review cases use mocks and fake hardware. Failing assertions record
missing safeguards at the reviewed revision.
"""
from dataclasses import replace
from unittest.mock import Mock

import pytest

from cell import geometry as G
from cell.arm_fake import FakeArm
from cell.perception import Detection
from cell.sorting import SortSettings, pick_and_place, sort_pile


@pytest.fixture
def arm():
    a = FakeArm()
    a.motion_enable(True)
    a.set_mode(0)
    a.set_state(0)
    a.object_under_cup = True
    a.auto_recover_allowed = False
    a.ft_reading = [0.] * 6
    return a


def phone():
    return Detection('phone0', 'bravo', .5, 0., .008, .004, 0., True)


def pick(a, settings=None, **kwargs):
    return pick_and_place(a, phone(), G.drop_zones()['bravo'], 0., settings or SortSettings(), **kwargs)


def test_control_nominal(arm):
    tops = {}
    r = pick(arm, SortSettings(guarded_setdown=True), stack_tops=tops)
    assert r.ok and tops['bravo'] == .008 and not arm.vacuum_on


def test_unknown_vacuum_state(arm):
    arm.get_vacuum_gripper = lambda: (-1, -1)
    r = pick(arm)
    assert arm.vacuum_on and not r.dropped, r


def test_failed_release_no_stack_credit(arm):
    events, tops = [], {}
    vacuum = arm.set_vacuum_gripper
    arm.set_vacuum_gripper = lambda on, **kw: vacuum(on, **kw) if on else -1
    r = pick(arm, SortSettings(guard_hook=lambda key, info: events.append(key)), stack_tops=tops)
    assert not r.ok and not tops and 'released' not in events, (r, tops, events, arm.vacuum_on)


def test_unguarded_rejected_setdown(arm):
    move = arm.set_position
    def reject(**kw):
        if arm.vacuum_on and kw['z'] < 30:
            return -6
        return move(**kw)
    arm.set_position = reject
    r = pick(arm)
    assert arm.vacuum_on and not r.ok, r


def test_wrist_lost_after_rehover(arm):
    first = replace(phone(), x=.55, wrist_seen=True, wrist_shift_mm=50.)
    looks = iter([first, replace(first, wrist_seen=False)])
    r = pick(arm, refine=lambda d: next(looks, replace(first, wrist_seen=False)))
    assert not any(k == 'set_vacuum_gripper' and v['on'] for k, v in arm.calls), r


def test_full_overflow_after_wrist_reroute(arm):
    zones = G.pad_layout()
    d = replace(phone(), brand='samsung', y=.4, x=0.)
    per = Mock()
    per.find_phones.return_value = per.pick_order.return_value = [d]
    stacks = {'apple':12, 'unknown':12}
    r = sort_pile(arm, per, zones, SortSettings(max_picks=1, max_stack=12, match_mm=25),
                  stacks=stacks, zone_of=lambda d: d.brand, live=lambda path: None,
                  refine=lambda d: replace(d, brand='apple', wrist_seen=True), log=lambda _: None)
    assert stacks['unknown'] <= 12, (r, stacks)
