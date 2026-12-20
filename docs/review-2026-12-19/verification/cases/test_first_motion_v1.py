"""First motion and controller readiness for isaac-tests 14ce60e.

From the project root, run python -m pytest -q ../verification/cases/test_first_motion_v1.py
Offline review cases use mocks and fake hardware. Failing assertions record
missing safeguards at the reviewed revision.
"""
from pathlib import Path
import runpy
from unittest.mock import Mock

import pytest


@pytest.mark.parametrize('bad', ['none', 'error_read', 'angle_read', 'enable', 'mode', 'state'])
def test_first_motion_preconditions(bad, monkeypatch):
    module = runpy.run_path(str(Path('real-v1.py')))
    monkeypatch.setattr(module['time'], 'sleep', lambda _: None)
    a = Mock()
    a.get_state.return_value = (0, 2)
    a.get_err_warn_code.return_value = (-1 if bad == 'error_read' else 0, [0, 0])
    q = [0.] * 6
    a.get_servo_angle.side_effect = lambda: (-1 if bad == 'angle_read' else 0, q.copy())
    a.motion_enable.return_value = int(bad == 'enable')
    a.set_mode.return_value = int(bad == 'mode')
    a.set_state.return_value = int(bad == 'state')
    a.get_position.return_value = (0, [0.] * 6)
    def send(**kw):
        q[0] = kw['angle']
        return 0
    a.set_servo_angle.side_effect = send
    module['do_move'](a, q.copy())
    assert a.set_servo_angle.call_count == (2 if bad == 'none' else 0)
