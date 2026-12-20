"""Offline demonstration for guycaprioli/isaac-tests at 14ce60e.

From the repository root run
python ../verification/identity-check-v1.py in the project's CPU test environment.
No physical hardware, camera input, model weights or Isaac process are required.
"""
from pathlib import Path
import sys
from unittest.mock import Mock

if not Path('cell/loop_detector.py').is_file():
    raise SystemExit('Run from the isaac-tests repository root.')
sys.path.insert(0, str(Path.cwd()))

from cell import geometry
from cell.arm_fake import FakeArm
from cell.loop_detector import DetectorLoop
from cell.perception import Detection
from cell.sorting import SortSettings, sort_pile


def compare(use_sim_identify):
    arm = FakeArm()
    arm.motion_enable(True)
    arm.set_mode(0)
    arm.set_state(0)
    arm.object_under_cup = True
    target = Detection('cam1:box1', 'bravo', 0.5, 0, 0.008, 0.004, 0, True)
    frames = Mock()
    frames.find_phones.return_value = frames.pick_order.return_value = [target]
    frames.classify.return_value = 'bravo'
    sim_loop = Mock()

    def identify(held, current, intended):
        if use_sim_identify:
            return DetectorLoop.identify(sim_loop, held, current, intended)
        # A comparison baseline only. This is not verification of physical identity.
        return intended

    result = sort_pile(
        arm, frames, geometry.drop_zones(),
        SortSettings(max_picks=1, match_mm=25, auto_recover=False),
        log=lambda _: None, live=lambda path: None, identify=identify,
    )
    trace = []
    for name, args in arm.calls:
        if name == 'set_vacuum_gripper':
            trace.append('vacuum on' if args['on'] else 'vacuum off')
        elif name == 'set_position':
            trace.append(f"Z {args['z']:g} mm")
    return result[0].ok, trace


if __name__ == '__main__':
    for mode, enabled in [('Intended candidate', False), ('Simulator identity hook', True)]:
        ok, commands = compare(enabled)
        print(f'{mode}    ok={ok}')
        print(' -> '.join(commands))
