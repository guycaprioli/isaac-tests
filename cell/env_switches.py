"""Every environment switch the cell code reads, in one place (issue #184).

The sim keeps its switches; the real-cell runner (#189) takes its configuration from the cell profile only
(`cell/cell_profile.py`, `profiles/cell-v1.toml`) and refuses to start while any switch listed here is set
(`cell.cell_profile.check_environment`). `tests/test_cell_profile.py` scans `cell/*.py` and `scenario-v1.py`
with `scan()` and fails when a switch is read there that is not in SWITCHES, or when SWITCHES lists one no
longer read: add a new switch here in the same commit that adds it.

`scan()` finds `os.environ.get("X", ...)`, `os.environ["X"]`, `"X" in os.environ`,
`__import__("os").environ.get("X")` and `os.getenv("X")`, with the key a string literal or a module-level
string constant (cell/tools.py's `STACK_ENV`). A read whose key it cannot resolve is reported as unresolved,
and the registry test fails on it too. No third-party imports.
"""
from __future__ import annotations

import ast
import glob
import os
from typing import Dict, List, Tuple

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SCANNED = ("cell/*.py", "scenario-v1.py")

# name -> (where it is read, what it does). Every one is refused by a real run.
SWITCHES: Dict[str, Tuple[str, str]] = {
    # cell/*.py
    "STACK": ("cell/tools.py", "tool stack, legacy or stand (default legacy, DEFAULT_STACK; #168)"),
    "UNIT_FACE_CONNECTED": ("cell/perception_vision.py", "0: the unit check's old held face (every on-plane point, yaw within 15 deg) for an A/B (#158, FMEA S1)"),
    "STAND_PHYSICS": ("cell/arm_sim.py, scenario-v1.py", "the stand's physics in the sim, collide or other (#168 -913 test)"),
    "CAMERA_RIG_MODE": ("cell/build.py", "camera rig capture mode in the sim"),
    "CAMERA_RIG_WARMUP": ("cell/build.py", "render warm-up frames per capture"),
    "CAMERA_RIG_GC": ("cell/build.py", "a full garbage collection after each capture (GPU leak experiment)"),
    "CAMERA_RIG_RUNNING_ABOVE_MIB": ("cell/memwatch.py", "memory watch threshold, MiB"),
    "CAMERA_RIG_RUNNING_FRACTION": ("cell/memwatch.py", "memory watch threshold as a fraction"),
    "FIDUCIALS_CAMERA_Z": ("cell/fiducials.py", "overhead camera height for the fiducial layout, m (default 1.2)"),
    "OVERHEAD_CAMERA_MODEL": ("cell/geometry.py", "overhead camera model, D455 or D435"),
    "OVERHEAD_CAMERA_Z": ("cell/geometry.py", "overhead camera lens height, m"),
    "CELL_LOCKS_DIR": ("cell/locks.py", "lock directory (default ~/.cell-locks)"),
    "LOCK_POLL_S": ("cell/locks.py", "lock queue poll interval, s"),
    "OCCL_WEIGHT": ("cell/view_fusion.py", "occlusion-edge weight in the view-fusion study"),
    "NOISE_DRAWS": ("cell/view_fusion.py", "noise draws in the view-fusion study"),
    "PROFILE_MAP": ("cell/view_fusion_v2.py", "noise profile per camera in the view-fusion study"),
    "RESULTS_TAG": ("cell/view_fusion_v2.py", "tag on the view-fusion study's result files"),
    # scenario-v1.py
    "HEADLESS": ("scenario-v1.py", "no window"),
    "SCENARIO": ("scenario-v1.py", "scene name"),
    "SEED": ("scenario-v1.py", "scene seed"),
    "STATION": ("scenario-v1.py", "under-view station on or off"),
    "STATION_RULE": ("scenario-v1.py", "station trigger rule (fused, any_view)"),
    "ISAAC_TESTS_MAIN": ("scenario-v1.py", "main checkout to find runs/ in"),
    "CLASSIFIER": ("scenario-v1.py", "classifier run folder (default runs/classify-v2)"),
    "DETECTOR": ("scenario-v1.py", "detector weights (default runs/phone-detector-v2/weights/best.pt)"),
    "KIT_ARGS": ("scenario-v1.py", "extra Kit arguments"),
    "CARB_SETTINGS": ("scenario-v1.py", "renderer settings for an experiment"),
    "N_PHONES": ("scenario-v1.py", "phones in the scene"),
    "WALL_BUDGET_S": ("scenario-v1.py", "wall-clock budget, s"),
    "DROP_RATE": ("scenario-v1.py", "simulated drop rate"),
    "SEAL_FAIL_RATE": ("scenario-v1.py", "simulated seal failure rate"),
    "PRESCAN": ("scenario-v1.py", "wrist pre-scan mode"),
    "PRESCAN_CAP": ("scenario-v1.py", "most picks on one pre-scan"),
    "TAG": ("scenario-v1.py", "variant tag on the run's files"),
    "TOOL": ("scenario-v1.py", "tool by cell.tools name"),
    "WRIST_MOUNT": ("scenario-v1.py", "wrist camera along tool x or y"),
    "TOOL_BODY": ("scenario-v1.py", "jaw tool palm visible or hidden to the cameras"),
    "FT": ("scenario-v1.py", "F/T sensor model on"),
    "GUARDED": ("scenario-v1.py", "force backstop on the set-down and the pick"),
    "CUP_CONTACT": ("scenario-v1.py", "compliant cup collider"),
    "TILT_PICK": ("scenario-v1.py", "tool aligned to the face (#21)"),
    "STIFF_SEAL": ("scenario-v1.py", "tilt-limited seal in the sim (#21)"),
    "VERBOSE": ("scenario-v1.py", "print every loop line"),
    "LIGHT": ("scenario-v1.py", "station light intensity"),
    "FIDUCIALS": ("scenario-v1.py", "AprilTags and the extrinsics check (#142)"),
    "FIDUCIALS_EVERY": ("scenario-v1.py", "fiducial check every Nth capture"),
    "FIDUCIALS_TAGS": ("scenario-v1.py", "which tags stand on the table"),
    "FIDUCIALS_VISIBLE": ("scenario-v1.py", "tags visible to every camera"),
    "FIDUCIALS_MASK": ("scenario-v1.py", "detector ignores flat detections on a tag plate"),
    "VIEW": ("scenario-v1.py", "source of the topness ranking"),
    "CLASSIFIER_DEVICE": ("scenario-v1.py", "classifier device"),
    "THRESHOLD": ("scenario-v1.py", "brand threshold override"),
    "CONF": ("scenario-v1.py", "detector confidence threshold"),
    "DETECTOR_DEVICE": ("scenario-v1.py", "detector device"),
    "FAST_MM_S": ("scenario-v1.py", "transit TCP speed, mm/s"),
    "FAST_MM_S2": ("scenario-v1.py", "transit TCP acceleration, mm/s^2"),
    "SLOW_MM_S": ("scenario-v1.py", "approach and set-down speed, mm/s"),
    "SLOW_MM_S2": ("scenario-v1.py", "approach and set-down acceleration, mm/s^2"),
    "TRANSIT_DEG_S": ("scenario-v1.py", "joint transit speed, deg/s"),
    "TRANSIT_DEG_S2": ("scenario-v1.py", "joint transit acceleration, deg/s^2"),
    "HOLD_WATCH": ("scenario-v1.py", "hold watched during the carry"),
    "PILE_TOP": ("scenario-v1.py", "pile-top heights wired (#114, #161)"),
    "CEILING_Z_M": ("scenario-v1.py", "transit ceiling check height, m"),
    "AUDIT": ("scenario-v1.py", "post-run auditor (#52)"),
    "TOPNESS": ("scenario-v1.py", "topness pick order"),
    "UNIT_SET_BACK_FIRST": ("scenario-v1.py", "every first unit-check refusal set back once before the reject area (#158, FMEA S4; default off)"),
    "BUDGET_ATTEMPTS_ONLY": ("scenario-v1.py", "skips at the hover do not spend max_picks (#158, FMEA S5; default off)"),
    "CLEANUP_DROP_RATE": ("scenario-v1.py", "simulated drop rate in the clean-up"),
    "MEMWATCH": ("scenario-v1.py", "memory line per pick"),
    "MEMWATCH_EVERY": ("scenario-v1.py", "memory growth report interval, picks"),
    "TRACEMALLOC": ("scenario-v1.py", "tracemalloc frames"),
    "MEMWATCH_ATTRIB": ("scenario-v1.py", "GPU memory per loop call (diagnosis)"),
    "MEMWATCH_TRACE": ("scenario-v1.py", "GPU memory per capture stage (diagnosis)"),
    "MEM_PROBE_MOVES": ("scenario-v1.py", "memory probe moves, no picks (diagnosis)"),
    "MEM_PROBE_CAMS": ("scenario-v1.py", "memory probe cameras"),
    "MEM_PROBE_STATION": ("scenario-v1.py", "memory probe visits the station"),
    "AUDIT_ISSUES": ("scenario-v1.py", "auditor files issues"),
}


def _is_environ(node: ast.AST) -> bool:
    """`os.environ` or `__import__("os").environ`."""
    return isinstance(node, ast.Attribute) and node.attr == "environ"


def _constants(tree: ast.Module) -> Dict[str, str]:
    out = {}
    for st in tree.body:
        if isinstance(st, ast.Assign) and isinstance(st.value, ast.Constant) and isinstance(st.value.value, str):
            for t in st.targets:
                if isinstance(t, ast.Name):
                    out[t.id] = st.value.value
    return out


def scan_source(src: str, where: str = "<source>") -> Tuple[Dict[str, List[str]], List[str]]:
    """(switch -> ["file:line", ...], unresolved ["file:line", ...]) for one file's source."""
    tree = ast.parse(src)
    consts = _constants(tree)
    found: Dict[str, List[str]] = {}
    unresolved: List[str] = []

    def key(node, line):
        if isinstance(node, ast.Constant) and isinstance(node.value, str):
            found.setdefault(node.value, []).append(f"{where}:{line}")
        elif isinstance(node, ast.Name) and node.id in consts:
            found.setdefault(consts[node.id], []).append(f"{where}:{line}")
        else:
            unresolved.append(f"{where}:{line}")

    for node in ast.walk(tree):
        if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute):
            f = node.func
            if f.attr in ("get", "pop", "setdefault") and _is_environ(f.value) and node.args:
                key(node.args[0], node.lineno)
            elif f.attr == "getenv" and node.args:
                key(node.args[0], node.lineno)
        elif isinstance(node, ast.Subscript) and _is_environ(node.value):
            key(node.slice, node.lineno)
        elif isinstance(node, ast.Compare) and len(node.ops) == 1 and isinstance(node.ops[0], (ast.In, ast.NotIn)) \
                and _is_environ(node.comparators[0]):
            key(node.left, node.lineno)
    return found, unresolved


def scan(root: str = HERE, patterns=SCANNED) -> Tuple[Dict[str, List[str]], List[str]]:
    """Every switch read in the scanned files under root, with where; and the reads whose key is not resolved."""
    found: Dict[str, List[str]] = {}
    unresolved: List[str] = []
    for pat in patterns:
        for path in sorted(glob.glob(os.path.join(root, pat))):
            rel = os.path.relpath(path, root)
            with open(path, encoding="utf-8") as fh:
                f, u = scan_source(fh.read(), rel)
            for k, v in f.items():
                found.setdefault(k, []).extend(v)
            unresolved += u
    return found, unresolved


if __name__ == "__main__":
    found, unresolved = scan()
    for k in sorted(found):
        print(f"{k:32s} {'listed' if k in SWITCHES else 'NOT LISTED':10s} {', '.join(found[k])}")
    for k in sorted(set(SWITCHES) - set(found)):
        print(f"{k:32s} listed but no longer read")
    print(f"RESULT env switches: {len(found)} read, {len(SWITCHES)} listed, {len(unresolved)} unresolved {unresolved}")
