"""cell.locks: the lock directories of CLAUDE.md, against a temporary root."""
import os
import sys
import threading
import time
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from cell import locks  # noqa: E402


def test_hold_makes_and_removes_the_directory(tmp_path):
    root = str(tmp_path / "locks")
    with locks.hold("camera", "test", root=root) as d:
        assert os.path.isdir(d)
        assert locks.owner_of("camera", root=root).startswith("test ")
    assert not os.path.exists(d)
    assert locks.owner_of("camera", root=root) is None


def test_release_on_error(tmp_path):
    root = str(tmp_path)
    with pytest.raises(RuntimeError):
        with locks.hold("gpu", "test", root=root):
            raise RuntimeError("boom")
    assert locks.owner_of("gpu", root=root) is None


def test_waits_for_a_holder_then_times_out(tmp_path):
    root = str(tmp_path)
    os.mkdir(os.path.join(root, "camera"))
    with open(os.path.join(root, "camera", "owner"), "w") as fh:
        fh.write("someone else\n")
    t0 = time.time()
    with pytest.raises(locks.LockBusy):
        locks.acquire("camera", "test", poll_s=0.05, timeout_s=0.2, root=root, log=None)
    assert time.time() - t0 >= 0.2
    assert locks.owner_of("camera", root=root) == "someone else"      # untouched


def test_second_holder_gets_it_after_release(tmp_path):
    root = str(tmp_path)
    locks.acquire("camera", "first", root=root, log=None)
    got = []

    def waiter():
        with locks.hold("camera", "second", poll_s=0.02, timeout_s=5, root=root, log=None):
            got.append(locks.owner_of("camera", root=root))

    th = threading.Thread(target=waiter)
    th.start()
    time.sleep(0.1)
    assert not got
    locks.release("camera", root=root)
    th.join(5)
    assert got and got[0].startswith("second ")
