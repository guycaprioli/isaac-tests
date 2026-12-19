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


# ---- fair queue and stale locks -------------------------------------------------------------

def test_owner_file_carries_the_pid(tmp_path):
    root = str(tmp_path)
    with locks.hold("gpu", "me", root=root, log=None):
        assert locks.owner_of("gpu", root=root).endswith(f" pid {os.getpid()}")
        assert locks.owner_pid("gpu", root=root) == os.getpid()
    assert locks.queue_tickets("gpu", root=root) == []        # ticket gone


def test_tickets_order_by_time_and_dead_pid_removed(tmp_path):
    root = str(tmp_path)
    q = locks.queue_dir("gpu", root)
    os.makedirs(q)
    me = os.getpid()
    for name in (f"3000-{me}-c", f"1000-4000000-dead", f"2000-{me}-b"):
        open(os.path.join(q, name), "w").close()
    assert locks.queue_tickets("gpu", root=root)[0].startswith("1000-")
    assert locks.head_ticket("gpu", root=root, log=None) == f"2000-{me}-b"     # the dead one was skipped
    assert sorted(os.listdir(q)) == [f"2000-{me}-b", f"3000-{me}-c"]


def test_waiters_get_the_lock_in_ticket_order_whatever_their_poll(tmp_path):
    root = str(tmp_path)
    locks.acquire("gpu", "first", root=root, log=None)
    order, ths = [], []

    def waiter(tag, poll):
        with locks.hold("gpu", tag, poll_s=poll, timeout_s=10, root=root, log=None):
            order.append(tag)
            time.sleep(0.05)

    for tag, poll in (("slow", 1.0), ("fast", 0.01), ("mid", 0.1)):
        th = threading.Thread(target=waiter, args=(tag, poll))
        th.start()
        ths.append(th)
        while len(locks.queue_tickets("gpu", root=root)) < len(ths):      # ticket taken before the next starts
            time.sleep(0.005)
    time.sleep(0.2)
    assert order == []
    locks.release("gpu", root=root)
    for th in ths:
        th.join(10)
    assert order == ["slow", "fast", "mid"]
    assert locks.queue_tickets("gpu", root=root) == []


def test_stale_lock_dead_owner_pid_is_removed(tmp_path):
    root = str(tmp_path)
    d = locks.lock_dir("gpu", root)
    os.makedirs(d)
    Path(d, "owner").write_text("ghost 2026-01-01T00:00:00+00:00 pid 4000000\n")
    logged = []
    with locks.hold("gpu", "me", poll_s=0.01, timeout_s=5, root=root, log=logged.append):
        assert locks.owner_of("gpu", root=root).startswith("me ")
    assert any("stale" in m and "4000000" in m for m in logged)


def test_live_owner_and_pidless_owner_are_not_stale(tmp_path):
    root = str(tmp_path)
    d = locks.lock_dir("gpu", root)
    os.makedirs(d)
    Path(d, "owner").write_text(f"me now pid {os.getpid()}\n")
    assert not locks.clear_stale("gpu", root=root, log=None)
    Path(d, "owner").write_text("old-format-owner 2026-01-01\n")
    assert not locks.clear_stale("gpu", root=root, log=None)
    assert os.path.isdir(d)


def test_ownerless_lock_removed_only_after_60_s(tmp_path):
    root = str(tmp_path)
    d = locks.lock_dir("gpu", root)
    os.makedirs(d)
    assert not locks.clear_stale("gpu", root=root, log=None)                  # fresh: kept
    old = time.time() - 120
    os.utime(d, (old, old))
    assert locks.clear_stale("gpu", root=root, log=None)
    assert not os.path.exists(d)


def test_timeout_removes_own_ticket_and_keeps_holder(tmp_path):
    root = str(tmp_path)
    d = locks.lock_dir("gpu", root)
    os.makedirs(d)
    Path(d, "owner").write_text(f"holder now pid {os.getpid()}\n")
    with pytest.raises(locks.LockBusy):
        locks.acquire("gpu", "late", poll_s=0.02, timeout_s=0.1, root=root, log=None)
    assert locks.queue_tickets("gpu", root=root) == []
    assert locks.owner_of("gpu", root=root).startswith("holder")


def test_poll_env(monkeypatch):
    monkeypatch.setenv("LOCK_POLL_S", "0.25")
    assert locks._poll_default() == 0.25
