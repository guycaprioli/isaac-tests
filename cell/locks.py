"""The shared-resource locks of CLAUDE.md "Working in parallel", from Python.

A lock is a directory under ~/.cell-locks (override: env CELL_LOCKS_DIR; mkdir is atomic) with an
`owner` file `<owner> <iso time> pid <pid>`: `gpu` for Isaac Sim runs and training, `controller` for
the arm and viam-server, `camera` for the RealSense (another session may be testing it through Viam).

Fair queue: a waiter first creates a ticket `<name>.queue/<epoch-ns>-<pid>-<owner>`, polls
(LOCK_POLL_S, default 2 s, +-25 % jitter) and only tries the mkdir when its ticket is the oldest live
one (a ticket whose pid is dead is removed by whoever notices). A lock dir with no owner file for over
60 s, or whose owner pid is dead, is removed by the head waiter with a logged line. Readers of the
lock (the owner file, the directory) see the old protocol. scripts/lock-lib.sh has the same logic
for shell. `hold("camera", "capture-v1")` waits up to 2 h, holds for the with-block and releases
however it ends. No third-party imports, so it runs in every venv.
"""
from __future__ import annotations

import contextlib
import datetime as _dt
import os
import random
import re
import shutil
import time

LOCK_ROOT = os.environ.get("CELL_LOCKS_DIR") or os.path.expanduser("~/.cell-locks")
NAMES = ("gpu", "controller", "camera")
NO_OWNER_STALE_S = 60.0
_PID_RE = re.compile(r"\bpid (\d+)\s*$")


class LockBusy(TimeoutError):
    pass


def lock_dir(name: str, root: str | None = None) -> str:
    return os.path.join(root or LOCK_ROOT, name)


def queue_dir(name: str, root: str | None = None) -> str:
    return os.path.join(root or LOCK_ROOT, name + ".queue")


def _poll_default() -> float:
    try:
        return float(os.environ.get("LOCK_POLL_S", "2"))
    except ValueError:
        return 2.0


def pid_alive(pid: int) -> bool:
    return os.path.isdir(f"/proc/{pid}") if os.path.isdir("/proc") else _kill0(pid)


def _kill0(pid: int) -> bool:
    try:
        os.kill(pid, 0)
    except ProcessLookupError:
        return False
    except PermissionError:
        return True
    return True


def owner_of(name: str, root: str | None = None):
    """Who holds the lock (the owner file's text), None when it is free."""
    d = lock_dir(name, root)
    if not os.path.isdir(d):
        return None
    try:
        with open(os.path.join(d, "owner")) as fh:
            return fh.read().strip() or "(no owner file)"
    except OSError:
        return "(no owner file)"


def owner_pid(name: str, root: str | None = None):
    text = owner_of(name, root)
    m = _PID_RE.search(text or "")
    return int(m.group(1)) if m else None


def _safe(owner: str) -> str:
    return re.sub(r"[^A-Za-z0-9._@-]", "_", owner)


def make_ticket(name: str, owner: str, root: str | None = None) -> str:
    os.makedirs(queue_dir(name, root), exist_ok=True)
    ticket = f"{time.time_ns()}-{os.getpid()}-{_safe(owner)}"
    open(os.path.join(queue_dir(name, root), ticket), "w").close()
    return ticket


def drop_ticket(name: str, ticket: str, root: str | None = None) -> None:
    try:
        os.unlink(os.path.join(queue_dir(name, root), ticket))
    except OSError:
        pass


def queue_tickets(name: str, root: str | None = None) -> list[str]:
    try:
        return sorted(os.listdir(queue_dir(name, root)), key=lambda t: (int(t.split("-", 1)[0]) if t.split("-", 1)[0].isdigit() else 0, t))
    except OSError:
        return []


def head_ticket(name: str, root: str | None = None, log=print):
    """Oldest live ticket; tickets of dead pids met on the way are removed."""
    for t in queue_tickets(name, root):
        parts = t.split("-", 2)
        pid = int(parts[1]) if len(parts) > 1 and parts[1].isdigit() else -1
        if pid > 0 and pid_alive(pid):
            return t
        drop_ticket(name, t, root)
        if log:
            log(f"lock {name}: removed ticket of dead pid {pid} ({t})")
    return None


def clear_stale(name: str, root: str | None = None, log=print, now: float | None = None) -> bool:
    """Remove the lock dir when its owner pid is dead or it has had no owner file for over 60 s."""
    d = lock_dir(name, root)
    if not os.path.isdir(d):
        return False
    f = os.path.join(d, "owner")
    try:
        with open(f) as fh:
            text = fh.read().strip()
    except OSError:
        text = None
    if text is None:
        try:
            age = (now or time.time()) - os.stat(d).st_mtime
        except OSError:
            return False
        if age > NO_OWNER_STALE_S:
            if log:
                log(f"lock {name}: removing stale lock (no owner file for {age:.0f} s)")
            shutil.rmtree(d, ignore_errors=True)
            return True
        return False
    m = _PID_RE.search(text)
    if m and not pid_alive(int(m.group(1))):
        if log:
            log(f"lock {name}: removing stale lock (owner pid {m.group(1)} is dead): {text}")
        shutil.rmtree(d, ignore_errors=True)
        return True
    return False


def acquire(name: str, owner: str, poll_s: float | None = None, timeout_s: float = 7200.0, root: str | None = None,
            log=print) -> str:
    """Queue for the lock, then claim it; returns the lock directory. Raises LockBusy after timeout_s."""
    root = root or LOCK_ROOT
    poll_s = _poll_default() if poll_s is None else poll_s
    os.makedirs(root, exist_ok=True)
    d = lock_dir(name, root)
    ticket = make_ticket(name, owner, root)
    t0 = time.monotonic()
    last_note = -1
    try:
        while True:
            if head_ticket(name, root, log) == ticket:
                clear_stale(name, root, log)
                try:
                    os.mkdir(d)
                except FileExistsError:
                    pass
                else:
                    with open(os.path.join(d, "owner"), "w") as fh:
                        fh.write(f"{owner} {_dt.datetime.now().astimezone().isoformat(timespec='seconds')} pid {os.getpid()}\n")
                    return d
            waited = time.monotonic() - t0
            if waited >= timeout_s:
                raise LockBusy(f"{name} lock held by {owner_of(name, root)} after {timeout_s / 60:.0f} min")
            if log and int(waited // 300) != last_note:
                last_note = int(waited // 300)
                log(f"lock {name}: waiting (held by {owner_of(name, root)}; {len(queue_tickets(name, root))} in queue)")
            time.sleep(poll_s * random.uniform(0.75, 1.25))
    finally:
        drop_ticket(name, ticket, root)     # on success the ticket goes too (the lock dir now says who holds)


def release(name: str, root: str | None = None) -> None:
    shutil.rmtree(lock_dir(name, root), ignore_errors=True)


@contextlib.contextmanager
def hold(name: str, owner: str, poll_s: float | None = None, timeout_s: float = 7200.0, root: str | None = None, log=print):
    acquire(name, owner, poll_s, timeout_s, root, log)
    try:
        yield lock_dir(name, root)
    finally:
        release(name, root)
