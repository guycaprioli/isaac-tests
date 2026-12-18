"""The shared-resource locks of CLAUDE.md "Working in parallel", from Python.

A lock is a directory under ~/.cell-locks (mkdir is atomic) with an `owner` file naming who
holds it and since when: `gpu` for Isaac Sim runs and training, `controller` for the arm and
viam-server, `camera` for the RealSense (another session may be testing it through Viam).
`hold("camera", "capture-v1")` waits, polling every 30 s for up to 2 h, then holds the lock
for the with-block and removes it however the block ends. scripts/with-gpu-lock.sh and
scripts/with-camera-lock.sh do the same for a shell command. No third-party imports, so it
runs in every venv.
"""
from __future__ import annotations

import contextlib
import datetime as _dt
import os
import shutil
import time

LOCK_ROOT = os.path.expanduser("~/.cell-locks")
NAMES = ("gpu", "controller", "camera")


class LockBusy(TimeoutError):
    pass


def lock_dir(name: str, root: str = LOCK_ROOT) -> str:
    return os.path.join(root, name)


def owner_of(name: str, root: str = LOCK_ROOT):
    """Who holds the lock (the owner file's text), None when it is free."""
    d = lock_dir(name, root)
    if not os.path.isdir(d):
        return None
    try:
        with open(os.path.join(d, "owner")) as fh:
            return fh.read().strip() or "(no owner file)"
    except OSError:
        return "(no owner file)"


def acquire(name: str, owner: str, poll_s: float = 30.0, timeout_s: float = 7200.0, root: str = LOCK_ROOT,
            log=print) -> str:
    """Claim the lock, waiting for it; returns the lock directory. Raises LockBusy after timeout_s."""
    os.makedirs(root, exist_ok=True)
    d = lock_dir(name, root)
    waited = 0.0
    while True:
        try:
            os.mkdir(d)
            break
        except FileExistsError:
            if waited >= timeout_s:
                raise LockBusy(f"{name} lock held by {owner_of(name, root)} after {timeout_s / 60:.0f} min")
            if log and (waited == 0 or int(waited) % 300 == 0):
                log(f"lock {name}: waiting (held by {owner_of(name, root)})")
            time.sleep(poll_s)
            waited += poll_s
    with open(os.path.join(d, "owner"), "w") as fh:
        fh.write(f"{owner} {_dt.datetime.now().astimezone().isoformat(timespec='seconds')}\n")
    return d


def release(name: str, root: str = LOCK_ROOT) -> None:
    shutil.rmtree(lock_dir(name, root), ignore_errors=True)


@contextlib.contextmanager
def hold(name: str, owner: str, poll_s: float = 30.0, timeout_s: float = 7200.0, root: str = LOCK_ROOT, log=print):
    acquire(name, owner, poll_s, timeout_s, root, log)
    try:
        yield lock_dir(name, root)
    finally:
        release(name, root)
