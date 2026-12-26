"""Exclusive local manager lock (Linux, one Qbo account)."""

import fcntl
import os
from contextlib import contextmanager
from pathlib import Path


class ManagerLockError(RuntimeError):
    """The manager cannot establish exclusive ownership."""


@contextmanager
def manager_lock(path=None):
    """Hold the lock until the manager has finished shutting down."""
    path = Path(path) if path is not None else (
        Path.home() / '.local' / 'state' / 'qbo_bringup' / 'manager.lock'
    )
    try:
        path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
        fd = os.open(path, os.O_CREAT | os.O_RDWR | os.O_CLOEXEC | os.O_NOFOLLOW, 0o600)
    except OSError as exc:
        raise ManagerLockError(f"Cannot open manager lock {path}: {exc}") from exc

    try:
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise ManagerLockError(
                f"QBO Bringup Manager is already running (lock: {path}). Startup refused."
            ) from exc
        except OSError as exc:
            raise ManagerLockError(f"Cannot acquire manager lock {path}: {exc}") from exc
        yield
    finally:
        # Never unlink the file: another process may already be acquiring
        # the same inode. Closing releases the kernel lock.
        os.close(fd)
