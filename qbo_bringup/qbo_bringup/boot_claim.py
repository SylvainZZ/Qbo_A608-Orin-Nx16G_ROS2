"""Authorize at most one automatic MINIMAL bootstrap per Linux boot.

This is admission, not a profile start. The normal manager lock is held
before the caller invokes this module. The exclusive claim also survives
manager/SBE/service restarts. Missing or unwritable state fails closed.
"""
import os
from pathlib import Path
import uuid

BOOT_TTL_S = 180.0
BOOT_ID_FILE = Path("/proc/sys/kernel/random/boot_id")


class BootClaimError(RuntimeError):
    """The boot identity or durable claim could not be established."""


def claim_boot_once(directory=None, boot_id_file=BOOT_ID_FILE):
    """Atomically claim this boot, even when automatic arming is disabled.

    Claim filenames are kernel boot UUIDs; each is an empty private file.
    Never delete a current claim to rearm. Existing (even empty) = claimed.
    """
    directory = (Path(directory) if directory is not None else
                 Path.home() / ".local" / "state" / "qbo_bringup" / "boot_claims")
    try:
        boot_id = Path(boot_id_file).read_text(encoding="ascii").strip()
        if str(uuid.UUID(boot_id)) != boot_id:
            raise ValueError("invalid canonical Linux boot UUID")
        directory.mkdir(mode=0o700, parents=True, exist_ok=True)
        try:
            fd = os.open(directory / boot_id, os.O_CREAT | os.O_EXCL | os.O_WRONLY |
                         os.O_CLOEXEC | os.O_NOFOLLOW, 0o600)
        except FileExistsError:
            return False
        # A partial claim still blocks repeat admission; no unlink on error.
        try:
            os.fsync(fd)
        finally:
            os.close(fd)
        dir_fd = os.open(directory, os.O_RDONLY | os.O_DIRECTORY | os.O_CLOEXEC)
        try:
            os.fsync(dir_fd)
        finally:
            os.close(dir_fd)
        return True
    except (OSError, ValueError, UnicodeError) as exc:
        raise BootClaimError("Cannot establish durable Linux boot claim: " + type(exc).__name__) from exc


def configure_bootstrap(gate, *, enabled, idle, claim=claim_boot_once):
    """Claim the first manager start and, only if opted in, arm once.

    Deliberately consumes the boot opportunity when disabled or not safe.
    A later service restart must not reinterpret a stopped robot as consent.
    """
    try:
        first = claim()
    except BootClaimError:
        return "CLAIM_UNAVAILABLE"
    if not first:
        return "ALREADY_CLAIMED_THIS_BOOT"
    if not enabled:
        return "DISABLED_THIS_BOOT"
    if not idle or not gate.arm(True, origin="BOOT", ttl_s=BOOT_TTL_S):
        return "NOT_ELIGIBLE_THIS_BOOT"
    return "ARMED_THIS_BOOT"
