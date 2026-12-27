"""Loopback-only temporary operator authorization; no ROS or command dispatch."""
import hashlib
import hmac
import math
import os
from pathlib import Path
import re
import secrets
import stat
import time

LEASE_SECONDS = 300
FAILURE_COOLDOWN_S = 2.0
HEX_KEY = re.compile(r'[0-9a-f]{64}', re.ASCII)


def key_digest(value):
    """Only accept the generated 256-bit hexadecimal key format."""
    if type(value) is not str or HEX_KEY.fullmatch(value) is None:
        return None
    return hashlib.sha256(value.encode('ascii')).digest()


def read_key_digest(path=None):
    """Load once, fail closed for absent/unsafe files (Linux/Qbo)."""
    path = Path.home() / '.config/qbo_interface/maintenance.key' if path is None else Path(path)
    try:
        # Never follow a final symlink or block on a FIFO/device.
        fd = os.open(path, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK | os.O_CLOEXEC)
        try:
            info = os.fstat(fd)
            if (not stat.S_ISREG(info.st_mode) or info.st_uid != os.getuid()
                    or info.st_mode & 0o077 or info.st_size not in (64, 65)):
                return None
            value = os.read(fd, 66).decode('ascii').removesuffix('\n')
            return key_digest(value)
        finally:
            os.close(fd)
    except (OSError, UnicodeError, ValueError):
        return None


class MaintenanceAuthorization:
    """Single short-lived lease, owned exclusively by the aiohttp event loop.

    Authorization is not robot readiness or permission to dispatch in 3B.1.
    Neither the configured key nor session token is retained in plaintext.
    """
    def __init__(self, digest=None, clock=time.monotonic):
        self._key = digest
        self._clock = clock
        self._lease = None
        self._expires = 0.0
        self._retry_after = 0.0

    @property
    def configured(self):
        return self._key is not None

    def _expire(self):
        if self._lease is not None and self._clock() >= self._expires:
            self.clear()

    def clear(self):
        self._lease = None
        self._expires = 0.0

    def authorized(self, token):
        self._expire()
        digest = key_digest(token)
        return bool(self._lease is not None and digest is not None
                    and hmac.compare_digest(self._lease, digest))

    def status(self, token=None):
        authorized = self.authorized(token)
        return {
            'configured': self.configured,
            'lease_active': self._lease is not None,
            'authorized': authorized,
            'expires_in_s': max(0, math.ceil(self._expires - self._clock())) if authorized else None,
            'commands_enabled': False,
        }

    def unlock(self, key):
        self._expire()
        if not self.configured:
            return 503, 'unconfigured', None
        now = self._clock()
        if now < self._retry_after:
            return 429, 'cooldown', None
        digest = key_digest(key)
        if digest is None or not hmac.compare_digest(self._key, digest):
            self._retry_after = now + FAILURE_COOLDOWN_S
            return 401, 'invalid_key', None
        # A new successful authentication immediately revokes the old token.
        token = secrets.token_hex(32)
        self._lease = key_digest(token)
        self._expires = now + LEASE_SECONDS
        return 200, 'unlocked', token

    def lock(self, token):
        if not self.authorized(token):
            return False
        self.clear()
        return True
