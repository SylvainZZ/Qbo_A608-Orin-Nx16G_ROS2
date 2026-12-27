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
from functools import wraps
from threading import RLock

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


def synchronized(method):
    @wraps(method)
    def wrapped(self, *args, **kwargs):
        with self._lock:
            return method(self, *args, **kwargs)
    return wrapped


class MaintenanceAuthorization:
    """Single short-lived lease, shared safely with the ROS dispatch check.

    Authorization is not robot readiness or permission to dispatch in 3B.1.
    Neither the configured key nor session token is retained in plaintext.
    """
    def __init__(self, digest=None, clock=time.monotonic, password_verifier=None, lease_seconds=LEASE_SECONDS):
        self._lock = RLock()
        self._key = digest
        self._password_verifier = password_verifier
        self._lease_seconds = lease_seconds
        self._clock = clock
        self._lease = None
        self._expires = 0.0
        self._retry_after = 0.0

    @property
    def configured(self):
        return self._key is not None or self._password_verifier is not None

    def _expire(self):
        if self._lease is not None and self._clock() >= self._expires:
            self.clear()

    @synchronized
    def clear(self):
        self._lease = None
        self._expires = 0.0

    @synchronized
    def authorized(self, token):
        self._expire()
        digest = key_digest(token)
        return bool(self._lease is not None and digest is not None
                    and hmac.compare_digest(self._lease, digest))

    @synchronized
    def status(self, token=None):
        authorized = self.authorized(token)
        return {
            'configured': self.configured,
            'lease_active': self._lease is not None,
            'authorized': authorized,
            'expires_in_s': max(0, math.ceil(self._expires - self._clock())) if authorized else None,
            'commands_enabled': False,
        }

    @synchronized
    def unlock(self, key):
        self._expire()
        if not self.configured:
            return 503, 'unconfigured', None
        now = self._clock()
        if now < self._retry_after:
            return 429, 'cooldown', None
        digest = key_digest(key) if self._password_verifier is None else None
        valid = (self._password_verifier(key) if self._password_verifier is not None else
                 digest is not None and hmac.compare_digest(self._key, digest))
        if not valid:
            self._retry_after = now + FAILURE_COOLDOWN_S
            return 401, 'invalid_key', None
        # A new successful authentication immediately revokes the old token.
        token = secrets.token_hex(32)
        self._lease = key_digest(token)
        self._expires = self._clock() + self._lease_seconds
        return 200, 'unlocked', token

    @synchronized
    def lock(self, token):
        if not self.authorized(token):
            return False
        self.clear()
        return True
