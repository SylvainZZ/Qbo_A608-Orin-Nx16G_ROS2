"""Small persistent uncertainty marker: never automatically retry a mutation."""
import json
import os
from pathlib import Path
import stat


class CommandMarker:
    def __init__(self, path=None):
        self.path = Path(path) if path else Path.home() / '.config/qbo_interface/command_pending.json'
        self.data = None
        try:
            # Treat any existing entry (including broken link) as uncertain.
            if os.path.lexists(self.path):
                self.data = {'profile': None, 'action': None}
                fd = os.open(self.path, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
                with os.fdopen(fd, 'r') as f:
                    info = os.fstat(f.fileno())
                    if (not stat.S_ISREG(info.st_mode) or info.st_uid != os.getuid()
                            or info.st_mode & 0o077 or info.st_size > 1024):
                        raise ValueError('Unsafe pending marker')
                    data = json.loads(f.read(1024))
                if (type(data) is dict and type(data.get('profile')) is str
                        and type(data.get('action')) is str):
                    self.data = data
        except (OSError, ValueError):
            self.data = {'profile': None, 'action': None}

    def mark(self, profile, action):
        if self.data is not None:
            raise OSError('Pending mutation must be reconciled')
        self.path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
        info = self.path.parent.stat()
        if info.st_uid != os.getuid() or info.st_mode & 0o077:
            raise OSError('Unsafe command marker directory')
        # Set the memory state immediately once a file is created; even a
        # partial write, crash or failed unlink must fail closed.
        fd = os.open(self.path, os.O_CREAT | os.O_EXCL | os.O_WRONLY | os.O_NOFOLLOW, 0o600)
        self.data = {'profile': profile, 'action': action}
        with os.fdopen(fd, 'w') as f:
            json.dump(self.data, f)
            f.flush()
            os.fsync(f.fileno())
        self._sync_dir()

    def _sync_dir(self):
        fd = os.open(self.path.parent, os.O_RDONLY | os.O_DIRECTORY)
        try:
            os.fsync(fd)
        finally:
            os.close(fd)

    def clear(self):
        self.path.unlink()
        self._sync_dir()
        self.data = None
