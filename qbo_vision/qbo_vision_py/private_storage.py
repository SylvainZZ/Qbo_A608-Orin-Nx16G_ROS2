"""Private on-device storage policy; no ROS or third-party imports."""
import os
from pathlib import Path
import pwd
import stat


def private_dir(path):
    try:
        s = path.lstat()
        return (stat.S_ISDIR(s.st_mode) and s.st_uid == os.geteuid()
                and stat.S_IMODE(s.st_mode) == 0o700)
    except OSError:
        return False


def safe_component(name):
    return (bool(name) and name not in (".", "..") and len(name.encode()) <= 200
            and all(ord(c) >= 32 and ord(c) != 127 and c not in "/\\" for c in name))


def identity(name):
    return safe_component(name) and name != "unknown" and bool(name.strip(" "))


def resolve(configured, leaf, home=None):
    if leaf not in ("faces", "learning"):
        raise ValueError("Invalid private storage category")
    home = Path(pwd.getpwuid(os.geteuid()).pw_dir).resolve(strict=True) if home is None else Path(home)
    root = home / "qbo_private"
    vision = root / "vision"
    target = vision / leaf
    if configured and str(configured) != str(target):
        raise ValueError("Private storage path rejected")
    if not all(private_dir(p) for p in (root, vision, target)):
        raise ValueError("Private storage missing or permissions invalid")
    return target


def capture_directory(configured, name, home=None):
    if not identity(name):
        raise ValueError("Explicit safe identity required")
    root = resolve(configured, "learning", home)
    target = root / name
    try:
        target.mkdir(mode=0o700)
    except FileExistsError:
        pass
    if not private_dir(target):
        raise ValueError("Private capture directory rejected")
    return target


def write_exclusive(path, payload):
    """No overwrites and no symlink following; inaccessible to other users."""
    fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL | os.O_NOFOLLOW, 0o600)
    try:
        os.fchmod(fd, 0o600)
        with os.fdopen(fd, "wb") as stream:
            fd = -1
            stream.write(payload)
    except BaseException:
        if fd >= 0:
            os.close(fd)
        path.unlink(missing_ok=True)
        raise
