#!/usr/bin/env python3
"""Phase 3A.1: local, aggregate-only inventory and non-destructive staging.
No ROS, no image decoding, no network, no identity output.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import stat
import subprocess
import tempfile


class InventoryError(Exception):
    pass


def require(condition, message):
    if not condition:
        raise InventoryError(message)


def inside(path, root):
    return path == root or root in path.parents


def git(repo, *args):
    try:
        return subprocess.check_output(['git', '-C', str(repo), *args], stderr=subprocess.DEVNULL)
    except (OSError, subprocess.CalledProcessError):
        raise InventoryError('Git inventory failed') from None


def digest(path):
    h = hashlib.sha256()
    with path.open('rb') as f:
        for chunk in iter(lambda: f.read(1024 * 1024), b''):
            h.update(chunk)
    return h.hexdigest()


def scan(root):
    """Reject symlinks and special files instead of following them."""
    if not root.exists() and not root.is_symlink():
        return {}
    require(root.is_dir() and not root.is_symlink(), 'Source is not a real directory')
    result = {}
    for folder, dirs, files in os.walk(root, followlinks=False):
        base = Path(folder)
        for name in dirs:
            p = base / name
            require(stat.S_ISDIR(p.lstat().st_mode), 'Source contains a linked or special directory')
        for name in files:
            p = base / name
            st = p.lstat()
            require(stat.S_ISREG(st.st_mode), 'Source contains a linked or special file')
            result[p.relative_to(root)] = (st.st_size, digest(p))
    return result


def split_inventory(files):
    groups = {'faces': {}, 'learning': {}}
    for rel, value in files.items():
        if rel.parts[0] == 'learn':
            require(len(rel.parts) > 1, 'Learning path is not a directory')
            groups['learning'][Path(*rel.parts[1:])] = value
        else:
            groups['faces'][rel] = value
    return groups


def counts(files):
    return {'files': len(files), 'bytes': sum(v[0] for v in files.values())}


def private_directory(path):
    if not path.exists():
        path.mkdir(mode=0o700)
    st = path.lstat()
    require(stat.S_ISDIR(st.st_mode) and st.st_uid == os.getuid() and
            stat.S_IMODE(st.st_mode) == 0o700, 'Private root must be owned by user and mode 0700')


def stage(source, root, inventory):
    """Publish a verified fresh directory only; never overwrite existing data."""
    private_directory(root)
    dest = root / 'vision'
    require(not dest.exists() and not dest.is_symlink(), 'Private vision already exists; no overwrite')
    tmp = Path(tempfile.mkdtemp(prefix='.vision-stage-', dir=root))
    try:
        groups = split_inventory(inventory)
        for group, files in groups.items():
            out = tmp / group
            out.mkdir(mode=0o700)
            for rel in files:
                src = source / ('learn' if group == 'learning' else '') / rel
                target = out / rel
                target.parent.mkdir(parents=True, exist_ok=True, mode=0o700)
                with src.open('rb') as fi, target.open('xb') as fo:
                    shutil.copyfileobj(fi, fo)
                target.chmod(0o600)
            require(scan(out) == files, 'Copied contents did not verify')
        require(scan(source) == inventory, 'Source changed during copy; retry with vision stopped')
        require(not dest.exists() and not dest.is_symlink(), 'Private vision already exists; no overwrite')
        # Same filesystem, atomic publication; caller must not run concurrent migration.
        tmp.rename(dest)
    finally:
        if tmp.exists():
            shutil.rmtree(tmp)


def inspect(repo, root, copy=False):
    repo = repo.resolve(strict=True)
    require(Path(os.fsdecode(git(repo, 'rev-parse', '--show-toplevel')).strip()).resolve() == repo,
            'Specify the repository root')
    relative = 'qbo_vision/faces'
    source = repo / relative
    require(not (repo / 'qbo_vision').is_symlink(), 'Vision package is a symbolic link')
    require(root.is_absolute() and not root.is_symlink() and root == root.resolve(),
            'Private root must be an absolute canonical non-linked path')
    # Also exclude adjacent install/build/log when the repository is the ROS src directory.
    workspace = repo.parent if repo.name == 'src' else repo
    require(not inside(root, workspace) and not inside(workspace, root),
            'Private root must be outside the ROS workspace')
    tracked = set(git(repo, 'ls-files', '-z', '--', relative).split(b'\0')) - {b''}
    historical = set(git(repo, 'log', '--all', '--format=', '--name-only', '-z', '--', relative).split(b'\0'))
    historical = {p.strip(b'\n') for p in historical if p.strip(b'\n').startswith(b'qbo_vision/faces/')}
    inventory = scan(source)
    present = {os.fsencode(str(Path(relative) / p)) for p in inventory}
    missing = len(tracked - present)
    report = {'tracked_paths': len(tracked), 'missing_tracked_paths': missing, 'historical_paths_local_refs': len(historical),
              'source': {k: counts(v) for k, v in split_inventory(inventory).items()},
              'copy_verified': False}
    if copy:
        require(bool(inventory), 'No files to copy; verify source first')
        require(missing == 0, 'Tracked source files are missing; verify before copy')
        # Restrict all intermediate directories and files, independent of umask at invocation.
        previous = os.umask(0o077)
        try:
            stage(source, root, inventory)
        finally:
            os.umask(previous)
        report['copy_verified'] = True
        report['source_unchanged'] = True
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--repo', type=Path, default=Path(__file__).resolve().parents[2])
    parser.add_argument('--private-root', type=Path, default=Path.home() / 'qbo_private')
    parser.add_argument('--stage-copy', action='store_true', help='Copy and verify; do not remove original')
    args = parser.parse_args()
    try:
        report = inspect(args.repo, args.private_root, args.stage_copy)
    except InventoryError as exc:
        parser.exit(1, f'ERROR: {exc}\n')
    except OSError:
        parser.exit(1, 'ERROR: local filesystem operation failed; no names printed\n')
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
