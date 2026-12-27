"""Private resource paths for the operator's Home Intent deployment.

Defaults never fall back to package-share or source-tree examples.
"""

from __future__ import annotations

import json
import os
from pathlib import Path
import tempfile


def private_root() -> Path:
    """Return the operator-owned directory; never create a nominal dataset."""
    root = Path.home().resolve() / "qbo_private" / "home_intent"
    if root.resolve() != root:
        raise ValueError("Home Intent private root must not be a symlink")
    if not root.is_dir():
        raise FileNotFoundError("Prepare ~/qbo_private/home_intent before starting Home Intent")
    if root.stat().st_mode & 0o077:
        raise PermissionError("Home Intent private root must have mode 0700")
    return root


def private_resource(relative: str | Path) -> Path:
    """Resolve a required file strictly inside the private root."""
    root = private_root()
    path = (root / relative).resolve()
    if not path.is_relative_to(root):
        raise ValueError("Home Intent resource must remain inside the private root")
    if not path.is_file():
        raise FileNotFoundError(f"Missing private Home Intent resource: {relative}")
    return path


def private_test_files() -> list[Path]:
    """Return private scenario files; missing tests are not a successful 0/0."""
    root = private_root()
    directory = root / "tests"
    if directory.resolve() != directory:
        raise ValueError("Home Intent private tests directory must not be a symlink")
    paths = sorted(directory.glob("*.yaml"))
    if not paths:
        raise FileNotFoundError("No private Home Intent YAML tests found")
    return [private_resource(Path("tests") / path.name) for path in paths]


def private_inventory_path(output: Path | None = None) -> Path:
    """Restrict inventory writes to JSON files in private knowledge/."""
    root = private_root()
    knowledge = root / "knowledge"
    if knowledge.resolve() != knowledge:
        raise ValueError("Home Intent private knowledge directory must not be a symlink")
    path = (
        Path(output).expanduser().resolve() if output is not None
        else knowledge / "ha_entities.json"
    )
    if not path.is_relative_to(knowledge) or path.suffix != ".json":
        raise ValueError("Inventory output must be a JSON file inside ~/qbo_private/home_intent/knowledge")
    if path == knowledge:
        raise ValueError("Inventory output must be a file")
    return path


def write_private_inventory(payload: dict, output: Path | None = None) -> Path:
    """Write a private inventory atomically with mode 0600."""
    path = private_inventory_path(output)
    path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
    fd, filename = tempfile.mkstemp(prefix=".ha_entities-", suffix=".tmp", dir=path.parent)
    temporary = Path(filename)
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as stream:
            json.dump(payload, stream, ensure_ascii=False, indent=2)
        os.replace(temporary, path)
    finally:
        temporary.unlink(missing_ok=True)
    return path
