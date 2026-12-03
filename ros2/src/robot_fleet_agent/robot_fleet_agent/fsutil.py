"""Small durability helpers shared by site_swap, outbox and the node. ROS-free."""

import os
import tempfile


def fsync_dir(path: str) -> None:
    """fsync the directory holding `path` (or `path` itself if a directory), so a
    rename or unlink in it survives power loss."""
    directory = path if os.path.isdir(path) else (os.path.dirname(path) or ".")
    fd = os.open(directory, os.O_RDONLY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def atomic_write(path: str, data: bytes) -> None:
    """Write `path` so that a crash leaves the old file or the new one, never
    half of either: temp file in the same directory, fsync, rename, fsync dir."""
    directory = os.path.dirname(path) or "."
    os.makedirs(directory, exist_ok=True)
    fd, tmp = tempfile.mkstemp(dir=directory, suffix=".tmp")
    with os.fdopen(fd, "wb") as handle:
        handle.write(data)
        handle.flush()
        os.fsync(handle.fileno())
    os.replace(tmp, path)
    fsync_dir(path)
