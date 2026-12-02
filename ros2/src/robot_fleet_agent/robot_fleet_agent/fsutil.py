"""Small durability helper shared by site_swap and outbox. ROS-free."""

import os


def fsync_dir(path: str) -> None:
    """fsync the directory holding `path` (or `path` itself if a directory), so a
    rename or unlink in it survives power loss."""
    directory = path if os.path.isdir(path) else (os.path.dirname(path) or ".")
    fd = os.open(directory, os.O_RDONLY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)
