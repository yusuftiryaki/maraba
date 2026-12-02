"""Swap the robot's site file for an order's, and put the original back. ROS-free.

install() validates the document, keeps the current site file as
state_dir/site.before.geojson (or notes that there was none), records the order
in state_dir/active_order and writes the new file atomically. restore() copies
the backup back (or removes the file when there was none), THEN clears the
marker. The backup stays: restore() is idempotent, and a restore cut short
before the marker is cleared simply copies again. The next install replaces it.
"""

import json
import os
import tempfile
from typing import Optional

from robot_missions.site import parse_site

from robot_fleet_agent.fsutil import fsync_dir

BACKUP = "site.before.geojson"
ABSENT = "site.before.absent"
MARKER = "active_order"


def _atomic_write(path: str, data: bytes) -> None:
    directory = os.path.dirname(path) or "."
    os.makedirs(directory, exist_ok=True)
    fd, tmp = tempfile.mkstemp(dir=directory, suffix=".tmp")
    with os.fdopen(fd, "wb") as handle:
        handle.write(data)
        handle.flush()
        os.fsync(handle.fileno())
    os.replace(tmp, path)
    fsync_dir(path)


def _remove(path: str) -> None:
    try:
        os.remove(path)
    except FileNotFoundError:
        return
    fsync_dir(path)


class SiteSwap:
    def __init__(self, site_file: str, state_dir: str):
        self.site_file = site_file
        self.state_dir = state_dir
        os.makedirs(state_dir, exist_ok=True)

    def _path(self, name: str) -> str:
        return os.path.join(self.state_dir, name)

    def install(self, order_id: str, document: dict) -> None:
        parse_site(document)  # raises SiteError before anything is touched
        if self.active_order() is None:
            # Only a site nobody has swapped is the real original. With the marker
            # present the file is a previous order's: keep the existing backup.
            if os.path.exists(self.site_file):
                with open(self.site_file, "rb") as handle:
                    _atomic_write(self._path(BACKUP), handle.read())
                _remove(self._path(ABSENT))
            else:
                _atomic_write(self._path(ABSENT), b"")
                _remove(self._path(BACKUP))
        _atomic_write(self._path(MARKER), order_id.encode("utf-8"))
        _atomic_write(self.site_file, json.dumps(document).encode("utf-8"))

    def restore(self) -> None:
        if self.active_order() is None:
            return
        if os.path.exists(self._path(ABSENT)):
            _remove(self.site_file)
        elif os.path.exists(self._path(BACKUP)):
            with open(self._path(BACKUP), "rb") as handle:
                _atomic_write(self.site_file, handle.read())
        _remove(self._path(MARKER))

    def active_order(self) -> Optional[str]:
        try:
            with open(self._path(MARKER), encoding="utf-8") as handle:
                return handle.read()
        except FileNotFoundError:
            return None
