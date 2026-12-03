"""Disk outbox: messages for orchadOS that survive a crash or a lost link. ROS-free.

Files are `%012d-<kind>.json` with a rising counter (kinds: ack, state, chunk,
action_result, result). A message is written atomically (temp file in the same
directory + os.replace), so a half-written file never shows up in pending().
"""

import json
import os
import re
import tempfile
import threading
from typing import List, Tuple

from robot_fleet_agent.fsutil import fsync_dir

_NAME = re.compile(r"^(\d{12})-([a-z_]+)\.json$")


class Outbox:
    def __init__(self, directory: str):
        self.directory = directory
        self._lock = threading.Lock()
        os.makedirs(directory, exist_ok=True)
        self._next = max([int(m.group(1)) for m in map(_NAME.match, os.listdir(directory)) if m],
                         default=0) + 1

    def put(self, kind: str, message: dict) -> None:
        with self._lock:
            path = os.path.join(self.directory, "%012d-%s.json" % (self._next, kind))
            fd, tmp = tempfile.mkstemp(dir=self.directory, suffix=".tmp")
            with os.fdopen(fd, "w", encoding="utf-8") as handle:
                json.dump(message, handle)
                handle.flush()
                os.fsync(handle.fileno())
            os.replace(tmp, path)
            fsync_dir(path)
            self._next += 1

    def pending(self) -> List[Tuple[str, str, dict]]:
        found = []
        for name in sorted(os.listdir(self.directory)):
            match = _NAME.match(name)
            if not match:
                continue
            path = os.path.join(self.directory, name)
            try:
                with open(path, encoding="utf-8") as handle:
                    found.append((path, match.group(2), json.load(handle)))
            except FileNotFoundError:
                continue
        return found

    def done(self, path: str) -> None:
        try:
            os.remove(path)
        except FileNotFoundError:
            return
        fsync_dir(path)
