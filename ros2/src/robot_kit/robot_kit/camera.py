"""The kit's 360° camera through Insta360's Camera SDK — the robot's side. ROS-free.

The SDK is a C++ library (libCameraSDK.so, USB only, Ubuntu 22.04 x86-64 and
aarch64 per Insta360's docs) that comes by application and does NOT go into
this repo. So the robot talks to it through a small separate program, the
SHIM, over JSON lines on stdin/stdout:

    request   {"id": 7, "cmd": "status"}
    response  {"id": 7, "ok": true, "data": {...}}   or  {"id": 7, "ok": false, "error": "..."}
    event     {"event": "temperature_high"}  (also storage_full, battery_low, capture_stopped)

    cmd          data in / out
    connect      -> {"model", "serial", "firmware"}
    status       -> {"recording": bool, "battery_pct": int, "on_adapter": bool,
                     "storage": "ok"|"no_card"|"full"|..., "free_bytes": int}
    start        {"resolution": "5.7K30"|...} -> {}
    stop         -> {"files": [...]}               (the SD card's paths)
    sync_time    {"utc_ms": int, "tz_offset_s": int} -> {}
    media_time   -> {"media_time": int}            (GetCameraMediaTime)
    photo        {"dir": str} -> {"file": str}      (a 360° still taken and copied to
                                                    `dir` on the robot; "camera_busy"
                                                    while recording)

Why a separate process: the SDK needs root or a udev rule for USB, runs its
own HTTP server (port 9099), and is closed source — a crash in it must not
take a ROS node down with it, and a robot built without it must still build.
`fake_camera_shim` speaks the same protocol with a simulated camera; the real
one is robot_kit/shim/kit_camera_shim.cpp, built against the SDK outside the
repo (scripts/build_camera_shim.sh -> ~/.robot/sdk/kit_camera_shim).
"""

from __future__ import annotations

import base64
import json
import os
import queue
import subprocess
import threading
import time
from dataclasses import dataclass
from typing import Any, Dict, List, Optional, Sequence, Tuple

EVENTS = ("temperature_high", "storage_full", "battery_low", "capture_stopped")
# A photo refused because the camera is recording (the fleet agent's camera_busy).
CAMERA_BUSY = "camera_busy"
PHOTO_TIMEOUT_S = 30.0

# The fake camera's 360° still when OpenCV is not installed: a tiny synthetic
# equirectangular JPEG (2:1; sky over grass). Generated, not photographed.
_FALLBACK_PANO_JPEG = base64.b64decode(
    "/9j/4AAQSkZJRgABAQAAAQABAAD/2wBDAA0JCgsKCA0LCgsODg0PEyAVExISEyccHhcgLikxMC4p"
    "LSwzOko+MzZGNywtQFdBRkxOUlNSMj5aYVpQYEpRUk//2wBDAQ4ODhMREyYVFSZPNS01T09PT09P"
    "T09PT09PT09PT09PT09PT09PT09PT09PT09PT09PT09PT09PT09PT09PT0//wAARCABAAIADASIA"
    "AhEBAxEB/8QAHwAAAQUBAQEBAQEAAAAAAAAAAAECAwQFBgcICQoL/8QAtRAAAgEDAwIEAwUFBAQA"
    "AAF9AQIDAAQRBRIhMUEGE1FhByJxFDKBkaEII0KxwRVS0fAkM2JyggkKFhcYGRolJicoKSo0NTY3"
    "ODk6Q0RFRkdISUpTVFVWV1hZWmNkZWZnaGlqc3R1dnd4eXqDhIWGh4iJipKTlJWWl5iZmqKjpKWm"
    "p6ipqrKztLW2t7i5usLDxMXGx8jJytLT1NXW19jZ2uHi4+Tl5ufo6erx8vP09fb3+Pn6/8QAHwEA"
    "AwEBAQEBAQEBAQAAAAAAAAECAwQFBgcICQoL/8QAtREAAgECBAQDBAcFBAQAAQJ3AAECAxEEBSEx"
    "BhJBUQdhcRMiMoEIFEKRobHBCSMzUvAVYnLRChYkNOEl8RcYGRomJygpKjU2Nzg5OkNERUZHSElK"
    "U1RVVldYWVpjZGVmZ2hpanN0dXZ3eHl6goOEhYaHiImKkpOUlZaXmJmaoqOkpaanqKmqsrO0tba3"
    "uLm6wsPExcbHyMnK0tPU1dbX2Nna4uPk5ebn6Onq8vP09fb3+Pn6/9oADAMBAAIRAxEAPwDqs0Zp"
    "uaM11XOWw7NGabmjNFwsOzRmm5ozRcLDs0ZpuaM0XCw7NGabmjNFwsOzRmm5ozRcLDs0ZpuaM0XC"
    "w7NGabmjNFwsNzRmm5ozUXKsOzRmm5ozRcLDs0ZpuaM0XCw7NGabmjNFwsOzRmm5ozRcLDs0Zpua"
    "M0XCw7NGabmjNFwsOzRmm5ozRcLHC0UUV5RyBRRRQAUUUUAFFFFABRRRQAUUUUAFFFFABRRRQAUU"
    "UUAFFFFABRRRQAUUUUAFFFFABRRRQAUUUUAFFFFAH//Z")


class CameraError(RuntimeError):
    """The shim refused or is gone; the message says which."""


@dataclass
class TimePair:
    """One (robot clock, camera media clock) sample — orchadOS lines the video
    up with the GNSS log from these (the QR step's replacement on the robot)."""
    robot_ms: int
    camera_media: int
    round_trip_ms: float


class ShimClient:
    def __init__(self, command: Sequence[str], timeout_s: float = 5.0) -> None:
        self.timeout_s = timeout_s
        self._proc = subprocess.Popen(list(command), stdin=subprocess.PIPE,
                                      stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                                      text=True, bufsize=1)
        self._next = 0
        self._replies: "queue.Queue[dict]" = queue.Queue()
        self._events: "queue.Queue[str]" = queue.Queue()
        self._lock = threading.Lock()
        threading.Thread(target=self._reader, daemon=True).start()

    def _reader(self) -> None:
        for line in self._proc.stdout:
            try:
                message = json.loads(line)
            except ValueError:
                continue
            if "event" in message:
                self._events.put(str(message["event"]))
            else:
                self._replies.put(message)
        self._replies.put({"id": None, "ok": False, "error": "the camera shim exited"})

    def alive(self) -> bool:
        return self._proc.poll() is None

    def call(self, cmd: str, _timeout_s: Optional[float] = None, **args) -> Dict[str, Any]:
        timeout_s = self.timeout_s if _timeout_s is None else _timeout_s
        with self._lock:
            if not self.alive():
                raise CameraError("the camera shim is not running")
            self._next += 1
            ident = self._next
            self._proc.stdin.write(json.dumps({"id": ident, "cmd": cmd, **args}) + "\n")
            self._proc.stdin.flush()
            deadline = time.monotonic() + timeout_s
            while True:
                left = deadline - time.monotonic()
                if left <= 0:
                    raise CameraError(f"{cmd}: no answer in {timeout_s:.0f} s")
                try:
                    reply = self._replies.get(timeout=left)
                except queue.Empty:
                    continue
                if reply.get("id") is None and not reply.get("ok"):
                    raise CameraError(reply.get("error", "the camera shim exited"))
                if reply.get("id") != ident:
                    continue            # a late answer to a call that timed out
                if not reply.get("ok"):
                    raise CameraError(f"{cmd}: {reply.get('error', 'refused')}")
                return reply.get("data") or {}

    def events(self) -> List[str]:
        out = []
        while True:
            try:
                out.append(self._events.get_nowait())
            except queue.Empty:
                return out

    def time_pair(self, now_ms) -> TimePair:
        """now_ms(): the robot's clock (PPS-locked on the robot), ms."""
        before = now_ms()
        media = int(self.call("media_time")["media_time"])
        after = now_ms()
        return TimePair(robot_ms=(before + after) // 2, camera_media=media,
                        round_trip_ms=float(after - before))

    def close(self) -> None:
        try:
            self._proc.stdin.close()
        except OSError:
            pass
        try:
            self._proc.wait(timeout=2.0)
        except subprocess.TimeoutExpired:
            self._proc.kill()


class PhotoDesk:
    """Who has the 360° camera: a still (kit_camera/photo, the fleet agent) or
    the scan's recording (kit_camera/record, mission_runner). Thread-safe.

    The shim answers one command at a time, so a still (up to
    PHOTO_TIMEOUT_S: capture and download) holds the camera. kit_camera runs
    it off the thread that serves record and the status tick; while it runs
    the tick publishes the last status without asking the shim, and a
    recording asked for meanwhile wins: it starts as soon as the shim is
    free, and the still is answered camera_busy (and its file removed)."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._photo = False
        self._record_asked = False

    @property
    def busy(self) -> bool:
        return self._photo

    def begin(self, recording: bool) -> Optional[str]:
        """None: the still may go ahead; else why not (camera_busy)."""
        with self._lock:
            if recording or self._photo:
                return CAMERA_BUSY
            self._photo, self._record_asked = True, False
            return None

    def record_asked(self) -> None:
        with self._lock:
            if self._photo:
                self._record_asked = True

    def end(self) -> bool:
        """The still is done; True if a recording was asked for meanwhile."""
        with self._lock:
            self._photo = False
            return self._record_asked


def run_photo(desk: PhotoDesk, shim: Any, photo_dir: str, recording: bool,
              timeout_s: float = PHOTO_TIMEOUT_S) -> Tuple[bool, str]:
    """kit_camera/photo off the record/status thread: take_photo under the
    desk; camera_busy if the camera records, or a recording was asked for
    while the still was taken."""
    refused = desk.begin(recording)
    if refused is not None:
        return False, refused
    return finish_photo(desk, shim, photo_dir, timeout_s)


def finish_photo(desk: PhotoDesk, shim: Any, photo_dir: str,
                 timeout_s: float = PHOTO_TIMEOUT_S) -> Tuple[bool, str]:
    """run_photo after desk.begin() said yes."""
    try:
        ok, message = take_photo(shim, photo_dir, timeout_s)
    finally:
        superseded = desk.end()
    if superseded:
        if ok:
            try:
                os.remove(message)
            except OSError:
                pass
        return False, CAMERA_BUSY
    return ok, message


def take_photo(shim: Any, photo_dir: str,
               timeout_s: float = PHOTO_TIMEOUT_S) -> Tuple[bool, str]:
    """kit_camera/photo's answer: (True, the still's path on the robot) or
    (False, "camera_busy" | "camera_unavailable: <why>"). The directory is
    made first: the shim (the real one too) only writes into it."""
    try:
        os.makedirs(photo_dir, exist_ok=True)
    except OSError as exc:
        return False, f"camera_unavailable: {photo_dir}: {exc}"
    try:
        data = shim.call("photo", _timeout_s=timeout_s, dir=photo_dir)
        return True, str(data["file"])
    except (CameraError, KeyError) as exc:
        if CAMERA_BUSY in str(exc):
            return False, CAMERA_BUSY
        return False, f"camera_unavailable: {exc}"


class FakeCamera:
    """What fake_camera_shim simulates: a camera that records to a card, warms
    up while recording and stops itself when too hot (the Gaziantep-summer
    risk in docs/kit-soketi.md) — and which never really records anything."""

    def __init__(self, overheat_after_s: float = 0.0, free_bytes: int = 400 * 10 ** 9,
                 bytes_per_s: int = 12_500_000, photo_s: float = 0.0) -> None:
        self.overheat_after_s = overheat_after_s     # 0 = never
        self.photo_s = photo_s                       # a still's capture + download time
        self.free_bytes = free_bytes
        self.bytes_per_s = bytes_per_s
        self.recording_since: Optional[float] = None
        self.clock_offset_ms = 0
        self.files: List[str] = []
        self.pending_events: List[str] = []
        self.connected = False
        self.photos = 0

    def handle(self, cmd: str, args: Dict[str, Any], now: float) -> Dict[str, Any]:
        self.tick(now)
        if cmd == "connect":
            self.connected = True
            return {"model": "fake X5", "serial": "FAKE0001", "firmware": "0.0"}
        if not self.connected:
            raise CameraError("not connected")
        if cmd == "status":
            return {"recording": self.recording_since is not None, "battery_pct": 100,
                    "on_adapter": True, "storage": "ok" if self.free_bytes > 0 else "full",
                    "free_bytes": self.free_bytes}
        if cmd == "start":
            if self.recording_since is not None:
                raise CameraError("already recording")
            self.recording_since = now
            return {}
        if cmd == "stop":
            if self.recording_since is None:
                raise CameraError("not recording")
            self.recording_since = None
            name = f"/DCIM/Camera01/VID_{len(self.files) + 1:03d}.insv"
            self.files.append(name)
            return {"files": [name]}
        if cmd == "sync_time":
            self.clock_offset_ms = int(args["utc_ms"]) - int(now * 1000)
            return {}
        if cmd == "media_time":
            return {"media_time": int(now * 1000) + self.clock_offset_ms}
        if cmd == "photo":
            if self.recording_since is not None:
                raise CameraError(CAMERA_BUSY)
            directory = str(args.get("dir") or ".")
            os.makedirs(directory, exist_ok=True)
            if self.photo_s:
                time.sleep(self.photo_s)             # like the real shim: nothing else meanwhile
            self.photos += 1
            path = os.path.join(directory, f"IMG_{self.photos:03d}.jpg")
            with open(path, "wb") as handle:
                handle.write(synthetic_equirect(seed=self.photos))
            return {"file": path}
        raise CameraError(f"unknown command {cmd!r}")

    def tick(self, now: float) -> None:
        last, self._last = getattr(self, "_last", None), now
        if self.recording_since is None:
            return
        if last is not None:
            self.free_bytes = max(0, self.free_bytes - int(self.bytes_per_s * (now - last)))
        if self.free_bytes == 0:
            self.recording_since = None
            self.pending_events += ["storage_full", "capture_stopped"]
        elif self.overheat_after_s and now - self.recording_since >= self.overheat_after_s:
            self.recording_since = None
            self.pending_events += ["temperature_high", "capture_stopped"]


def synthetic_equirect(width: int = 2048, seed: int = 1) -> bytes:
    """A synthetic equirectangular JPEG (width x width/2): sky above the
    horizon, a grass checker below, a few grey posts round the horizon — what
    the fake camera "photographs". With OpenCV absent: the small fallback."""
    try:
        import cv2
        import numpy as np
    except ImportError:
        return _FALLBACK_PANO_JPEG
    height = width // 2
    rows = np.arange(height)[:, None]
    cols = np.arange(width)[None, :]
    sky = rows < height // 2
    checker = ((rows // 32 + cols // 32 + seed) % 2 == 0)
    img = np.empty((height, width, 3), dtype=np.uint8)                       # BGR
    img[...] = np.where(sky[..., None], np.array([235, 205, 170], np.uint8),
                        np.where(checker[..., None], np.array([50, 125, 46], np.uint8),
                                 np.array([64, 150, 67], np.uint8)))
    for k in range(6):
        x = (k * width // 6 + seed * 97) % width
        top, bottom = height // 2 - height // 10, height // 2 + height // 40
        img[top:bottom, x:x + width // 120] = (128, 132, 135)
    ok, encoded = cv2.imencode(".jpg", img, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
    return encoded.tobytes() if ok else _FALLBACK_PANO_JPEG
