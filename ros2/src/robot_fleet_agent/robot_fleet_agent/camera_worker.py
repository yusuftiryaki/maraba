"""The fleet agent's photos: capture, upload, report — in a thread of its own. ROS-free.

    CameraPolicy ──Capture──▶ CameraWorker (thread fleet-camera, one job at a time)
        capture(kind) ──▶ JPEG within the cap (re-encoded smaller if needed: the
          front at lower qualities, the 360° scaled to 4096x2048 first)
        upload robot-snapshots/<snapshot_prefix><sha256>.jpg (the robot's own
          account; an object already there counts as uploaded), 3 tries
        snapshot message ──▶ outbox (robot_report_snapshot, retried like any)
    a requested photo that fails ──▶ camera_result ok=false (outbox)

⚠️ The mission loop never waits for this: the node only queues jobs, and the
queue is bounded (a full queue refuses the request too_soon). Capturing,
encoding and uploading block only this thread. The images go to orchadOS's
private bucket only — never to an LLM.

The capture functions are the node's: `front()` gives the latest front
camera frame as JPEG bytes (with a quality to try), `pano()` asks the kit
camera for a 360° photo. Both return the JPEG with the time its image was
taken (the snapshot's `taken_at`: the capture, not the upload), and raise
CaptureError with a protocol code (camera_unavailable, camera_busy).
"""

from __future__ import annotations

import hashlib
import logging
import queue
import threading
import time
import uuid
from dataclasses import dataclass
from datetime import datetime, timezone
from typing import Any, Callable, Dict, Optional, Tuple, Union

from robot_fleet_agent.camera_policy import (
    CAMERA_UNAVAILABLE, TOO_SOON, UPLOAD_FAILED, Capture)
from robot_fleet_agent.protocol import SNAPSHOT_MAX_BYTES, camera_result, snapshot_message

_LOG = logging.getLogger(__name__)

# Front camera JPEG qualities, best first, until the photo fits 512 KB.
FRONT_QUALITIES = (80, 65, 50, 35)
# A 360° still over 4 MB (a real camera's are 5-25 MB, up to 72 MP) is made
# smaller the same way: at most PANO_MAX_SIZE, then these qualities.
PANO_MAX_SIZE = (4096, 2048)
PANO_QUALITIES = (85, 75, 65, 50, 35)
UPLOAD_TRIES = 3
UPLOAD_BACKOFF_S = 1.0
QUEUE_SIZE = 4


# What a capture function returns: the JPEG, or (JPEG, when it was taken, epoch s).
Shot = Union[bytes, Tuple[bytes, float]]


class CaptureError(Exception):
    """A photo that could not be taken; `code` is the protocol's."""

    def __init__(self, code: str, detail: str = ""):
        super().__init__(detail or code)
        self.code = code


@dataclass(frozen=True)
class Job:
    capture: Capture
    order_id: Optional[str]
    position: Optional[Dict[str, Any]]
    heading_deg: Optional[float]


def _iso(now: float) -> str:
    stamp = datetime.fromtimestamp(now, tz=timezone.utc).isoformat(timespec="milliseconds")
    return stamp.replace("+00:00", "Z")


def jpeg_size(data: bytes) -> Optional[Tuple[int, int]]:
    """(width, height) from a JPEG's SOF marker, without decoding; None if not a JPEG."""
    if len(data) < 4 or data[0] != 0xFF or data[1] != 0xD8:
        return None
    i = 2
    while i + 9 < len(data):
        if data[i] != 0xFF:
            return None
        marker = data[i + 1]
        if marker in (0xD8, 0x01) or 0xD0 <= marker <= 0xD7:
            i += 2
            continue
        length = (data[i + 2] << 8) | data[i + 3]
        if 0xC0 <= marker <= 0xCF and marker not in (0xC4, 0xC8, 0xCC):
            height = (data[i + 5] << 8) | data[i + 6]
            width = (data[i + 7] << 8) | data[i + 8]
            return (width, height) if width and height else None
        i += 2 + length
    return None


def fit_pano(data: bytes, cap: int) -> Optional[bytes]:
    """A 360° JPEG over `cap` scaled down to PANO_MAX_SIZE (keeping its 2:1)
    and re-encoded at PANO_QUALITIES until it fits; None if it never does,
    it is not a JPEG, or OpenCV is not installed."""
    size = jpeg_size(data)
    if size is None:
        return None
    try:
        import cv2
        import numpy as np
    except ImportError:
        return None
    width, height = size
    max_w, max_h = PANO_MAX_SIZE
    # libjpeg scales by 1/2, 1/4, 1/8 while decoding: a 72 MP still need not
    # be held at full size on the Pi.
    flags = {8: cv2.IMREAD_REDUCED_COLOR_8, 4: cv2.IMREAD_REDUCED_COLOR_4,
             2: cv2.IMREAD_REDUCED_COLOR_2, 1: cv2.IMREAD_COLOR}
    target_w = min(width, max_w)
    reduce = next(r for r in (8, 4, 2, 1) if width // r >= target_w)
    image = cv2.imdecode(np.frombuffer(data, dtype=np.uint8), flags[reduce])
    if image is None:
        return None
    h, w = image.shape[:2]
    scale = min(1.0, max_w / w, max_h / h)
    if scale < 1.0:
        image = cv2.resize(image, (max(1, round(w * scale)), max(1, round(h * scale))),
                           interpolation=cv2.INTER_AREA)
    for quality in PANO_QUALITIES:
        ok, encoded = cv2.imencode(".jpg", image, [int(cv2.IMWRITE_JPEG_QUALITY), quality])
        if ok and len(encoded) <= cap:
            return encoded.tobytes()
    return None


class CameraWorker:
    def __init__(self, robot_id: str, transport: Any,
                 post: Callable[[str, Dict[str, Any]], None],
                 front: Callable[[int], Shot], pano: Callable[[], Shot],
                 prefix: Callable[[], Optional[str]],
                 finished: Callable[[str], None],
                 clock: Callable[[], float] = time.time,
                 sleep: Callable[[float], None] = time.sleep):
        self._robot_id = robot_id
        self._transport = transport
        self._post = post
        self._front = front
        self._pano = pano
        self._prefix = prefix
        self._finished = finished
        self._clock = clock
        self._sleep = sleep
        self._jobs: "queue.Queue[Optional[Job]]" = queue.Queue(maxsize=QUEUE_SIZE)
        self._thread = threading.Thread(target=self._run, name="fleet-camera", daemon=True)

    def start(self) -> None:
        self._thread.start()

    def stop(self, timeout: float = 5.0) -> None:
        try:
            self._jobs.put(None, timeout=timeout)
        except queue.Full:
            pass
        if self._thread.is_alive():
            self._thread.join(timeout)

    def submit(self, job: Job) -> bool:
        """Never blocks. False (and the request answered too_soon) when full."""
        try:
            self._jobs.put_nowait(job)
            return True
        except queue.Full:
            self._finished(job.capture.kind)
            if job.capture.request_id is not None:
                self._fail(job.capture.request_id, TOO_SOON)
            return False

    # --- the thread -----------------------------------------------------------

    def _run(self) -> None:
        while True:
            job = self._jobs.get()
            if job is None:
                return
            try:
                self.run_job(job)
            except Exception:  # noqa: BLE001 — the worker outlives any job
                _LOG.exception("camera job failed")
                if job.capture.request_id is not None:
                    self._fail(job.capture.request_id, UPLOAD_FAILED)
            finally:
                self._finished(job.capture.kind)

    def run_job(self, job: Job) -> Optional[Dict[str, Any]]:
        """One photo, start to end; the snapshot message posted, or None."""
        c = job.capture
        try:
            data, taken_at = self._capture(c.kind)
        except CaptureError as err:
            _LOG.warning("camera: %s photo not taken (%s)", c.kind, err)
            if c.request_id is not None:
                self._fail(c.request_id, err.code)
            return None
        size = jpeg_size(data)
        prefix = self._prefix()
        if size is None or prefix is None:
            _LOG.error("camera: %s", "not a JPEG" if size is None else "no snapshot_prefix yet")
            if c.request_id is not None:
                self._fail(c.request_id, CAMERA_UNAVAILABLE if size is None else UPLOAD_FAILED)
            return None
        sha = hashlib.sha256(data).hexdigest()
        if not self._upload(prefix + sha + ".jpg", data):
            if c.request_id is not None:
                self._fail(c.request_id, UPLOAD_FAILED)
            return None
        message = snapshot_message(
            self._robot_id, _iso(self._clock()), str(uuid.uuid4()), c.request_id, c.kind,
            c.reason, sha, len(data), size[0], size[1], _iso(taken_at), job.order_id,
            job.position, job.heading_deg)
        self._post("snapshot", message)
        return message

    def _shot(self, take: Callable[[], Shot]) -> Tuple[bytes, float]:
        """(JPEG, capture time). A capture function that knows when its image
        was taken returns (bytes, epoch s); bare bytes were taken just now."""
        before = self._clock()
        result = take()
        if isinstance(result, tuple):
            return bytes(result[0]), float(result[1])
        return bytes(result), before

    def _capture(self, kind: str) -> Tuple[bytes, float]:
        cap = SNAPSHOT_MAX_BYTES[kind]
        if kind == "pano360":
            data, taken_at = self._shot(self._pano)
            if len(data) > cap:
                smaller = fit_pano(data, cap)
                if smaller is None:
                    raise CaptureError(CAMERA_UNAVAILABLE,
                                       f"360° photo of {len(data)} bytes does not fit 4 MB")
                _LOG.info("camera: 360° photo %d -> %d bytes", len(data), len(smaller))
                data = smaller
            return data, taken_at
        for quality in FRONT_QUALITIES:
            data, taken_at = self._shot(lambda: self._front(quality))
            if len(data) <= cap:
                return data, taken_at
        raise CaptureError(CAMERA_UNAVAILABLE, "front photo over 512 KB at every quality")

    def _upload(self, path: str, data: bytes) -> bool:
        delay = UPLOAD_BACKOFF_S
        for attempt in range(1, UPLOAD_TRIES + 1):
            try:
                self._transport.upload_snapshot(path, data)
                return True
            except Exception as err:  # noqa: BLE001 — TransportError and the like
                _LOG.warning("camera upload %d/%d failed: %s", attempt, UPLOAD_TRIES, err)
                if attempt < UPLOAD_TRIES:
                    self._sleep(delay)
                    delay *= 2
        return False

    def _fail(self, request_id: str, code: str) -> None:
        self._post("camera_result", camera_result(self._robot_id, _iso(self._clock()),
                                                  request_id, code))
