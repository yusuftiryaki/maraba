"""The front camera's latest frame, with the time it arrived. ROS-free.

The node's image callback only stores the message and its arrival time here
(no conversion); the photo worker and the live view read it from their own
threads:

  * latest(now): the frame, or None when it is older than FRONT_MAX_AGE_S —
    an old frame is not what the robot sees now. The live view sends black
    frames for None; a photo is refused camera_unavailable.
  * The frame's time is the snapshot's `taken_at` (when the image arrived,
    the robot's clock: a sim or driver header stamp is not wall time).

state.camera's `front` follows the same arrival times but drops only after a
longer outage (camera_policy.FRONT_OUTAGE_S), so a short gap does not make
the screen's buttons flicker.

⚠️ The raw image topic is heavy (every message is deserialised in Python),
so the node subscribes only while wanted(now) says so:
  * a lease: a live session (its offer, then every frame it takes) or a
    photo (the request, then the worker waiting for a fresh frame);
  * otherwise a slow probe for state.camera: every PROBE_EVERY_S, subscribed
    until the first frame comes or PROBE_WINDOW_S passes.
"""

from __future__ import annotations

import threading
import time
from typing import Any, Callable, Dict, Optional, Tuple

from robot_fleet_agent.camera_policy import FRONT_MAX_AGE_S

# A probe every PROBE_EVERY_S, PROBE_WINDOW_S long: well inside
# camera_policy.FRONT_OUTAGE_S, so one missed probe does not drop `front`.
PROBE_EVERY_S = 5.0
PROBE_WINDOW_S = 3.0
LEASE_S = 3.0
# A photo waits this long for a fresh frame (the subscription may only just
# have been made) before it is camera_unavailable.
PHOTO_WAIT_S = 3.0


class FrontFrames:
    def __init__(self, max_age_s: float = FRONT_MAX_AGE_S,
                 probe_every_s: float = PROBE_EVERY_S,
                 probe_window_s: float = PROBE_WINDOW_S):
        self.max_age_s = max_age_s
        self.probe_every_s = probe_every_s
        self.probe_window_s = probe_window_s
        self._cond = threading.Condition()
        self._image: Any = None
        self._at: Optional[float] = None
        self._leases: Dict[str, float] = {}
        self._next_probe = float("-inf")
        self._probe: Optional[Tuple[float, float]] = None   # (started, until)

    def put(self, image: Any, at: float) -> None:
        with self._cond:
            self._image, self._at = image, at
            self._cond.notify_all()

    @property
    def last_at(self) -> Optional[float]:
        return self._at

    def latest(self, now: float) -> Optional[Tuple[Any, float]]:
        """(frame, arrival time) if the frame is fresh at `now`, else None."""
        with self._cond:
            image, at = self._image, self._at
        if image is None or at is None or now - at > self.max_age_s:
            return None
        return image, at

    def wait_fresh(self, clock: Callable[[], float] = time.time,
                   timeout_s: float = PHOTO_WAIT_S) -> Optional[Tuple[Any, float]]:
        """The fresh frame, waiting up to timeout_s for one (the photo
        worker's thread); the photo lease is held meanwhile."""
        deadline = time.monotonic() + timeout_s
        while True:
            now = clock()
            self.want("photo", now)
            got = self.latest(now)
            left = deadline - time.monotonic()
            if got is not None or left <= 0:
                return got
            with self._cond:
                self._cond.wait(min(left, 0.25))

    # --- when to subscribe ------------------------------------------------------

    def want(self, reason: str, now: float, for_s: float = LEASE_S) -> None:
        """Frames are wanted for `reason` until now + for_s (any thread)."""
        with self._cond:
            self._leases[reason] = max(self._leases.get(reason, now), now + for_s)

    def wanted(self, now: float) -> bool:
        """Subscribe now? (the node's camera timer)."""
        with self._cond:
            if any(until > now for until in self._leases.values()):
                return True
            if self._probe is not None:
                started, until = self._probe
                if (self._at is not None and self._at >= started) or now >= until:
                    self._probe = None
                    self._next_probe = now + self.probe_every_s
                    return False
                return True
            if now >= self._next_probe:
                self._probe = (now, now + self.probe_window_s)
                return True
            return False

    def rgb(self, now: float) -> Any:
        """The fresh frame as an RGB HxWx3 uint8 array (the live view), or None."""
        got = self.latest(now)
        return None if got is None else rgb_of(got[0])


_CHANNELS = {"rgb8": 3, "bgr8": 3, "rgba8": 4, "bgra8": 4, "mono8": 1}


def rgb_of(image: Any) -> Any:
    """A sensor_msgs/Image (or anything with its fields) as an RGB array; None
    for an encoding this does not know or a short buffer."""
    import numpy as np

    encoding = str(image.encoding).lower()
    channels = _CHANNELS.get(encoding)
    if channels is None:
        return None
    raw = np.frombuffer(bytes(image.data), dtype=np.uint8)
    if raw.size < image.step * image.height:
        return None
    rows = raw[: image.step * image.height].reshape(image.height, image.step)
    pixels = rows[:, : image.width * channels].reshape(image.height, image.width, channels)
    if channels == 1:
        return np.repeat(pixels, 3, axis=2)
    if encoding.startswith("bgr"):
        return pixels[:, :, 2::-1]
    return pixels[:, :, :3]
