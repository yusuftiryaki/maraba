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
"""

from __future__ import annotations

import threading
from typing import Any, Optional, Tuple

from robot_fleet_agent.camera_policy import FRONT_MAX_AGE_S


class FrontFrames:
    def __init__(self, max_age_s: float = FRONT_MAX_AGE_S):
        self.max_age_s = max_age_s
        self._cond = threading.Condition()
        self._image: Any = None
        self._at: Optional[float] = None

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
