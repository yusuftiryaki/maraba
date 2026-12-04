"""The fleet agent's camera decisions. ROS-free, no I/O — the agent_policy pattern.

orchadOS docs/arayuzler.md "Robot görev protokolü" › "Kamera"; spec
2026-12-04-filo-haritasi-design.md §5. Three things:

  * state.camera — what the robot can do NOW: `front` while a frame of the
    front camera came within FRONT_OUTAGE_S, `pano360` while the kit's
    360° camera is connected, `live` when `front` holds and the WebRTC
    library (aiortc) is installed.
  * camera_request — once per request_id: a kind the robot cannot do now is
    answered `camera_unavailable`; a second capture of a kind already in
    flight `too_soon` (the server allows one request per robot per 10 s; a
    360° photo takes longer). Otherwise the worker captures it.
    `camera_busy` comes from the kit camera itself (recording).
  * Automatic photos — from the states the agent sends: a change into
    `paused` that no pause of ours explains (an applied pause command — ops',
    the planner's evening pause — within PAUSE_COMMAND_WINDOW_S) is the robot
    pausing itself (obstacle, stuck): `self_paused`; a new code in `errors`,
    or a change into `failed`: `error`. At most one per reason per
    AUTO_MIN_INTERVAL_S, and only with a front camera.

⚠️ Nothing here touches the mission: the decisions only say what to capture.
The worker captures in its own thread; the mission loop never waits for it.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Dict, List, Optional, Set

# A frame older than this is not the robot's view now: the live view shows
# black, a photo is refused camera_unavailable (front_frames.py).
FRONT_MAX_AGE_S = 2.0
# state.camera's front (and live) drop only after this long without a frame:
# a short gap is black frames, not buttons that come and go.
FRONT_OUTAGE_S = 12.0
AUTO_MIN_INTERVAL_S = 120.0
PAUSE_COMMAND_WINDOW_S = 60.0
_KEEP_REQUESTS = 200

SELF_PAUSED = "self_paused"
ERROR = "error"
REQUESTED = "requested"

CAMERA_UNAVAILABLE = "camera_unavailable"
CAMERA_BUSY = "camera_busy"
TOO_SOON = "too_soon"
UPLOAD_FAILED = "upload_failed"


@dataclass(frozen=True)
class Capture:
    """Take a photo: request_id None for an automatic one."""
    kind: str
    reason: str
    request_id: Optional[str]


@dataclass(frozen=True)
class Refuse:
    """Answer the request with camera_result ok=false, message."""
    request_id: str
    message: str


class CameraPolicy:
    def __init__(self, auto_min_interval_s: float = AUTO_MIN_INTERVAL_S,
                 pause_window_s: float = PAUSE_COMMAND_WINDOW_S,
                 front_outage_s: float = FRONT_OUTAGE_S):
        self.auto_min_interval_s = auto_min_interval_s
        self.pause_window_s = pause_window_s
        self.front_outage_s = front_outage_s
        self._front_at: Optional[float] = None
        self._pano_connected = False
        self._video_library = False
        self._seen: List[str] = []
        self._in_flight: Set[str] = set()
        self._last_auto: Dict[str, float] = {}
        self._last_state: Optional[str] = None
        self._seen_state = False
        self._last_order: Optional[str] = None
        self._last_errors: Set[str] = set()
        self._pause_at: Optional[float] = None

    # --- what the robot has ---------------------------------------------------

    def front_frame(self, now: float) -> None:
        self._front_at = now

    def pano_connected(self, connected: bool) -> None:
        self._pano_connected = bool(connected)

    def video_library(self, available: bool) -> None:
        self._video_library = bool(available)

    def caps(self, now: float) -> Dict[str, bool]:
        front = self._front_at is not None and now - self._front_at <= self.front_outage_s
        return {"front": front, "live": front and self._video_library,
                "pano360": self._pano_connected}

    # --- requests -------------------------------------------------------------

    def request(self, request_id: str, kind: str, now: float) -> List[Any]:
        if request_id in self._seen:
            return []
        self._seen.append(request_id)
        del self._seen[:-_KEEP_REQUESTS]
        if not self.caps(now).get(kind):
            return [Refuse(request_id, CAMERA_UNAVAILABLE)]
        if kind in self._in_flight:
            return [Refuse(request_id, TOO_SOON)]
        self._in_flight.add(kind)
        return [Capture(kind, REQUESTED, request_id)]

    def finished(self, kind: str) -> None:
        """The worker is done with a capture of `kind` (ok or not)."""
        self._in_flight.discard(kind)

    # --- automatic photos -----------------------------------------------------

    def pause_applied(self, now: float) -> None:
        """A pause command of ours (ops' or the planner's) went to the runner."""
        self._pause_at = now

    def state(self, message: Dict[str, Any], now: float) -> List[Any]:
        """Every state the agent sends (live or persisted)."""
        mission_state = message.get("mission_state")
        order_id = message.get("order_id")
        errors = {e for e in (message.get("errors") or []) if isinstance(e, str)}
        reasons: List[str] = []
        # The first state since the agent started is only where we stand: a
        # `paused`, `failed` or error code it shows was there before (seen,
        # and photographed if at all, by the agent that ran then).
        seen = self._seen_state
        changed = mission_state != self._last_state or order_id != self._last_order
        if seen and changed and mission_state == "paused":
            ours = self._pause_at is not None and now - self._pause_at <= self.pause_window_s
            if not ours:
                reasons.append(SELF_PAUSED)
        if seen and ((errors - self._last_errors) or (changed and mission_state == "failed")):
            reasons.append(ERROR)
        self._last_state, self._last_order, self._last_errors = mission_state, order_id, errors
        self._seen_state = True
        out: List[Any] = []
        if not self.caps(now)["front"]:
            return out
        for reason in reasons:
            last = self._last_auto.get(reason)
            if last is not None and now - last < self.auto_min_interval_s:
                continue
            if "front" in self._in_flight:
                continue
            self._last_auto[reason] = now
            self._in_flight.add("front")
            out.append(Capture("front", reason, None))
        return out
