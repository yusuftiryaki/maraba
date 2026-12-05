"""orchadOS robot recording topics: the pure half (docs/kit-soketi.md, "Robot kaydı").

ROS-free. orchados_topics_node.py feeds it what the robot already publishes and
republishes the result under the names orchadOS's kit recorder records
(orchadOS docs/arayuzler.md, "Robot kaydı"):

    /joint_states  (bridge)        -> /maraba/wheel_state   wheel_names()
    /battery       (battery_monitor) -> /battery_state      verbatim
    /jam_monitor/state, /diagnostics, /bumper, feedback age -> /maraba/events

/cmd_vel and /imu/data_raw already match the contract and are not touched.

Nothing here is on the motor command path: the node only listens and publishes
on topics no maraba node subscribes to.
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from typing import List, Optional, Sequence, Tuple

# The contract's names (orchadOS field/msgdefs.py WHEEL_NAMES) and the bridge's.
WHEEL_NAMES = ("wheel_left", "wheel_right")
BRIDGE_WHEEL_NAMES = ("left_wheel_joint", "right_wheel_joint")

# hoverboard_bridge's diagnostic entry for the serial link (bridge_node._diag_tick).
BRIDGE_LINK_STATUS = "hoverboard_bridge: ESP32 link"

EVENT_TYPES = ("jam", "estop", "stop", "link_lost", "link_restored")


def wheel_state(names: Sequence[str], position: Sequence[float],
                velocity: Sequence[float]) -> Optional[Tuple[List[float], List[float]]]:
    """The bridge's JointState as the contract's (position, velocity), ordered
    WHEEL_NAMES; None if either wheel is missing.

    No unit or sign conversion: the bridge already publishes rad/s at the wheel,
    signed so that both are positive driving forward (invert_left/right in
    config/hoverboard_bridge.yaml, the same signs its /odom uses). `effort`
    stays empty: the hoverboard board reports no per-wheel current.
    """
    index = {name: i for i, name in enumerate(names)}
    out_pos, out_vel = [], []
    for name in BRIDGE_WHEEL_NAMES:
        i = index.get(name)
        if i is None or i >= len(velocity):
            return None
        out_vel.append(float(velocity[i]))
        out_pos.append(float(position[i]) if i < len(position) else math.nan)
    return out_pos, out_vel


def event_json(kind: str, state: Optional[str], reason: Optional[str] = None,
               **extra) -> str:
    """One /maraba/events message body."""
    if kind not in EVENT_TYPES:
        raise ValueError(f"unknown event type {kind!r}")
    if state not in ("start", "end", None):
        raise ValueError(f"unknown event state {state!r}")
    body = {"type": kind, "state": state, "reason": reason}
    body.update({k: v for k, v in extra.items() if v is not None})
    return json.dumps(body, sort_keys=False)


def parse_jam_state(data: str) -> Optional[Tuple[bool, Optional[str], str]]:
    """jam_monitor's ~/state JSON -> (jammed, kind, detail); None if unreadable."""
    try:
        body = json.loads(data)
    except (TypeError, ValueError):
        return None
    if not isinstance(body, dict) or not isinstance(body.get("jammed"), bool):
        return None
    kind = body.get("kind")
    return body["jammed"], (str(kind) if kind is not None else None), str(body.get("detail") or "")


def _bool(value: str) -> Optional[bool]:
    if value == "True":
        return True
    if value == "False":
        return False
    return None


def parse_link_status(name: str, values: dict) -> Optional[dict]:
    """The bridge's link diagnostic -> {"estop": bool|None, "watchdog_ok": bool|None};
    None for any other status, or one without values (no feedback yet)."""
    if name != BRIDGE_LINK_STATUS or not values:
        return None
    return {"estop": _bool(values.get("estop", "")),
            "watchdog_ok": _bool(values.get("watchdog_ok", ""))}


@dataclass
class _Edge:
    """A level whose changes become start/end events. Unknown until first seen;
    a level first seen True is a start (the robot came up in it)."""

    level: Optional[bool] = None

    def update(self, value: bool) -> Optional[str]:
        before, self.level = self.level, bool(value)
        if before is None:
            return "start" if self.level else None
        if before == self.level:
            return None
        return "start" if self.level else "end"


@dataclass
class EventTracker:
    """Level changes in, /maraba/events bodies out (each call returns a list).

    Semantics (orchadOS docs/arayuzler.md "Robot kaydı", maraba's side):
      jam    start/end   jam_monitor's verdict; reason = its kind, detail = its text
      estop  start/end   the ESP32's E-stop latch (bridge diagnostics, 1 Hz)
      stop   start/end   the stack holding the robot for safety without an
                         E-stop: reason "bumper" (forward vetoed by the ESP32)
      link_lost / link_restored (state null)
                         the Pi <-> ESP32 drive link: no feedback for
                         `link_timeout_s`, or the ESP32 saying our heartbeat is
                         stale (its watchdog stopped the motors). Reported only
                         once the link has been up; a robot whose ESP32 never
                         answers reports nothing (the bag simply has no wheels).
    """

    link_timeout_s: float = 0.5
    _jam: _Edge = field(default_factory=_Edge)
    _jam_kind: Optional[str] = None
    _estop: _Edge = field(default_factory=_Edge)
    _bump: _Edge = field(default_factory=_Edge)
    _last_feedback: Optional[float] = None
    _watchdog_ok: Optional[bool] = None
    _link_up: Optional[bool] = None          # None: never seen up
    _link_reason: Optional[str] = None

    def jam(self, jammed: bool, kind: Optional[str], detail: str = "") -> List[str]:
        edge = self._jam.update(jammed)
        if edge == "start":
            self._jam_kind = kind
            return [event_json("jam", "start", kind, detail=detail or None)]
        if edge == "end":
            kind, self._jam_kind = self._jam_kind, None
            return [event_json("jam", "end", kind)]
        return []

    def estop(self, latched: Optional[bool]) -> List[str]:
        if latched is None:
            return []
        edge = self._estop.update(latched)
        return [event_json("estop", edge, "esp32_latch")] if edge else []

    def bumper(self, pressed: bool) -> List[str]:
        edge = self._bump.update(pressed)
        return [event_json("stop", edge, "bumper")] if edge else []

    def feedback(self, now: float) -> None:
        """A frame from the ESP32 arrived (the bridge published /joint_states)."""
        self._last_feedback = now

    def watchdog(self, ok: Optional[bool]) -> None:
        if ok is not None:
            self._watchdog_ok = ok

    def tick(self, now: float) -> List[str]:
        """Re-evaluate the link; call periodically (and after feedback/watchdog)."""
        reason = None
        if self._last_feedback is None or now - self._last_feedback > self.link_timeout_s:
            reason = "esp32_feedback_timeout"
        elif self._watchdog_ok is False:
            reason = "esp32_watchdog"
        up = reason is None
        if self._link_up is None:
            if up:
                self._link_up = True
            return []
        if up == self._link_up:
            return []
        self._link_up = up
        if up:
            lost, self._link_reason = self._link_reason, None
            return [event_json("link_restored", None, lost)]
        self._link_reason = reason
        return [event_json("link_lost", None, reason)]
