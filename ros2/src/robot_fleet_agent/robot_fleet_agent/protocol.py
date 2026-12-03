"""orchados.robot/1: the messages between orchadOS and the robot. ROS-free.

Parsing (centre -> robot) validates and raises ProtocolError; unknown fields
are ignored, unknown actions and mission states are rejected. Building
(robot -> centre) returns plain dicts shaped like the shared vectors in
protocol/v1/. The contract lives in orchadOS docs/arayuzler.md ("Robot görev
protokolü"); the vectors are copied from there unchanged.
"""

from __future__ import annotations

import os
from dataclasses import dataclass
from typing import Any, Dict, List, Optional, Sequence, Tuple

SCHEMA = "orchados.robot/1"

MISSION_STATES = frozenset({
    "received", "starting", "running", "paused", "charging",
    "done", "failed", "aborted", "idle"})
ACTIONS = frozenset({"pause", "resume", "abort"})
OUTCOMES = frozenset({"done", "failed", "aborted"})
# instant_action's optional `reason` (additive): the fleet planner's evening
# pause (go home and charge, do not resume) and morning resume (undock first).
# Any other value, or none, is no reason: the command applies as before.
PLANNER_EVENING = "planner_evening"
PLANNER_MORNING = "planner_morning"
REASONS = frozenset({PLANNER_EVENING, PLANNER_MORNING})

# Source tree: <pkg>/protocol/v1; installed: share/robot_fleet_agent/protocol/v1
# (setup.py data_files). Prefer whichever exists.
_HERE = os.path.dirname(os.path.abspath(__file__))
_CANDIDATES = (
    os.path.join(_HERE, "..", "protocol", "v1"),
    os.path.join(_HERE, "..", "..", "..", "..", "share", "robot_fleet_agent", "protocol", "v1"),
)
PROTOCOL_DIR = next(
    (os.path.normpath(p) for p in _CANDIDATES if os.path.isdir(p)),
    os.path.normpath(_CANDIDATES[0]))

# maraba runner_policy.State name -> protocol mission_state (state-map.json).
_STATE_MAP = {
    "PLANNING": "starting",
    "RUNNING": "running",
    "WAITING_DOCK": "charging",
    "PAUSED": "paused",
    "DONE": "done",
    "FAILED": "failed",
    "IDLE": "idle",
}
_ABORTED = "aborted"


class ProtocolError(ValueError):
    """A message that is not valid orchados.robot/1."""


@dataclass(frozen=True)
class Order:
    order_id: str
    order_update: int
    site: Dict[str, Any]
    mission: Dict[str, Any]


@dataclass(frozen=True)
class InstantAction:
    action_id: str
    order_id: str
    action: str
    reason: Optional[str] = None      # PLANNER_EVENING, PLANNER_MORNING or None


def _require(msg: Any, name: str, kind: type, what: str) -> Any:
    if not isinstance(msg, dict):
        raise ProtocolError("%s: not an object" % what)
    value = msg.get(name)
    if isinstance(value, bool) and kind is int:
        value = None
    if not isinstance(value, kind) or (kind is str and not value):
        raise ProtocolError("%s: %r missing or not %s" % (what, name, kind.__name__))
    return value


def _check_schema(msg: Any, what: str) -> None:
    if not isinstance(msg, dict):
        raise ProtocolError("%s: not an object" % what)
    if msg.get("schema") != SCHEMA:
        raise ProtocolError("%s: schema %r, expected %r" % (what, msg.get("schema"), SCHEMA))


def parse_order(msg: Dict[str, Any]) -> Order:
    _check_schema(msg, "order")
    order_update = _require(msg, "order_update", int, "order")
    if order_update < 0:
        raise ProtocolError("order: order_update negative")
    return Order(
        order_id=_require(msg, "order_id", str, "order"),
        order_update=order_update,
        site=_require(msg, "site", dict, "order"),
        mission=_require(msg, "mission", dict, "order"))


def parse_instant_action(msg: Dict[str, Any]) -> InstantAction:
    _check_schema(msg, "instant_action")
    action = _require(msg, "action", str, "instant_action")
    if action not in ACTIONS:
        raise ProtocolError("instant_action: unknown action %r" % action)
    reason = msg.get("reason")
    return InstantAction(
        action_id=_require(msg, "action_id", str, "instant_action"),
        order_id=_require(msg, "order_id", str, "instant_action"),
        action=action,
        reason=reason if isinstance(reason, str) and reason in REASONS else None)


def parse_fetch(result: Dict[str, Any]) -> Tuple[Optional[Order], List[InstantAction]]:
    """robot_fetch_order's {"order": message | null, "commands": [messages]}."""
    if not isinstance(result, dict):
        raise ProtocolError("fetch: not an object")
    raw_order = result.get("order")
    commands = result.get("commands") or []
    if not isinstance(commands, list):
        raise ProtocolError("fetch: commands not a list")
    order = None if raw_order is None else parse_order(raw_order)
    return order, [parse_instant_action(c) for c in commands]


def _base(robot_id: str, now_iso: str) -> Dict[str, Any]:
    return {"schema": SCHEMA, "robot_id": robot_id, "ts": now_iso}


def state_message(
        robot_id: str, seq: int, now_iso: str, order_id: Optional[str], mission_state: str,
        progress: Dict[str, Any], work: bool, position: Optional[Dict[str, Any]],
        heading_deg: Optional[float], battery: Optional[Dict[str, Any]], skipped: int,
        errors: Sequence[str]) -> Dict[str, Any]:
    if mission_state not in MISSION_STATES:
        raise ProtocolError("state: unknown mission_state %r" % (mission_state,))
    msg = _base(robot_id, now_iso)
    msg.update({
        "order_id": order_id, "seq": seq, "mission_state": mission_state,
        "progress": progress, "work": work, "position": position,
        "heading_deg": heading_deg, "battery": battery, "skipped": skipped,
        "errors": list(errors)})
    return msg


def order_ack(
        robot_id: str, now_iso: str, order_id: str, accepted: bool, reason: Optional[str],
        work_width_m: float, agent_version: str,
        ready_at: Optional[str] = None) -> Dict[str, Any]:
    """ready_at: a `charging` refusal's estimate of when the robot can work
    (ISO 8601, UTC); left out when there is none."""
    msg = _base(robot_id, now_iso)
    msg.update({
        "order_id": order_id, "accepted": accepted, "reason": reason,
        "work_width_m": work_width_m, "agent_version": agent_version})
    if ready_at is not None:
        msg["ready_at"] = ready_at
    return msg


def action_result(
        robot_id: str, now_iso: str, action_id: str, ok: bool, message: str) -> Dict[str, Any]:
    msg = _base(robot_id, now_iso)
    msg.update({"action_id": action_id, "ok": ok, "message": message})
    return msg


def track_chunk(
        robot_id: str, now_iso: str, order_id: str, chunk_seq: int,
        points: Sequence[Sequence[Any]]) -> Dict[str, Any]:
    """points: [t, lat, lon, work] rows, about one per second."""
    msg = _base(robot_id, now_iso)
    msg.update({"order_id": order_id, "chunk_seq": chunk_seq, "points": [list(p) for p in points]})
    return msg


def order_result(
        robot_id: str, now_iso: str, order_id: str, outcome: str, last_chunk_seq: int,
        message: str) -> Dict[str, Any]:
    if outcome not in OUTCOMES:
        raise ProtocolError("order_result: unknown outcome %r" % (outcome,))
    msg = _base(robot_id, now_iso)
    msg.update({
        "order_id": order_id, "outcome": outcome,
        "last_chunk_seq": last_chunk_seq, "message": message})
    return msg


def map_runner_state(
        runner_state: str, order_active: bool, aborted_by_us: bool) -> Tuple[str, Optional[str]]:
    """maraba runner state -> (protocol mission_state, reason).

    IDLE while an order is active only comes from the runner's ~/abort: ours
    (we sent the abort) is plain `aborted`; otherwise it was the Pi's local UI
    and the reason is `local_abort`.
    """
    if runner_state not in _STATE_MAP:
        raise ProtocolError("unknown runner state %r" % (runner_state,))
    if runner_state == "IDLE" and order_active:
        return _ABORTED, None if aborted_by_us else "local_abort"
    return _STATE_MAP[runner_state], None
