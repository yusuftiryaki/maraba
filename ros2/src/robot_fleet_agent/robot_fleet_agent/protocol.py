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
# Camera (additive, docs/arayuzler.md "Kamera").
CAMERA_KINDS = frozenset({"front", "pano360"})
SNAPSHOT_REASONS = frozenset({"requested", "self_paused", "error"})
CAMERA_FAILURES = frozenset({"camera_unavailable", "camera_busy", "too_soon", "upload_failed"})
VIDEO_SIGNAL_TYPES = frozenset({"offer", "answer", "ice", "bye"})
# Byte caps by kind (robot_report_snapshot checks them too).
SNAPSHOT_MAX_BYTES = {"front": 512 * 1024, "pano360": 4 * 1024 * 1024}
# Station network (additive, docs/arayuzler.md "İstasyon ağı"): the transit
# mission, order.dock, state.dock / state.transit and their codes.
TRANSIT = "transit"
TRANSIT_FAR = "transit_far"
OFF_ROUTE = "off_route"
DOCK_FAILED = "dock_failed"
# What this agent runs; any other mission.type is refused unsupported_mission
# before anything is touched (an older agent said start_refused).
SUPPORTED_MISSIONS = frozenset({"coverage", "orchard_grid", "patrol", "route", "goto", TRANSIT})
UNSUPPORTED_MISSION = "unsupported_mission"
# transit params.max_offset_m bounds (maraba mission.py; orchadOS protocol.ts).
TRANSIT_MAX_OFFSET_M = (0.5, 50.0)
_UNSET = object()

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
class OrderDock:
    """order.dock: the station the robot charges at during this order and the
    route to it (from the parcel's entry); both name features of the site."""
    station: str
    route: str


@dataclass(frozen=True)
class Order:
    order_id: str
    order_update: int
    site: Dict[str, Any]
    mission: Dict[str, Any]
    dock: Optional[OrderDock] = None


@dataclass(frozen=True)
class InstantAction:
    action_id: str
    order_id: str
    action: str
    reason: Optional[str] = None      # PLANNER_EVENING, PLANNER_MORNING or None


@dataclass(frozen=True)
class CameraRequest:
    request_id: str
    kind: str                         # CAMERA_KINDS


@dataclass(frozen=True)
class VideoSignal:
    video_session_id: str
    type: str                         # VIDEO_SIGNAL_TYPES
    sdp: Optional[str] = None         # offer, answer
    candidate: Optional[Dict[str, Any]] = None   # ice: candidate, sdpMid, sdpMLineIndex
    reason: Optional[str] = None      # bye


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


def _site_names(site: Dict[str, Any]) -> Dict[str, set]:
    """kind -> the names of the site's features of that kind. Only the names:
    the geometry is maraba's site reader's (robot_missions.site), at install."""
    names: Dict[str, set] = {}
    features = site.get("features")
    if not isinstance(features, list):
        raise ProtocolError("order: site has no features list")
    for feature in features:
        props = feature.get("properties") if isinstance(feature, dict) else None
        if isinstance(props, dict) and isinstance(props.get("name"), str):
            names.setdefault(props.get("kind"), set()).add(props["name"])
    return names


def parse_order(msg: Dict[str, Any]) -> Order:
    """An order. ProtocolError when it is malformed — and when its mission or
    order.dock names an area, route or station its site does not have (the
    agent then refuses it invalid_order, like any order it cannot read)."""
    _check_schema(msg, "order")
    order_update = _require(msg, "order_update", int, "order")
    if order_update < 0:
        raise ProtocolError("order: order_update negative")
    site = _require(msg, "site", dict, "order")
    mission = _require(msg, "mission", dict, "order")
    names = _site_names(site)
    dock = None
    raw_dock = msg.get("dock")
    if raw_dock is not None:
        station = _require(raw_dock, "station", str, "order.dock")
        route = _require(raw_dock, "route", str, "order.dock")
        if station not in names.get("station", ()):
            raise ProtocolError("order.dock: the site has no station %r" % station)
        if route not in names.get("route", ()):
            raise ProtocolError("order.dock: the site has no route %r" % route)
        dock = OrderDock(station, route)
    if mission.get("type") == TRANSIT:
        route = _require(mission, "route", str, "order transit mission")
        if route not in names.get("route", ()):
            raise ProtocolError("order: transit route %r is not in the site" % route)
        area = mission.get("area")
        if area is not None and area not in names.get("area", ()):
            raise ProtocolError("order: transit area %r is not in the site" % (area,))
        params = mission.get("params") or {}
        if not isinstance(params, dict):
            raise ProtocolError("order: transit params not an object")
        # The same rules as orchadOS's parseMission and maraba's parse_mission
        # (an order the runner would refuse is invalid here, not start_refused).
        if "dock" in params and not isinstance(params["dock"], bool):
            raise ProtocolError("order: transit params.dock must be true or false")
        offset = params.get("max_offset_m")
        if offset is not None and (isinstance(offset, bool)
                                   or not isinstance(offset, (int, float))
                                   or not TRANSIT_MAX_OFFSET_M[0] <= offset
                                   <= TRANSIT_MAX_OFFSET_M[1]):
            raise ProtocolError("order: transit params.max_offset_m must be 0.5-50 m")
        if params.get("dock") is True and dock is None:
            raise ProtocolError("order: a transit that docks needs order.dock")
    return Order(
        order_id=_require(msg, "order_id", str, "order"),
        order_update=order_update,
        site=site,
        mission=mission,
        dock=dock)


# orchadOS's mission params that are the ROBOT's, not the mission's: maraba's
# parse_mission refuses an unknown parameter on purpose, so they are dropped
# before mission_runner sees the mission. work_width_m is the machine's cut
# (RobotSpec.cut_width); the robot reports its own in order_ack.work_width_m.
CENTER_ONLY_PARAMS = frozenset({"work_width_m"})


def runner_mission(mission: Dict[str, Any]) -> Dict[str, Any]:
    """orchadOS's mission as mission_runner/start takes it (a copy)."""
    out = dict(mission)
    params = mission.get("params")
    if isinstance(params, dict):
        out["params"] = {k: v for k, v in params.items() if k not in CENTER_ONLY_PARAMS}
    return out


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


def parse_camera_request(msg: Dict[str, Any]) -> CameraRequest:
    _check_schema(msg, "camera_request")
    kind = _require(msg, "kind", str, "camera_request")
    if kind not in CAMERA_KINDS:
        raise ProtocolError("camera_request: unknown kind %r" % kind)
    return CameraRequest(request_id=_require(msg, "request_id", str, "camera_request"), kind=kind)


def parse_video_signal(msg: Dict[str, Any]) -> VideoSignal:
    _check_schema(msg, "video_signal")
    session = _require(msg, "video_session_id", str, "video_signal")
    kind = _require(msg, "type", str, "video_signal")
    if kind not in VIDEO_SIGNAL_TYPES:
        raise ProtocolError("video_signal: unknown type %r" % kind)
    if kind in ("offer", "answer"):
        return VideoSignal(session, kind, sdp=_require(msg, "sdp", str, "video_signal"))
    if kind == "ice":
        candidate = _require(msg, "candidate", dict, "video_signal")
        _require(candidate, "candidate", str, "video_signal candidate")
        return VideoSignal(session, kind, candidate=candidate)
    reason = msg.get("reason")
    return VideoSignal(session, kind, reason=reason if isinstance(reason, str) else None)


def _base(robot_id: str, now_iso: str) -> Dict[str, Any]:
    return {"schema": SCHEMA, "robot_id": robot_id, "ts": now_iso}


def state_message(
        robot_id: str, seq: int, now_iso: str, order_id: Optional[str], mission_state: str,
        progress: Dict[str, Any], work: bool, position: Optional[Dict[str, Any]],
        heading_deg: Optional[float], battery: Optional[Dict[str, Any]], skipped: int,
        errors: Sequence[str], camera: Optional[Dict[str, bool]] = None,
        dock: Any = _UNSET, transit: bool = False) -> Dict[str, Any]:
    """camera: {"front", "live", "pano360"} (additive); left out when None.
    dock: the station docked at ("ST-…") or None (sent as null); left out when
    not given. transit: state.transit = true (left out when False)."""
    if mission_state not in MISSION_STATES:
        raise ProtocolError("state: unknown mission_state %r" % (mission_state,))
    msg = _base(robot_id, now_iso)
    msg.update({
        "order_id": order_id, "seq": seq, "mission_state": mission_state,
        "progress": progress, "work": work, "position": position,
        "heading_deg": heading_deg, "battery": battery, "skipped": skipped,
        "errors": list(errors)})
    if camera is not None:
        msg["camera"] = {k: bool(camera.get(k)) for k in ("front", "live", "pano360")}
    if dock is not _UNSET:
        msg["dock"] = dock
    if transit:
        msg["transit"] = True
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


def snapshot_message(
        robot_id: str, now_iso: str, snapshot_id: str, request_id: Optional[str], kind: str,
        reason: str, sha256: str, size: int, width: int, height: int, taken_at: str,
        order_id: Optional[str], position: Optional[Dict[str, Any]],
        heading_deg: Optional[float]) -> Dict[str, Any]:
    """An uploaded photo's record (robot_report_snapshot)."""
    if kind not in CAMERA_KINDS:
        raise ProtocolError("snapshot: unknown kind %r" % (kind,))
    if reason not in SNAPSHOT_REASONS or (reason == "requested") != (request_id is not None):
        raise ProtocolError("snapshot: reason %r with request_id %r" % (reason, request_id))
    if not 0 < size <= SNAPSHOT_MAX_BYTES[kind]:
        raise ProtocolError("snapshot: %d bytes, at most %d" % (size, SNAPSHOT_MAX_BYTES[kind]))
    msg = _base(robot_id, now_iso)
    msg.update({
        "snapshot_id": snapshot_id, "request_id": request_id, "kind": kind, "reason": reason,
        "sha256": sha256, "bytes": size, "width": width, "height": height,
        "taken_at": taken_at, "order_id": order_id, "position": position,
        "heading_deg": heading_deg})
    return msg


def camera_result(robot_id: str, now_iso: str, request_id: str, message: str) -> Dict[str, Any]:
    """A failed camera_request (only failures are reported)."""
    msg = _base(robot_id, now_iso)
    msg.update({"request_id": request_id, "ok": False, "message": message})
    return msg


def video_signal(robot_id: str, now_iso: str, session_id: str, kind: str,
                 sdp: Optional[str] = None, reason: Optional[str] = None) -> Dict[str, Any]:
    """The robot's side: an answer (sdp) or a bye (reason)."""
    if kind not in ("answer", "bye"):
        raise ProtocolError("video_signal: the robot sends answer or bye, not %r" % (kind,))
    msg = _base(robot_id, now_iso)
    msg.update({"video_session_id": session_id, "type": kind})
    if kind == "answer":
        msg["sdp"] = sdp or ""
    elif reason is not None:
        msg["reason"] = reason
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
