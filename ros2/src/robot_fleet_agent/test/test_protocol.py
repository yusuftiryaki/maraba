"""orchados.robot/1: parsing, building and the state map, against the shared vectors. ROS-free."""

import hashlib
import json
import os
import sys

import pytest

from robot_fleet_agent import protocol
from robot_fleet_agent.protocol import (
    ACTIONS, MISSION_STATES, PROTOCOL_DIR, SCHEMA, ProtocolError, map_runner_state,
    parse_fetch, parse_instant_action, parse_order, state_message)

# robot_missions is ROS-free too, but a sibling package: import it from the
# source tree so this stays a no-ROS test (the `unit` stage strips PYTHONPATH).
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "robot_missions"))
from robot_missions.site import parse_site  # noqa: E402


def vector(kind, name):
    with open(os.path.join(PROTOCOL_DIR, "vectors", kind, name), encoding="utf-8") as handle:
        return json.load(handle)


def state_map():
    with open(os.path.join(PROTOCOL_DIR, "state-map.json"), encoding="utf-8") as handle:
        return json.load(handle)


def test_vectors_match_sha256sums():
    with open(os.path.join(PROTOCOL_DIR, "SHA256SUMS"), encoding="utf-8") as handle:
        lines = [line.split() for line in handle if line.strip()]
    assert len(lines) >= 16
    for digest, relative in lines:
        with open(os.path.join(PROTOCOL_DIR, relative), "rb") as data:
            assert hashlib.sha256(data.read()).hexdigest() == digest, relative


def test_constants():
    assert SCHEMA == "orchados.robot/1"
    assert ACTIONS == {"pause", "resume", "abort"}
    assert MISSION_STATES == {"received", "starting", "running", "paused", "charging",
                              "done", "failed", "aborted", "idle"}


def test_valid_order_vector_parses():
    order = parse_order(vector("valid", "order.json"))
    assert order.order_id == "22222222-2222-4222-8222-222222222222"
    assert order.order_update == 0
    assert order.mission["type"] == "coverage"
    assert order.site["type"] == "FeatureCollection"


def test_order_vector_site_passes_maraba_validation():
    site = parse_site(parse_order(vector("valid", "order.json")).site)
    assert len(site.areas) == 1
    assert len(site.circle_obstacles) == 6


def test_instant_action_vector_parses():
    action = parse_instant_action(vector("valid", "instant_action.pause.json"))
    assert (action.action, action.order_id) == ("pause", "22222222-2222-4222-8222-222222222222")
    assert action.action_id == "33333333-3333-4333-8333-333333333333"


@pytest.mark.parametrize("name,parser", [
    ("instant_action.unknown_action.json", parse_instant_action),
    ("order.wrong_schema.json", parse_order),
])
def test_invalid_vectors_rejected(name, parser):
    with pytest.raises(ProtocolError):
        parser(vector("invalid", name))


def test_order_missing_field_rejected():
    msg = vector("valid", "order.json")
    del msg["order_id"]
    with pytest.raises(ProtocolError):
        parse_order(msg)


def test_unknown_fields_are_ignored():
    msg = vector("valid", "order.json")
    msg["future_field"] = 1
    assert parse_order(msg).order_id


def test_parse_fetch():
    order_msg = vector("valid", "order.json")
    action_msg = vector("valid", "instant_action.pause.json")
    order, actions = parse_fetch({"order": order_msg, "commands": [action_msg]})
    assert order.order_id == order_msg["order_id"]
    assert [a.action for a in actions] == ["pause"]
    assert parse_fetch({"order": None, "commands": []}) == (None, [])
    with pytest.raises(ProtocolError):
        parse_fetch({"order": None, "commands": [vector("invalid", "instant_action.unknown_action.json")]})
    with pytest.raises(ProtocolError):
        parse_fetch([])


def test_state_message_matches_vector_shape():
    ref = vector("valid", "state.running.json")
    msg = state_message(
        ref["robot_id"], 42, ref["ts"], ref["order_id"], "running", ref["progress"], True,
        ref["position"], 90.5, ref["battery"], 0, [])
    assert set(msg) == set(ref)
    assert msg == ref


def test_state_message_rejects_unknown_state():
    with pytest.raises(ProtocolError):
        state_message("r", 1, "t", None, "flying", {}, False, None, None, None, 0, [])


def test_other_builders_match_vector_shape():
    ts, rid, oid = "2026-12-02T08:00:00Z", "11111111-1111-4111-8111-111111111111", \
        "22222222-2222-4222-8222-222222222222"
    ref = vector("valid", "order_ack.rejected.json")
    assert protocol.order_ack(rid, ts, oid, False, "robot_busy", 1.2, "0.1.0") == ref
    ref = vector("valid", "action_result.ok.json")
    assert protocol.action_result(rid, ts, ref["action_id"], True, "") == ref
    ref = vector("valid", "track_chunk.json")
    assert protocol.track_chunk(rid, ts, oid, 0, ref["points"]) == ref
    ref = vector("valid", "order_result.done.json")
    assert protocol.order_result(rid, ts, oid, "done", 0, "") == ref
    with pytest.raises(ProtocolError):
        protocol.order_result(rid, ts, oid, "exploded", 0, "")


@pytest.mark.parametrize("runner_state", ["PLANNING", "RUNNING", "WAITING_DOCK", "PAUSED",
                                          "DONE", "FAILED", "IDLE"])
def test_runner_state_map(runner_state):
    expected = state_map()[runner_state]
    assert map_runner_state(runner_state, False, False) == (expected, None)
    if runner_state != "IDLE":
        assert map_runner_state(runner_state, True, False) == (expected, None)


def test_idle_during_order_is_local_abort_unless_ours():
    aborted = state_map()["IDLE_during_order"]
    assert map_runner_state("IDLE", True, True) == (aborted, None)
    assert map_runner_state("IDLE", True, False) == (aborted, "local_abort")


def test_unknown_runner_state_rejected():
    with pytest.raises(ProtocolError):
        map_runner_state("EXPLODING", True, False)


def test_planner_reason_vectors_parse():
    evening = parse_instant_action(vector("valid", "instant_action.pause_evening.json"))
    assert (evening.action, evening.reason) == ("pause", protocol.PLANNER_EVENING)
    morning = parse_instant_action(vector("valid", "instant_action.resume_morning.json"))
    assert (morning.action, morning.reason) == ("resume", protocol.PLANNER_MORNING)
    # No reason (ops, an old server): None, applied as before.
    assert parse_instant_action(vector("valid", "instant_action.pause.json")).reason is None


def test_unknown_or_bad_reason_is_no_reason():
    msg = vector("valid", "instant_action.pause_evening.json")
    for value in ("some_new_reason", 3, None, "", ["planner_evening"]):
        msg["reason"] = value
        assert parse_instant_action(msg).reason is None


def test_charging_ack_with_ready_at_matches_vector():
    ref = vector("valid", "order_ack.rejected_charging.json")
    built = protocol.order_ack(ref["robot_id"], ref["ts"], ref["order_id"], False, "charging",
                               1.2, "0.2.0", ready_at=ref["ready_at"])
    assert built == ref
    # Without an estimate the field is not sent at all.
    plain = protocol.order_ack(ref["robot_id"], ref["ts"], ref["order_id"], False, "charging",
                               1.2, "0.2.0")
    assert "ready_at" not in plain


def test_undock_failed_result_matches_vector():
    ref = vector("valid", "action_result.undock_failed.json")
    assert protocol.action_result(ref["robot_id"], ref["ts"], ref["action_id"], False,
                                  "undock_failed") == ref


# --- camera (additive; docs/arayuzler.md "Kamera") ---------------------------

def test_camera_request_vectors():
    front = protocol.parse_camera_request(vector("valid", "camera_request.front.json"))
    assert (front.request_id, front.kind) == ("44444444-4444-4444-8444-444444444444", "front")
    assert protocol.parse_camera_request(vector("valid", "camera_request.pano360.json")).kind \
        == "pano360"
    with pytest.raises(ProtocolError):
        protocol.parse_camera_request(vector("invalid", "camera_request.unknown_kind.json"))
    fetched = vector("valid", "fetch.camera_requests.json")
    assert [protocol.parse_camera_request(m).kind for m in fetched["camera_requests"]] == ["front"]


def test_video_signal_vectors():
    for kind in ("offer", "answer", "ice", "bye"):
        signal = protocol.parse_video_signal(vector("valid", "video_signal.%s.json" % kind))
        assert signal.type == kind
        assert signal.video_session_id == "66666666-6666-4666-8666-666666666666"
    assert protocol.parse_video_signal(vector("valid", "video_signal.offer.json")).sdp \
        .startswith("v=0")
    assert protocol.parse_video_signal(vector("valid", "video_signal.ice.json")) \
        .candidate["sdpMLineIndex"] == 0
    assert protocol.parse_video_signal(vector("valid", "video_signal.bye.json")).reason \
        == "expired"
    for name in ("video_signal.unknown_type.json", "video_signal.answer_without_sdp.json"):
        with pytest.raises(ProtocolError):
            protocol.parse_video_signal(vector("invalid", name))


def _same_shape(built, ref):
    assert set(built) == set(ref)
    for key in ref:
        assert type(built[key]) is type(ref[key]) or ref[key] is None or built[key] is None, key


def test_state_camera_matches_vector_and_is_optional():
    ref = vector("valid", "state.camera.json")
    built = state_message(
        ref["robot_id"], ref["seq"], ref["ts"], ref["order_id"], ref["mission_state"],
        ref["progress"], ref["work"], ref["position"], ref["heading_deg"], ref["battery"],
        ref["skipped"], ref["errors"], camera=ref["camera"])
    assert built == ref
    without = state_message(
        ref["robot_id"], ref["seq"], ref["ts"], ref["order_id"], ref["mission_state"],
        ref["progress"], ref["work"], ref["position"], ref["heading_deg"], ref["battery"],
        ref["skipped"], ref["errors"])
    assert "camera" not in without


@pytest.mark.parametrize("name", ["snapshot.requested.json", "snapshot.self_paused.json",
                                  "snapshot.pano360.json"])
def test_snapshot_builder_matches_vectors(name):
    ref = vector("valid", name)
    built = protocol.snapshot_message(
        ref["robot_id"], ref["ts"], ref["snapshot_id"], ref["request_id"], ref["kind"],
        ref["reason"], ref["sha256"], ref["bytes"], ref["width"], ref["height"],
        ref["taken_at"], ref["order_id"], ref["position"], ref["heading_deg"])
    assert built == ref


def test_snapshot_builder_refuses_what_the_server_refuses():
    ref = vector("valid", "snapshot.requested.json")
    args = dict(robot_id=ref["robot_id"], now_iso=ref["ts"], snapshot_id=ref["snapshot_id"],
                request_id=ref["request_id"], kind="front", reason="requested",
                sha256=ref["sha256"], size=1000, width=1, height=1, taken_at=ref["taken_at"],
                order_id=None, position=None, heading_deg=None)
    protocol.snapshot_message(**args)
    for bad in (dict(kind="thermal"), dict(request_id=None),
                dict(reason="error"), dict(size=512 * 1024 + 1), dict(size=0)):
        with pytest.raises(ProtocolError):
            protocol.snapshot_message(**{**args, **bad})
    protocol.snapshot_message(**{**args, "kind": "pano360", "size": 4 * 1024 * 1024})


def test_camera_result_and_video_signal_builders_match_vectors():
    ref = vector("valid", "camera_result.busy.json")
    assert protocol.camera_result(ref["robot_id"], ref["ts"], ref["request_id"],
                                  ref["message"]) == ref
    answer = vector("valid", "video_signal.answer.json")
    assert protocol.video_signal(answer["robot_id"], answer["ts"], answer["video_session_id"],
                                 "answer", sdp=answer["sdp"]) == answer
    bye = vector("valid", "video_signal.bye.json")
    assert protocol.video_signal(bye["robot_id"], bye["ts"], bye["video_session_id"], "bye",
                                 reason="expired") == bye
    with pytest.raises(ProtocolError):
        protocol.video_signal(bye["robot_id"], bye["ts"], bye["video_session_id"], "offer")


# --- station network (additive; docs/arayuzler.md "İstasyon ağı") -------------

NETWORK_ORDERS = ["order.transit.json", "order.transit_no_dock.json",
                  "order.transit_from_area.json", "order.coverage_dock.json"]


@pytest.mark.parametrize("name", NETWORK_ORDERS)
def test_station_network_orders_parse_and_their_sites_pass_maraba(name):
    order = parse_order(vector("valid", name))
    site = parse_site(order.site)
    assert site.routes and site.stations
    # The server densifies routes to <= 5 m (docs/arayuzler.md).
    from robot_missions.site import distance_m
    for route in site.routes:
        steps = [distance_m(a, b) for a, b in zip(route.points, route.points[1:])]
        assert max(steps) <= 5.0 + 1e-6


def test_transit_vectors_read_as_expected():
    order = parse_order(vector("valid", "order.transit.json"))
    assert order.mission == {"type": "transit", "route": "E-7c000001",
                             "params": {"dock": True, "max_offset_m": 3.0}}
    assert order.dock == protocol.OrderDock("ST-5b000002", "E-7c000001")
    no_dock = parse_order(vector("valid", "order.transit_no_dock.json"))
    assert no_dock.dock is None and no_dock.mission["params"]["dock"] is False
    from_area = parse_order(vector("valid", "order.transit_from_area.json"))
    assert from_area.mission["area"] == "H-2026-900001"
    assert from_area.dock == protocol.OrderDock("ST-5a000001", "E-7c000003")
    work = parse_order(vector("valid", "order.coverage_dock.json"))
    assert work.mission["type"] == "coverage"
    assert work.dock == protocol.OrderDock("ST-5a000001", "E-7c000003")
    # No order.dock: today's behaviour (the robot's own dock_id).
    assert parse_order(vector("valid", "order.json")).dock is None


@pytest.mark.parametrize("name", ["order.transit_unknown_route.json",
                                  "order.dock_unknown_station.json"])
def test_station_network_invalid_vectors_rejected(name):
    with pytest.raises(ProtocolError):
        parse_order(vector("invalid", name))


def test_transit_order_rules():
    msg = vector("valid", "order.transit.json")
    del msg["dock"]                      # a docking transit needs order.dock
    with pytest.raises(ProtocolError):
        parse_order(msg)
    msg = vector("valid", "order.transit_from_area.json")
    msg["mission"]["area"] = "H-nope"    # the area, when given, is in the site
    with pytest.raises(ProtocolError):
        parse_order(msg)
    msg = vector("valid", "order.coverage_dock.json")
    msg["dock"]["route"] = "E-nope"      # order.dock's route is in the site
    with pytest.raises(ProtocolError):
        parse_order(msg)
    msg = vector("valid", "order.coverage_dock.json")
    msg["dock"] = "ST-5a000001"          # an object, not a name
    with pytest.raises(ProtocolError):
        parse_order(msg)


def test_state_dock_and_transit_match_vector_and_are_optional():
    ref = vector("valid", "state.docked_at.json")
    args = (ref["robot_id"], ref["seq"], ref["ts"], ref["order_id"], ref["mission_state"],
            ref["progress"], ref["work"], ref["position"], ref["heading_deg"], ref["battery"],
            ref["skipped"], ref["errors"])
    assert state_message(*args, dock="ST-5b000002", transit=True) == ref
    undocked = state_message(*args, dock=None, transit=True)
    assert undocked["dock"] is None and undocked["transit"] is True
    old = state_message(*args)
    assert "dock" not in old and "transit" not in old


def test_transit_codes_match_vectors():
    ref = vector("valid", "order_ack.transit_far.json")
    assert protocol.order_ack(ref["robot_id"], ref["ts"], ref["order_id"], False,
                              protocol.TRANSIT_FAR, 0.3, "0.3.0") == ref
    ref = vector("valid", "order_result.off_route.json")
    assert protocol.order_result(ref["robot_id"], ref["ts"], ref["order_id"], "failed", 3,
                                 protocol.OFF_ROUTE) == ref


@pytest.mark.parametrize("params", [{"dock": "yes"}, {"dock": 1}, {"max_offset_m": 0.3},
                                    {"max_offset_m": 60}, {"max_offset_m": "3"},
                                    {"max_offset_m": True}])
def test_transit_params_follow_the_runners_rules(params):
    msg = vector("valid", "order.transit_no_dock.json")
    msg["mission"]["params"] = params
    with pytest.raises(ProtocolError):
        parse_order(msg)


def test_transit_bounds_and_a_null_area_are_accepted():
    msg = vector("valid", "order.transit_no_dock.json")
    for offset in (0.5, 50, 3):
        msg["mission"]["params"] = {"dock": False, "max_offset_m": offset}
        parse_order(msg)
    msg["mission"]["area"] = None        # null = no area (orchadOS agrees)
    assert parse_order(msg).mission["area"] is None
