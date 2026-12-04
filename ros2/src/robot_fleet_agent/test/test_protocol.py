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
