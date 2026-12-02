"""The fleet agent's decisions, event by event. ROS-free, time is a float."""

import json

import pytest

from robot_fleet_agent.agent_policy import (
    AgentPolicy, CallRunner, FetchNow, InstallSite, Persist, ReloadSite, RestoreSite,
    SendAck, SendActionResult, SendChunk, SendResult, SendState, StartMission)
from robot_fleet_agent.protocol import InstantAction, Order

T0 = 1_796_000_000.0
SITE = {"type": "FeatureCollection", "features": []}
MISSION = {"type": "coverage", "area": "H-2026-000001", "params": {}}
ORDER = Order(order_id="order-1", order_update=0, site=SITE, mission=MISSION)


def status(state, work=False, index=0, total=10, lap=0, reason="", skipped=()):
    msg = {"state": state, "reason": reason, "mission": MISSION if state != "IDLE" else None,
           "index": index, "total": total, "lap": lap, "repeat": 1,
           "skipped": list(skipped), "supervisor": "NORMAL"}
    if state != "IDLE":
        msg["work"] = work
    return msg


def of(actions, kind):
    return [a for a in actions if isinstance(a, kind)]


def kinds(actions):
    return [type(a).__name__ for a in actions]


def ready(supervisor="NORMAL", runner="IDLE", **kwargs):
    """A policy that has heard the runner and the supervisor."""
    policy = AgentPolicy("robot-1", 0.3, "0.1.0", **kwargs)
    policy.supervisor(supervisor, T0)
    policy.runner_status(status(runner), T0)
    return policy


def accepted(policy=None, order=ORDER, now=T0):
    """Drive an order through install, reload, map and start; return the ack actions."""
    policy = policy or ready()
    assert of(policy.order(order, now), InstallSite)
    assert policy.site_installed(True, "", now) == [ReloadSite()]
    assert policy.reload_result(True, "", now) == []
    assert of(policy.map_ready(now), StartMission)
    return policy, policy.start_result(True, "planning", now)


def running(now=T0, **kwargs):
    """An accepted order whose runner reports RUNNING (cutting)."""
    policy, _ = accepted(ready(**kwargs), now=now)
    policy.runner_status(status("PLANNING"), now)
    policy.runner_status(status("RUNNING", work=True), now)
    return policy


# --- taking an order ------------------------------------------------------------

def test_order_while_runner_busy_is_rejected():
    policy = ready(runner="RUNNING")
    actions = policy.order(ORDER, T0)
    (ack,) = actions
    assert isinstance(ack, SendAck)
    assert ack.message["order_id"] == "order-1"
    assert ack.message["accepted"] is False and ack.message["reason"] == "busy"
    assert not of(actions, InstallSite)


def test_order_while_supervisor_returning_is_rejected():
    policy = ready(supervisor="RETURNING")
    (ack,) = policy.order(ORDER, T0)
    assert ack.message["accepted"] is False and ack.message["reason"] == "busy"


def test_order_while_another_order_is_set_up_is_rejected():
    policy = ready()
    policy.order(ORDER, T0)
    other = Order("order-2", 0, SITE, MISSION)
    (ack,) = policy.order(other, T0)
    assert ack.message["order_id"] == "order-2" and ack.message["reason"] == "busy"


@pytest.mark.parametrize("runner", ["DONE", "FAILED"])
def test_order_after_a_finished_mission_is_taken(runner):
    # The runner stays DONE/FAILED until the next start; that is not busy.
    policy = ready(runner=runner)
    assert of(policy.order(ORDER, T0), InstallSite)


def test_order_waits_until_runner_and_supervisor_are_heard():
    policy = AgentPolicy("robot-1", 0.3, "0.1.0")
    assert policy.order(ORDER, T0) == []
    assert policy.supervisor("DOCKED_IDLE", T0) == []
    actions = policy.runner_status(status("IDLE"), T0)
    assert of(actions, InstallSite) == [InstallSite("order-1", SITE)]


def test_order_happy_path_installs_reloads_starts_then_acks():
    policy = ready()
    actions = policy.order(ORDER, T0)
    assert kinds(actions) == ["SendState", "InstallSite", "Persist"]
    state = actions[0]
    assert state.persist and state.message["mission_state"] == "received"
    assert state.message["order_id"] == "order-1"
    assert actions[1] == InstallSite("order-1", SITE)

    assert policy.site_installed(True, "", T0) == [ReloadSite()]
    assert policy.reload_result(True, "", T0) == []
    (start,) = policy.map_ready(T0 + 2)
    assert isinstance(start, StartMission) and json.loads(start.mission_json) == MISSION

    actions = policy.start_result(True, "planning", T0 + 2)
    (ack,) = of(actions, SendAck)
    assert ack.message["accepted"] is True and ack.message["reason"] is None
    assert ack.message["work_width_m"] == 0.3 and ack.message["agent_version"] == "0.1.0"
    assert ack.message["robot_id"] == "robot-1" and ack.message["schema"] == "orchados.robot/1"
    assert Persist() in actions
    assert not of(actions, RestoreSite)


def test_map_ready_before_reload_is_ignored():
    policy = ready()
    policy.order(ORDER, T0)
    assert policy.map_ready(T0) == []
    policy.site_installed(True, "", T0)
    assert policy.map_ready(T0) == []


def rejected_with(actions, reason):
    assert kinds(actions) == ["RestoreSite", "ReloadSite", "SendAck", "Persist"]
    ack = actions[2]
    assert ack.message["accepted"] is False and ack.message["reason"] == reason


def test_invalid_site_restores_and_rejects():
    policy = ready()
    policy.order(ORDER, T0)
    rejected_with(policy.site_installed(False, "site: no area", T0), "site_invalid")


def test_reload_refused_restores_and_rejects():
    policy = ready()
    policy.order(ORDER, T0)
    policy.site_installed(True, "", T0)
    rejected_with(policy.reload_result(False, "busy docking", T0), "reload_failed")
    # The reload that puts the old site back answers too: nothing more happens.
    assert policy.reload_result(True, "", T0) == []


def test_map_timeout_restores_and_rejects():
    policy = ready()
    policy.order(ORDER, T0)
    policy.site_installed(True, "", T0)
    policy.reload_result(True, "", T0)
    assert not of(policy.tick(T0 + 29), SendAck)
    actions = policy.tick(T0 + 31)
    (ack,) = of(actions, SendAck)
    assert ack.message["reason"] == "map_timeout"
    assert kinds(actions)[:3] == ["RestoreSite", "ReloadSite", "SendAck"]
    assert kinds(actions)[-1] == "Persist"
    assert policy.map_ready(T0 + 32) == []


def test_start_refused_restores_and_rejects():
    policy = ready()
    policy.order(ORDER, T0)
    policy.site_installed(True, "", T0)
    policy.reload_result(True, "", T0)
    policy.map_ready(T0)
    rejected_with(policy.start_result(False, "battery_supervisor is RETURNING", T0),
                  "start_refused")


def test_a_rejected_order_frees_the_robot():
    policy = ready()
    policy.order(ORDER, T0)
    policy.site_installed(False, "bad", T0)
    assert of(policy.order(Order("order-2", 0, SITE, MISSION), T0), InstallSite)


def test_duplicate_order_is_ignored():
    policy = ready()
    policy.order(ORDER, T0)
    assert policy.order(ORDER, T0 + 1) == []
    policy.site_installed(True, "", T0)
    assert policy.order(ORDER, T0 + 2) == []
    # ...also after it was rejected (a refetch must not ack twice).
    policy = ready(runner="RUNNING")
    policy.order(ORDER, T0)
    assert policy.order(ORDER, T0 + 1) == []


# --- instant actions ------------------------------------------------------------

@pytest.mark.parametrize("action", ["pause", "resume", "abort"])
def test_instant_actions_map_to_runner_calls(action):
    policy = running()
    actions = policy.instant_action(InstantAction("act-1", "order-1", action), T0 + 5)
    assert of(actions, CallRunner) == [CallRunner(action, "act-1")]
    actions = policy.runner_call_result("act-1", True, action + "d", T0 + 5)
    (result,) = of(actions, SendActionResult)
    assert result.message["action_id"] == "act-1"
    assert result.message["ok"] is True and result.message["message"] == action + "d"


def test_duplicate_action_id_is_applied_once():
    policy = running()
    pause = InstantAction("act-1", "order-1", "pause")
    assert of(policy.instant_action(pause, T0), CallRunner)
    assert policy.instant_action(pause, T0) == []           # in flight
    policy.runner_call_result("act-1", True, "paused", T0)
    assert policy.instant_action(pause, T0) == []           # handled
    assert not of(policy.fetch_result(None, [pause], T0), CallRunner)
    assert policy.runner_call_result("act-1", True, "paused", T0) == []


def test_unknown_order_action_reports_failure():
    policy = running()
    stale = InstantAction("act-9", "order-0", "abort")
    assert policy.instant_action(stale, T0) == [FetchNow()]
    assert policy.instant_action(stale, T0) == []           # parked, no second fetch
    actions = policy.fetch_result(None, [], T0 + 1)
    assert not of(actions, CallRunner)
    (result,) = of(actions, SendActionResult)
    assert result.message["action_id"] == "act-9"
    assert result.message["ok"] is False and result.message["message"] == "not_current_order"
    assert policy.instant_action(stale, T0 + 2) == []       # answered: handled


def test_action_for_an_order_the_fetch_brings_is_applied_after_the_ack():
    policy = ready()
    pause = InstantAction("act-1", "order-1", "pause")
    assert policy.instant_action(pause, T0) == [FetchNow()]
    actions = policy.fetch_result(ORDER, [], T0 + 1)
    assert of(actions, InstallSite) and not of(actions, SendActionResult)
    assert not of(actions, CallRunner)                      # not started yet: held
    policy.site_installed(True, "", T0 + 1)
    policy.reload_result(True, "", T0 + 1)
    policy.map_ready(T0 + 1)
    actions = policy.start_result(True, "planning", T0 + 1)
    assert kinds(actions).index("SendAck") < kinds(actions).index("CallRunner")
    assert of(actions, CallRunner) == [CallRunner("pause", "act-1")]


def test_actions_held_for_a_rejected_order_are_answered():
    policy = ready()
    policy.order(ORDER, T0)
    assert policy.instant_action(InstantAction("act-1", "order-1", "abort"), T0) == []
    actions = policy.site_installed(False, "bad", T0)
    (result,) = of(actions, SendActionResult)
    assert result.message["ok"] is False and result.message["message"] == "not_current_order"


def test_commands_in_a_fetch_are_routed_without_another_fetch():
    policy = running()
    fetched = [InstantAction("a", "order-1", "pause"), InstantAction("b", "order-0", "resume")]
    actions = policy.fetch_result(ORDER, fetched, T0)
    assert of(actions, CallRunner) == [CallRunner("pause", "a")]
    (result,) = of(actions, SendActionResult)
    assert result.message["action_id"] == "b" and result.message["message"] == "not_current_order"
    assert not of(actions, FetchNow)


def test_action_parked_during_a_fetch_waits_for_the_next_one():
    # The fetch in flight may have started before its order existed.
    policy = ready()
    first = InstantAction("act-1", "order-0", "pause")
    second = InstantAction("act-2", "order-1", "pause")
    assert policy.instant_action(first, T0) == [FetchNow()]
    assert policy.instant_action(second, T0) == []
    actions = policy.fetch_result(None, [], T0 + 1)
    assert [r.message["action_id"] for r in of(actions, SendActionResult)] == ["act-1"]
    assert FetchNow() in actions
    actions = policy.fetch_result(ORDER, [second], T0 + 2)
    assert of(actions, InstallSite) and not of(actions, SendActionResult)


def test_fetch_result_with_a_new_order_while_idle_takes_it():
    policy = ready()
    assert kinds(policy.fetch_result(ORDER, [], T0)) == ["SendState", "InstallSite", "Persist"]
    assert policy.fetch_result(ORDER, [], T0 + 15) == []


# --- the end of an order --------------------------------------------------------

def test_done_sends_last_chunk_then_result_then_restores():
    policy = running()
    policy.position(37.06, 37.38, "rtk_fixed", 0.02, 90.0, T0 + 1)
    policy.position(37.0601, 37.38, "rtk_fixed", 0.02, 90.0, T0 + 2)
    actions = policy.runner_status(status("DONE"), T0 + 3)
    names = kinds(actions)
    assert names == ["SendState", "SendChunk", "SendResult", "RestoreSite", "ReloadSite",
                     "Persist"]
    assert actions[0].persist and actions[0].message["mission_state"] == "done"
    assert actions[0].message["order_id"] == "order-1"
    chunk, result = actions[1].message, actions[2].message
    assert chunk["chunk_seq"] == 0 and len(chunk["points"]) == 2
    assert result["outcome"] == "done" and result["last_chunk_seq"] == 0
    assert result["message"] == ""
    # Afterwards: no order, the state carries no order_id.
    (state,) = of(policy.tick(T0 + 4), SendState)
    assert state.message["order_id"] is None


def test_done_without_track_reports_minus_one():
    policy = running()
    actions = policy.runner_status(status("DONE"), T0 + 3)
    assert not of(actions, SendChunk)
    assert of(actions, SendResult)[0].message["last_chunk_seq"] == -1


def test_failed_reports_the_runner_reason():
    policy = running()
    actions = policy.runner_status(status("FAILED", reason="planning failed"), T0 + 3)
    (result,) = of(actions, SendResult)
    assert result.message["outcome"] == "failed" and result.message["message"] == "planning failed"


def test_local_abort_reports_aborted_local_abort():
    policy = running()
    actions = policy.runner_status(status("IDLE"), T0 + 3)
    assert of(actions, SendState)[0].message["mission_state"] == "aborted"
    (result,) = of(actions, SendResult)
    assert result.message["outcome"] == "aborted" and result.message["message"] == "local_abort"
    assert of(actions, RestoreSite) and of(actions, ReloadSite)


def test_our_abort_reports_aborted_without_reason():
    policy = running()
    policy.instant_action(InstantAction("act-1", "order-1", "abort"), T0 + 1)
    actions = policy.runner_status(status("IDLE"), T0 + 2)
    (result,) = of(actions, SendResult)
    assert result.message["outcome"] == "aborted" and not result.message["message"]
    (answer,) = of(policy.runner_call_result("act-1", True, "aborted", T0 + 2), SendActionResult)
    assert answer.message["ok"] is True


def test_failed_abort_call_does_not_hide_a_later_local_abort():
    policy = running()
    policy.instant_action(InstantAction("act-1", "order-1", "abort"), T0 + 1)
    policy.runner_call_result("act-1", False, "nothing to abort", T0 + 1)
    (result,) = of(policy.runner_status(status("IDLE"), T0 + 2), SendResult)
    assert result.message["message"] == "local_abort"


def test_stale_idle_or_done_after_start_is_not_the_end():
    # A status published before the start can arrive after its answer.
    policy, _ = accepted()
    assert not of(policy.runner_status(status("IDLE"), T0 + 1), SendResult)
    assert not of(policy.runner_status(status("DONE"), T0 + 1), SendResult)
    policy.runner_status(status("PLANNING"), T0 + 2)
    assert of(policy.runner_status(status("DONE"), T0 + 3), SendResult)


def test_local_pause_and_resume_are_only_states():
    policy = running()
    actions = policy.runner_status(status("PAUSED"), T0 + 1)
    assert kinds(actions) == ["SendState", "Persist"]
    assert actions[0].message["mission_state"] == "paused"
    actions = policy.runner_status(status("RUNNING"), T0 + 2)
    assert actions[0].message["mission_state"] == "running"


# --- track ----------------------------------------------------------------------

def test_track_points_only_while_running_and_work_flag():
    policy = ready()
    policy.position(37.0, 37.0, "rtk_fixed", 0.02, 0.0, T0)    # no order: no track
    policy, _ = accepted(policy)
    policy.runner_status(status("PLANNING"), T0)
    policy.position(37.0, 37.0, "rtk_fixed", 0.02, 0.0, T0 + 1)     # planning: work false
    policy.runner_status(status("RUNNING", work=True), T0 + 1)
    policy.position(37.1, 37.0, "rtk_fixed", 0.02, 0.0, T0 + 2)     # cutting
    policy.position(37.1, 37.0, "rtk_fixed", 0.02, 0.0, T0 + 2.5)   # within a second: dropped
    policy.position(37.2, 37.0, "none", None, None, T0 + 3)         # no fix: dropped
    policy.runner_status(status("RUNNING", work=False), T0 + 3)
    policy.position(37.3, 37.0, "gps", 3.0, 0.0, T0 + 4)             # transit
    policy.runner_status(status("PAUSED", work=True), T0 + 4)
    policy.position(37.4, 37.0, "gps", 3.0, 0.0, T0 + 5)             # paused: work false
    actions = policy.runner_status(status("DONE"), T0 + 6)
    (chunk,) = of(actions, SendChunk)
    assert chunk.message["points"] == [
        [T0 + 1, 37.0, 37.0, False], [T0 + 2, 37.1, 37.0, True],
        [T0 + 4, 37.3, 37.0, False], [T0 + 5, 37.4, 37.0, False]]
    assert chunk.message["order_id"] == "order-1"


def test_chunk_after_60_points_or_60_seconds():
    policy = running()
    chunks = []
    for i in range(60):
        chunks += of(policy.position(37.0, 37.0, "rtk_fixed", 0.02, 0.0, T0 + i), SendChunk)
    (chunk,) = chunks
    assert chunk.message["chunk_seq"] == 0 and len(chunk.message["points"]) == 60

    # Sparse fixes: the 60 seconds close the chunk on a tick.
    t = T0 + 100
    for i in range(3):
        assert not of(policy.position(37.0, 37.0, "gps", 3.0, 0.0, t + 10 * i), SendChunk)
    assert not of(policy.tick(t + 59), SendChunk)
    actions = policy.tick(t + 60)
    (chunk,) = of(actions, SendChunk)
    assert chunk.message["chunk_seq"] == 1 and len(chunk.message["points"]) == 3
    assert Persist() in actions                       # chunk_seq survives a restart
    assert not of(policy.tick(t + 200), SendChunk)    # empty: nothing to send


# --- state ----------------------------------------------------------------------

def test_state_persisted_on_change_and_every_30_s_live_every_tick():
    policy = AgentPolicy("robot-1", 0.3, "0.1.0")
    policy.supervisor("NORMAL", T0)
    assert policy.tick(T0) == []                      # runner not heard: nothing to say
    (first,) = of(policy.runner_status(status("IDLE"), T0), SendState)
    assert first.persist and first.message["mission_state"] == "idle"
    assert first.message["order_id"] is None
    assert policy.tick(T0 + 1) == []                  # idle: no live state
    (beat,) = of(policy.tick(T0 + 30), SendState)
    assert beat.persist

    policy, _ = accepted(policy, now=T0 + 31)
    actions = policy.runner_status(status("RUNNING", work=True, index=3, total=9, lap=1),
                                   T0 + 31)
    (change,) = of(actions, SendState)
    assert change.persist and change.message["mission_state"] == "running"
    assert change.message["progress"] == {"index": 3, "total": 9, "lap": 1}
    assert change.message["work"] is True

    for t in range(32, 61):
        (live,) = of(policy.tick(T0 + t), SendState)
        assert not live.persist
    (beat,) = of(policy.tick(T0 + 61), SendState)
    assert beat.persist
    assert not policy.runner_status(status("RUNNING", work=True, index=4), T0 + 62)


def test_state_message_carries_position_battery_and_skips():
    policy = running()
    policy.supervisor("NORMAL", T0)
    policy.position(37.06, 37.38, "rtk_float", 0.05, 181.0, T0 + 1)
    policy.runner_status(status("RUNNING", skipped=[2, 5]), T0 + 1)
    (state,) = of(policy.tick(T0 + 1), SendState)
    msg = state.message
    assert msg["position"] == {"lat": 37.06, "lon": 37.38, "fix": "rtk_float", "sigma_m": 0.05}
    assert msg["heading_deg"] == 181.0
    assert msg["battery"] == {"supervisor": "NORMAL"}
    assert msg["skipped"] == 2 and msg["errors"] == []
    assert msg["ts"].endswith("Z")
    # An old fix is no position.
    (state,) = of(policy.tick(T0 + 30), SendState)
    assert state.message["position"] is None


def test_seq_strictly_increases():
    policy = running()
    seqs = [a.message["seq"] for t in range(5) for a in of(policy.tick(T0 + t), SendState)]
    assert seqs == sorted(set(seqs)) and len(seqs) == 5


# --- restart --------------------------------------------------------------------

def test_snapshot_is_plain_json():
    policy = running()
    policy.instant_action(InstantAction("act-1", "order-1", "pause"), T0)
    snapshot = json.loads(json.dumps(policy.snapshot()))
    assert snapshot["order"]["order_id"] == "order-1"


def test_seq_monotonic_across_restore():
    policy = running()
    seqs = [a.message["seq"] for t in range(3) for a in of(policy.tick(T0 + t), SendState)]
    snapshot = policy.snapshot()
    # Live states after the snapshot are not on disk; the next one must still be newer.
    seqs += [a.message["seq"] for t in range(3, 40) for a in of(policy.tick(T0 + t), SendState)]
    fresh = AgentPolicy("robot-1", 0.3, "0.1.0")
    fresh.restore(json.loads(json.dumps(snapshot)))
    fresh.supervisor("NORMAL", T0 + 50)
    states = of(fresh.runner_status(status("PAUSED"), T0 + 50), SendState)
    assert states and states[0].message["seq"] > max(seqs)


def test_restart_with_paused_runner_never_resumes():
    policy = running()
    for i in range(3):
        policy.position(37.0, 37.0, "rtk_fixed", 0.02, 0.0, T0 + i)
    policy.tick(T0 + 61)                              # a chunk went out
    snapshot = json.loads(json.dumps(policy.snapshot()))

    fresh = AgentPolicy("robot-1", 0.3, "0.1.0")
    assert fresh.restore(snapshot) == []
    actions = fresh.supervisor("DOCKED_IDLE", T0 + 100)
    actions += fresh.runner_status(status("PAUSED"), T0 + 100)
    for t in range(100, 200):
        actions += fresh.tick(T0 + t)
    assert not of(actions, CallRunner)
    (state,) = [a for a in actions if isinstance(a, SendState) and a.persist][:1]
    assert state.message["mission_state"] == "paused"
    assert state.message["order_id"] == "order-1"
    # The same order fetched again is not taken twice; an operator's resume works.
    assert fresh.order(ORDER, T0 + 200) == []
    assert of(fresh.instant_action(InstantAction("r", "order-1", "resume"), T0 + 200),
              CallRunner) == [CallRunner("resume", "r")]
    # chunk_seq carries on.
    fresh.runner_status(status("RUNNING"), T0 + 201)
    fresh.position(37.0, 37.0, "rtk_fixed", 0.02, 0.0, T0 + 202)
    (chunk,) = of(fresh.runner_status(status("DONE"), T0 + 203), SendChunk)
    assert chunk.message["chunk_seq"] == 1


def test_restore_answers_actions_left_in_flight_and_never_reapplies_them():
    policy = running()
    pause = InstantAction("act-1", "order-1", "pause")
    policy.instant_action(pause, T0)
    snapshot = json.loads(json.dumps(policy.snapshot()))
    fresh = AgentPolicy("robot-1", 0.3, "0.1.0")
    actions = fresh.restore(snapshot)
    (answer,) = of(actions, SendActionResult)
    assert answer.message["action_id"] == "act-1" and answer.message["ok"] is False
    fresh.supervisor("NORMAL", T0)
    fresh.runner_status(status("PAUSED"), T0)
    assert fresh.instant_action(pause, T0 + 1) == []


def test_restore_mid_setup_puts_the_site_back_and_rejects():
    policy = ready()
    policy.order(ORDER, T0)
    policy.site_installed(True, "", T0)
    snapshot = json.loads(json.dumps(policy.snapshot()))
    fresh = AgentPolicy("robot-1", 0.3, "0.1.0")
    actions = fresh.restore(snapshot, now=T0 + 10)
    assert kinds(actions) == ["RestoreSite", "ReloadSite", "SendAck", "Persist"]
    assert actions[2].message["accepted"] is False
    assert actions[2].message["reason"] == "agent_restarted"
    assert actions[2].message["ts"] == "2026-11-30T00:53:30.000Z"
    fresh.supervisor("NORMAL", T0)
    fresh.runner_status(status("IDLE"), T0)
    assert fresh.order(ORDER, T0 + 1) == []


def test_restore_of_an_idle_snapshot_does_nothing():
    policy = ready()
    fresh = AgentPolicy("robot-1", 0.3, "0.1.0")
    assert fresh.restore(json.loads(json.dumps(policy.snapshot()))) == []
