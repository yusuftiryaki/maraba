"""The fleet agent's decisions, event by event. ROS-free, time is a float."""

import json

import pytest

from robot_fleet_agent.agent_policy import (
    AgentPolicy, CallRunner, CallSupervisor, FetchNow, InstallSite, Persist, ReloadSite,
    RestoreSite, SendAck, SendActionResult, SendChunk, SendResult, SendState, StartMission)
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
    assert policy.site_installed(True, "", now) == [Persist(), ReloadSite()]
    assert policy.reload_result(True, "", now) == [Persist()]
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
    assert kinds(actions) == ["SendAck", "Persist"]     # the refused id is remembered
    ack = actions[0]
    assert ack.message["order_id"] == "order-1"
    assert ack.message["accepted"] is False and ack.message["reason"] == "busy"
    assert not of(actions, InstallSite)


def test_order_while_supervisor_returning_is_rejected():
    policy = ready(supervisor="RETURNING")
    (ack,) = of(policy.order(ORDER, T0), SendAck)
    assert ack.message["accepted"] is False and ack.message["reason"] == "busy"


def test_order_while_another_order_is_set_up_is_rejected():
    policy = ready()
    policy.order(ORDER, T0)
    other = Order("order-2", 0, SITE, MISSION)
    (ack,) = of(policy.order(other, T0), SendAck)
    assert ack.message["order_id"] == "order-2" and ack.message["reason"] == "busy"


@pytest.mark.parametrize("runner", ["DONE", "FAILED"])
def test_order_after_a_finished_mission_is_taken(runner):
    # The runner stays DONE/FAILED until the next start; that is not busy.
    policy = ready(runner=runner)
    assert of(policy.order(ORDER, T0), InstallSite)


def test_order_waits_until_runner_and_supervisor_are_heard():
    policy = AgentPolicy("robot-1", 0.3, "0.1.0")
    assert policy.order(ORDER, T0) == []
    assert policy.supervisor("NORMAL", T0) == []
    actions = policy.runner_status(status("IDLE"), T0)
    assert of(actions, InstallSite) == [InstallSite("order-1", SITE)]


def test_order_happy_path_installs_reloads_starts_then_acks():
    policy = ready()
    actions = policy.order(ORDER, T0)
    assert kinds(actions) == ["SendState", "Persist", "InstallSite"]
    state = actions[0]
    assert state.persist and state.message["mission_state"] == "received"
    assert state.message["order_id"] == "order-1"
    assert actions[2] == InstallSite("order-1", SITE)

    assert policy.site_installed(True, "", T0) == [Persist(), ReloadSite()]
    assert policy.reload_result(True, "", T0) == [Persist()]
    persist, start = policy.map_ready(T0 + 2)
    assert persist == Persist()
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
    # The reload that puts the old site back answers too: nothing more starts.
    assert policy.reload_result(True, "", T0) == [Persist()]
    assert policy.snapshot()["reload_pending"] is False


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


def test_a_rejected_order_frees_the_robot_once_the_site_is_reloaded():
    policy = ready()
    policy.order(ORDER, T0)
    policy.site_installed(False, "bad", T0)
    assert policy.order(Order("order-2", 0, SITE, MISSION), T0) == []    # waits
    actions = policy.reload_result(True, "", T0 + 1)
    assert of(actions, InstallSite) == [InstallSite("order-2", SITE)]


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
    assert not of(policy.fetch_result(None, [pause], 0, T0), CallRunner)
    assert policy.runner_call_result("act-1", True, "paused", T0) == []


def test_unknown_order_action_reports_failure():
    policy = running()
    stale = InstantAction("act-9", "order-0", "abort")
    assert policy.instant_action(stale, T0) == [FetchNow(1)]
    assert policy.instant_action(stale, T0) == []           # parked, no second fetch
    actions = policy.fetch_result(None, [], 1, T0 + 1)
    assert not of(actions, CallRunner)
    (result,) = of(actions, SendActionResult)
    assert result.message["action_id"] == "act-9"
    assert result.message["ok"] is False and result.message["message"] == "not_current_order"
    assert policy.instant_action(stale, T0 + 2) == []       # answered: handled


def test_action_for_an_order_the_fetch_brings_is_applied_after_the_ack():
    policy = ready()
    pause = InstantAction("act-1", "order-1", "pause")
    assert policy.instant_action(pause, T0) == [FetchNow(1)]
    actions = policy.fetch_result(ORDER, [], 1, T0 + 1)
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
    assert policy.instant_action(InstantAction("act-1", "order-1", "pause"), T0) == []
    actions = policy.site_installed(False, "bad", T0)
    (result,) = of(actions, SendActionResult)
    assert result.message["ok"] is False and result.message["message"] == "not_current_order"


def test_commands_in_a_fetch_are_routed_without_another_fetch():
    policy = running()
    fetched = [InstantAction("a", "order-1", "pause"), InstantAction("b", "order-0", "resume")]
    actions = policy.fetch_result(ORDER, fetched, 0, T0)
    assert of(actions, CallRunner) == [CallRunner("pause", "a")]
    (result,) = of(actions, SendActionResult)
    assert result.message["action_id"] == "b" and result.message["message"] == "not_current_order"
    assert not of(actions, FetchNow)


def test_action_parked_during_a_fetch_waits_for_the_next_one():
    # The fetch in flight may have started before its order existed.
    policy = ready()
    first = InstantAction("act-1", "order-0", "pause")
    second = InstantAction("act-2", "order-1", "pause")
    assert policy.instant_action(first, T0) == [FetchNow(1)]
    assert policy.instant_action(second, T0) == [FetchNow(2)]
    actions = policy.fetch_result(None, [], 1, T0 + 1)     # started before act-2
    assert [r.message["action_id"] for r in of(actions, SendActionResult)] == ["act-1"]
    assert FetchNow(2) in actions
    actions = policy.fetch_result(ORDER, [second], 2, T0 + 2)
    assert of(actions, InstallSite) and not of(actions, SendActionResult)


def test_fetch_result_with_a_new_order_while_idle_takes_it():
    policy = ready()
    assert kinds(policy.fetch_result(ORDER, [], 0, T0)) == [
        "SendState", "Persist", "InstallSite"]
    assert policy.fetch_result(ORDER, [], 0, T0 + 15) == []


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
    fresh.restore(json.loads(json.dumps(snapshot)), now=T0 + 50)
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
    assert fresh.restore(snapshot, now=T0 + 100) == []
    actions = fresh.supervisor("DOCKED_IDLE", T0 + 100)
    actions += fresh.runner_status(status("PAUSED"), T0 + 100)
    for t in range(100, 200):
        actions += fresh.tick(T0 + t)
    assert not of(actions, CallRunner)
    (state,) = [a for a in actions if isinstance(a, SendState) and a.persist][:1]
    assert state.message["mission_state"] == "paused"
    assert state.message["order_id"] == "order-1"
    # The same order fetched again is not taken twice; after that first fetch
    # an operator's resume works.
    assert fresh.fetch_result(ORDER, [], 0, T0 + 200) == []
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
    actions = fresh.restore(snapshot, now=T0)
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
    assert fresh.restore(json.loads(json.dumps(policy.snapshot())), now=T0) == []


# --- fix round 1 ----------------------------------------------------------------

# Finding 1: write-ahead, and a restart after StartMission.

def test_install_start_and_runner_calls_are_written_ahead():
    policy = ready()
    actions = policy.order(ORDER, T0)
    assert kinds(actions).index("Persist") < kinds(actions).index("InstallSite")
    snapshot = policy.snapshot()
    assert snapshot["phase"] == "installing" and snapshot["site_swapped"] is True
    assert snapshot["order"]["order_id"] == "order-1"
    assert policy.site_installed(True, "", T0) == [Persist(), ReloadSite()]
    assert policy.snapshot()["phase"] == "reloading"
    assert policy.reload_result(True, "", T0) == [Persist()]
    assert policy.snapshot()["phase"] == "waiting_map"
    assert kinds(policy.map_ready(T0)) == ["Persist", "StartMission"]
    assert policy.snapshot()["phase"] == "starting"
    policy.start_result(True, "planning", T0)
    policy.runner_status(status("RUNNING"), T0)
    assert kinds(policy.instant_action(InstantAction("p", "order-1", "pause"), T0)) == [
        "Persist", "CallRunner"]


def test_restart_right_after_install_puts_the_site_back():
    policy = ready()
    policy.order(ORDER, T0)                     # Persist ran, then the crash
    fresh = AgentPolicy("robot-1", 0.3, "0.1.0")
    actions = fresh.restore(json.loads(json.dumps(policy.snapshot())), now=T0 + 5)
    assert kinds(actions) == ["RestoreSite", "ReloadSite", "SendAck", "Persist"]
    assert actions[2].message["reason"] == "agent_restarted"


def starting_snapshot():
    policy = ready()
    policy.order(ORDER, T0)
    policy.site_installed(True, "", T0)
    policy.reload_result(True, "", T0)
    policy.map_ready(T0)                        # StartMission sent, then the crash
    return json.loads(json.dumps(policy.snapshot()))


def test_restart_after_start_adopts_a_working_runner():
    fresh = AgentPolicy("robot-1", 0.3, "0.1.0")
    assert fresh.restore(starting_snapshot(), now=T0 + 5) == []
    fresh.supervisor("NORMAL", T0 + 5)
    assert fresh.start_result(True, "", T0 + 5) == []        # nobody is asking
    actions = fresh.runner_status(status("PAUSED"), T0 + 5)
    assert not of(actions, RestoreSite) and not of(actions, CallRunner)
    (ack,) = of(actions, SendAck)
    assert ack.message["accepted"] is True and ack.message["order_id"] == "order-1"
    (state,) = of(actions, SendState)
    assert state.message["mission_state"] == "paused"
    (result,) = of(fresh.runner_status(status("DONE"), T0 + 6), SendResult)
    assert result.message["outcome"] == "done"


def test_restart_after_start_with_a_free_runner_undoes_and_rejects():
    fresh = AgentPolicy("robot-1", 0.3, "0.1.0")
    fresh.restore(starting_snapshot(), now=T0 + 5)
    fresh.supervisor("NORMAL", T0 + 5)
    actions = fresh.runner_status(status("IDLE"), T0 + 5)
    assert kinds(actions)[:3] == ["RestoreSite", "ReloadSite", "SendAck"]
    assert actions[2].message["accepted"] is False
    assert actions[2].message["reason"] == "agent_restarted"
    assert kinds(actions)[-1] == "Persist"


# Finding 2: an abort for the waiting or in-setup order cancels it.

def test_abort_for_an_order_in_setup_cancels_it():
    policy = ready()
    policy.order(ORDER, T0)
    policy.site_installed(True, "", T0)
    actions = policy.instant_action(InstantAction("x", "order-1", "abort"), T0 + 1)
    assert kinds(actions) == ["SendActionResult", "RestoreSite", "ReloadSite", "SendAck",
                              "Persist"]
    assert actions[0].message["ok"] is True and actions[0].message["action_id"] == "x"
    assert actions[3].message["accepted"] is False and actions[3].message["reason"] == "cancelled"
    assert policy.reload_result(True, "", T0 + 1) == []     # the setup reload: order gone
    assert policy.map_ready(T0 + 2) == []
    assert policy.reload_result(True, "", T0 + 2) == [Persist()]   # the restoring reload
    assert policy.order(ORDER, T0 + 3) == []


def test_abort_for_a_waiting_order_cancels_it_without_touching_the_site():
    policy = AgentPolicy("robot-1", 0.3, "0.1.0")
    assert policy.order(ORDER, T0) == []
    actions = policy.instant_action(InstantAction("x", "order-1", "abort"), T0 + 1)
    assert kinds(actions) == ["SendActionResult", "SendAck", "Persist"]
    assert actions[0].message["ok"] is True
    assert actions[1].message["reason"] == "cancelled"
    policy.supervisor("NORMAL", T0 + 2)
    assert not of(policy.runner_status(status("IDLE"), T0 + 2), InstallSite)


def test_abort_for_an_order_found_by_fetch_cancels_it():
    policy = ready()
    abort = InstantAction("x", "order-1", "abort")
    assert policy.instant_action(abort, T0) == [FetchNow(1)]
    actions = policy.fetch_result(ORDER, [abort], 1, T0 + 1)
    (answer,) = of(actions, SendActionResult)
    assert answer.message["ok"] is True
    assert [a.message["reason"] for a in of(actions, SendAck)] == ["cancelled"]
    assert of(actions, RestoreSite)


def test_abort_after_start_was_sent_goes_to_the_runner_once_accepted():
    policy = ready()
    policy.order(ORDER, T0)
    policy.site_installed(True, "", T0)
    policy.reload_result(True, "", T0)
    policy.map_ready(T0)
    assert policy.instant_action(InstantAction("x", "order-1", "abort"), T0) == []
    actions = policy.start_result(True, "planning", T0)
    assert of(actions, SendAck)[0].message["accepted"] is True
    assert of(actions, CallRunner) == [CallRunner("abort", "x")]


def test_abort_after_start_was_sent_and_refused_cancels():
    policy = ready()
    policy.order(ORDER, T0)
    policy.site_installed(True, "", T0)
    policy.reload_result(True, "", T0)
    policy.map_ready(T0)
    policy.instant_action(InstantAction("x", "order-1", "abort"), T0)
    actions = policy.start_result(False, "refused", T0)
    assert of(actions, SendActionResult)[0].message["ok"] is True
    assert of(actions, SendAck)[0].message["reason"] == "cancelled"


# Finding 3: an order waits at most wait_ready_s.

def test_waiting_order_is_refused_busy_after_wait_ready_s():
    policy = AgentPolicy("robot-1", 0.3, "0.1.0", wait_ready_s=30.0)
    assert policy.order(ORDER, T0) == []
    assert policy.instant_action(InstantAction("p", "order-1", "pause"), T0) == []
    assert not of(policy.tick(T0 + 30), SendAck)
    actions = policy.tick(T0 + 31)
    (ack,) = of(actions, SendAck)
    assert ack.message["accepted"] is False and ack.message["reason"] == "busy"
    assert not of(actions, RestoreSite) and not of(actions, InstallSite)
    (answer,) = of(actions, SendActionResult)
    assert answer.message["ok"] is False
    policy.supervisor("NORMAL", T0 + 32)
    assert not of(policy.runner_status(status("IDLE"), T0 + 32), InstallSite)


# Finding 4: a failed restoring reload is retried; no order starts meanwhile.

def test_failed_restore_reload_is_retried_on_the_next_reloadable_phase():
    policy = running()
    actions = policy.runner_status(status("DONE"), T0 + 1)
    assert of(actions, ReloadSite)
    assert policy.reload_result(False, "supervisor is RETURNING", T0 + 1) == []
    assert policy.snapshot()["reload_pending"] is True
    assert policy.order(Order("order-2", 0, SITE, MISSION), T0 + 2) == []   # waits
    assert policy.supervisor("RETURNING", T0 + 3) == []
    assert policy.supervisor("DOCKING", T0 + 4) == []
    assert policy.supervisor("CHARGING", T0 + 5) == [ReloadSite()]
    assert policy.supervisor("NORMAL", T0 + 6) == []          # one in flight
    actions = policy.reload_result(True, "", T0 + 6)
    assert of(actions, InstallSite) == [InstallSite("order-2", SITE)]
    assert policy.snapshot()["reload_pending"] is False


def test_failed_reload_waits_for_a_phase_change():
    policy = running()
    policy.runner_status(status("DONE"), T0 + 1)
    policy.reload_result(False, "x", T0 + 1)
    assert policy.supervisor("NORMAL", T0 + 2) == []          # no change
    assert policy.supervisor("SAFE_STOP", T0 + 3) == [ReloadSite()]


def test_pending_reload_survives_a_restart():
    policy = running()
    policy.runner_status(status("DONE"), T0 + 1)
    policy.reload_result(False, "x", T0 + 1)
    fresh = AgentPolicy("robot-1", 0.3, "0.1.0")
    actions = fresh.restore(json.loads(json.dumps(policy.snapshot())), now=T0 + 2)
    assert kinds(actions) == ["RestoreSite", "ReloadSite", "Persist"]


# Finding 5: seq is clock based.

def test_seq_is_clock_based_without_a_snapshot():
    fresh = AgentPolicy("robot-1", 0.3, "0.1.0")
    assert fresh.restore({}, now=T0) == []
    fresh.supervisor("NORMAL", T0)
    (state,) = of(fresh.runner_status(status("RUNNING"), T0), SendState)   # a local mission
    assert state.message["seq"] >= int(T0 * 1000)
    (again,) = of(fresh.tick(T0), SendState)                   # live, same millisecond
    assert again.message["seq"] == state.message["seq"] + 1
    (later,) = of(fresh.tick(T0 + 30), SendState)
    assert later.message["seq"] == int((T0 + 30) * 1000)


# --- fix round 2: a failed restoring reload is retried on tick ------------------

def done_with_refused_reload(supervisor_during="UNDOCKING"):
    """An order that finished; the restoring ReloadSite is in flight."""
    policy = running()
    policy.supervisor(supervisor_during, T0 + 1)
    assert of(policy.runner_status(status("DONE"), T0 + 1), ReloadSite)
    return policy


def test_reload_refused_while_the_supervisor_turns_normal_is_retried_on_tick():
    policy = done_with_refused_reload("UNDOCKING")
    assert policy.supervisor("NORMAL", T0 + 2) == []           # one is still in flight
    assert policy.reload_result(False, "supervisor is UNDOCKING", T0 + 3) == []
    assert not of(policy.tick(T0 + 4.9), ReloadSite)
    assert of(policy.tick(T0 + 5), ReloadSite) == [ReloadSite()]
    assert not of(policy.tick(T0 + 6), ReloadSite)              # in flight: no second
    assert policy.order(Order("order-2", 0, SITE, MISSION), T0 + 6) == []
    actions = policy.reload_result(True, "", T0 + 7)
    assert of(actions, InstallSite) == [InstallSite("order-2", SITE)]


def test_reload_failing_while_normal_is_retried_on_tick():
    policy = done_with_refused_reload("NORMAL")
    policy.reload_result(False, "site_map_server: bad file", T0 + 1)
    assert of(policy.tick(T0 + 3), ReloadSite) == [ReloadSite()]


def test_no_tick_retry_while_the_supervisor_refuses():
    policy = done_with_refused_reload("RETURNING")
    policy.reload_result(False, "x", T0 + 1)
    assert not of(policy.tick(T0 + 100), ReloadSite)
    assert policy.supervisor("DOCKING", T0 + 101) == []
    assert not of(policy.tick(T0 + 200), ReloadSite)
    assert policy.supervisor("CHARGING", T0 + 201) == [ReloadSite()]   # the phase change


def test_reload_retry_backs_off_to_30_s_and_resets_on_success():
    policy = done_with_refused_reload("NORMAL")
    t = T0 + 1
    delays = []
    for _ in range(7):
        policy.reload_result(False, "x", t)
        retry = next(s for s in range(1, 100) if of(policy.tick(t + s), ReloadSite))
        delays.append(retry)
        t += retry
    assert delays == [2, 4, 8, 16, 30, 30, 30]
    policy.reload_result(True, "", t)
    assert policy.snapshot()["reload_pending"] is False
    assert not of(policy.tick(t + 100), ReloadSite)
    # The next order's failure starts again at 2 s (same policy).
    t += 200
    accepted(policy, order=Order("order-2", 0, SITE, MISSION), now=t)
    policy.runner_status(status("RUNNING"), t)
    assert of(policy.runner_status(status("DONE"), t), ReloadSite)
    policy.reload_result(False, "x", t)
    assert not of(policy.tick(t + 1), ReloadSite)
    assert of(policy.tick(t + 2), ReloadSite)


# --- final review ---------------------------------------------------------------

def restored_paused():
    """A robot restarted mid-order: the order back, the runner PAUSED."""
    policy = running()
    fresh = AgentPolicy("robot-1", 0.3, "0.1.0")
    fresh.restore(json.loads(json.dumps(policy.snapshot())), now=T0 + 100)
    fresh.supervisor("NORMAL", T0 + 100)
    fresh.runner_status(status("PAUSED"), T0 + 100)
    return fresh


# C1: a resume queued before the restart must not drive the robot on boot.

def test_resume_queued_before_a_restart_is_refused_by_the_first_fetch():
    fresh = restored_paused()
    old = InstantAction("r-old", "order-1", "resume")
    actions = fresh.fetch_result(ORDER, [old], 0, T0 + 101)
    assert not of(actions, CallRunner)
    (answer,) = of(actions, SendActionResult)
    assert answer.message["action_id"] == "r-old"
    assert answer.message["ok"] is False and answer.message["message"] == "agent_restarted"
    assert Persist() in actions                      # handled survives another restart
    # The next fetch brings it again until the centre has the answer: nothing.
    assert not of(fresh.fetch_result(ORDER, [old], 0, T0 + 116), CallRunner)


def test_pause_and_abort_still_apply_in_the_first_fetch_after_a_restart():
    fresh = restored_paused()
    commands = [InstantAction("p", "order-1", "pause"), InstantAction("r", "order-1", "resume"),
                InstantAction("a", "order-1", "abort")]
    actions = fresh.fetch_result(ORDER, commands, 0, T0 + 101)
    assert of(actions, CallRunner) == [CallRunner("pause", "p"), CallRunner("abort", "a")]
    assert [r.message["action_id"] for r in of(actions, SendActionResult)] == ["r"]


def test_live_resume_before_the_first_fetch_is_refused():
    fresh = restored_paused()
    actions = fresh.instant_action(InstantAction("r", "order-1", "resume"), T0 + 101)
    assert not of(actions, CallRunner)
    (answer,) = of(actions, SendActionResult)
    assert answer.message["message"] == "agent_restarted"
    # A pause is not refused.
    assert of(fresh.instant_action(InstantAction("p", "order-1", "pause"), T0 + 101),
              CallRunner) == [CallRunner("pause", "p")]


def test_fresh_resume_after_the_first_fetch_is_applied():
    fresh = restored_paused()
    fresh.fetch_result(ORDER, [], 0, T0 + 101)
    resume = InstantAction("r-new", "order-1", "resume")
    assert of(fresh.fetch_result(ORDER, [resume], 0, T0 + 116), CallRunner) == [
        CallRunner("resume", "r-new")]


def test_resume_refusal_only_after_a_restored_order():
    # Nothing restored: there is no order a stale resume could drive.
    fresh = AgentPolicy("robot-1", 0.3, "0.1.0")
    fresh.restore({}, now=T0)
    fresh.supervisor("NORMAL", T0)
    fresh.runner_status(status("IDLE"), T0)
    actions = fresh.fetch_result(None, [InstantAction("r", "order-0", "resume")], 0, T0 + 1)
    (answer,) = of(actions, SendActionResult)
    assert answer.message["message"] == "not_current_order"


# I1: an order must not wedge before it engages.

def started(abort=False):
    """An order whose StartMission is in flight; optionally an abort held for it."""
    policy = ready()
    policy.order(ORDER, T0)
    policy.site_installed(True, "", T0)
    policy.reload_result(True, "", T0)
    policy.map_ready(T0)
    if abort:
        assert policy.instant_action(InstantAction("x", "order-1", "abort"), T0) == []
    return policy


def test_planning_before_the_start_answer_counts_then_idle_closes():
    policy = started()
    policy.runner_status(status("PLANNING"), T0 + 1)        # published inside the start
    policy.start_result(True, "planning", T0 + 1)
    (result,) = of(policy.runner_status(status("IDLE"), T0 + 2), SendResult)
    assert result.message["outcome"] == "aborted"
    assert result.message["message"] == "local_abort"


def test_fast_failure_after_planning_before_the_answer_closes_failed():
    policy = started()
    policy.runner_status(status("PLANNING"), T0 + 1)
    policy.start_result(True, "planning", T0 + 1)
    actions = policy.runner_status(status("FAILED", reason="the plan has no waypoints"), T0 + 2)
    (result,) = of(actions, SendResult)
    assert result.message["outcome"] == "failed"
    assert result.message["message"] == "the plan has no waypoints"


@pytest.mark.parametrize("idle_first", [True, False])
def test_held_abort_then_idle_closes_aborted(idle_first):
    policy = started(abort=True)
    actions = policy.start_result(True, "planning", T0 + 1)
    assert of(actions, CallRunner) == [CallRunner("abort", "x")]
    if idle_first:
        # The IDLE could be stale (from before the start): alone it does not end the order.
        assert not of(policy.runner_status(status("IDLE"), T0 + 1), SendResult)
    # The runner aborts only a mission it works on, and is IDLE after it.
    actions = policy.runner_call_result("x", True, "aborted", T0 + 2)
    (result,) = of(actions, SendResult)
    assert result.message["outcome"] == "aborted" and result.message["message"] == ""
    assert of(actions, RestoreSite)
    assert policy.snapshot()["order"] is None
    assert not of(policy.runner_status(status("IDLE"), T0 + 3), SendResult)


def test_held_abort_answered_while_the_runner_still_plans_closes_on_idle():
    policy = started(abort=True)
    policy.start_result(True, "planning", T0 + 1)
    policy.runner_status(status("PLANNING"), T0 + 1)        # published before the abort
    assert not of(policy.runner_call_result("x", True, "aborted", T0 + 2), SendResult)
    (result,) = of(policy.runner_status(status("IDLE"), T0 + 3), SendResult)
    assert result.message["outcome"] == "aborted" and result.message["message"] == ""


def test_order_that_never_engages_fails_after_the_watchdog():
    policy = started()
    policy.start_result(True, "planning", T0 + 1)
    policy.runner_status(status("IDLE"), T0 + 1)            # PLANNING never seen
    assert not of(policy.tick(T0 + 10), SendResult)
    actions = policy.tick(T0 + 12)
    (result,) = of(actions, SendResult)
    assert result.message["outcome"] == "failed"
    assert "not_started" in result.message["message"]
    assert of(actions, RestoreSite)


def test_watchdog_leaves_a_working_runner_alone():
    policy = started()
    policy.start_result(True, "planning", T0 + 1)
    policy.runner_status(status("PLANNING"), T0 + 2)
    assert not of(policy.tick(T0 + 100), SendResult)


# I2: only a fetch that started after a command was parked answers it.

def test_parked_command_is_not_resolved_by_a_fetch_that_started_earlier():
    policy = ready()
    abort = InstantAction("x", "order-1", "abort")
    # The routine poll (generation 0) was already running when the order was
    # dispatched and the abort arrived live.
    assert policy.instant_action(abort, T0) == [FetchNow(1)]
    actions = policy.fetch_result(None, [], 0, T0 + 1)
    assert not of(actions, SendActionResult)                 # not "not_current_order"
    assert FetchNow(1) in actions                            # still wanted
    actions = policy.fetch_result(ORDER, [abort], 1, T0 + 2)
    (answer,) = of(actions, SendActionResult)
    assert answer.message["ok"] is True and answer.message["message"] == "cancelled"
    assert [a.message["reason"] for a in of(actions, SendAck)] == ["cancelled"]


def test_a_later_poll_resolves_a_parked_command():
    policy = running()
    stale = InstantAction("x", "order-0", "pause")
    assert policy.instant_action(stale, T0) == [FetchNow(1)]
    # A routine poll that started after the request carries its generation.
    (answer,) = of(policy.fetch_result(ORDER, [], 1, T0 + 15), SendActionResult)
    assert answer.message["message"] == "not_current_order"


# I4: mission_runner starts only in NORMAL. A full robot on the dock
# (DOCKED_IDLE) is undocked for the order; one still charging is refused.

def test_order_while_charging_is_refused_charging_without_touching_anything():
    policy = ready(supervisor="CHARGING")
    actions = policy.order(ORDER, T0)
    assert kinds(actions) == ["SendAck", "Persist"]     # the refused id is remembered
    (ack,) = of(actions, SendAck)
    assert ack.message["accepted"] is False and ack.message["reason"] == "charging"
    assert not of(actions, CallSupervisor) and not of(actions, InstallSite)
    assert policy.snapshot()["site_swapped"] is False


@pytest.mark.parametrize("phase", ["UNDOCKING", "RETURNING", "DOCKING", "SAFE_STOP"])
def test_other_supervisor_phases_stay_busy(phase):
    # UNDOCKING: a person's resume is already taking it off the dock — not a
    # second undock.
    actions = ready(supervisor=phase).order(ORDER, T0)
    (ack,) = of(actions, SendAck)
    assert ack.message["reason"] == "busy"
    assert not of(actions, CallSupervisor)


def undocking(policy=None, now=T0):
    """An order taken on the dock: resume asked for; nothing acknowledged yet."""
    policy = policy or ready(supervisor="DOCKED_IDLE")
    actions = policy.order(ORDER, now)
    assert actions[-1] == CallSupervisor("resume")
    return policy


def test_order_while_docked_undocks_first_and_acks_nothing_yet():
    policy = ready(supervisor="DOCKED_IDLE")
    actions = policy.order(ORDER, T0)
    assert kinds(actions) == ["SendState", "Persist", "CallSupervisor"]
    assert actions[0].message["mission_state"] == "received"
    assert actions[2] == CallSupervisor("resume")
    snapshot = policy.snapshot()
    assert snapshot["phase"] == "undocking" and snapshot["undocked"] is True
    assert snapshot["site_swapped"] is False              # the site is not touched yet
    assert policy.supervisor_call_result("resume", True, "undocking", T0 + 1) == []
    assert not of(policy.supervisor("UNDOCKING", T0 + 2), InstallSite)
    assert not of(policy.tick(T0 + 3), SendAck)


def test_undocked_order_runs_the_usual_setup_then_acks():
    policy = undocking()
    policy.supervisor_call_result("resume", True, "undocking", T0 + 1)
    policy.supervisor("UNDOCKING", T0 + 2)
    actions = policy.supervisor("NORMAL", T0 + 20)
    assert actions == [Persist(), InstallSite("order-1", SITE)]
    assert policy.snapshot()["phase"] == "installing"
    assert policy.site_installed(True, "", T0 + 20) == [Persist(), ReloadSite()]
    assert policy.reload_result(True, "", T0 + 20) == [Persist()]
    assert of(policy.map_ready(T0 + 21), StartMission)
    (ack,) = of(policy.start_result(True, "planning", T0 + 21), SendAck)
    assert ack.message["accepted"] is True and ack.message["order_id"] == "order-1"
    # A done order does not send the robot home (out of scope).
    policy.runner_status(status("RUNNING"), T0 + 22)
    actions = policy.runner_status(status("DONE"), T0 + 30)
    assert of(actions, SendResult) and not of(actions, CallSupervisor)


def test_normal_before_the_resume_answer_is_enough_and_the_answer_is_ignored():
    policy = undocking()
    assert of(policy.supervisor("NORMAL", T0 + 5), InstallSite)
    assert policy.supervisor_call_result("resume", True, "undocking", T0 + 5) == []
    assert policy.snapshot()["phase"] == "installing"


def test_waiting_order_meets_a_docked_robot_and_undocks_it():
    policy = AgentPolicy("robot-1", 0.3, "0.1.0")
    assert policy.order(ORDER, T0) == []
    policy.supervisor("DOCKED_IDLE", T0)
    actions = policy.runner_status(status("IDLE"), T0)
    assert actions[-1] == CallSupervisor("resume") and not of(actions, SendAck)


def test_undock_timeout_refuses_undock_failed_and_sends_home_once_undocked():
    policy = undocking()
    policy.supervisor_call_result("resume", True, "undocking", T0 + 1)
    policy.supervisor("UNDOCKING", T0 + 2)
    assert not of(policy.tick(T0 + 89), SendAck)
    actions = policy.tick(T0 + 91)
    (ack,) = of(actions, SendAck)
    assert ack.message["accepted"] is False and ack.message["reason"] == "undock_failed"
    # The site was never swapped: nothing to put back.
    assert not of(actions, RestoreSite) and not of(actions, ReloadSite)
    # return_home is refused while UNDOCKING: it goes once the undock is through.
    assert not of(actions, CallSupervisor)
    assert policy.snapshot()["phase"] is None
    actions = policy.supervisor("NORMAL", T0 + 95)
    assert of(actions, CallSupervisor) == [CallSupervisor("return_home")]
    assert not of(actions, InstallSite) and not of(actions, StartMission)
    # Once.
    assert not of(policy.supervisor("RETURNING", T0 + 96), CallSupervisor)
    assert not of(policy.supervisor("NORMAL", T0 + 97), CallSupervisor)


def test_undock_timeout_is_a_parameter():
    policy = undocking(ready(supervisor="DOCKED_IDLE", undock_timeout_s=10.0))
    (ack,) = of(policy.tick(T0 + 11), SendAck)
    assert ack.message["reason"] == "undock_failed"


def test_undock_timeout_with_the_robot_still_on_the_dock_sends_nothing_home():
    policy = undocking()
    actions = policy.tick(T0 + 91)               # supervisor still DOCKED_IDLE
    (ack,) = of(actions, SendAck)
    assert ack.message["reason"] == "undock_failed"
    assert not of(actions, CallSupervisor)
    assert not of(policy.supervisor("CHARGING", T0 + 92), CallSupervisor)


def test_safe_stop_while_undocking_refuses_undock_failed():
    policy = undocking()
    policy.supervisor("UNDOCKING", T0 + 2)
    actions = policy.supervisor("SAFE_STOP", T0 + 10)
    (ack,) = of(actions, SendAck)
    assert ack.message["accepted"] is False and ack.message["reason"] == "undock_failed"
    # The supervisor refuses return_home in SAFE_STOP; a person clears it. Her
    # resume (SAFE_STOP -> NORMAL) does not send the robot anywhere either.
    assert not of(actions, CallSupervisor) and not of(actions, InstallSite)
    actions = policy.supervisor("NORMAL", T0 + 60)
    assert not of(actions, CallSupervisor) and not of(actions, InstallSite)
    assert not of(policy.tick(T0 + 200), SendAck)


def test_resume_refused_refuses_undock_failed():
    policy = undocking()
    actions = policy.supervisor_call_result("resume", False, "nothing to resume in NORMAL",
                                            T0 + 1)
    (ack,) = of(actions, SendAck)
    assert ack.message["accepted"] is False and ack.message["reason"] == "undock_failed"
    assert not of(actions, InstallSite) and not of(actions, RestoreSite)
    assert kinds(actions)[-1] == "Persist"
    assert policy.snapshot()["phase"] is None
    # Still on the dock: nothing to send home, and nothing left pending.
    assert not of(actions, CallSupervisor)
    assert policy.snapshot()["home_pending"] is False


def test_resume_unanswered_but_taken_late_still_sends_the_robot_home():
    # No answer within call_timeout_s is a refusal — but the supervisor may
    # have started the undock all the same.
    policy = undocking()
    policy.supervisor("UNDOCKING", T0 + 1)
    actions = policy.supervisor_call_result("resume", False, "no answer", T0 + 10)
    assert of(actions, SendAck)[0].message["reason"] == "undock_failed"
    assert not of(actions, CallSupervisor)
    assert of(policy.supervisor("NORMAL", T0 + 20), CallSupervisor) == [
        CallSupervisor("return_home")]


# Fix round 1: an order refused while the agent still sees DOCKED_IDLE, with
# its resume in flight or taken late. The supervisor undocks all the same.

def test_order_and_abort_in_one_fetch_still_send_the_undocked_robot_home():
    policy = ready(supervisor="DOCKED_IDLE")
    abort = InstantAction("x", "order-1", "abort")
    actions = policy.fetch_result(ORDER, [abort], 0, T0)
    assert CallSupervisor("resume") in actions             # already on its way
    (ack,) = of(actions, SendAck)
    assert ack.message["reason"] == "cancelled"
    later = policy.supervisor_call_result("resume", True, "undocking", T0 + 1)
    later += policy.supervisor("UNDOCKING", T0 + 1)
    assert not of(later, CallSupervisor)                    # refused while UNDOCKING
    # Not free while it is on its way off the dock and home.
    (busy,) = of(policy.order(Order("order-2", 0, SITE, MISSION), T0 + 2), SendAck)
    assert busy.message["reason"] == "busy"
    later = policy.supervisor("NORMAL", T0 + 15)
    assert of(later, CallSupervisor) == [CallSupervisor("return_home")]
    assert not of(later, InstallSite)
    (busy,) = of(policy.order(Order("order-3", 0, SITE, MISSION), T0 + 16), SendAck)
    assert busy.message["reason"] == "busy"


@pytest.mark.parametrize("answer_first", [True, False])
def test_live_abort_before_undocking_is_seen_still_sends_the_robot_home(answer_first):
    policy = undocking()
    actions = policy.instant_action(InstantAction("x", "order-1", "abort"), T0 + 0.2)
    assert of(actions, SendAck)[0].message["reason"] == "cancelled"
    assert not of(actions, CallSupervisor)                  # still DOCKED_IDLE here
    if answer_first:
        later = policy.supervisor_call_result("resume", True, "undocking", T0 + 0.3)
        later += policy.supervisor("UNDOCKING", T0 + 0.4)
    else:
        later = policy.supervisor("UNDOCKING", T0 + 0.3)
        later += policy.supervisor_call_result("resume", True, "undocking", T0 + 0.4)
    later += policy.supervisor("NORMAL", T0 + 15)
    assert of(later, CallSupervisor) == [CallSupervisor("return_home")]
    assert not of(later, InstallSite) and not of(later, StartMission)


def test_resume_unanswered_and_taken_late_while_seen_docked_sends_home():
    # call_timeout_s ran out with the supervisor still DOCKED_IDLE; it takes
    # the resume after all.
    policy = undocking()
    actions = policy.supervisor_call_result("resume", False,
                                            "battery_supervisor did not answer", T0 + 10)
    assert of(actions, SendAck)[0].message["reason"] == "undock_failed"
    assert not of(actions, CallSupervisor)
    later = policy.supervisor("UNDOCKING", T0 + 11)
    later += policy.supervisor("NORMAL", T0 + 25)
    assert of(later, CallSupervisor) == [CallSupervisor("return_home")]


def test_a_resume_that_never_took_leaves_the_robot_free_on_the_dock():
    policy = undocking()
    policy.supervisor_call_result("resume", False, "battery_supervisor did not answer",
                                  T0 + 10)
    # Not `busy` forever: the next order is taken (and undocks).
    actions = policy.order(Order("order-2", 0, SITE, MISSION), T0 + 12)
    assert actions[-1] == CallSupervisor("resume") and not of(actions, SendAck)


def test_a_persons_resume_long_after_a_cancelled_undock_is_hers():
    policy = undocking()
    policy.instant_action(InstantAction("x", "order-1", "abort"), T0 + 1)
    policy.supervisor_call_result("resume", False, "battery_supervisor did not answer",
                                  T0 + 11)
    # Hours later someone resumes it by hand: the agent does not send it home.
    later = policy.supervisor("UNDOCKING", T0 + 3600)
    later += policy.supervisor("NORMAL", T0 + 3615)
    assert not of(later, CallSupervisor)


def test_a_refusal_after_our_undock_sends_the_robot_home():
    policy = undocking()
    policy.supervisor("NORMAL", T0 + 20)
    actions = policy.site_installed(False, "bad site", T0 + 20)
    (ack,) = of(actions, SendAck)
    assert ack.message["reason"] == "site_invalid"
    assert of(actions, CallSupervisor) == [CallSupervisor("return_home")]


def test_map_timeout_after_our_undock_sends_the_robot_home():
    policy = undocking()
    policy.supervisor("NORMAL", T0 + 20)
    policy.site_installed(True, "", T0 + 20)
    policy.reload_result(True, "", T0 + 20)
    actions = policy.tick(T0 + 60)
    assert of(actions, SendAck)[0].message["reason"] == "map_timeout"
    assert of(actions, CallSupervisor) == [CallSupervisor("return_home")]


def test_no_order_is_taken_until_the_supervisor_leaves_normal_for_home():
    # return_home goes after the restoring reload; a waiting order taken in
    # between would be set up on a robot about to drive home.
    policy = undocking()
    policy.supervisor("NORMAL", T0 + 20)
    actions = policy.site_installed(False, "bad site", T0 + 20)
    assert of(actions, CallSupervisor) == [CallSupervisor("return_home")]
    policy.reload_result(True, "", T0 + 21)              # the site is back
    other = Order("order-2", 0, SITE, MISSION)
    (ack,) = of(policy.order(other, T0 + 21), SendAck)
    assert ack.message["reason"] == "busy"
    policy.supervisor("RETURNING", T0 + 22)
    policy.supervisor("DOCKING", T0 + 40)
    policy.supervisor("CHARGING", T0 + 50)
    (ack,) = of(policy.order(Order("order-3", 0, SITE, MISSION), T0 + 51), SendAck)
    assert ack.message["reason"] == "charging"


def test_a_refused_return_home_frees_the_robot_again():
    policy = undocking()
    policy.supervisor("NORMAL", T0 + 20)
    policy.site_installed(False, "bad site", T0 + 20)
    policy.reload_result(True, "", T0 + 21)
    assert policy.supervisor_call_result("return_home", False, "no answer", T0 + 22) == []
    assert of(policy.order(Order("order-2", 0, SITE, MISSION), T0 + 23), InstallSite)


def test_a_refusal_without_an_undock_sends_nobody_home():
    policy = ready()
    policy.order(ORDER, T0)
    actions = policy.site_installed(False, "bad site", T0)
    assert of(actions, SendAck) and not of(actions, CallSupervisor)


def test_another_order_while_undocking_is_busy():
    policy = undocking()
    actions = policy.order(Order("order-2", 0, SITE, MISSION), T0 + 1)
    (ack,) = of(actions, SendAck)
    assert ack.message["order_id"] == "order-2" and ack.message["reason"] == "busy"
    assert not of(actions, CallSupervisor)


@pytest.mark.parametrize("live", [True, False])
def test_abort_while_undocking_cancels_and_sends_home_never_starts(live):
    policy = undocking()
    policy.supervisor("UNDOCKING", T0 + 1)
    abort = InstantAction("x", "order-1", "abort")
    if live:
        actions = policy.instant_action(abort, T0 + 2)
    else:
        actions = policy.fetch_result(ORDER, [abort], 0, T0 + 2)
    (answer,) = of(actions, SendActionResult)
    assert answer.message["ok"] is True and answer.message["message"] == "cancelled"
    (ack,) = of(actions, SendAck)
    assert ack.message["accepted"] is False and ack.message["reason"] == "cancelled"
    assert not of(actions, RestoreSite)
    later = policy.supervisor_call_result("resume", True, "undocking", T0 + 3)
    later += policy.supervisor("NORMAL", T0 + 20)
    later += policy.map_ready(T0 + 21)
    for t in range(22, 200):
        later += policy.tick(T0 + t)
    assert not of(later, InstallSite) and not of(later, StartMission)
    assert of(later, CallSupervisor) == [CallSupervisor("return_home")]


def test_pause_and_resume_wait_for_the_start_while_undocking():
    policy = undocking()
    pause = InstantAction("p", "order-1", "pause")
    assert policy.instant_action(pause, T0 + 1) == []
    policy.supervisor("NORMAL", T0 + 20)
    policy.site_installed(True, "", T0 + 20)
    policy.reload_result(True, "", T0 + 20)
    policy.map_ready(T0 + 21)
    actions = policy.start_result(True, "planning", T0 + 21)
    assert of(actions, SendAck)[0].message["accepted"] is True
    assert of(actions, CallRunner) == [CallRunner("pause", "p")]


def test_restart_while_undocking_refuses_and_never_carries_on():
    policy = undocking()
    snapshot = json.loads(json.dumps(policy.snapshot()))
    fresh = AgentPolicy("robot-1", 0.3, "0.1.0")
    actions = fresh.restore(snapshot, now=T0 + 10)
    assert kinds(actions) == ["SendAck", "Persist"]       # no site to put back
    assert actions[0].message["reason"] == "agent_restarted"
    # The supervisor's latched phase arrives after restore: still undocking.
    later = fresh.supervisor("UNDOCKING", T0 + 10)
    later += fresh.runner_status(status("IDLE"), T0 + 10)
    later += fresh.supervisor_call_result("resume", True, "", T0 + 11)
    later += fresh.supervisor("NORMAL", T0 + 20)
    for t in range(21, 120):
        later += fresh.tick(T0 + t)
    assert not of(later, InstallSite) and not of(later, StartMission)
    assert CallSupervisor("resume") not in later
    # Our undock: the robot goes home, not left idle in the field.
    assert of(later, CallSupervisor) == [CallSupervisor("return_home")]
    assert fresh.order(ORDER, T0 + 121) == []              # not taken twice


def test_restart_after_our_undock_mid_setup_puts_the_site_back_and_sends_home():
    policy = undocking()
    policy.supervisor("NORMAL", T0 + 20)
    policy.site_installed(True, "", T0 + 20)
    fresh = AgentPolicy("robot-1", 0.3, "0.1.0")
    actions = fresh.restore(json.loads(json.dumps(policy.snapshot())), now=T0 + 30)
    assert kinds(actions) == ["RestoreSite", "ReloadSite", "SendAck", "Persist"]
    assert of(fresh.supervisor("NORMAL", T0 + 30), CallSupervisor) == [
        CallSupervisor("return_home")]


def test_restart_after_our_undock_and_start_with_a_free_runner_sends_home():
    policy = undocking()
    policy.supervisor("NORMAL", T0 + 20)
    policy.site_installed(True, "", T0 + 20)
    policy.reload_result(True, "", T0 + 20)
    policy.map_ready(T0 + 21)
    fresh = AgentPolicy("robot-1", 0.3, "0.1.0")
    assert fresh.restore(json.loads(json.dumps(policy.snapshot())), now=T0 + 30) == []
    actions = fresh.supervisor("NORMAL", T0 + 30)
    actions += fresh.runner_status(status("IDLE"), T0 + 30)
    assert of(actions, SendAck)[0].message["reason"] == "agent_restarted"
    assert of(actions, CallSupervisor) == [CallSupervisor("return_home")]


def test_resume_is_written_ahead():
    policy = ready(supervisor="DOCKED_IDLE")
    actions = policy.order(ORDER, T0)
    assert kinds(actions).index("Persist") < kinds(actions).index("CallSupervisor")


def test_watchdog_waits_for_an_abort_in_flight():
    policy = started(abort=True)
    policy.start_result(True, "planning", T0 + 1)           # CallRunner(abort) sent
    policy.runner_status(status("IDLE"), T0 + 1)            # stale or not: wait for the answer
    assert not of(policy.tick(T0 + 20), SendResult)
    (result,) = of(policy.runner_call_result("x", True, "aborted", T0 + 21), SendResult)
    assert result.message["outcome"] == "aborted"


def test_resume_refusal_survives_a_fetch_result_that_raised(monkeypatch):
    fresh = restored_paused()
    real = fresh._route

    def broken(a, now, server_checked):
        raise RuntimeError("boom")

    monkeypatch.setattr(fresh, "_route", broken)
    old = InstantAction("r-old", "order-1", "resume")
    with pytest.raises(RuntimeError):
        fresh.fetch_result(ORDER, [InstantAction("p", "order-1", "pause"), old], 0, T0 + 101)
    monkeypatch.setattr(fresh, "_route", real)
    actions = fresh.fetch_result(ORDER, [old], 0, T0 + 116)
    assert not of(actions, CallRunner)
    assert [r.message["message"] for r in of(actions, SendActionResult)] == ["agent_restarted"]


# --- the planner's evening pause and morning resume --------------------------------
# docs/missions.md "Filo ajanı"; orchadOS docs/arayuzler.md "Akşam istasyona dönüş".

EVENING = InstantAction("eve-1", "order-1", "pause", "planner_evening")
MORNING = InstantAction("morn-1", "order-1", "resume", "planner_morning")


def answer_of(actions, action_id):
    (result,) = [a for a in of(actions, SendActionResult)
                 if a.message["action_id"] == action_id]
    return result.message["ok"], result.message["message"]


def evening_docked(now=T0):
    """Paused in the evening, sent home, charged: the supervisor DOCKED_IDLE."""
    policy = running(now=now)
    policy.instant_action(EVENING, now + 1)
    policy.runner_status(status("PAUSED"), now + 2)
    policy.runner_call_result("eve-1", True, "paused", now + 2)
    policy.supervisor_call_result("return_home", True, "returning to dock", now + 3)
    for phase in ("RETURNING", "DOCKING", "CHARGING", "DOCKED_IDLE"):
        policy.supervisor(phase, now + 4)
    return policy


def test_evening_pause_pauses_the_runner_then_sends_the_robot_home():
    policy = running()
    actions = policy.instant_action(EVENING, T0 + 1)
    # The pause first: the runner must be PAUSED before the supervisor takes
    # over, or mission_runner would wait on the dock and undock by itself.
    assert of(actions, CallRunner) == [CallRunner("pause", "eve-1")]
    assert not of(actions, CallSupervisor)
    actions = policy.runner_call_result("eve-1", True, "paused", T0 + 2)
    assert answer_of(actions, "eve-1") == (True, "paused")
    assert of(actions, CallSupervisor) == [CallSupervisor("return_home")]
    assert kinds(actions).index("SendActionResult") < kinds(actions).index("CallSupervisor")


def test_a_plain_pause_does_not_send_the_robot_home():
    policy = running()
    policy.instant_action(InstantAction("p-1", "order-1", "pause"), T0 + 1)
    assert not of(policy.runner_call_result("p-1", True, "paused", T0 + 2), CallSupervisor)


def test_evening_pause_of_an_already_paused_mission_still_sends_it_home():
    policy = running()
    policy.runner_status(status("PAUSED"), T0 + 1)              # paused on the Pi
    policy.instant_action(EVENING, T0 + 2)
    actions = policy.runner_call_result("eve-1", False, "nothing to pause in PAUSED", T0 + 3)
    assert answer_of(actions, "eve-1") == (False, "nothing to pause in PAUSED")
    assert of(actions, CallSupervisor) == [CallSupervisor("return_home")]


def test_evening_pause_that_failed_on_a_working_runner_sends_nobody_home():
    policy = running()
    policy.instant_action(EVENING, T0 + 1)
    actions = policy.runner_call_result("eve-1", False, "mission_runner did not answer", T0 + 2)
    assert not of(actions, CallSupervisor)


@pytest.mark.parametrize("phase", ["RETURNING", "DOCKING", "CHARGING", "DOCKED_IDLE", "SAFE_STOP"])
def test_evening_pause_away_from_normal_calls_no_return_home(phase):
    # Already going home, on the dock, or stopped for a person.
    policy = running()
    policy.supervisor(phase, T0 + 1)
    policy.runner_status(status("WAITING_DOCK"), T0 + 1)
    policy.instant_action(EVENING, T0 + 2)
    actions = policy.runner_call_result("eve-1", True, "paused", T0 + 3)
    actions += policy.tick(T0 + 4)
    assert not of(actions, CallSupervisor)


def test_evening_pause_while_undocking_sends_home_once_normal():
    policy = running()
    policy.supervisor("UNDOCKING", T0 + 1)               # charged, the runner undocks
    policy.runner_status(status("WAITING_DOCK"), T0 + 1)
    policy.instant_action(EVENING, T0 + 2)
    assert not of(policy.runner_call_result("eve-1", True, "paused", T0 + 3), CallSupervisor)
    assert of(policy.supervisor("NORMAL", T0 + 20), CallSupervisor) == [
        CallSupervisor("return_home")]


def test_evening_docked_robot_never_resumes_by_itself():
    policy = evening_docked()
    actions = []
    for t in range(10, 4000, 7):
        actions += policy.tick(T0 + t)
    actions += policy.supervisor("DOCKED_IDLE", T0 + 4000)
    assert not of(actions, CallRunner) and not of(actions, CallSupervisor)
    persisted = [a.message["mission_state"] for a in actions
                 if isinstance(a, SendState) and a.persist]
    assert set(persisted) == {"paused"}


def test_abort_during_the_evening_return_closes_the_order_the_robot_goes_on_home():
    policy = running()
    policy.instant_action(EVENING, T0 + 1)
    policy.runner_status(status("PAUSED"), T0 + 2)
    policy.runner_call_result("eve-1", True, "paused", T0 + 2)
    policy.supervisor("RETURNING", T0 + 3)
    abort = InstantAction("ab-1", "order-1", "abort")
    assert of(policy.instant_action(abort, T0 + 4), CallRunner) == [CallRunner("abort", "ab-1")]
    actions = policy.runner_status(status("IDLE"), T0 + 5)
    actions += policy.runner_call_result("ab-1", True, "aborted", T0 + 5)
    (result,) = of(actions, SendResult)
    assert result.message["outcome"] == "aborted"
    assert not of(actions, CallSupervisor)                   # nothing stops the return
    assert of(actions, RestoreSite)                          # the site goes back
    assert policy.snapshot()["order"] is None


def test_morning_resume_on_the_dock_undocks_then_resumes():
    policy = evening_docked()
    actions = policy.instant_action(MORNING, T0 + 100)
    # Written ahead, then off the dock; the runner is not called yet.
    assert actions[-2:] == [Persist(), CallSupervisor("resume")]
    assert not of(actions, CallRunner)
    assert policy.supervisor_call_result("resume", True, "undocking", T0 + 101) == []
    assert not of(policy.supervisor("UNDOCKING", T0 + 102), CallRunner)
    assert not of(policy.tick(T0 + 103), SendActionResult)
    actions = policy.supervisor("NORMAL", T0 + 130)
    assert actions[-2:] == [Persist(), CallRunner("resume", "morn-1")]
    actions = policy.runner_call_result("morn-1", True, "resuming", T0 + 131)
    assert answer_of(actions, "morn-1") == (True, "resuming")
    # ...and the order runs on to its end.
    policy.runner_status(status("RUNNING", work=True), T0 + 132)
    (result,) = of(policy.runner_status(status("DONE"), T0 + 500), SendResult)
    assert result.message["outcome"] == "done"


def test_morning_resume_while_still_charging_undocks_too():
    policy = running()
    policy.instant_action(EVENING, T0 + 1)
    policy.runner_status(status("PAUSED"), T0 + 2)
    policy.runner_call_result("eve-1", True, "paused", T0 + 2)
    policy.supervisor("RETURNING", T0 + 3)
    policy.supervisor("CHARGING", T0 + 4)
    assert of(policy.instant_action(MORNING, T0 + 5), CallSupervisor) == [
        CallSupervisor("resume")]


def test_morning_resume_away_from_the_dock_goes_straight_to_the_runner():
    policy = running()
    policy.runner_status(status("PAUSED"), T0 + 1)
    actions = policy.instant_action(MORNING, T0 + 2)
    assert of(actions, CallRunner) == [CallRunner("resume", "morn-1")]
    assert not of(actions, CallSupervisor)


def test_a_plain_resume_on_the_dock_is_the_runners_as_before():
    policy = evening_docked()
    actions = policy.instant_action(InstantAction("r-1", "order-1", "resume"), T0 + 100)
    assert of(actions, CallRunner) == [CallRunner("resume", "r-1")]
    assert not of(actions, CallSupervisor)


@pytest.mark.parametrize("how", ["refused", "safe_stop", "timeout"])
def test_morning_undock_that_fails_answers_undock_failed_and_stays_paused(how):
    policy = evening_docked()
    policy.instant_action(MORNING, T0 + 100)
    if how == "refused":
        actions = policy.supervisor_call_result("resume", False, "nothing to resume", T0 + 101)
    elif how == "safe_stop":
        policy.supervisor_call_result("resume", True, "undocking", T0 + 101)
        policy.supervisor("UNDOCKING", T0 + 102)
        actions = policy.supervisor("SAFE_STOP", T0 + 110)
    else:
        policy.supervisor_call_result("resume", True, "undocking", T0 + 101)
        assert not of(policy.tick(T0 + 100 + 89), SendActionResult)
        actions = policy.tick(T0 + 100 + 91)
    assert answer_of(actions, "morn-1") == (False, "undock_failed")
    assert not of(actions, CallRunner)
    # Never resumed later either, and the order stays open (paused).
    later = policy.supervisor("NORMAL", T0 + 300) + policy.tick(T0 + 301)
    assert not of(later, CallRunner)
    assert policy.snapshot()["order"]["order_id"] == "order-1"
    assert policy.instant_action(MORNING, T0 + 302) == []    # handled once


def test_morning_undock_that_times_out_mid_undock_sends_the_robot_home():
    policy = evening_docked()
    policy.instant_action(MORNING, T0 + 100)
    policy.supervisor_call_result("resume", True, "undocking", T0 + 101)
    policy.supervisor("UNDOCKING", T0 + 102)
    actions = policy.tick(T0 + 100 + 91)
    assert answer_of(actions, "morn-1") == (False, "undock_failed")
    assert of(policy.supervisor("NORMAL", T0 + 200), CallSupervisor) == [
        CallSupervisor("return_home")]


def test_abort_during_the_morning_undock_closes_the_order_and_sends_home():
    policy = evening_docked()
    policy.instant_action(MORNING, T0 + 100)
    policy.supervisor_call_result("resume", True, "undocking", T0 + 101)
    policy.supervisor("UNDOCKING", T0 + 102)
    abort = InstantAction("ab-1", "order-1", "abort")
    assert of(policy.instant_action(abort, T0 + 103), CallRunner) == [CallRunner("abort", "ab-1")]
    actions = policy.runner_status(status("IDLE"), T0 + 104)
    actions += policy.runner_call_result("ab-1", True, "aborted", T0 + 104)
    assert answer_of(actions, "morn-1") == (False, "cancelled")
    (result,) = of(actions, SendResult)
    assert result.message["outcome"] == "aborted"
    later = policy.supervisor("NORMAL", T0 + 130)
    assert not of(later, CallRunner)
    assert of(later, CallSupervisor) == [CallSupervisor("return_home")]


def test_morning_resume_after_a_restart_is_refused_like_any_resume():
    policy = evening_docked()
    snapshot = json.loads(json.dumps(policy.snapshot()))
    fresh = AgentPolicy("robot-1", 0.3, "0.1.0")
    fresh.restore(snapshot, now=T0 + 200)
    fresh.supervisor("DOCKED_IDLE", T0 + 200)
    fresh.runner_status(status("PAUSED"), T0 + 200)
    actions = fresh.fetch_result(None, [MORNING], 0, T0 + 201)
    assert answer_of(actions, "morn-1") == (False, "agent_restarted")
    assert not of(actions, CallSupervisor) and not of(actions, CallRunner)


def test_restart_during_the_morning_undock_never_resumes_and_sends_home():
    policy = evening_docked()
    policy.instant_action(MORNING, T0 + 100)
    snapshot = json.loads(json.dumps(policy.snapshot()))
    assert snapshot["morning_undock"] is True
    fresh = AgentPolicy("robot-1", 0.3, "0.1.0")
    actions = fresh.restore(snapshot, now=T0 + 200)
    assert answer_of(actions, "morn-1") == (False, "agent_restarted")
    actions = fresh.runner_status(status("PAUSED"), T0 + 200)
    actions += fresh.supervisor("NORMAL", T0 + 201)
    assert not of(actions, CallRunner)
    assert of(actions, CallSupervisor) == [CallSupervisor("return_home")]


def test_restart_during_the_evening_pause_still_sends_the_robot_home():
    policy = running()
    policy.instant_action(EVENING, T0 + 1)                    # in flight
    snapshot = json.loads(json.dumps(policy.snapshot()))
    assert snapshot["evening_home"] is True
    fresh = AgentPolicy("robot-1", 0.3, "0.1.0")
    actions = fresh.restore(snapshot, now=T0 + 100)
    assert answer_of(actions, "eve-1") == (False, "agent_restarted")
    actions = fresh.runner_status(status("PAUSED"), T0 + 100)   # maraba restores PAUSED
    actions += fresh.supervisor("NORMAL", T0 + 101)
    assert not of(actions, CallRunner)
    assert of(actions, CallSupervisor) == [CallSupervisor("return_home")]


# --- a charging refusal's ready time ----------------------------------------------

def test_charging_refusal_carries_ready_at_from_the_charge_current():
    policy = ready(supervisor="CHARGING")
    # 1.76 Ah of 4.4 missing at 4 A: 26.4 min; the SoC rule (40 % of a
    # 90 min full charge: 36 min) is longer and wins (the taper is slow).
    policy.battery(0.6, 4.0, 2.64, 4.4, T0)
    (ack,) = of(policy.order(ORDER, T0 + 1), SendAck)
    assert ack.message["reason"] == "charging"
    assert ack.message["ready_at"] == "2026-11-30T01:29:21.000Z"
    # At 1 A the current says 105.6 min: that wins.
    policy = ready(supervisor="CHARGING")
    policy.battery(0.6, 1.0, 2.64, 4.4, T0)
    (ack,) = of(policy.order(ORDER, T0), SendAck)
    assert ack.message["ready_at"] == "2026-11-30T02:38:56.000Z"


def test_charging_refusal_from_the_soc_alone():
    policy = ready(supervisor="CHARGING", full_charge_min=60.0)
    policy.battery(0.5, float("nan"), float("nan"), float("nan"), T0)
    (ack,) = of(policy.order(ORDER, T0), SendAck)
    assert ack.message["ready_at"] == "2026-11-30T01:23:20.000Z"   # 30 min on


def test_charging_refusal_without_a_battery_reading_sends_no_ready_at():
    policy = ready(supervisor="CHARGING")
    (ack,) = of(policy.order(ORDER, T0), SendAck)
    assert "ready_at" not in ack.message
    # A stale reading is none either.
    policy = ready(supervisor="CHARGING")
    policy.battery(0.5, 1.0, 2.2, 4.4, T0)
    (ack,) = of(policy.order(ORDER, T0 + 600), SendAck)
    assert "ready_at" not in ack.message


def test_other_refusals_carry_no_ready_at():
    policy = ready(runner="RUNNING")
    policy.battery(0.5, 1.0, 2.2, 4.4, T0)
    (ack,) = of(policy.order(ORDER, T0), SendAck)
    assert ack.message["reason"] == "busy" and "ready_at" not in ack.message


def test_start_mission_drops_the_centers_work_width():
    # orchadOS sends params.work_width_m; maraba's parse_mission refuses it.
    order = Order("order-ww", 0, SITE, {"type": "coverage", "area": "H-2026-000001",
                                         "params": {"work_width_m": 1.2, "overlap": 0.3}})
    policy = ready()
    policy.order(order, T0)
    policy.site_installed(True, "", T0)
    policy.reload_result(True, "", T0)
    (start,) = of(policy.map_ready(T0), StartMission)
    assert json.loads(start.mission_json) == {"type": "coverage", "area": "H-2026-000001",
                                              "params": {"overlap": 0.3}}


# --- station network (docs/missions.md "İstasyon ağı") --------------------------

import os  # noqa: E402

from robot_fleet_agent.protocol import PROTOCOL_DIR, parse_order  # noqa: E402


def network_order(name):
    with open(os.path.join(PROTOCOL_DIR, "vectors", "valid", name), encoding="utf-8") as h:
        return parse_order(json.load(h))


@pytest.mark.parametrize("kind", ["per_tree", "rental", "teleport"])
def test_a_mission_type_it_does_not_run_is_refused_unsupported_mission(kind):
    policy = ready()
    order = Order("order-u", 0, SITE, {"type": kind, "area": "H-2026-000001"})
    actions = policy.order(order, T0)
    (ack,) = of(actions, SendAck)
    assert ack.message["reason"] == "unsupported_mission" and not of(actions, InstallSite)
    # Even before the robot is heard from: nothing to wait for.
    fresh = AgentPolicy("robot-1", 0.3, "0.1.0")
    (ack,) = of(fresh.order(Order("order-v", 0, SITE, {"type": kind}), T0), SendAck)
    assert ack.message["reason"] == "unsupported_mission"


def test_the_order_dock_goes_into_the_installed_site():
    order = network_order("order.coverage_dock.json")
    policy = ready()
    (install,) = of(policy.order(order, T0), InstallSite)
    assert install.document["dock"] == {"station": "ST-5a000001", "route": "E-7c000003"}
    assert install.document["features"] == order.site["features"]
    assert "dock" not in order.site                 # the order itself is untouched
    # And the runner gets the mission without the centre's work_width_m.
    policy.site_installed(True, "", T0)
    policy.reload_result(True, "", T0)
    (start,) = of(policy.map_ready(T0), StartMission)
    assert json.loads(start.mission_json)["params"] == {}


def test_a_transit_too_far_from_its_route_is_refused_transit_far():
    order = network_order("order.transit.json")      # starts at ST-5a000001 (37.059, 37.374)
    policy = ready()
    policy.position(37.070, 37.374, "gps", None, None, T0)   # 1.2 km north
    actions = policy.order(order, T0)
    (ack,) = of(actions, SendAck)
    assert ack.message["reason"] == "transit_far" and not of(actions, InstallSite)


def test_a_transit_at_its_routes_start_is_taken():
    order = network_order("order.transit.json")
    policy = ready()
    policy.position(37.05901, 37.37399, "gps", None, None, T0)  # ~1.4 m away
    assert of(policy.order(order, T0), InstallSite)


def test_a_transit_inside_its_area_is_taken_and_an_old_fix_does_not_refuse():
    order = network_order("order.transit_from_area.json")   # area H-2026-900001
    policy = ready()
    policy.position(37.06008, 37.38015, "gps", None, None, T0)   # in the parcel, ~20 m away
    assert of(policy.order(order, T0), InstallSite)
    far = network_order("order.transit.json")
    stale = ready()
    stale.position(37.070, 37.374, "gps", None, None, T0 - 60)   # too old to judge
    assert of(stale.order(far, T0), InstallSite)


def test_every_state_says_transit_and_where_it_is_docked():
    policy = ready(supervisor="DOCKED_IDLE")
    assert of(policy.docked_at("ST-5b000002", T0 + 1), SendState)
    (state,) = of(policy.tick(T0 + 40), SendState)
    assert state.message["transit"] is True and state.message["dock"] == "ST-5b000002"
    assert policy.docked_at("ST-5b000002", T0 + 41) == []     # no change, nothing sent
    policy.supervisor("UNDOCKING", T0 + 42)
    (state,) = of(policy.tick(T0 + 80), SendState)
    assert state.message["dock"] is None                       # not docked: null


def test_a_runner_failing_off_route_sends_the_code():
    policy = running()
    failed = dict(status("FAILED", reason="off_route: 4.2 m from the route (max 3 m)"),
                  error="off_route")
    actions = policy.runner_status(failed, T0 + 5)
    (result,) = of(actions, SendResult)
    assert result.message["outcome"] == "failed" and result.message["message"] == "off_route"
    (state,) = of(actions, SendState)
    assert state.message["errors"] == ["off_route"]


def test_a_runner_failing_without_a_code_sends_its_reason_as_before():
    policy = running()
    (result,) = of(policy.runner_status(status("FAILED", reason="planning failed: x"), T0),
                   SendResult)
    assert result.message["message"] == "planning failed: x"


def test_the_morning_undock_waits_while_the_robot_follows_the_orders_dock_route_out():
    order = network_order("order.coverage_dock.json")
    policy, _ = accepted(order=order)
    policy.runner_status(status("PLANNING"), T0)
    policy.runner_status(status("RUNNING", work=True), T0)
    evening = InstantAction("eve-1", order.order_id, "pause", reason="planner_evening")
    policy.instant_action(evening, T0 + 1)
    policy.runner_call_result("eve-1", True, "paused", T0 + 2)
    policy.runner_status(status("PAUSED"), T0 + 2)
    policy.supervisor("RETURNING", T0 + 3)
    policy.supervisor("CHARGING", T0 + 60)
    morning = InstantAction("morn-1", order.order_id, "resume", reason="planner_morning")
    assert of(policy.instant_action(morning, T0 + 100), CallSupervisor) == [
        CallSupervisor("resume")]
    policy.supervisor_call_result("resume", True, "undocking", T0 + 101)
    policy.supervisor("UNDOCKING", T0 + 102)
    # Minutes along the route out, progress reported: no undock_failed.
    for t in range(110, 700, 5):
        policy.route_progress("LEAVE_ROUTE", T0 + t)
        assert not of(policy.tick(T0 + t), SendActionResult)
    actions = policy.supervisor("NORMAL", T0 + 700)
    assert of(actions, CallRunner) == [CallRunner("resume", "morn-1")]


def evening_docked_with_route():
    order = network_order("order.coverage_dock.json")
    policy, _ = accepted(order=order)
    policy.runner_status(status("PLANNING"), T0)
    policy.runner_status(status("RUNNING", work=True), T0)
    evening = InstantAction("eve-1", order.order_id, "pause", reason="planner_evening")
    policy.instant_action(evening, T0 + 1)
    policy.runner_call_result("eve-1", True, "paused", T0 + 2)
    policy.runner_status(status("PAUSED"), T0 + 2)
    policy.supervisor("RETURNING", T0 + 3)
    policy.supervisor("CHARGING", T0 + 60)
    morning = InstantAction("morn-1", order.order_id, "resume", reason="planner_morning")
    policy.instant_action(morning, T0 + 100)
    policy.supervisor_call_result("resume", True, "undocking", T0 + 101)
    policy.supervisor("UNDOCKING", T0 + 102)
    return policy


def test_the_morning_wait_ends_when_the_route_progress_stops():
    # A supervisor that died leaves UNDOCKING latched, but no progress.
    policy = evening_docked_with_route()
    policy.route_progress("LEAVE_ROUTE", T0 + 250)       # past the 90 s, moving
    assert not of(policy.tick(T0 + 255), SendActionResult)
    actions = policy.tick(T0 + 250 + 11)
    assert answer_of(actions, "morn-1") == (False, "undock_failed")


def test_the_morning_wait_needs_progress_on_the_way_out_not_home():
    policy = evening_docked_with_route()
    policy.route_progress("FOLLOW_ROUTE", T0 + 189)
    assert answer_of(policy.tick(T0 + 191), "morn-1") == (False, "undock_failed")


def test_a_restart_keeps_the_orders_dock():
    order = network_order("order.coverage_dock.json")
    policy, _ = accepted(order=order)
    policy.runner_status(status("RUNNING", work=True), T0)
    snap = json.loads(json.dumps(policy.snapshot()))
    assert snap["order"]["dock"] == {"station": "ST-5a000001", "route": "E-7c000003"}
    again = AgentPolicy("robot-1", 0.3, "0.1.0")
    again.restore(snap, now=T0 + 10)
    assert again.snapshot()["order"]["dock"] == snap["order"]["dock"]
    # An old snapshot without it restores as before.
    del snap["order"]["dock"]
    old = AgentPolicy("robot-1", 0.3, "0.1.0")
    old.restore(snap, now=T0 + 10)
    assert "dock" not in old.snapshot()["order"]
