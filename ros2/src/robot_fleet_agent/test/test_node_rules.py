"""The node's own small rules, ROS-free: which reload counts, which
/diagnostics count as "the map is drawn", and what a start that never
answered does."""

from types import SimpleNamespace

import pytest

from robot_fleet_agent.agent_policy import (
    CallRunner, CallSupervisor, FetchNow, InstallSite, Persist, ReloadSite, RestoreSite, SendAck,
    StartMission)
from robot_fleet_agent.node_rules import (
    NOT_RUNNING, MapGate, failure_answer, reload_outcome, run_batch, start_or_abort)

SITE_MAP = "site_map_server/reload"
SUPERVISOR = "battery_supervisor/reload_site"


# --- reload_outcome -----------------------------------------------------------

def test_both_reloads_answered_yes():
    ok, message, site_map_ok = reload_outcome(
        [(SITE_MAP, (True, "1 area")), (SUPERVISOR, (True, "home from docks.yaml"))])
    assert (ok, site_map_ok) == (True, True)
    assert message == f"{SITE_MAP}: 1 area; {SUPERVISOR}: home from docks.yaml"


def test_a_service_not_running_is_skipped_but_the_map_is_not_reloaded():
    # web_ui's rule: not running is not a failure ...
    ok, message, site_map_ok = reload_outcome(
        [(SITE_MAP, NOT_RUNNING), (SUPERVISOR, (True, "home from docks.yaml"))])
    assert ok is True and f"{SITE_MAP}: not running" in message
    # ... but nothing drew a map from the new site.
    assert site_map_ok is False
    ok, _, site_map_ok = reload_outcome([(SITE_MAP, (True, "x")), (SUPERVISOR, NOT_RUNNING)])
    assert (ok, site_map_ok) == (True, True)


def test_a_refusal_or_no_answer_is_a_failure():
    ok, message, site_map_ok = reload_outcome(
        [(SITE_MAP, None), (SUPERVISOR, (True, "x"))])
    assert (ok, site_map_ok) == (False, False) and f"{SITE_MAP}: no answer" in message
    ok, _, site_map_ok = reload_outcome(
        [(SITE_MAP, (True, "x")), (SUPERVISOR, (False, "not while RETURNING"))])
    assert (ok, site_map_ok) == (False, True)
    ok, _, site_map_ok = reload_outcome([(SITE_MAP, (False, "not reloaded: bad"))])
    assert (ok, site_map_ok) == (False, False)


# --- MapGate ------------------------------------------------------------------

def test_nothing_counts_before_a_reload():
    gate = MapGate()
    assert not gate.drawn(published=True, level_ok=True, stamp_ns=10 ** 18)


def test_only_a_drawn_map_stamped_after_the_reload_counts():
    gate = MapGate()
    gate.reloaded(site_map_ok=True, stamp_ns=1000)
    assert not gate.drawn(published=True, level_ok=True, stamp_ns=999)
    assert not gate.drawn(published=True, level_ok=True, stamp_ns=1000)   # equal: not after
    assert not gate.drawn(published=False, level_ok=True, stamp_ns=1001)  # still converting
    assert not gate.drawn(published=True, level_ok=False, stamp_ns=1001)  # ERROR
    assert gate.drawn(published=True, level_ok=True, stamp_ns=1001)


def test_reload_skipped_means_no_map_ready_from_the_old_map():
    """site_map_server running but its service not found within 1 s: its 1 Hz
    diagnostics still say published=True — for the previous site's map."""
    gate = MapGate()
    gate.reloaded(site_map_ok=True, stamp_ns=1000)       # an earlier order's reload
    gate.reloaded(site_map_ok=False, stamp_ns=5000)      # this one: skipped
    for stamp in (5001, 6000, 10 ** 18):
        assert not gate.drawn(published=True, level_ok=True, stamp_ns=stamp)
    gate.reloaded(site_map_ok=True, stamp_ns=7000)       # the next reload that worked
    assert gate.drawn(published=True, level_ok=True, stamp_ns=7001)


# --- start_or_abort -----------------------------------------------------------

def test_an_answered_start_is_passed_through_and_nothing_aborted():
    calls = []
    accepted, message = start_or_abort(
        lambda: (True, SimpleNamespace(accepted=True, message="planning")),
        lambda: calls.append("abort"))
    assert (accepted, message) == (True, "planning") and calls == []
    accepted, message = start_or_abort(
        lambda: (True, SimpleNamespace(accepted=False, message="not while PAUSED")),
        lambda: calls.append("abort"))
    assert (accepted, message) == (False, "not while PAUSED") and calls == []


def test_a_start_that_never_answered_is_aborted_before_the_failure():
    """mission_runner may still accept it late: abort first, then refuse."""
    order = []

    def start():
        order.append("start")
        return True, None                      # sent, no answer within the timeout

    def abort():
        order.append("abort")
        return True, SimpleNamespace(success=True, message="aborted")

    accepted, message = start_or_abort(start, abort)
    order.append("reported")
    assert (accepted, message) == (False, "mission_runner did not answer")
    assert order == ["start", "abort", "reported"]


def test_abort_without_an_answer_still_reports_the_failure():
    accepted, message = start_or_abort(lambda: (True, None), lambda: (True, None))
    assert (accepted, message) == (False, "mission_runner did not answer")


def test_a_start_never_sent_is_not_aborted():
    calls = []
    accepted, message = start_or_abort(lambda: (False, None),
                                       lambda: calls.append("abort") or (True, None))
    assert (accepted, message) == (False, "mission_runner is not running")
    assert calls == []


# --- run_batch: write-ahead (M2) ------------------------------------------------

def batch(actions, persists):
    """run_batch with Persist answering from `persists`; (done, skipped)."""
    answers = list(persists)
    done = []
    skipped = run_batch(actions, lambda: answers.pop(0), done.append)
    return done, skipped


def test_a_failed_persist_skips_the_write_ahead_effects_after_it():
    install, start = InstallSite("o", {}), StartMission("{}")
    ack = SendAck({"a": 1})
    done, skipped = batch([ack, Persist(), install, RestoreSite(), ReloadSite(), FetchNow(1)],
                          [False])
    assert skipped == [install]
    assert done == [ack, RestoreSite(), ReloadSite(), FetchNow(1)]     # the rest still runs
    done, skipped = batch([Persist(), start], [False])
    assert (done, skipped) == ([], [start])
    # Each Persist gates what follows it, up to the next one.
    resume = CallRunner("resume", "x")
    done, skipped = batch([Persist(), resume, Persist(), CallRunner("resume", "y")],
                          [False, True])
    assert skipped == [resume] and done == [CallRunner("resume", "y")]


def test_abort_and_pause_run_even_when_the_persist_failed():
    # Stopping the robot must never wait for the disk; after a crash the
    # restored order sees the runner IDLE (local_abort) or PAUSED.
    abort, pause = CallRunner("abort", "a"), CallRunner("pause", "p")
    done, skipped = batch([Persist(), abort, Persist(), pause], [False, False])
    assert (done, skipped) == ([abort, pause], [])


def test_undocking_needs_its_snapshot_going_home_does_not():
    # The undock moves the robot off the dock for an order: like StartMission,
    # not without the order on disk. return_home takes it back to the dock:
    # like abort, always.
    resume, home = CallSupervisor("resume"), CallSupervisor("return_home")
    done, skipped = batch([Persist(), resume, home], [False])
    assert (done, skipped) == ([home], [resume])
    assert batch([Persist(), resume], [True]) == ([resume], [])


def test_a_written_persist_lets_the_effects_run():
    actions = [Persist(), InstallSite("o", {}), StartMission("{}"), CallRunner("pause", "p")]
    assert batch(actions, [True]) == (actions[1:], [])


# --- failure_answer: what answers a side effect that did not happen (M2, M4) ---

@pytest.mark.parametrize("action,event,args", [
    (InstallSite("o", {}), "site_installed", (False, "why")),
    (ReloadSite(), "reload_result", (False, "why")),
    (StartMission("{}"), "start_result", (False, "why")),
    (CallRunner("pause", "act-1"), "runner_call_result", ("act-1", False, "why")),
    (CallSupervisor("resume"), "supervisor_call_result", ("resume", False, "why")),
    (CallSupervisor("return_home"), "supervisor_call_result", ("return_home", False, "why")),
])
def test_failure_answer_matches_the_policy_event(action, event, args):
    assert failure_answer(action, "why") == (event, args)


def test_restore_site_needs_no_answer():
    assert failure_answer(RestoreSite(), "why") is None
