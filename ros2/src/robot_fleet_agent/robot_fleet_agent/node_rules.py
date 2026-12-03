"""The fleet agent node's own small rules, kept out of the node so they are
testable without ROS. ROS-free.

  * reload_outcome: web_ui's reload_site rule (a service that is not running
    is skipped, one that says no or never answers is a failure) — plus whether
    site_map_server itself reloaded, which is what map_ready depends on.
  * MapGate: which /diagnostics count as "the survey map drawn from the site
    we just reloaded".
  * start_or_abort: a start that never answered is aborted before it is
    reported as refused.
  * run_batch: the write-ahead on the node's side — a side effect that
    starts the robot (InstallSite, StartMission, CallRunner resume, the
    supervisor's resume that undocks it) does not run when its Persist was
    not written; abort, pause and return_home always run.
  * failure_answer: the policy event that answers a side effect that did not
    happen (snapshot not written, or the call failed unexpectedly), so the
    policy's gates and its ReloadSite queue never wait for an answer that
    will not come.
"""

from __future__ import annotations

from typing import Any, Callable, List, Optional, Sequence, Tuple, Union

from robot_fleet_agent.agent_policy import (
    CallRunner, CallSupervisor, InstallSite, Persist, ReloadSite, StartMission)

# A reload service that was not up within the wait: skipped.
NOT_RUNNING = "not running"
NO_ANSWER = "mission_runner did not answer"
NOT_UP = "mission_runner is not running"

# (service name, NOT_RUNNING | None (no answer) | (success, message)), in
# call order; site_map_server's is the first.
ReloadAnswer = Union[str, None, Tuple[bool, str]]


def reload_outcome(answers: Sequence[Tuple[str, ReloadAnswer]]) -> Tuple[bool, str, bool]:
    """(ok, message, site_map_ok). ok follows web_ui.reload_site; site_map_ok
    is True only when the first service (site_map_server) answered yes."""
    ok, messages = True, []
    for name, answer in answers:
        if answer == NOT_RUNNING:
            messages.append(f"{name}: {NOT_RUNNING}")
        elif answer is None:
            ok = False
            messages.append(f"{name}: no answer")
        else:
            success, text = answer
            ok = ok and bool(success)
            messages.append(f"{name}: {text}")
    first = answers[0][1] if answers else None
    site_map_ok = isinstance(first, tuple) and bool(first[0])
    return ok, "; ".join(messages), site_map_ok


class MapGate:
    """⚠️ site_map_server keeps publishing its previous status (published,
    level OK) until the new map is out, and it says nothing new when its
    reload never happened. So a /diagnostics status counts only when
      * site_map_server's own reload said yes (a skipped one — service not
        found within 1 s — leaves the gate shut: the order times out),
      * it is stamped strictly after that reload answered,
      * the map is published, at level OK or WARN (WARN: docks.yaml's station
        missing from the site, orchadOS sites have none; the map is drawn).
    Not thread-safe: the node uses it under the policy lock."""

    def __init__(self) -> None:
        self._after: Optional[int] = None

    def reloaded(self, site_map_ok: bool, stamp_ns: int) -> None:
        self._after = stamp_ns if site_map_ok else None

    def drawn(self, published: bool, level_ok: bool, stamp_ns: int) -> bool:
        return (self._after is not None and published and level_ok
                and stamp_ns > self._after)


def start_or_abort(start: Callable[[], Tuple[bool, Any]],
                   abort: Callable[[], Tuple[bool, Any]]) -> Tuple[bool, str]:
    """start() / abort(): (sent, response or None when it did not answer in
    time). A start that was sent and never answered may still be accepted by
    mission_runner later — a mission nobody tracks, on the site put back after
    the refusal. So it is aborted first (bounded by abort's own timeout), and
    only then reported as refused."""
    sent, response = start()
    if response is not None:
        return bool(response.accepted), str(response.message)
    if not sent:
        return False, NOT_UP
    abort()
    return False, NO_ANSWER



# Commands that stop the robot run even without their snapshot: a full disk
# must never keep it mowing. After a crash the restored order sees the runner
# IDLE (closed local_abort) or PAUSED, which is harmless.
STOPPING = frozenset({"abort", "pause"})
# The supervisor's calls that take the robot back to the dock: they always run
# too. Its `resume` moves the robot off the dock for an order — write-ahead.
SUPERVISOR_STOPPING = frozenset({"return_home"})


def needs_snapshot(action: Any) -> bool:
    """Whether `action` may only run once the Persist before it was written."""
    if isinstance(action, (InstallSite, StartMission)):
        return True
    if isinstance(action, CallSupervisor):
        return action.action not in SUPERVISOR_STOPPING
    return isinstance(action, CallRunner) and action.action not in STOPPING


def run_batch(actions: Sequence[Any], persist: Callable[[], bool],
              do: Callable[[Any], None]) -> List[Any]:
    """Carry out one batch of policy actions in order: persist() for each
    Persist (True: written), do() for the rest — except an effect that starts
    the robot (needs_snapshot) after a Persist that was not written: with no
    intent on disk, a restart right after it would not know about it. Those
    are returned, in order, to be answered to the policy as failures
    (failure_answer) after the batch. abort, pause and return_home always
    run. The last
    Persist before an effect decides."""
    written = True
    skipped: List[Any] = []
    for action in actions:
        if isinstance(action, Persist):
            written = persist()
        elif not written and needs_snapshot(action):
            skipped.append(action)
        else:
            do(action)
    return skipped


def failure_answer(action: Any, message: str) -> Optional[Tuple[str, tuple]]:
    """(policy method, args before `now`) answering `action` as failed; None
    for an action the policy expects no answer to (RestoreSite)."""
    if isinstance(action, InstallSite):
        return "site_installed", (False, message)
    if isinstance(action, ReloadSite):
        return "reload_result", (False, message)
    if isinstance(action, StartMission):
        return "start_result", (False, message)
    if isinstance(action, CallRunner):
        return "runner_call_result", (action.action_id, False, message)
    if isinstance(action, CallSupervisor):
        return "supervisor_call_result", (action.action, False, message)
    return None
