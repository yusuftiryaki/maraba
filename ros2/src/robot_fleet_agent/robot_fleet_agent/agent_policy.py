"""The fleet agent's decisions. ROS-free, no I/O — the runner_policy pattern.

An order from orchadOS runs through a short setup before the robot moves:

    order, supervisor DOCKED_IDLE ──▶ undocking: battery_supervisor/resume ──▶ wait NORMAL ──┐
                   │ resume refused, SAFE_STOP, undock_timeout_s: order_ack(undock_failed)   │
    order, supervisor NORMAL ──▶ received: InstallSite ◀───────────────────────────────────┘
    InstallSite ──ok──▶ ReloadSite ──ok──▶ wait map_ready ──▶ StartMission
           │                │                 │ (map_timeout_s)   │
           └── any step fails: RestoreSite + ReloadSite + order_ack(rejected) ┘
    StartMission accepted ──▶ order_ack(accepted) ──▶ active: states, track, commands
    active, runner DONE / FAILED / IDLE ──▶ last chunk, order_result, RestoreSite + ReloadSite
    refused after an undock we caused ──▶ also battery_supervisor/return_home (once NORMAL)
    order, supervisor CHARGING ──▶ order_ack(rejected, charging, ready_at): orchadOS plans when
    active, pause planner_evening ──▶ runner pause ──▶ return_home: charges, never resumes itself
    active, resume planner_morning, on the dock ──▶ battery_supervisor/resume ──▶ NORMAL ──▶ runner resume
                 │ refused, SAFE_STOP, undock_timeout_s: action_result(undock_failed), stays paused

The node feeds events (orders, fetch results, runner status, supervisor
phase, service answers, positions, a 1 Hz tick) and executes the Actions that
come back, in order. Its side of the contract:

  * On every Persist it writes snapshot() — the state after the event, i.e.
    what the policy intends — to disk, atomically.
  * At start-up it ALWAYS calls restore(), with {} when there is no snapshot,
    before any other event — and only once the system clock is synchronised
    (chrony): the clock is the floor of `seq`.
  * RestoreSite is idempotent: it copies the backup back and leaves it in
    place (it is not consumed), so a repeat after a crash or a retry is
    harmless. The backup goes only when the next InstallSite replaces it.
  * ReloadSite calls run one at a time and reload_result answers them in the
    order they were emitted (the policy matches them by position).

Rules that are easy to get wrong, and why:

  * ⚠️ THE AGENT NEVER RESUMES ON ITS OWN. After a restart maraba brings the
    mission back PAUSED; the agent reports `paused` and waits for an
    operator's `resume`. There is no code path that emits CallRunner("resume")
    except an instant_action for the current order. And a `resume` queued
    while the robot was away is not that operator: robot_fetch_order hands
    back every pending command, however old. So after restore() brought an
    order back, every `resume` not seen before — live, or in the first
    fetch_result — is answered ok=false `agent_restarted` until that first
    fetch_result is through; `pause` and `abort` still apply.
  * Write-ahead: a Persist comes BEFORE InstallSite, StartMission,
    CallRunner and the undock (CallSupervisor resume), so a crash right after
    the side effect finds the intent on disk. Restored while undocking or
    mid-setup, the order is undone and refused (`agent_restarted`): the undock
    is not carried on, and one we started sends the robot home once the
    supervisor is NORMAL — except after StartMission, where the runner
    decides: working on it means the order is adopted and acknowledged, free
    means it is undone and refused.
  * The site is ours until it is back. RestoreSite is followed by a ReloadSite
    that the supervisor refuses while RETURNING, DOCKING or UNDOCKING; a
    reload that failed is retried on the supervisor's next change to NORMAL,
    CHARGING, DOCKED_IDLE or SAFE_STOP, and on tick while the supervisor is
    in one of those (2 s after the failure, doubling up to 30 s, reset on
    success) — a change can come while a reload is still in flight, or the
    reload can fail for another reason in NORMAL. No new order starts until
    it went through (it waits, at most wait_ready_s).
  * Local control stays. A pause or resume on the Pi only shows up as a
    state. IDLE during an order only comes from the runner's ~/abort: ours is
    `aborted`, anyone else's is `aborted` with message `local_abort`.
  * "Free" is runner IDLE, DONE or FAILED (the runner keeps DONE/FAILED until
    the next start, which it accepts) and the supervisor NORMAL: mission_runner
    starts nothing in any other phase. With a free runner and the supervisor
    DOCKED_IDLE (full, on the dock) the agent undocks first: the order is
    taken (`received`), battery_supervisor/resume is called and the site is
    touched only once the supervisor is NORMAL. The ack still waits for
    StartMission: an undock that fails (resume refused or unanswered,
    SAFE_STOP, not NORMAL within undock_timeout_s) refuses the order
    `undock_failed`. CHARGING is refused `charging` — orchadOS decides when
    the robot works, the robot only says it cannot yet. Anything else
    (UNDOCKING from a person's resume included: not a second undock), or an
    order already in hand, is `busy`. Until both have been heard from (and a
    pending reload went through), an order waits instead of being refused —
    for wait_ready_s, then `busy`.
  * The robot is not left idle in the field. An order refused after an
    undock the agent caused (also cancelled, or restarted) calls
    battery_supervisor/return_home — after the restoring reload, which the
    supervisor refuses while RETURNING. return_home is accepted only in
    NORMAL: while UNDOCKING it waits for NORMAL; on the dock or in SAFE_STOP
    (a person's to clear) it is not sent. ⚠️ The resume can outlive its
    order: an abort in the same fetch, or before UNDOCKING is heard, or a
    resume unanswered in call_timeout_s and taken late. So for
    undock_timeout_s after the resume (the undock watch) an UNDOCKING with
    no order in hand, or a resume accepted after its order, is ours and
    goes home too; later it is a person's. No order is taken until the
    supervisor has left NORMAL. A finished order does not go home (not yet).
  * A runner status published before our start can be delivered after the
    start's answer. IDLE, DONE or FAILED only end the order once the runner
    has been seen working on it (PLANNING, RUNNING, WAITING_DOCK, PAUSED).
    mission_runner publishes PLANNING inside the start, before it answers, so
    a working state seen while StartMission runs counts; so does an `abort`
    the runner accepted (it aborts only a mission it works on, and is IDLE
    after). Last resort: an accepted order never seen working, with the
    runner free for engage_timeout_s, is closed `failed` (`not_started: …`).
  * A command whose order_id is not the current order is never applied. The
    server is asked first (FetchNow): the command may belong to an order that
    was just sent and not fetched yet. Only a fetch that STARTED after the
    command was parked may answer it — a routine poll already running may
    predate its order. FetchNow carries a generation; the link reports with
    each fetch_result the highest generation asked for before that fetch
    started, and a parked command waits for its own. An action_id is handled
    once it was applied (and its result reported) or answered; a repeat does
    nothing.
  * Commands for an order that waits, undocks or is being set up belong to
    it: an abort cancels it (answered ok, site put back, order_ack `cancelled`);
    pause and resume wait for the start. After StartMission was sent the
    abort waits too and goes to the runner once the start is accepted.
  * `seq` is clock based, max(last + 1, now in ms), so it increases also
    across a restart without a snapshot; restore() skips RESTORE_SEQ_GAP past
    the saved one for live states that never reached the disk.
  * The fleet planner's evening pause (`reason` planner_evening) pauses the
    runner FIRST and only then calls return_home: a runner left RUNNING when
    the supervisor leaves NORMAL waits on the dock (WAITING_DOCK) and asks to
    undock as soon as it is full — the robot would drive back out at night.
    PAUSED, it does nothing on the dock: charged, the robot stays until a
    `resume`. return_home goes also when the runner was already PAUSED (a
    person's pause: the robot still must not spend the night in the field);
    not when the pause failed on a working runner. In NORMAL it is called
    at once, while UNDOCKING once NORMAL (_send_home); anywhere else the
    robot is home, going home, or in a SAFE_STOP that a person clears.
  * The morning resume (planner_morning) on the dock (DOCKED_IDLE, or still
    CHARGING: the planner has decided) undocks first, as an order does:
    battery_supervisor/resume, written ahead, and the runner's resume only
    once the supervisor is NORMAL. Refused, SAFE_STOP or not NORMAL within
    undock_timeout_s: action_result ok=false `undock_failed`, the mission
    stays paused (orchadOS shows it to ops), and a robot caught mid-undock
    goes home. Off the dock it is a plain resume. A resume without the
    reason is the runner's, as before (mission_runner undocks a full robot
    itself). An abort while undocking closes the order (the resume is
    answered `cancelled`) and sends the robot home.
  * A restart during either keeps the rule above: the in-flight command is
    answered agent_restarted and NOTHING resumes; the robot is only sent
    home once the supervisor is NORMAL (evening_home, morning_undock in the
    snapshot).
  * A `charging` refusal carries ready_at when /battery allows a guess: the
    longer of (capacity − charge) / charge current and (1 − SoC) ×
    full_charge_min; none without a reading of the last BATTERY_MAX_AGE_S.
  * The station network (docs/missions.md "İstasyon ağı"). A mission type
    this agent does not run is refused `unsupported_mission` at once (an
    older agent said start_refused). A `transit` the robot is too far for —
    more than 15 m from the route's start and outside its area, by the last
    fresh fix — is refused `transit_far` before the site or the dock is
    touched (transit_check.py; no fix: mission_runner decides when it plans).
    order.dock goes into the installed site as its top-level "dock" member:
    battery_supervisor docks there along that route (dock_choice.py), and
    the restored site takes it away again. Every state carries `transit:
    true` and `dock`: the orchadOS station the supervisor says it is docked
    at (battery_supervisor/docked_at), null when it is not docked. A runner
    FAILED with an `error` code (off_route, transit_far, dock_failed) sends
    that code as order_result.message and in state.errors.
"""

from __future__ import annotations

import json
import math
import time
from dataclasses import dataclass
from datetime import datetime, timezone
from typing import Any, Dict, List, Optional, Tuple

from robot_fleet_agent.protocol import (
    PLANNER_EVENING, PLANNER_MORNING, SUPPORTED_MISSIONS, TRANSIT_FAR, UNSUPPORTED_MISSION,
    InstantAction, Order, OrderDock, action_result, map_runner_state, order_ack, order_result,
    runner_mission, state_message, track_chunk)
from robot_fleet_agent.transit_check import transit_far

# Retry of a failed restoring reload on tick: first delay, doubling, cap.
RELOAD_RETRY_FIRST_S = 2.0
RELOAD_RETRY_MAX_S = 30.0
# Live states between two persisted ones: at most report_s ticks at 1 Hz (30).
RESTORE_SEQ_GAP = 1000
# A fix older than this is reported as no position.
POSITION_MAX_AGE_S = 5.0
# Track points are about one per second; faster fixes are thinned.
TRACK_MIN_DT_S = 0.9
# An accepted order the runner was never seen working on, while the runner is
# free (IDLE, DONE, FAILED), is closed `failed` after this (it publishes 1 Hz).
ENGAGE_TIMEOUT_S = 10.0
# An order taken on the dock is refused `undock_failed` if the supervisor is not
# NORMAL this long after the resume was asked for.
UNDOCK_TIMEOUT_S = 90.0
# ready_at of a charging refusal: a /battery older than this is no reading.
BATTERY_MAX_AGE_S = 60.0
# MARABA-I's empty-to-full charge (orchadOS robot_model.charge_min). CALIBRATE.
FULL_CHARGE_MIN = 90.0
# Below this charge current (A) the current says nothing about the time left.
MIN_CHARGE_CURRENT_A = 0.05
# The supervisor's LEAVE_ROUTE progress older than this: it is not moving (or
# not running), and the morning undock's timeout counts again.
ROUTE_PROGRESS_FRESH_S = 10.0
# How much history survives a restart (duplicate orders and commands).
_KEEP_ORDERS = 50
_KEEP_ACTIONS = 500

_RUNNER_STATES = frozenset({
    "IDLE", "PLANNING", "RUNNING", "WAITING_DOCK", "PAUSED", "DONE", "FAILED"})
_RUNNER_FREE = frozenset({"IDLE", "DONE", "FAILED"})
_RUNNER_ENGAGED = frozenset({"PLANNING", "RUNNING", "WAITING_DOCK", "PAUSED"})
# mission_runner starts a mission only in NORMAL (runner_policy.start).
_SUPERVISOR_FREE = frozenset({"NORMAL"})
# Phases in which battery_supervisor accepts reload_site.
_SUPERVISOR_RELOADABLE = frozenset({"NORMAL", "CHARGING", "DOCKED_IDLE", "SAFE_STOP"})

# Order phases.
_UNDOCKING = "undocking"
_INSTALLING = "installing"
_RELOADING = "reloading"
_WAITING_MAP = "waiting_map"
_STARTING = "starting"
_ACTIVE = "active"

# What a ReloadSite in flight is for (answered in order by reload_result).
_SETUP = "setup"
_RESTORE = "restore"

NOT_CURRENT_ORDER = "not_current_order"
AGENT_RESTARTED = "agent_restarted"
CANCELLED = "cancelled"
CHARGING = "charging"
UNDOCK_FAILED = "undock_failed"
NOT_STARTED = "not_started"


# --- actions ------------------------------------------------------------------

@dataclass(frozen=True)
class InstallSite:
    """Back up the site file and write the order's site in its place."""
    order_id: str
    document: Dict[str, Any]


@dataclass(frozen=True)
class RestoreSite:
    """Put the backed-up site file back (no-op without a backup)."""


@dataclass(frozen=True)
class ReloadSite:
    """site_map_server ~/reload and battery_supervisor/reload_site."""


@dataclass(frozen=True)
class StartMission:
    mission_json: str


@dataclass(frozen=True)
class CallRunner:
    """mission_runner ~/pause, ~/resume or ~/abort; answer with runner_call_result."""
    action: str
    action_id: str


@dataclass(frozen=True)
class CallSupervisor:
    """battery_supervisor/resume (undock for an order; answer with
    supervisor_call_result) or battery_supervisor/return_home (no answer needed)."""
    action: str


@dataclass(frozen=True)
class FetchNow:
    """Run robot_fetch_order now and answer with fetch_result.

    `generation` is the policy's request number: the node passes it on
    (Link.fetch) and fetch_result gets back the highest generation asked for
    BEFORE that fetch started."""
    generation: int


@dataclass(frozen=True)
class SendAck:
    message: Dict[str, Any]


@dataclass(frozen=True)
class SendActionResult:
    message: Dict[str, Any]


@dataclass(frozen=True)
class SendState:
    """persist=True: robot_report_state (and live); False: live only."""
    message: Dict[str, Any]
    persist: bool


@dataclass(frozen=True)
class SendChunk:
    message: Dict[str, Any]


@dataclass(frozen=True)
class SendResult:
    message: Dict[str, Any]


@dataclass(frozen=True)
class Persist:
    """Write snapshot() to disk (atomically) before the next action."""


Action = Any


def _iso(now: float) -> str:
    stamp = datetime.fromtimestamp(now, tz=timezone.utc).isoformat(timespec="milliseconds")
    return stamp.replace("+00:00", "Z")


def _remember(items: List[str], item: str, keep: int) -> None:
    if item not in items:
        items.append(item)
        del items[:-keep]


class AgentPolicy:
    def __init__(self, robot_id: str, work_width_m: float, agent_version: str,
                 map_timeout_s: float = 30.0, report_s: float = 30.0,
                 chunk_points: int = 60, chunk_s: float = 60.0, wait_ready_s: float = 30.0,
                 engage_timeout_s: float = ENGAGE_TIMEOUT_S,
                 undock_timeout_s: float = UNDOCK_TIMEOUT_S,
                 full_charge_min: float = FULL_CHARGE_MIN):
        self.robot_id = robot_id
        self.work_width_m = work_width_m
        self.agent_version = agent_version
        self.map_timeout_s = map_timeout_s
        self.report_s = report_s
        self.chunk_points = chunk_points
        self.chunk_s = chunk_s
        self.wait_ready_s = wait_ready_s
        self.engage_timeout_s = engage_timeout_s
        self.undock_timeout_s = undock_timeout_s
        self.full_charge_min = full_charge_min

        self.seq = 0                                  # the last seq sent
        self._runner: Optional[Dict[str, Any]] = None
        self._supervisor: Optional[str] = None
        self._position: Optional[Tuple[float, Dict[str, Any]]] = None
        self._heading: Optional[float] = None
        # (time, percentage, current, charge, capacity) of the last /battery.
        self._battery: Optional[Tuple[float, float, float, float, float]] = None
        # The planner's evening pause in flight: return_home once it is answered.
        self._evening: Optional[str] = None
        # The planner's morning resume undocking first: (action_id, since).
        self._morning: Optional[Tuple[str, float]] = None
        # battery_supervisor/docked_at: the orchadOS station docked at, or None.
        self._docked_at: Optional[str] = None
        # When battery_supervisor/route_progress last said LEAVE_ROUTE.
        self._leaving_at: Optional[float] = None

        self._order: Optional[Order] = None
        self._phase: Optional[str] = None
        self._phase_since = 0.0
        self._waiting_order: Optional[Order] = None   # robot not ready yet
        self._waiting_since = 0.0
        self._adopt_on_status = False                 # restored after StartMission
        self._engaged = False                         # runner seen working on the order
        self._start_engaged = False                   # ... already while StartMission ran
        self._aborted_by_us = False
        self._undocked = False                        # we took the robot off the dock for it
        self._home_pending = False                    # return_home once the supervisor is NORMAL
        self._homing = False                          # return_home sent, supervisor still NORMAL
        # Our resume may still undock the robot after its order is gone (in
        # flight, or taken late): until then, UNDOCKING means "ours, send home".
        self._undock_watch_until: Optional[float] = None
        self._site_swapped = False                    # until the restoring reload went through
        self._reload_pending = False
        self._reloads: List[str] = []                 # ReloadSite in flight: _SETUP/_RESTORE
        self._reload_retry_at: Optional[float] = None  # tick retry after a failed restore
        self._reload_backoff = RELOAD_RETRY_FIRST_S

        self._chunk_seq = 0
        self._points: List[List[Any]] = []
        self._chunk_since: Optional[float] = None
        self._last_point_t: Optional[float] = None

        self._persisted_key: Optional[Tuple[Optional[str], str]] = None
        self._persisted_at: Optional[float] = None

        self._seen_orders: List[str] = []
        self._handled: List[str] = []
        self._in_flight: Dict[str, InstantAction] = {}
        self._held: List[InstantAction] = []          # for the order waiting or in setup
        # Commands waiting for the server: id -> (action, the fetch generation
        # that answers it: a fetch that started after it was parked).
        self._parked: Dict[str, Tuple[InstantAction, int]] = {}
        self._fetch_gen = 0
        # Restored an order: until the first fetch answered, a resume is refused.
        self._refuse_resume = False
        self._dirty = False

    # --- orders ---------------------------------------------------------------

    def order(self, o: Order, now: float) -> List[Action]:
        return self._flush(self._take(o, now))

    def site_installed(self, ok: bool, message: str, now: float) -> List[Action]:
        if self._phase != _INSTALLING:
            return []
        if not ok:
            return self._flush(self._reject("site_invalid", now))
        self._enter(_RELOADING, now)
        return self._write_ahead(self._reload(_SETUP))

    def reload_result(self, ok: bool, message: str, now: float) -> List[Action]:
        """Answers the ReloadSite actions in the order they were emitted."""
        purpose = self._reloads.pop(0) if self._reloads else None
        if purpose == _SETUP:
            if self._phase != _RELOADING:
                return []           # the order is gone (cancelled meanwhile)
            if not ok:
                return self._flush(self._reject("reload_failed", now))
            self._enter(_WAITING_MAP, now)
            self._dirty = True
            return self._flush([])
        if purpose == _RESTORE and _RESTORE not in self._reloads:
            if not ok:
                # Retried on tick (backoff) or the supervisor's next reloadable phase.
                self._reload_retry_at = now + self._reload_backoff
                self._reload_backoff = min(self._reload_backoff * 2, RELOAD_RETRY_MAX_S)
                return []
            self._reload_retry_at = None
            self._reload_backoff = RELOAD_RETRY_FIRST_S
            self._reload_pending = False
            self._site_swapped = False
            self._dirty = True
            return self._flush(self._take_waiting(now))
        return []

    def map_ready(self, now: float) -> List[Action]:
        if self._phase != _WAITING_MAP:
            return []
        self._enter(_STARTING, now)
        return self._write_ahead([StartMission(json.dumps(runner_mission(self._order.mission)))])

    def start_result(self, accepted: bool, message: str, now: float) -> List[Action]:
        if self._phase != _STARTING or self._adopt_on_status:
            return []
        if not accepted:
            abort = next((a for a in self._held if a.action == "abort"), None)
            if abort is not None:
                self._held.remove(abort)
                return self._flush(self._cancel(abort, now))
            return self._flush(self._reject("start_refused", now))
        return self._flush(self._activate(engaged=self._start_engaged, now=now))

    def supervisor_call_result(self, action: str, ok: bool, message: str,
                               now: float) -> List[Action]:
        """The answer to a CallSupervisor. A refused (or unanswered) resume
        refuses the order; the undock itself is followed on the supervisor's
        phase."""
        if action == "return_home":
            if not ok:
                self._homing = False
            return []
        if action != "resume":
            return []
        if self._morning is not None:
            return [] if ok else self._flush(self._morning_failed(now))
        if self._phase == _UNDOCKING:
            return [] if ok else self._flush(self._reject(UNDOCK_FAILED, now))
        if ok and self._order is None and self._watching(now):
            # Accepted after its order was refused (an abort while it was in
            # flight): the robot is leaving the dock, ours to send home.
            self._undock_watch_until = None
            self._dirty = True
            if self._supervisor == "NORMAL":
                return self._flush(self._go_home())
            self._home_pending = True       # the supervisor says UNDOCKING next
        return self._flush([])

    def fetch_result(self, order: Optional[Order], actions: List[InstantAction],
                     generation: int, now: float) -> List[Action]:
        """Every robot_fetch_order answer, asked for (FetchNow) or a regular poll.

        `generation`: the highest FetchNow generation asked for before this
        fetch started (Link). A parked command is answered only by a fetch
        whose generation reaches its own; a command the fetch itself carries
        is answered by it (one snapshot: its order is in it, if still open)."""
        out: List[Action] = []
        if order is not None:
            out += self._take(order, now)
        refuse_resume = self._refuse_resume
        candidates: Dict[str, InstantAction] = {}
        for action_id, (a, needs) in list(self._parked.items()):
            if generation >= needs:
                candidates[action_id] = a
                del self._parked[action_id]
        for a in actions:
            if a.action_id in self._parked:
                del self._parked[a.action_id]
                candidates[a.action_id] = a
            elif a.action_id not in candidates and not self._seen_action(a.action_id):
                candidates[a.action_id] = a
        for a in candidates.values():
            if refuse_resume and a.action == "resume":
                out.append(self._answer(a, False, AGENT_RESTARTED, now))
            else:
                out += self._route(a, now, server_checked=True)
        # Cleared only once every candidate went through: a raise above leaves
        # the refusal in place for the next fetch.
        self._refuse_resume = False
        if self._parked:
            # Still waiting: make sure a later fetch is wanted (the link merges these).
            out.append(FetchNow(max(needs for _, needs in self._parked.values())))
        return self._flush(out)

    # --- commands -------------------------------------------------------------

    def instant_action(self, a: InstantAction, now: float) -> List[Action]:
        if self._seen_action(a.action_id):
            return []
        if self._refuse_resume and a.action == "resume":
            return self._flush([self._answer(a, False, AGENT_RESTARTED, now)])
        return self._flush(self._route(a, now, server_checked=False))

    def runner_call_result(self, action_id: str, ok: bool, message: str,
                           now: float) -> List[Action]:
        a = self._in_flight.pop(action_id, None)
        if a is None:
            return []
        _remember(self._handled, action_id, _KEEP_ACTIONS)
        self._dirty = True
        actions: List[Action] = [SendActionResult(
            action_result(self.robot_id, _iso(now), action_id, ok, message))]
        if self._evening == action_id:
            self._evening = None
            # Paused (by us, or already): home. Still working: not on our word.
            if (self._order is not None and a.order_id == self._order.order_id
                    and (ok or (self._runner or {}).get("state") == "PAUSED")):
                actions += self._send_home()
        if a.action == "abort" and not ok:
            self._aborted_by_us = False
        elif (a.action == "abort" and self._phase == _ACTIVE
              and a.order_id == self._order.order_id):
            # mission_runner aborts only a mission it works on, and is IDLE
            # after: the order engaged, whatever statuses were missed.
            self._engaged = True
            if (self._runner or {}).get("state") in _RUNNER_FREE:
                actions += self._finish("aborted", "", now)
        return self._flush(actions)

    # --- what the robot reports ----------------------------------------------

    def runner_status(self, status: Dict[str, Any], now: float) -> List[Action]:
        if not isinstance(status, dict) or status.get("state") not in _RUNNER_STATES:
            return []
        self._runner = status
        state = status["state"]
        if self._adopt_on_status:
            # Restored after StartMission: the runner says whether it started.
            self._adopt_on_status = False
            if state in _RUNNER_ENGAGED:
                actions = self._activate(engaged=True, now=now)
            else:
                actions = self._reject(AGENT_RESTARTED, now)
            return self._flush(actions + self._state_on_change(now))
        if self._phase == _STARTING and state in _RUNNER_ENGAGED:
            # mission_runner publishes PLANNING inside the start, before it answers.
            self._start_engaged = True
        actions = self._take_waiting(now)
        if self._phase == _ACTIVE:
            if state in _RUNNER_ENGAGED:
                self._engaged = True
            elif self._engaged:
                if state == "DONE":
                    outcome, message = "done", ""
                elif state == "FAILED":
                    # The runner's short code (off_route, …) when it has one.
                    outcome = "failed"
                    message = str(status.get("error") or status.get("reason") or "")
                else:
                    outcome = "aborted"
                    message = "" if self._aborted_by_us else "local_abort"
                return self._flush(actions + self._finish(outcome, message, now))
        return self._flush(actions + self._state_on_change(now))

    def supervisor(self, phase: str, now: float) -> List[Action]:
        previous, self._supervisor = self._supervisor, phase
        actions: List[Action] = []
        if (self._reload_pending and _RESTORE not in self._reloads and phase != previous
                and phase in _SUPERVISOR_RELOADABLE):
            actions += self._reload(_RESTORE)
        if phase != "NORMAL":
            self._homing = False
        if self._watching(now):
            if phase == "UNDOCKING" and self._order is None:
                # Our resume, taken after its order was refused.
                self._undock_watch_until = None
                self._home_pending = True
                self._dirty = True
            elif phase not in ("DOCKED_IDLE", "CHARGING", "UNDOCKING"):
                self._undock_watch_until = None
        if self._home_pending and phase != "UNDOCKING":
            # Our undock is through (NORMAL), or it ended anywhere else: the
            # dock, or a SAFE_STOP that is a person's to clear.
            self._home_pending = False
            self._dirty = True
            if phase == "NORMAL":
                actions += self._go_home()
        if self._phase == _UNDOCKING:
            if phase == "NORMAL":
                actions += self._install(now)
            elif phase == "SAFE_STOP":
                actions += self._reject(UNDOCK_FAILED, now)
        if self._morning is not None:
            if phase == "NORMAL":
                # Off the dock: now the runner (written ahead, like any resume).
                action_id = self._morning[0]
                self._morning = None
                actions += self._write_ahead([CallRunner("resume", action_id)])
            elif phase == "SAFE_STOP":
                actions += self._morning_failed(now)
        return self._flush(actions + self._take_waiting(now))

    def docked_at(self, name: str, now: float) -> List[Action]:
        """battery_supervisor/docked_at: "ST-…" while docked there, "" otherwise.
        A change is a state worth sending (orchadOS keeps where robots are)."""
        new = name or None
        if new == self._docked_at:
            return []
        self._docked_at = new
        key = self._state_key()
        if key is None:
            return []
        return self._flush([self._state(now, persist=True)])

    def route_progress(self, step: str, now: float) -> List[Action]:
        """battery_supervisor/route_progress (1 Hz while it drives a dock route)."""
        if step == "LEAVE_ROUTE":
            self._leaving_at = now
        return []

    def battery(self, percentage: float, current: float, charge: float, capacity: float,
                now: float) -> List[Action]:
        """/battery (sensor_msgs/BatteryState): only for a charging refusal's ready_at."""
        self._battery = (now, percentage, current, charge, capacity)
        return []

    def position(self, lat: float, lon: float, fix: str, sigma_m: Optional[float],
                 heading_deg: Optional[float], now: float) -> List[Action]:
        where: Dict[str, Any] = {"lat": lat, "lon": lon, "fix": fix}
        if sigma_m is not None:
            where["sigma_m"] = sigma_m
        self._position = (now, where)
        self._heading = heading_deg
        if self._phase != _ACTIVE or fix == "none":
            return []
        if self._last_point_t is not None and now - self._last_point_t < TRACK_MIN_DT_S:
            return []
        runner = self._runner or {}
        work = bool(runner.get("work")) and runner.get("state") == "RUNNING"
        self._points.append([round(now, 3), round(lat, 7), round(lon, 7), work])
        self._last_point_t = now
        if self._chunk_since is None:
            self._chunk_since = now
        if len(self._points) >= self.chunk_points:
            return self._flush(self._chunk(now))
        return []

    def tick(self, now: float) -> List[Action]:
        actions: List[Action] = []
        if (self._reload_pending and _RESTORE not in self._reloads
                and self._reload_retry_at is not None and now >= self._reload_retry_at
                and self._supervisor in _SUPERVISOR_RELOADABLE):
            actions += self._reload(_RESTORE)
        if self._waiting_order is not None and now - self._waiting_since > self.wait_ready_s:
            o, self._waiting_order = self._waiting_order, None
            _remember(self._seen_orders, o.order_id, _KEEP_ORDERS)
            actions += [self._ack(o.order_id, False, "busy", now)]
            actions += self._drop_held(o.order_id, "busy", now)
            self._dirty = True
        if self._phase == _UNDOCKING and now - self._phase_since > self.undock_timeout_s:
            actions += self._reject(UNDOCK_FAILED, now)
        if (self._morning is not None and now - self._morning[1] > self.undock_timeout_s
                and not self._leaving_along_route(now)):
            actions += self._morning_failed(now)
        if self._phase == _WAITING_MAP and now - self._phase_since > self.map_timeout_s:
            actions += self._reject("map_timeout", now)
        if (self._phase == _ACTIVE and not self._engaged and self._runner is not None
                and self._runner["state"] in _RUNNER_FREE
                and now - self._phase_since > self.engage_timeout_s
                # An abort's answer decides (fleet-calls always answers).
                and not any(x.action == "abort" for x in self._in_flight.values())):
            state = self._runner["state"]
            why = f"{NOT_STARTED}: mission_runner {state} {self.engage_timeout_s:.0f} s " \
                  "after accepting the start"
            if state == "FAILED" and self._runner.get("reason"):
                why += f" ({self._runner['reason']})"
            actions += self._finish("failed", why, now)
        if (self._points and self._chunk_since is not None
                and now - self._chunk_since >= self.chunk_s):
            actions += self._chunk(now)
        key = self._state_key()
        if key is not None:
            due = self._persisted_at is None or now - self._persisted_at >= self.report_s
            if key != self._persisted_key or due:
                actions.append(self._state(now, persist=True))
            elif self._live():
                actions.append(self._state(now, persist=False))
        return self._flush(actions)

    # --- restart --------------------------------------------------------------

    def snapshot(self) -> Dict[str, Any]:
        order = None
        if self._order is not None:
            order = {"order_id": self._order.order_id,
                     "order_update": self._order.order_update,
                     "mission": self._order.mission}
            if self._order.dock is not None:
                # A restart must still know the way out is the dock route.
                order["dock"] = {"station": self._order.dock.station,
                                 "route": self._order.dock.route}
        return {
            "version": 1,
            "seq": self.seq,
            "order": order,
            "phase": self._phase,
            "chunk_seq": self._chunk_seq,
            "aborted_by_us": self._aborted_by_us,
            "undocked": self._undocked,
            "home_pending": self._home_pending,
            "evening_home": self._evening is not None,
            "morning_undock": self._morning is not None,
            "site_swapped": self._site_swapped,
            "reload_pending": self._reload_pending,
            "seen_orders": list(self._seen_orders),
            "handled_actions": list(self._handled),
            "in_flight_actions": [
                {"action_id": a.action_id, "order_id": a.order_id, "action": a.action}
                for a in self._in_flight.values()],
        }

    def restore(self, snapshot: Dict[str, Any], now: Optional[float] = None) -> List[Action]:
        """At start-up, before any other event; {} when there is no snapshot.

        Never resumes anything. `now` stamps the messages restore() sends and
        the seq floor; the wall clock if not given.
        """
        if now is None:
            now = time.time()
        self.seq = max(int(snapshot.get("seq", 0)) + RESTORE_SEQ_GAP, int(now * 1000))
        self._seen_orders = list(snapshot.get("seen_orders") or [])[-_KEEP_ORDERS:]
        self._handled = list(snapshot.get("handled_actions") or [])[-_KEEP_ACTIONS:]
        self._site_swapped = bool(snapshot.get("site_swapped"))
        self._reload_pending = bool(snapshot.get("reload_pending"))
        # The supervisor is not heard yet: a return_home waits for its NORMAL.
        # An evening pause or a morning undock cut short sends the robot home
        # too — never on with the mission (maraba restores it PAUSED).
        self._home_pending = bool(snapshot.get("home_pending") or snapshot.get("evening_home")
                                  or snapshot.get("morning_undock"))
        if snapshot.get("phase") == _UNDOCKING:
            # The resume sent before the restart may still be taken.
            self._undock_watch_until = now + self.undock_timeout_s
        actions: List[Action] = []
        # Whether a command left in flight reached the runner is unknown: it is
        # answered as failed and never applied again.
        for raw in snapshot.get("in_flight_actions") or []:
            _remember(self._handled, raw["action_id"], _KEEP_ACTIONS)
            actions.append(SendActionResult(action_result(
                self.robot_id, _iso(now), raw["action_id"], False, AGENT_RESTARTED)))
        raw_order = snapshot.get("order")
        phase = snapshot.get("phase")
        if raw_order is not None and phase in (_ACTIVE, _STARTING):
            raw_dock = raw_order.get("dock")
            dock = (OrderDock(raw_dock["station"], raw_dock["route"])
                    if isinstance(raw_dock, dict) else None)
            self._order = Order(raw_order["order_id"], int(raw_order.get("order_update", 0)),
                                {}, raw_order.get("mission") or {}, dock)
            self._site_swapped = True
            self._undocked = bool(snapshot.get("undocked"))
            self._enter(phase, now)
            # A resume sent while the robot was away must not drive it now.
            self._refuse_resume = True
            if phase == _ACTIVE:
                self._engaged = True        # maraba brings the mission back PAUSED
                self._aborted_by_us = bool(snapshot.get("aborted_by_us"))
                self._chunk_seq = int(snapshot.get("chunk_seq", 0))
            else:
                self._adopt_on_status = True
        elif raw_order is not None:
            # Interrupted before StartMission (undocking or in setup): never
            # acknowledged, undo and refuse. An undock is not carried on; one
            # we started sends the robot home once it is through.
            _remember(self._seen_orders, raw_order["order_id"], _KEEP_ORDERS)
            if self._site_swapped or self._reload_pending:
                actions += self._restore_site()
            actions.append(self._ack(raw_order["order_id"], False, AGENT_RESTARTED, now))
            if snapshot.get("undocked"):
                actions += self._send_home()
        elif self._site_swapped or self._reload_pending:
            actions += self._restore_site()
        if actions:
            self._dirty = True
        return self._flush(actions)

    # --- internals ------------------------------------------------------------

    def _flush(self, actions: List[Action]) -> List[Action]:
        """A Persist at the end if anything worth keeping changed since the last one."""
        if self._dirty:
            self._dirty = False
            if not actions or not isinstance(actions[-1], Persist):
                actions = actions + [Persist()]
        return actions

    def _write_ahead(self, effects: List[Action]) -> List[Action]:
        """Persist first: the snapshot holds the intent before the side effect runs."""
        self._dirty = False
        return [Persist()] + effects

    def _enter(self, phase: Optional[str], now: float) -> None:
        self._phase = phase
        self._phase_since = now

    def _ready(self) -> bool:
        return (self._runner is not None and self._supervisor is not None
                and not self._reload_pending)

    def _known_order(self, order_id: str) -> bool:
        return ((self._order is not None and self._order.order_id == order_id)
                or (self._waiting_order is not None
                    and self._waiting_order.order_id == order_id)
                or order_id in self._seen_orders)

    def _take(self, o: Order, now: float) -> List[Action]:
        if self._known_order(o.order_id):
            return []
        if o.mission.get("type") not in SUPPORTED_MISSIONS:
            # Nothing to wait for: this agent will never run it.
            _remember(self._seen_orders, o.order_id, _KEEP_ORDERS)
            self._dirty = True
            return [self._ack(o.order_id, False, UNSUPPORTED_MISSION, now)] + self._drop_held(
                o.order_id, UNSUPPORTED_MISSION, now)
        if self._order is None and self._waiting_order is None and not self._ready():
            self._waiting_order, self._waiting_since = o, now
            return []
        _remember(self._seen_orders, o.order_id, _KEEP_ORDERS)
        self._dirty = True
        reason = self._refusal()
        if reason is None and self._too_far(o, now):
            reason = TRANSIT_FAR
        if reason is not None:
            ready_at = self._ready_at(now) if reason == CHARGING else None
            return [self._ack(o.order_id, False, reason, now, ready_at)] + self._drop_held(
                o.order_id, reason, now)
        self._order = o
        self._engaged = False
        self._start_engaged = False
        self._aborted_by_us = False
        self._chunk_seq = 0
        self._points, self._chunk_since, self._last_point_t = [], None, None
        self._undocked = self._supervisor == "DOCKED_IDLE"
        self._undock_watch_until = now + self.undock_timeout_s if self._undocked else None
        self._enter(_UNDOCKING if self._undocked else _INSTALLING, now)
        received = self._state(now, persist=True)
        if self._undocked:
            # Full on the dock: off it first; the site is touched once NORMAL.
            return [received] + self._write_ahead([CallSupervisor("resume")])
        return [received] + self._install(now)

    def _refusal(self) -> Optional[str]:
        """Why a new order is refused now; None: it is taken."""
        if (self._order is not None or not self._ready() or self._homing
                or self._home_pending or self._runner.get("state") not in _RUNNER_FREE):
            return "busy"
        if self._supervisor == "CHARGING":
            return CHARGING
        if self._supervisor in _SUPERVISOR_FREE or self._supervisor == "DOCKED_IDLE":
            return None
        return "busy"

    def _too_far(self, o: Order, now: float) -> bool:
        """A transit the robot is too far for, by the last fresh fix."""
        if self._position is None or now - self._position[0] > POSITION_MAX_AGE_S:
            return False
        where = self._position[1]
        if where.get("fix") == "none":
            return False
        return transit_far(o.mission, o.site, where["lat"], where["lon"]) is not None

    def _ready_at(self, now: float) -> Optional[str]:
        """A charging robot's guess of when it can work: the longer of the
        charge current's and the SoC's (the taper makes the current
        optimistic); None without a fresh reading."""
        if self._battery is None or now - self._battery[0] > BATTERY_MAX_AGE_S:
            return None
        _, percentage, current, charge, capacity = self._battery
        guesses = []
        if (all(math.isfinite(v) for v in (current, charge, capacity))
                and current > MIN_CHARGE_CURRENT_A and capacity > 0):
            guesses.append(max(0.0, capacity - charge) / current * 3600.0)
        if math.isfinite(percentage) and 0.0 <= percentage <= 1.0:
            guesses.append((1.0 - percentage) * self.full_charge_min * 60.0)
        if not guesses:
            return None
        return _iso(now + max(guesses))

    def _morning_failed(self, now: float) -> List[Action]:
        """The morning undock did not happen: the resume is answered
        undock_failed and the mission stays paused; a robot caught leaving
        the dock goes home."""
        action_id = self._morning[0]
        self._morning = None
        a = self._in_flight.pop(action_id, None)
        actions: List[Action] = []
        if a is not None:
            actions.append(self._answer(a, False, UNDOCK_FAILED, now))
        return actions + self._send_home()

    def _leaving_along_route(self, now: float) -> bool:
        """The supervisor is out of the dock and follows the order's dock route
        back to the parcel (LEAVE_ROUTE, still UNDOCKING): minutes, not the
        seconds undock_timeout_s is for. The timeout waits only while that
        drive reports progress (route_progress within ROUTE_PROGRESS_FRESH_S):
        a supervisor that died leaves its latched UNDOCKING behind, but no
        progress. The drive itself is bounded (route_driver)."""
        return (self._supervisor == "UNDOCKING" and self._order is not None
                and self._order.dock is not None and self._leaving_at is not None
                and now - self._leaving_at <= ROUTE_PROGRESS_FRESH_S)

    def _watching(self, now: float) -> bool:
        return self._undock_watch_until is not None and now <= self._undock_watch_until

    def _install(self, now: float) -> List[Action]:
        self._undock_watch_until = None     # the undock is through
        self._enter(_INSTALLING, now)
        self._site_swapped = True
        document = self._order.site
        if self._order.dock is not None:
            # battery_supervisor reads it from the site (site.py "dock").
            document = dict(document, dock={"station": self._order.dock.station,
                                            "route": self._order.dock.route})
        return self._write_ahead([InstallSite(self._order.order_id, document)])

    def _take_waiting(self, now: float) -> List[Action]:
        if self._waiting_order is None or not self._ready():
            return []
        o, self._waiting_order = self._waiting_order, None
        return self._take(o, now)

    def _activate(self, engaged: bool, now: float) -> List[Action]:
        """StartMission accepted (or found running after a restart): ack, then held commands."""
        self._enter(_ACTIVE, now)
        self._engaged = engaged
        self._dirty = True
        actions: List[Action] = [self._ack(self._order.order_id, True, None, now)]
        held = [a for a in self._held if a.order_id == self._order.order_id]
        self._held = [a for a in self._held if a not in held]
        for a in held:
            actions += self._apply(a, now)
        return actions

    def _cancel(self, abort: InstantAction, now: float) -> List[Action]:
        """An abort for the order that waits or is being set up."""
        actions: List[Action] = [self._answer(abort, True, CANCELLED, now)]
        if self._waiting_order is not None and self._waiting_order.order_id == abort.order_id:
            order_id, self._waiting_order = self._waiting_order.order_id, None
            _remember(self._seen_orders, order_id, _KEEP_ORDERS)
            self._dirty = True
            actions.append(self._ack(order_id, False, CANCELLED, now))
            return actions + self._drop_held(order_id, CANCELLED, now)
        return actions + self._reject(CANCELLED, now)

    def _reject(self, reason: str, now: float) -> List[Action]:
        order_id, undocked = self._order.order_id, self._undocked
        self._close()
        # Nothing to put back while undocking: the site is swapped only after.
        actions = self._restore_site() if self._site_swapped else []
        actions.append(self._ack(order_id, False, reason, now))
        actions += self._drop_held(order_id, reason, now)
        if undocked:
            # After the reload (fleet-calls runs them in order): the supervisor
            # refuses reload_site while RETURNING.
            actions += self._send_home()
        return actions

    def _send_home(self) -> List[Action]:
        """An order we undocked for will not run: the robot must not stay idle
        in the field. return_home is accepted only in NORMAL; while UNDOCKING
        (or before the supervisor is heard, after a restart) it waits for
        NORMAL. Still DOCKED_IDLE: nothing now, and nothing pending (a resume
        that never takes must not keep the robot `busy`) — the undock watch
        turns a late UNDOCKING into a pending return_home. Anywhere else the
        robot is home, going home, or in a SAFE_STOP that a person clears."""
        if self._supervisor == "NORMAL":
            return self._go_home()
        if self._supervisor in (None, "UNDOCKING"):
            self._home_pending = True
            self._dirty = True
        return []

    def _go_home(self) -> List[Action]:
        # Until the supervisor leaves NORMAL (or refuses), it is not free.
        self._homing = True
        return [CallSupervisor("return_home")]

    def _drop_held(self, order_id: str, reason: str, now: float) -> List[Action]:
        """The order will not run: a held abort got what it wanted, the rest did not."""
        held = [a for a in self._held if a.order_id == order_id]
        self._held = [a for a in self._held if a.order_id != order_id]
        return [self._answer(a, True, reason, now) if a.action == "abort"
                else self._answer(a, False, NOT_CURRENT_ORDER, now) for a in held]

    def _finish(self, outcome: str, message: str, now: float) -> List[Action]:
        order_id = self._order.order_id
        actions: List[Action] = [self._state(now, persist=True)]
        if self._morning is not None:
            # Aborted while the morning undock runs: the resume never comes,
            # and the robot leaving the dock goes home (a resume still in
            # flight may undock it later: the undock watch).
            a = self._in_flight.pop(self._morning[0], None)
            self._morning = None
            if a is not None:
                actions.append(self._answer(a, False, CANCELLED, now))
            self._undock_watch_until = now + self.undock_timeout_s
            actions += self._send_home()
        if self._points:
            actions += self._chunk(now)
        actions.append(SendResult(order_result(
            self.robot_id, _iso(now), order_id, outcome, self._chunk_seq - 1, message)))
        self._close()
        return actions + self._restore_site()

    def _close(self) -> None:
        self._order = None
        self._enter(None, 0.0)
        self._adopt_on_status = False
        self._engaged = False
        self._start_engaged = False
        self._aborted_by_us = False
        self._undocked = False
        self._chunk_seq = 0
        self._points, self._chunk_since, self._last_point_t = [], None, None
        self._dirty = True

    def _restore_site(self) -> List[Action]:
        """Put the old site back; the robot is not ready until the reload went through."""
        self._reload_pending = True
        self._dirty = True
        return [RestoreSite()] + self._reload(_RESTORE)

    def _reload(self, purpose: str) -> List[Action]:
        self._reloads.append(purpose)
        if purpose == _RESTORE:
            self._reload_retry_at = None    # set again if this one fails
        return [ReloadSite()]

    def _chunk(self, now: float) -> List[Action]:
        message = track_chunk(self.robot_id, _iso(now), self._order.order_id,
                              self._chunk_seq, self._points)
        self._chunk_seq += 1
        self._points, self._chunk_since = [], None
        self._dirty = True
        return [SendChunk(message)]

    def _seen_action(self, action_id: str) -> bool:
        return (action_id in self._handled or action_id in self._in_flight
                or action_id in self._parked
                or any(a.action_id == action_id for a in self._held))

    def _route(self, a: InstantAction, now: float, server_checked: bool) -> List[Action]:
        pending = self._order or self._waiting_order
        if pending is not None and a.order_id == pending.order_id:
            if self._phase == _ACTIVE:
                return self._apply(a, now)
            if a.action == "abort" and self._phase != _STARTING:
                return self._cancel(a, now)
            self._held.append(a)
            return []
        if server_checked:
            return [self._answer(a, False, NOT_CURRENT_ORDER, now)]
        # Only a fetch that starts after this point may answer it: one already
        # running (a routine poll too) may predate the command's order.
        self._fetch_gen += 1
        self._parked[a.action_id] = (a, self._fetch_gen)
        return [FetchNow(self._fetch_gen)]

    def _apply(self, a: InstantAction, now: float) -> List[Action]:
        self._in_flight[a.action_id] = a
        if a.action == "abort":
            self._aborted_by_us = True
        elif a.action == "pause" and a.reason == PLANNER_EVENING:
            self._evening = a.action_id
        elif (a.action == "resume" and a.reason == PLANNER_MORNING
              and self._supervisor in ("DOCKED_IDLE", "CHARGING") and self._morning is None):
            # On the dock: off it first; the runner once the supervisor is NORMAL.
            self._morning = (a.action_id, now)
            return self._write_ahead([CallSupervisor("resume")])
        return self._write_ahead([CallRunner(a.action, a.action_id)])

    def _answer(self, a: InstantAction, ok: bool, message: str, now: float) -> SendActionResult:
        _remember(self._handled, a.action_id, _KEEP_ACTIONS)
        self._dirty = True
        return SendActionResult(action_result(self.robot_id, _iso(now), a.action_id, ok, message))

    def _ack(self, order_id: str, accepted: bool, reason: Optional[str],
             now: float, ready_at: Optional[str] = None) -> SendAck:
        return SendAck(order_ack(self.robot_id, _iso(now), order_id, accepted, reason,
                                 self.work_width_m, self.agent_version, ready_at=ready_at))

    # --- state ----------------------------------------------------------------

    def _mission_state(self) -> Optional[str]:
        if self._order is not None and self._phase != _ACTIVE:
            return "received"
        if self._runner is None:
            return None
        if self._order is not None and not self._engaged:
            return "starting"
        mission_state, _ = map_runner_state(
            self._runner["state"], self._order is not None, self._aborted_by_us)
        return mission_state

    def _state_key(self) -> Optional[Tuple[Optional[str], str]]:
        mission_state = self._mission_state()
        if mission_state is None:
            return None
        return (self._order.order_id if self._order else None, mission_state)

    def _live(self) -> bool:
        return self._order is not None or (
            self._runner is not None and self._runner["state"] in _RUNNER_ENGAGED)

    def _state_on_change(self, now: float) -> List[Action]:
        key = self._state_key()
        if key is None or key == self._persisted_key:
            return []
        return [self._state(now, persist=True)]

    def _state(self, now: float, persist: bool) -> SendState:
        order_id, mission_state = self._state_key()
        runner = self._runner or {}
        position = None
        if self._position is not None and now - self._position[0] <= POSITION_MAX_AGE_S \
                and self._position[1]["fix"] != "none":
            position = dict(self._position[1])
        self.seq = max(self.seq + 1, int(now * 1000))
        errors = []
        if runner.get("state") == "FAILED" and runner.get("error") and self._order is not None:
            errors.append(str(runner["error"]))
        docked = self._supervisor in ("DOCKED_IDLE", "CHARGING")
        message = state_message(
            self.robot_id, self.seq, _iso(now), order_id, mission_state,
            {"index": int(runner.get("index") or 0), "total": int(runner.get("total") or 0),
             "lap": int(runner.get("lap") or 0)},
            bool(runner.get("work")) and runner.get("state") == "RUNNING",
            position, self._heading if position is not None else None,
            {"supervisor": self._supervisor} if self._supervisor else None,
            len(runner.get("skipped") or []), errors,
            dock=self._docked_at if docked else None, transit=True)
        if persist:
            self._persisted_key, self._persisted_at = (order_id, mission_state), now
            self._dirty = True
        return SendState(message, persist)
