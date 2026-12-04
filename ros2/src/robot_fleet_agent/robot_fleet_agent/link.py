"""The agent's link to orchadOS: one thread for every transport call. ROS-free.

    fleet-link thread ── fetch (at start, on request, every poll_s, on a new
                         live join) ──▶ on_fetch(result, generation) ──▶ the policy
                      ── outbox, oldest first ──▶ robot_* RPCs

Transport calls block (several x the timeout with the auth lock held, in the
worst case), so they run here and never on the ROS executor's threads.

  * Fetches run one at a time. Only a fetch that got an answer is delivered;
    a failed one stays wanted and is tried again (backoff): the policy reads
    a fetch_result as "the server was asked", and a made-up empty answer would
    refuse commands it never checked.
  * fetch(generation): the policy's FetchNow numbers its requests. Each
    delivered result carries the highest generation asked for BEFORE that
    fetch started — a routine poll that was already running when a command
    was parked reports an older one, so it cannot answer that command.
  * The outbox goes in order. A message the server refuses for good
    (TransportError.retryable False: invalid input, wrong state, not found —
    transport.FINAL_CODES) is logged and dropped, sending it again cannot
    help. Any other failure — the network, 5xx, the robot deactivated, a
    function missing while PostgREST reloads its schema — stops the pass
    there, keeps the message, and everything waits for the backoff (1 s,
    doubling to 60 s, back to 1 s after a round without failures).
  * The loop looks at the live channel's join count at least once a second:
    a new join means broadcasts may have been missed while it was down.
  * Anything else that goes wrong in a round (the outbox's disk, an
    unexpected exception from the transport) is logged and treated like a
    retryable failure: the thread never ends on its own.

Plus the small helpers the node needs that do not need ROS.
"""

from __future__ import annotations

import ctypes
import ctypes.util
import logging
import threading
import time
from typing import Any, Callable, Dict, List, Mapping, Optional, Tuple

from robot_fleet_agent.outbox import Outbox
from robot_fleet_agent.protocol import (
    CameraRequest, InstantAction, Order, ProtocolError, parse_camera_request,
    parse_instant_action, parse_order)
from robot_fleet_agent.transport import TransportError

_LOG = logging.getLogger(__name__)

BACKOFF_FIRST_S = 1.0
BACKOFF_MAX_S = 60.0
# The longest the loop sleeps: how soon a new live join is noticed.
IDLE_WAIT_S = 1.0

# outbox kind -> transport method
_SENDERS = {
    "ack": "ack_order",
    "state": "report_state",
    "chunk": "append_track",
    "action_result": "ack_action",
    "result": "finish_order",
    # Camera (additive).
    "snapshot": "report_snapshot",
    "camera_result": "report_camera_result",
}

ENV = ("ORCHADOS_SUPABASE_URL", "ORCHADOS_SUPABASE_ANON_KEY", "ORCHADOS_ROBOT_EMAIL",
       "ORCHADOS_ROBOT_PASSWORD", "ORCHADOS_ROBOT_ID")

# adjtimex(2): the clock is not synchronised.
_TIME_ERROR = 5


class Link:
    def __init__(self, transport: Any, outbox: Outbox, on_fetch: Callable[[Dict[str, Any]], None],
                 poll_s: float = 15.0, backoff_first_s: float = BACKOFF_FIRST_S,
                 backoff_max_s: float = BACKOFF_MAX_S,
                 clock: Callable[[], float] = time.monotonic):
        self._transport = transport
        self._outbox = outbox
        self._on_fetch = on_fetch
        self._poll_s = poll_s
        self._backoff_first_s = backoff_first_s
        self._backoff_max_s = backoff_max_s
        self._clock = clock
        self._cond = threading.Condition()
        self._fetch_wanted = True            # at start-up
        self._wanted_gen = 0                 # the highest FetchNow generation asked for
        self._next_poll = 0.0
        self._retry_at = 0.0
        self._backoff = backoff_first_s
        self._woken = True
        self._joins = 0
        self._stopping = False
        self._thread = threading.Thread(target=self._run, name="fleet-link", daemon=True)

    def start(self) -> None:
        self._joins = self._transport.live_joins()
        self._thread.start()

    def stop(self, timeout: float = 5.0) -> None:
        with self._cond:
            self._stopping = True
            self._cond.notify_all()
        if self._thread.is_alive():
            self._thread.join(timeout)

    def fetch(self, generation: int = 0) -> None:
        """Fetch as soon as possible (FetchNow with its generation, order_available)."""
        with self._cond:
            self._fetch_wanted = True
            self._wanted_gen = max(self._wanted_gen, generation)
            self._cond.notify_all()

    def wake(self) -> None:
        """Something new in the outbox."""
        with self._cond:
            self._woken = True
            self._cond.notify_all()

    # --- the thread ---------------------------------------------------------

    def _run(self) -> None:
        while True:
            with self._cond:
                if self._stopping:
                    return
                now = self._clock()
                joins = self._transport.live_joins()
                if joins != self._joins:
                    self._joins = joins
                    self._fetch_wanted = True
                if now >= self._next_poll:
                    self._fetch_wanted = True
                due = now >= self._retry_at
                fetch = due and self._fetch_wanted
                drain = due and (self._woken or fetch)
                if fetch:
                    self._fetch_wanted = False
                    # Asked for before this fetch starts: what it may answer.
                    generation = self._wanted_gen
                if drain:
                    self._woken = False
            try:
                ok = True
                if fetch:
                    ok = self._fetch(generation)
                if ok and drain:
                    ok = self._drain()
                if ok and (fetch or drain):
                    self._backoff = self._backoff_first_s
            except Exception as err:  # noqa: BLE001 — the link must outlive anything
                # Type and text only: a request's headers (the token) never reach here.
                _LOG.error("link: unexpected %s: %s; again in %.0f s",
                           type(err).__name__, err, self._backoff)
                self._fail(wanted_fetch=fetch)
            with self._cond:
                if self._stopping:
                    return
                if self._fetch_wanted or self._woken:
                    wait = max(0.0, self._retry_at - self._clock())
                else:
                    wait = max(0.0, self._next_poll - self._clock())
                if wait > 0:
                    self._cond.wait(min(wait, IDLE_WAIT_S))

    def _fail(self, wanted_fetch: bool = False) -> None:
        with self._cond:
            if wanted_fetch:
                self._fetch_wanted = True
            self._woken = True               # what is left goes after the backoff
            self._retry_at = self._clock() + self._backoff
        self._backoff = min(self._backoff * 2, self._backoff_max_s)

    def _fetch(self, generation: int) -> bool:
        try:
            result = self._transport.fetch_order()
        except TransportError as err:
            _LOG.warning("fetch failed (%s); again in %.0f s", err, self._backoff)
            self._fail(wanted_fetch=True)
            return False
        self._next_poll = self._clock() + self._poll_s
        try:
            self._on_fetch(result, generation)
        except Exception:  # noqa: BLE001 — the link must outlive a bad delivery
            _LOG.exception("handling a fetch result failed")
        return True

    def _drain(self) -> bool:
        for path, kind, message in self._outbox.pending():
            with self._cond:
                if self._stopping:
                    return True
            method = _SENDERS.get(kind)
            if method is None:
                _LOG.error("outbox: unknown kind %r in %s, dropped", kind, path)
                self._outbox.done(path)
                continue
            try:
                getattr(self._transport, method)(message)
            except TransportError as err:
                if err.retryable:
                    _LOG.warning("%s failed (%s); kept, again in %.0f s", method, err,
                                 self._backoff)
                    self._fail()
                    return False
                _LOG.error("%s refused (%s): dropped %s", method, err, message)
            self._outbox.done(path)
        return True


# --- helpers ------------------------------------------------------------------

def split_fetch(result: Any) -> Tuple[Optional[Order], List[InstantAction],
                                      List[Tuple[Optional[str], str]]]:
    """robot_fetch_order's answer, parsed piece by piece: a bad command does not
    hide the order or the other commands. problems: (order_id of an order that
    did not parse, or None, why)."""
    problems: List[Tuple[Optional[str], str]] = []
    if not isinstance(result, dict):
        return None, [], [(None, "fetch: not an object")]
    order = None
    raw_order = result.get("order")
    if raw_order is not None:
        try:
            order = parse_order(raw_order)
        except ProtocolError as err:
            order_id = raw_order.get("order_id") if isinstance(raw_order, dict) else None
            problems.append((order_id if isinstance(order_id, str) and order_id else None,
                             str(err)))
    actions: List[InstantAction] = []
    commands = result.get("commands") or []
    if not isinstance(commands, list):
        problems.append((None, "fetch: commands not a list"))
        commands = []
    for raw in commands:
        try:
            actions.append(parse_instant_action(raw))
        except ProtocolError as err:
            problems.append((None, str(err)))
    return order, actions, problems


def split_camera(result: Any) -> Tuple[Optional[str], List[CameraRequest], List[str]]:
    """The fetch answer's camera part: snapshot_prefix ("<org>/<robot>/", or
    None from an older server), the camera requests that parse, and why the
    others did not. An older server sends neither: (None, [], [])."""
    if not isinstance(result, dict):
        return None, [], []
    prefix = result.get("snapshot_prefix")
    prefix = prefix if isinstance(prefix, str) and prefix.endswith("/") else None
    raw = result.get("camera_requests") or []
    if not isinstance(raw, list):
        return prefix, [], ["fetch: camera_requests not a list"]
    requests: List[CameraRequest] = []
    problems: List[str] = []
    for item in raw:
        try:
            requests.append(parse_camera_request(item))
        except ProtocolError as err:
            problems.append(str(err))
    return prefix, requests, problems


def read_config(environ: Mapping[str, str], robot_id: str = "") -> Tuple[Dict[str, str], List[str]]:
    """The ORCHADOS_* settings (~/robot.env) and the names missing from them;
    a non-empty `robot_id` (the node parameter) wins over the variable."""
    values = {name: (environ.get(name) or "").strip() for name in ENV}
    if robot_id.strip():
        values["ORCHADOS_ROBOT_ID"] = robot_id.strip()
    return values, [name for name in ENV if not values[name]]


def clock_synced() -> Optional[bool]:
    """Whether the kernel thinks the clock is synchronised (chrony/NTP clear
    STA_UNSYNC); None when it cannot tell. adjtimex with modes = 0 only reads."""
    try:
        libc = ctypes.CDLL(ctypes.util.find_library("c") or "libc.so.6", use_errno=True)
        timex = ctypes.create_string_buffer(512)     # > sizeof(struct timex), all zero
        state = libc.adjtimex(timex)
    except (OSError, AttributeError):
        return None
    if state < 0:
        return None
    return state != _TIME_ERROR
