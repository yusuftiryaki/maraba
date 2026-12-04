"""The agent's link to orchadOS: Supabase Auth + PostgREST RPC, and the live
Realtime channel. ROS-free; stdlib urllib for HTTP.

The durable path is the robot_* RPCs (orchadOS docs/arayuzler.md, "Robot
görev protokolü"): each takes the protocol message under the server
function's argument name, robot_fetch_order takes none. The live path is the
private Realtime channel robot:<robot_id> (realtime.RealtimeClient): states
out, instant_action and order_available in. It is best effort; anything that
matters also goes through an RPC.

Errors are TransportError. `retryable` tells the caller whether to keep the
message (outbox) and try again later. Only an error about the message itself
is final:
  * the robot_* functions' refusals of this message, whatever the HTTP status
    (PostgREST {code, message, details, hint}): 22023 invalid_input and
    P0001 invalid_status (400), P0002 not_found (500) — FINAL_CODES, not
    retryable. Sending it again cannot help.
  * everything else is retryable: network errors, timeouts, 5xx; a failed
    login or refresh, and a 401 that survives one refresh and retry; 42501
    (the robot deactivated, or not its order's org: an ops decision that can
    be undone); PGRST202 / 404 (function not found — PostgREST answers that
    while it reloads its schema cache after a migration); and any other 4xx.
    None of these is the message's fault, and dropping it would drop the
    whole backlog behind it — track chunks, an order_result.

Threads: the RPC methods are meant for one worker thread; the token is also
read from the Realtime thread, so token state is behind a lock.
"""

from __future__ import annotations

import json
import logging
import socket
import threading
import time
import urllib.error
import urllib.request
from http.client import HTTPException
from typing import Any, Callable, Dict, Optional, Protocol

from robot_fleet_agent.realtime import RealtimeClient

_LOG = logging.getLogger(__name__)

# Refresh the access token this long before it expires.
REFRESH_MARGIN_S = 120.0
LIVE_STATE_EVENT = "state"
LIVE_SIGNAL_EVENT = "video_signal"
SNAPSHOT_BUCKET = "robot-snapshots"
# The robot_* functions' refusals of the message itself (raise ... using
# errcode): the only final errors, whatever the HTTP status. PostgREST answers
# P0002 with 500, not 404.
FINAL_CODES = frozenset({"22023", "P0001", "P0002"})


class TransportError(Exception):
    """A failed call. `status` is the HTTP status (None: no answer);
    `code`, `message`, `details`, `hint` are PostgREST's error fields."""

    def __init__(self, message: str, retryable: bool, status: Optional[int] = None,
                 code: Optional[str] = None, details: Optional[str] = None,
                 hint: Optional[str] = None):
        where = [] if status is None else ["HTTP %d" % status]
        where += [c for c in (code, details) if c]
        super().__init__(message + (" (%s)" % ", ".join(where) if where else ""))
        self.message = message
        self.retryable = retryable
        self.status = status
        self.code = code
        self.details = details
        self.hint = hint


class Transport(Protocol):
    def fetch_order(self) -> dict: ...
    def ack_order(self, m: dict) -> None: ...
    def report_state(self, m: dict) -> None: ...
    def append_track(self, m: dict) -> None: ...
    def ack_action(self, m: dict) -> None: ...
    def report_snapshot(self, m: dict) -> None: ...
    def report_camera_result(self, m: dict) -> None: ...
    def finish_order(self, m: dict) -> None: ...
    def publish_live(self, m: dict) -> None: ...
    def set_live_handler(self, h: Callable[[str, dict], None]) -> None: ...
    def live_connected(self) -> bool: ...
    def live_joins(self) -> int: ...
    def close(self) -> None: ...


class _HttpAnswer(Exception):
    """Internal: a non-2xx answer."""

    def __init__(self, status: int, body: Any, text: str):
        super().__init__(status)
        self.status, self.body, self.text = status, body, text


class SupabaseTransport:
    """Transport over Supabase. Nothing touches the network before the first
    call (or, with a known robot_id and live on, before the channel asks for a
    token from its own thread)."""

    def __init__(self, url: str, anon_key: str, email: str, password: str,
                 robot_id: Optional[str] = None, live: bool = True,
                 clock: Callable[[], float] = time.time, timeout_s: float = 10.0,
                 *, realtime_factory: Optional[Callable[..., Any]] = None):
        self._url = url.rstrip("/")
        self._anon_key = anon_key
        self._email = email
        self._password = password
        self._robot_id = robot_id
        self._live = live
        self._clock = clock
        self._timeout_s = timeout_s
        self._realtime_factory = realtime_factory or RealtimeClient
        self._auth_lock = threading.Lock()
        self._access_token: Optional[str] = None
        self._refresh_token: Optional[str] = None
        self._renew_at = 0.0
        self._handler: Optional[Callable[[str, dict], None]] = None
        self._realtime: Optional[Any] = None
        self._closed = False
        if robot_id is not None:
            self._start_live()

    @property
    def robot_id(self) -> Optional[str]:
        return self._robot_id

    # --- RPCs -----------------------------------------------------------------

    def fetch_order(self) -> dict:
        result = self._rpc("robot_fetch_order", {})
        if not isinstance(result, dict):
            raise TransportError("robot_fetch_order: unexpected answer", retryable=True)
        if self._robot_id is None:
            self._learn_robot_id(result)
        return result

    def ack_order(self, m: dict) -> None:
        self._rpc("robot_ack_order", {"p_ack": m})

    def report_state(self, m: dict) -> None:
        self._rpc("robot_report_state", {"p_state": m})

    def append_track(self, m: dict) -> None:
        self._rpc("robot_append_track", {"p_chunk": m})

    def ack_action(self, m: dict) -> None:
        self._rpc("robot_ack_action", {"p_result": m})

    def finish_order(self, m: dict) -> None:
        self._rpc("robot_finish_order", {"p_result": m})

    # --- camera (orchadOS docs/arayuzler.md "Kamera") ---------------------------

    def report_snapshot(self, m: dict) -> None:
        self._rpc("robot_report_snapshot", {"p_snapshot": m})

    def report_camera_result(self, m: dict) -> None:
        self._rpc("robot_report_camera_result", {"p_result": m})

    def upload_snapshot(self, path: str, data: bytes) -> None:
        """PUT-once a JPEG into robot-snapshots/<path> with the robot's own
        account. The name is the content's hash: an object already there is
        this very photo, so "already exists" is a success."""
        token = self._token(force_refresh=False)
        url = "/storage/v1/object/%s/%s" % (SNAPSHOT_BUCKET, path)
        headers = {"Content-Type": "image/jpeg", "x-upsert": "false",
                   "Cache-Control": "max-age=3600"}
        try:
            self._send(url, data, token, headers)
        except _HttpAnswer as err:
            body = err.body if isinstance(err.body, dict) else {}
            text = " ".join(str(body.get(k) or "") for k in ("error", "message", "statusCode"))
            if err.status == 409 or "exists" in text.lower() or "Duplicate" in text \
                    or str(body.get("statusCode")) == "409":
                return
            raise TransportError("upload refused: %s" % (text.strip() or err.text[:200]),
                                 retryable=True, status=err.status) from None

    def video_ice(self, session_id: str) -> dict:
        """robot-video `ice`: {session_id, expires_at, ice_servers} while the
        session is open. TransportError with status 409 or 404: it is over."""
        token = self._token(force_refresh=False)
        try:
            answer = self._post("/functions/v1/robot-video",
                                {"action": "ice", "session_id": session_id}, token)
        except _HttpAnswer as err:
            raise TransportError("robot-video ice refused", retryable=err.status >= 500,
                                 status=err.status) from None
        if not isinstance(answer, dict) or not isinstance(answer.get("ice_servers"), list):
            raise TransportError("robot-video ice: unexpected answer", retryable=True)
        return answer

    def publish_signal(self, m: dict) -> None:
        """The robot's video_signal (answer, bye) on its channel; best effort."""
        channel = self._realtime
        if channel is None:
            return
        try:
            channel.send(LIVE_SIGNAL_EVENT, m)
        except Exception:  # best effort: the browser times out and says so
            _LOG.debug("live signal failed", exc_info=True)

    # --- live -----------------------------------------------------------------

    def publish_live(self, m: dict) -> None:
        channel = self._realtime
        if channel is None:
            return
        try:
            channel.send(LIVE_STATE_EVENT, m)
        except Exception:  # best effort: the RPC path carries what matters
            _LOG.debug("live publish failed", exc_info=True)

    def set_live_handler(self, h: Callable[[str, dict], None]) -> None:
        self._handler = h

    def live_connected(self) -> bool:
        channel = self._realtime
        return bool(channel is not None and channel.connected)

    def live_joins(self) -> int:
        """How often the channel has joined; fetch when it changes (spec §5.4:
        on every reconnect — broadcasts sent meanwhile are lost)."""
        channel = self._realtime
        return int(channel.joins) if channel is not None else 0

    def close(self) -> None:
        self._closed = True
        channel, self._realtime = self._realtime, None
        if channel is not None:
            channel.stop()

    def _learn_robot_id(self, result: Dict[str, Any]) -> None:
        candidates = [result.get("order")] + list(result.get("commands") or [])
        for message in candidates:
            if isinstance(message, dict) and isinstance(message.get("robot_id"), str) \
                    and message["robot_id"]:
                self._robot_id = message["robot_id"]
                _LOG.info("robot_id learned from the server: %s", self._robot_id)
                self._start_live()
                return

    def _start_live(self) -> None:
        if not self._live or self._realtime is not None or self._closed:
            return
        self._realtime = self._realtime_factory(
            self._url, self._anon_key, "robot:" + self._robot_id,
            token=self.access_token, on_event=self._on_live_event)
        self._realtime.start()

    def _on_live_event(self, event: str, payload: dict) -> None:
        handler = self._handler
        if handler is not None:
            handler(event, payload)

    # --- auth -----------------------------------------------------------------

    def access_token(self) -> str:
        """The access token, renewed REFRESH_MARGIN_S before it expires (logs
        in or refreshes when needed). Thread-safe; the channel calls it too."""
        return self._token(force_refresh=False)

    def _token(self, force_refresh: bool, stale: Optional[str] = None) -> str:
        changed = False
        with self._auth_lock:
            due = self._access_token is None or self._clock() >= self._renew_at
            # Another thread may already have replaced the refused token.
            if force_refresh and stale is not None and self._access_token != stale:
                force_refresh = False
            if due or force_refresh:
                previous = self._access_token
                self._renew()
                changed = previous is not None and self._access_token != previous
            token = self._access_token
        if changed and self._realtime is not None:
            self._realtime.update_token()
        return token

    def _renew(self) -> None:
        """Refresh, or log in when there is nothing to refresh or it was refused."""
        if self._refresh_token is not None:
            try:
                self._grant("refresh_token", {"refresh_token": self._refresh_token})
                return
            except TransportError as err:
                if err.status is None or err.status >= 500:
                    raise
                _LOG.warning("token refresh refused (%s); logging in again", err)
                self._refresh_token = None
        self._grant("password", {"email": self._email, "password": self._password})

    def _grant(self, grant_type: str, body: Dict[str, Any]) -> None:
        started = self._clock()
        try:
            answer = self._post("/auth/v1/token?grant_type=" + grant_type, body, token=None)
        except _HttpAnswer as err:
            body = err.body if isinstance(err.body, dict) else {}
            detail = (body.get("error_description") or body.get("msg") or body.get("message")
                      or err.text[:200])
            raise TransportError("auth %s refused: %s" % (grant_type, detail),
                                 retryable=True, status=err.status) from None
        try:
            access = answer["access_token"]
            refresh = answer["refresh_token"]
            expires_in = float(answer["expires_in"])
        except (TypeError, KeyError, ValueError):
            raise TransportError("auth %s: unexpected answer" % grant_type, retryable=True) from None
        # Our own clock and the server's lifetime: the robot's clock may be off.
        # A lifetime not longer than the margin is renewed at half-life.
        margin = REFRESH_MARGIN_S if expires_in > REFRESH_MARGIN_S else expires_in / 2
        self._access_token, self._refresh_token = access, refresh
        self._renew_at = started + expires_in - margin

    # --- HTTP -----------------------------------------------------------------

    def _rpc(self, name: str, body: Dict[str, Any]) -> Any:
        token = self._token(force_refresh=False)
        try:
            return self._post("/rest/v1/rpc/" + name, body, token)
        except _HttpAnswer as err:
            if err.status != 401:
                raise self._error(name, err) from None
        token = self._token(force_refresh=True, stale=token)
        try:
            return self._post("/rest/v1/rpc/" + name, body, token)
        except _HttpAnswer as err:
            error = self._error(name, err)
            if err.status == 401:
                error.retryable = True
            raise error from None

    @staticmethod
    def _error(name: str, err: _HttpAnswer) -> TransportError:
        body = err.body if isinstance(err.body, dict) else {}
        return TransportError(
            body.get("message") or err.text[:200] or "%s refused" % name,
            retryable=body.get("code") not in FINAL_CODES,
            status=err.status, code=body.get("code"), details=body.get("details"),
            hint=body.get("hint"))

    def _post(self, path: str, body: Dict[str, Any], token: Optional[str]) -> Any:
        return self._send(path, json.dumps(body).encode(), token,
                          {"Content-Type": "application/json"})

    def _send(self, path: str, data: bytes, token: Optional[str],
              extra: Dict[str, str]) -> Any:
        headers = {"apikey": self._anon_key, "Accept": "application/json",
                   "User-Agent": "robot-fleet-agent", **extra}
        if token is not None:
            headers["Authorization"] = "Bearer " + token
        request = urllib.request.Request(
            self._url + path, data=data, headers=headers, method="POST")
        try:
            with urllib.request.urlopen(request, timeout=self._timeout_s) as response:
                raw = response.read()
        except urllib.error.HTTPError as err:
            try:
                text = err.read().decode("utf-8", "replace")
            except (OSError, HTTPException):
                text = ""
            finally:
                err.close()
            try:
                parsed = json.loads(text) if text else None
            except ValueError:
                parsed = None
            raise _HttpAnswer(err.code, parsed, text) from None
        except (urllib.error.URLError, socket.timeout, OSError, HTTPException) as err:
            raise TransportError("%s: %s" % (path.split("?")[0], err), retryable=True) from None
        if not raw.strip():
            return None
        try:
            return json.loads(raw)
        except ValueError:
            raise TransportError("%s: answer is not JSON" % path, retryable=True) from None
