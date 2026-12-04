"""FakeCenter: a stand-in for orchadOS's Supabase, for tests. ROS-free.

An http.server on 127.0.0.1 (ephemeral port, own thread) that answers the two
things SupabaseTransport talks to:

  * Auth: POST /auth/v1/token?grant_type=password|refresh_token. Opaque
    tokens; `expires_in` is settable; a refresh token is used once (rotation).
  * PostgREST: POST /rest/v1/rpc/robot_* with the server functions' argument
    names (robot_fetch_order takes {}; the others p_ack, p_state, p_chunk,
    p_result). Wrong names are PGRST202 (404) like PostgREST.

Behind the RPCs an in-memory model of orders, commands, states and chunks
follows the server functions (orchadOS supabase/migrations/*_robot_rpc.sql)
closely enough for the agent: order_ack, finish_order and action_result
change statuses, a closed order fails its pending commands (order_closed),
errors come back as PostgREST JSON {code, message, details, hint} with the
server's codes and PostgREST's statuses (22023 400, P0001 400, P0002 500).
Inputs are checked like the server does where a wrong robot would otherwise
pass here and fail there: a state's `ts` (ISO 8601 with a zone) and each
track point ([t, lat -90..90, lon -180..180, work: bool]).

Camera (additive): the fetch answer carries snapshot_prefix and the pending
camera_requests (put_camera_request); POST /storage/v1/object/robot-snapshots/
<path> stores an object once (a second upload of the same path is the
storage API's "already exists"); robot_report_snapshot checks the object and
its size; robot_report_camera_result is recorded; POST
/functions/v1/robot-video {"action": "ice"} answers for an open session
(open_video_session), 409 otherwise.

It is installed with the package (not under test/) because robot_sim's stack
tests import it too. No Realtime: those tests run the agent with live off.
"""

from __future__ import annotations

import json
import re
import threading
import time
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any, Callable, Dict, List, Optional, Tuple
from urllib.parse import parse_qs, urlsplit

_OPEN = frozenset({"dispatched", "accepted", "running", "paused"})
_OUTCOMES = frozenset({"done", "failed", "aborted"})
_MISSION_STATES = frozenset({
    "received", "starting", "running", "paused", "charging", "done", "failed", "aborted", "idle"})

# rpc name -> the one argument it takes (None: no arguments).
RPC_ARGS: Dict[str, Optional[str]] = {
    "robot_fetch_order": None,
    "robot_ack_order": "p_ack",
    "robot_report_state": "p_state",
    "robot_append_track": "p_chunk",
    "robot_ack_action": "p_result",
    "robot_finish_order": "p_result",
    "robot_report_snapshot": "p_snapshot",
    "robot_report_camera_result": "p_result",
}

SNAPSHOT_BUCKET_PATH = "/storage/v1/object/robot-snapshots/"
ORG_ID = "33333333-3333-4333-8333-333333333333"


# The server's private.robot_json_ts: an ISO 8601 date-time with a zone.
_TS = re.compile(r"^\d{4}-\d\d-\d\dT\d\d:\d\d:\d\d(\.\d+)?(Z|[+-]\d\d:?\d\d)$")


def _ts_ok(value: Any) -> bool:
    if not isinstance(value, str) or not _TS.match(value):
        return False
    try:
        datetime.fromisoformat(value.replace("Z", "+00:00"))
    except ValueError:
        return False
    return True


def _number(value: Any) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool)


def _point_ok(p: Any) -> bool:
    """The server's private.robot_track_point_ok: [t, lat, lon, work]."""
    return (isinstance(p, list) and len(p) == 4 and _number(p[0]) and _number(p[1])
            and _number(p[2]) and isinstance(p[3], bool)
            and -90 <= p[1] <= 90 and -180 <= p[2] <= 180)


class _RpcError(Exception):
    def __init__(self, status: int, code: str, message: str, details: Optional[str] = None):
        super().__init__(message)
        self.status, self.code, self.message, self.details = status, code, message, details


def _invalid(details: str) -> _RpcError:
    return _RpcError(400, "22023", "invalid_input", details)


def _not_found() -> _RpcError:
    # PostgREST has no status for P0002 (no_data_found): 500, like the real one.
    return _RpcError(500, "P0002", "not_found")


def _invalid_status() -> _RpcError:
    return _RpcError(400, "P0001", "invalid_status")


class FakeCenter:
    """Use as a context manager, or start() / stop()."""

    def __init__(self, robot_id: str = "11111111-1111-4111-8111-111111111111",
                 email: str = "robot@example.com", password: str = "orchados-dev",
                 anon_key: str = "fake-anon-key", expires_in: int = 3600):
        self.robot_id = robot_id
        self.email = email
        self.password = password
        self.anon_key = anon_key
        self.expires_in = expires_in
        # (rpc name, request body, bearer token used) for every RPC request,
        # failed ones included, in arrival order.
        self.calls: List[Tuple[str, Dict[str, Any], str]] = []
        # (grant_type, request body) for every auth request.
        self.auth_calls: List[Tuple[str, Dict[str, Any]]] = []
        # What the robot reported (accepted by the model).
        self.acks: List[Dict[str, Any]] = []
        self.states: List[Dict[str, Any]] = []       # every state with a higher seq
        self.chunks: Dict[Tuple[str, int], Dict[str, Any]] = {}
        self.action_results: List[Dict[str, Any]] = []
        self.results: List[Dict[str, Any]] = []
        # Camera: uploaded objects (path -> bytes), snapshot and camera_result
        # messages, pending requests, open video sessions (id -> expires_at).
        self.objects: Dict[str, bytes] = {}
        self.snapshots: Dict[str, Dict[str, Any]] = {}
        self.camera_results: List[Dict[str, Any]] = []
        self._camera_requests: List[Dict[str, Any]] = []
        self.video_sessions: Dict[str, str] = {}
        self._orders: Dict[str, Dict[str, Any]] = {}     # id -> {"message", "status"}
        self._commands: Dict[str, Dict[str, Any]] = {}   # id -> {"message", "status"}
        self._access: Dict[str, float] = {}              # token -> expiry (time.time)
        self._refresh: set = set()
        self._serial = 0
        self._failures: List[Tuple[int, Dict[str, Any]]] = []
        self._lock = threading.Lock()
        self._changed = threading.Condition(self._lock)
        self._server: Optional[ThreadingHTTPServer] = None
        self._thread: Optional[threading.Thread] = None

    # --- lifecycle ------------------------------------------------------------

    def start(self) -> "FakeCenter":
        center = self

        class Handler(BaseHTTPRequestHandler):
            protocol_version = "HTTP/1.1"

            def do_POST(self):  # noqa: N802 (http.server's name)
                center._serve(self)

            def log_message(self, fmt, *args):  # quiet
                pass

        self._server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        self._server.daemon_threads = True
        self._thread = threading.Thread(
            target=self._server.serve_forever, kwargs={"poll_interval": 0.05}, daemon=True)
        self._thread.start()
        return self

    def stop(self) -> None:
        if self._server is not None:
            self._server.shutdown()
            self._server.server_close()
            self._server = None

    def __enter__(self) -> "FakeCenter":
        return self.start()

    def __exit__(self, *exc) -> None:
        self.stop()

    @property
    def url(self) -> str:
        assert self._server is not None, "not started"
        return "http://127.0.0.1:%d" % self._server.server_address[1]

    # --- test controls --------------------------------------------------------

    def fail_next(self, n: int, status: int, code: Optional[str] = None,
                  message: Optional[str] = None, details: Optional[str] = None) -> None:
        """The next n RPC requests get `status` with a PostgREST error body."""
        body = {"code": code or ("PGRST301" if status == 401 else "XX000"),
                "message": message or ("fake failure %d" % status),
                "details": details, "hint": None}
        with self._lock:
            self._failures.extend([(status, body)] * n)

    def revoke_tokens(self) -> None:
        """Every access and refresh token issued so far stops working."""
        with self._lock:
            self._access.clear()
            self._refresh.clear()

    def put_order(self, order: Dict[str, Any]) -> None:
        """A dispatched order (the order message, as robot_fetch_order returns it)."""
        with self._lock:
            if any(o["status"] in _OPEN for o in self._orders.values()):
                raise ValueError("robot_busy: an order is still open")
            self._orders[order["order_id"]] = {"message": dict(order), "status": "dispatched"}
            self._changed.notify_all()

    def add_command(self, command: Dict[str, Any]) -> None:
        """A pending instant_action (the message, as robot_fetch_order returns it)."""
        with self._lock:
            self._commands[command["action_id"]] = {"message": dict(command), "status": "pending"}
            self._changed.notify_all()

    def put_camera_request(self, message: Dict[str, Any]) -> None:
        with self._lock:
            self._camera_requests.append(message)
            self._changed.notify_all()

    def open_video_session(self, session_id: str, expires_at: str) -> None:
        with self._lock:
            self.video_sessions[session_id] = expires_at

    def close_video_session(self, session_id: str) -> None:
        with self._lock:
            self.video_sessions.pop(session_id, None)

    @property
    def snapshot_prefix(self) -> str:
        return "%s/%s/" % (ORG_ID, self.robot_id)

    def order_status(self, order_id: str) -> Optional[str]:
        with self._lock:
            order = self._orders.get(order_id)
            return None if order is None else order["status"]

    def command_status(self, action_id: str) -> Optional[str]:
        with self._lock:
            command = self._commands.get(action_id)
            return None if command is None else command["status"]

    def wait_for(self, predicate: Callable[["FakeCenter"], bool], timeout: float) -> bool:
        """Block until predicate(self) holds (checked after every RPC) or timeout."""
        end = time.monotonic() + timeout
        while True:
            if predicate(self):
                return True
            left = end - time.monotonic()
            if left <= 0:
                return False
            with self._changed:
                self._changed.wait(min(left, 0.2))

    # --- HTTP -----------------------------------------------------------------

    def _serve(self, request: BaseHTTPRequestHandler) -> None:
        parts = urlsplit(request.path)
        length = int(request.headers.get("Content-Length") or 0)
        raw = request.rfile.read(length) if length else b""
        if parts.path.startswith(SNAPSHOT_BUCKET_PATH):
            return self._reply(request, *self._upload(request, parts.path, raw))
        try:
            body = json.loads(raw) if raw else {}
        except ValueError:
            return self._reply(request, 400, {"code": "PGRST102", "message": "invalid JSON"})
        if request.headers.get("apikey") != self.anon_key:
            return self._reply(request, 401, {"message": "Invalid API key"})
        if parts.path == "/auth/v1/token":
            grant = parse_qs(parts.query).get("grant_type", [""])[0]
            status, answer = self._auth(grant, body)
            return self._reply(request, status, answer)
        if parts.path == "/functions/v1/robot-video":
            return self._reply(request, *self._video(request, body))
        prefix = "/rest/v1/rpc/"
        if not parts.path.startswith(prefix):
            return self._reply(request, 404, {"message": "no route"})
        if not (request.headers.get("Content-Type") or "").startswith("application/json"):
            return self._reply(request, 415, {"code": "PGRST107", "message": "content type"})
        name = parts.path[len(prefix):]
        authorization = request.headers.get("Authorization") or ""
        token = authorization[len("Bearer "):] if authorization.startswith("Bearer ") else ""
        status, answer = self._rpc(name, body, token)
        self._reply(request, status, answer)

    @staticmethod
    def _reply(request: BaseHTTPRequestHandler, status: int, answer: Any) -> None:
        data = b"" if status == 204 else json.dumps(answer).encode()
        request.send_response(status)
        if data:
            request.send_header("Content-Type", "application/json")
        request.send_header("Content-Length", str(len(data)))
        request.end_headers()
        request.wfile.write(data)

    # --- auth -----------------------------------------------------------------

    def _auth(self, grant: str, body: Dict[str, Any]) -> Tuple[int, Dict[str, Any]]:
        with self._lock:
            self.auth_calls.append((grant, body))
            if grant == "password":
                if body.get("email") != self.email or body.get("password") != self.password:
                    return 400, {"error": "invalid_grant",
                                 "error_description": "Invalid login credentials"}
            elif grant == "refresh_token":
                refresh = body.get("refresh_token")
                if refresh not in self._refresh:
                    return 400, {"error": "invalid_grant",
                                 "error_description": "Invalid Refresh Token"}
                self._refresh.discard(refresh)
            else:
                return 400, {"error": "unsupported_grant_type"}
            self._serial += 1
            access = "fake-access-%d" % self._serial
            refresh = "fake-refresh-%d" % self._serial
            now = time.time()
            self._access[access] = now + self.expires_in
            self._refresh.add(refresh)
            return 200, {"access_token": access, "token_type": "bearer",
                         "expires_in": self.expires_in, "expires_at": int(now + self.expires_in),
                         "refresh_token": refresh, "user": {"email": self.email}}

    # --- RPC ------------------------------------------------------------------

    def _rpc(self, name: str, body: Dict[str, Any], token: str) -> Tuple[int, Any]:
        with self._lock:
            self.calls.append((name, body, token))
            try:
                if self._failures:
                    status, error = self._failures.pop(0)
                    return status, error
                expiry = self._access.get(token)
                if expiry is None or expiry <= time.time():
                    return 401, {"code": "PGRST301", "message": "JWT expired or invalid",
                                 "details": None, "hint": None}
                arg = RPC_ARGS.get(name, "?")
                given = sorted(body) if isinstance(body, dict) else []
                if name not in RPC_ARGS or given != ([] if arg is None else [arg]):
                    return 404, {"code": "PGRST202",
                                 "message": "Could not find the function public.%s(%s)"
                                            % (name, ", ".join(given)),
                                 "details": None, "hint": None}
                try:
                    if arg is None:
                        return 200, getattr(self, "_" + name)()
                    getattr(self, "_" + name)(body[arg])
                    return 204, None
                except _RpcError as err:
                    return err.status, {"code": err.code, "message": err.message,
                                        "details": err.details, "hint": None}
            finally:
                self._changed.notify_all()

    def _own(self, message: Any, what: str) -> Dict[str, Any]:
        if not isinstance(message, dict) or message.get("schema") != "orchados.robot/1":
            raise _invalid(what)
        return message

    def _robot_fetch_order(self) -> Dict[str, Any]:
        order = next((o["message"] for o in self._orders.values() if o["status"] in _OPEN), None)
        answered = {m.get("request_id") for m in self.snapshots.values()} | \
            {m.get("request_id") for m in self.camera_results}
        return {"order": order,
                "commands": [c["message"] for c in self._commands.values()
                             if c["status"] == "pending"],
                "snapshot_prefix": self.snapshot_prefix,
                "camera_requests": [r for r in self._camera_requests
                                    if r.get("request_id") not in answered]}

    # --- camera ---------------------------------------------------------------

    def _bearer_ok(self, request: BaseHTTPRequestHandler) -> bool:
        authorization = request.headers.get("Authorization") or ""
        token = authorization[len("Bearer "):] if authorization.startswith("Bearer ") else ""
        expiry = self._access.get(token)
        return expiry is not None and expiry > time.time()

    def _upload(self, request: BaseHTTPRequestHandler, path: str,
                raw: bytes) -> Tuple[int, Dict[str, Any]]:
        with self._lock:
            if request.headers.get("apikey") != self.anon_key or not self._bearer_ok(request):
                return 400, {"statusCode": "403", "error": "Unauthorized", "message": "jwt"}
            name = path[len(SNAPSHOT_BUCKET_PATH):]
            if not name.startswith(self.snapshot_prefix) or \
                    request.headers.get("Content-Type") != "image/jpeg":
                return 400, {"statusCode": "403", "error": "Unauthorized",
                             "message": "new row violates row-level security policy"}
            if name in self.objects:
                return 400, {"statusCode": "409", "error": "Duplicate",
                             "message": "The resource already exists"}
            self.objects[name] = raw
            self._changed.notify_all()
            return 200, {"Key": "robot-snapshots/" + name}

    def _video(self, request: BaseHTTPRequestHandler, body: Any) -> Tuple[int, Dict[str, Any]]:
        with self._lock:
            if not self._bearer_ok(request):
                return 401, {"error": "unauthorized"}
            session = body.get("session_id") if isinstance(body, dict) else None
            if not isinstance(body, dict) or body.get("action") != "ice":
                return 400, {"error": "invalid_input"}
            expires = self.video_sessions.get(session)
            if expires is None:
                return 409, {"error": "invalid_status"}
            return 200, {"session_id": session, "expires_at": expires,
                         "ice_servers": [{"urls": ["stun:stun.cloudflare.com:3478"]}]}

    def _robot_report_snapshot(self, message: Any) -> None:
        m = self._own(message, "snapshot")
        sha = m.get("sha256")
        path = "%s%s.jpg" % (self.snapshot_prefix, sha)
        if path not in self.objects or len(self.objects[path]) != m.get("bytes"):
            raise _invalid("object")
        if m.get("kind") not in ("front", "pano360") or \
                (m.get("reason") == "requested") != (m.get("request_id") is not None):
            raise _invalid("snapshot")
        self.snapshots.setdefault(m["snapshot_id"], m)

    def _robot_report_camera_result(self, message: Any) -> None:
        m = self._own(message, "camera_result")
        if m.get("ok") is not False or not isinstance(m.get("message"), str):
            raise _invalid("camera_result")
        self.camera_results.append(m)

    def _close_commands(self, order_id: str) -> None:
        for command in self._commands.values():
            if command["status"] == "pending" and command["message"].get("order_id") == order_id:
                command["status"] = "failed"
                command["result"] = {"ok": False, "message": "order_closed"}

    def _robot_ack_order(self, ack: Any) -> None:
        ack = self._own(ack, "ack")
        accepted = ack.get("accepted")
        if not isinstance(accepted, bool) or not isinstance(ack.get("order_id"), str):
            raise _invalid("ack")
        if accepted:
            width = ack.get("work_width_m")
            if isinstance(width, bool) or not isinstance(width, (int, float)) or not 0 < width <= 5:
                raise _invalid("work_width_m")
        order = self._orders.get(ack["order_id"])
        if order is None:
            raise _not_found()
        if order["status"] != "dispatched":
            if accepted == (order["status"] != "rejected"):
                return
            raise _invalid_status()
        self.acks.append(ack)
        if accepted:
            order["status"] = "accepted"
        else:
            order["status"] = "rejected"
            self._close_commands(ack["order_id"])

    def _robot_report_state(self, state: Any) -> None:
        state = self._own(state, "state")
        seq = state.get("seq")
        if (isinstance(seq, bool) or not isinstance(seq, int) or seq < 0
                or not _ts_ok(state.get("ts"))
                or state.get("mission_state") not in _MISSION_STATES):
            raise _invalid("state")
        if self.states and self.states[-1]["seq"] >= seq:
            return
        self.states.append(state)
        order = self._orders.get(state.get("order_id") or "")
        if order is None or order["status"] not in _OPEN:
            return
        status = {"starting": "running", "running": "running", "charging": "running",
                  "paused": "paused"}.get(state["mission_state"])
        if status is not None:
            order["status"] = status

    def _robot_append_track(self, chunk: Any) -> None:
        chunk = self._own(chunk, "track")
        seq = chunk.get("chunk_seq")
        points = chunk.get("points")
        if (isinstance(seq, bool) or not isinstance(seq, int) or seq < 0
                or not isinstance(points, list) or len(points) > 600
                or not all(_point_ok(p) for p in points)):
            raise _invalid("track")
        if chunk.get("order_id") not in self._orders:
            raise _not_found()
        self.chunks.setdefault((chunk["order_id"], seq), chunk)

    def _robot_ack_action(self, result: Any) -> None:
        result = self._own(result, "action_result")
        if not isinstance(result.get("ok"), bool) or not isinstance(result.get("action_id"), str):
            raise _invalid("action_result")
        command = self._commands.get(result["action_id"])
        if command is None:
            raise _not_found()
        if command["status"] != "pending":
            return
        self.action_results.append(result)
        command["status"] = "ok" if result["ok"] else "failed"
        command["result"] = result

    def _robot_finish_order(self, result: Any) -> None:
        result = self._own(result, "result")
        last = result.get("last_chunk_seq")
        if (result.get("outcome") not in _OUTCOMES or isinstance(last, bool)
                or not isinstance(last, int) or last < -1):
            raise _invalid("result")
        order = self._orders.get(result.get("order_id") or "")
        if order is None:
            raise _not_found()
        if order["status"] not in _OPEN:
            if order["status"] == result["outcome"]:
                return
            raise _invalid_status()
        self.results.append(result)
        order["status"] = result["outcome"]
        self._close_commands(result["order_id"])
