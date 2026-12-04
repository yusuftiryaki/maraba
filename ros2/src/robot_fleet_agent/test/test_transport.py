"""Transport: Supabase Auth + PostgREST RPC against FakeCenter, and the
Realtime client's frames and loop against a local Phoenix stand-in. ROS-free;
the only sockets are on 127.0.0.1."""

import asyncio
import json
import os
import threading
import time

import pytest

from robot_fleet_agent.fake_center import FakeCenter
from robot_fleet_agent.protocol import PROTOCOL_DIR
from robot_fleet_agent.realtime import (
    RealtimeClient, access_token_frame, broadcast_frame, heartbeat_frame, join_frame,
    websocket_url)
from robot_fleet_agent.transport import SupabaseTransport, TransportError

ROBOT = "11111111-1111-4111-8111-111111111111"
ORDER = "22222222-2222-4222-8222-222222222222"
ACTION = "33333333-3333-4333-8333-333333333333"


def vector(name):
    with open(os.path.join(PROTOCOL_DIR, "vectors", "valid", name), encoding="utf-8") as handle:
        return json.load(handle)


class FakeClock:
    def __init__(self, now=1000.0):
        self.now = now

    def __call__(self):
        return self.now


class FakeRealtime:
    """Stands in for RealtimeClient: records what the transport does with it."""

    made = []

    def __init__(self, url, anon_key, topic, token, on_event):
        self.url, self.anon_key, self.topic = url, anon_key, topic
        self.token, self.on_event = token, on_event
        self.started = self.stopped = False
        self.token_updates = 0
        self.sent = []
        self.connected = False
        self.joins = 0
        self.fail_send = False
        FakeRealtime.made.append(self)

    def start(self):
        self.started = True

    def stop(self):
        self.stopped = True

    def update_token(self):
        self.token_updates += 1

    def send(self, event, payload):
        if self.fail_send:
            raise RuntimeError("socket gone")
        self.sent.append((event, payload))
        return self.connected


@pytest.fixture
def center():
    with FakeCenter(robot_id=ROBOT) as fake:
        yield fake


@pytest.fixture(autouse=True)
def _reset_fake_realtime():
    FakeRealtime.made = []


def core(fetched):
    """The fetch answer without its camera part (FakeCenter sends one)."""
    return {k: v for k, v in fetched.items() if k in ("order", "commands")}


def make(center, **kw):
    kw.setdefault("live", False)
    return SupabaseTransport(center.url, center.anon_key, center.email, center.password, **kw)


# --- RPC ----------------------------------------------------------------------

def test_fetch_and_ack_roundtrip(center):
    center.put_order(vector("order.json"))
    transport = make(center)

    fetched = transport.fetch_order()
    assert fetched["order"]["order_id"] == ORDER
    assert fetched["commands"] == []

    transport.ack_order(vector("order_ack.accepted.json"))
    transport.report_state(vector("state.running.json"))
    transport.append_track(vector("track_chunk.json"))
    center.add_command(vector("instant_action.pause.json"))
    assert [c["action_id"] for c in transport.fetch_order()["commands"]] == [ACTION]
    transport.ack_action(vector("action_result.ok.json"))
    transport.finish_order(vector("order_result.done.json"))

    names = [name for name, _, _ in center.calls]
    assert names == [
        "robot_fetch_order", "robot_ack_order", "robot_report_state", "robot_append_track",
        "robot_fetch_order", "robot_ack_action", "robot_finish_order"]
    bodies = [body for _, body, _ in center.calls]
    assert bodies[0] == {} and bodies[4] == {}
    assert bodies[1] == {"p_ack": vector("order_ack.accepted.json")}
    assert bodies[2] == {"p_state": vector("state.running.json")}
    assert bodies[3] == {"p_chunk": vector("track_chunk.json")}
    assert bodies[5] == {"p_result": vector("action_result.ok.json")}
    assert bodies[6] == {"p_result": vector("order_result.done.json")}
    # One login, the same bearer token throughout.
    assert [grant for grant, _ in center.auth_calls] == ["password"]
    assert len({token for _, _, token in center.calls}) == 1
    # The fake's model moved with the messages.
    assert center.order_status(ORDER) == "done"
    assert center.command_status(ACTION) == "ok"
    assert [s["seq"] for s in center.states] == [42]
    assert list(center.chunks) == [(ORDER, 0)]
    assert core(transport.fetch_order()) == {"order": None, "commands": []}


def test_401_refreshes_once_then_retries(center):
    transport = make(center)
    transport.fetch_order()
    first_token = center.calls[-1][2]

    center.fail_next(1, 401)
    assert core(transport.fetch_order()) == {"order": None, "commands": []}
    assert [grant for grant, _ in center.auth_calls] == ["password", "refresh_token"]
    assert center.calls[-2][2] == first_token          # refused
    assert center.calls[-1][2] != first_token          # retried with the new one

    # Two 401s in a row: one refresh, one retry, then the error.
    center.fail_next(2, 401)
    before = len(center.calls)
    with pytest.raises(TransportError) as err:
        transport.fetch_order()
    assert err.value.status == 401
    assert len(center.calls) == before + 2
    assert [grant for grant, _ in center.auth_calls] == ["password", "refresh_token", "refresh_token"]


def test_refresh_falls_back_to_password_login(center):
    transport = make(center)
    transport.fetch_order()
    center.revoke_tokens()            # access and refresh tokens no longer valid
    assert core(transport.fetch_order()) == {"order": None, "commands": []}
    assert [grant for grant, _ in center.auth_calls] == ["password", "refresh_token", "password"]


def test_token_refreshed_before_expiry_and_sent_to_channel(center):
    center.expires_in = 180
    clock = FakeClock()
    transport = make(center, robot_id=ROBOT, live=True, clock=clock,
                     realtime_factory=FakeRealtime)
    (channel,) = FakeRealtime.made
    assert channel.started and channel.topic == "robot:" + ROBOT
    assert (channel.url, channel.anon_key) == (center.url, center.anon_key)

    transport.fetch_order()
    first_token = center.calls[-1][2]
    assert channel.token() == first_token
    updates = channel.token_updates

    clock.now += 50                   # 130 s left: still good
    transport.fetch_order()
    assert center.calls[-1][2] == first_token
    assert channel.token_updates == updates

    clock.now += 20                   # 110 s left: inside the 120 s margin
    transport.fetch_order()
    second_token = center.calls[-1][2]
    assert second_token != first_token
    assert center.auth_calls[-1][0] == "refresh_token"
    assert channel.token_updates == updates + 1
    assert channel.token() == second_token

    transport.close()
    assert channel.stopped


def test_channel_token_callable_refreshes_on_its_own(center):
    """The channel asks for the token on (re)join and heartbeat; without any
    RPC in between it still gets a fresh one."""
    center.expires_in = 180
    clock = FakeClock()
    make(center, robot_id=ROBOT, live=True, clock=clock, realtime_factory=FakeRealtime)
    (channel,) = FakeRealtime.made
    first = channel.token()                   # logs in
    clock.now += 70
    assert channel.token() != first
    assert [grant for grant, _ in center.auth_calls] == ["password", "refresh_token"]


def test_only_the_messages_own_refusals_are_final(center):
    transport = make(center)
    center.fail_next(1, 503)
    with pytest.raises(TransportError) as err:
        transport.fetch_order()
    assert err.value.retryable and err.value.status == 503

    center.fail_next(1, 400, code="22023", message="invalid_input", details="ack")
    with pytest.raises(TransportError) as err:
        transport.ack_order(vector("order_ack.accepted.json"))
    assert not err.value.retryable
    assert (err.value.status, err.value.code, err.value.message, err.value.details) == (
        400, "22023", "invalid_input", "ack")

    # The fake's own model: an unknown order is not_found. PostgREST answers
    # P0002 with 500; it is still the server's refusal, not retryable.
    with pytest.raises(TransportError) as err:
        transport.finish_order(vector("order_result.done.json"))
    assert not err.value.retryable
    assert (err.value.status, err.value.code, err.value.message) == (500, "P0002", "not_found")

    center.fail_next(1, 400, code="P0001", message="invalid_status")
    with pytest.raises(TransportError) as err:
        transport.ack_order(vector("order_ack.accepted.json"))
    assert not err.value.retryable and err.value.code == "P0001"

    # Not about the message: the robot deactivated (42501), a function not
    # found while PostgREST reloads its schema (PGRST202), any other 4xx.
    # Kept and tried again: dropping them would lose the backlog.
    for status, code in ((403, "42501"), (404, "PGRST202"), (400, "PGRST100"), (409, "23505")):
        center.fail_next(1, status, code=code, message="x")
        with pytest.raises(TransportError) as err:
            transport.report_state(vector("state.running.json"))
        assert err.value.retryable and err.value.code == code, code

    # Nobody listening: a network error, retryable.
    center.stop()
    with pytest.raises(TransportError) as err:
        transport.fetch_order()
    assert err.value.retryable and err.value.status is None


def test_short_lived_token_renewed_at_half_life(center):
    center.expires_in = 60
    clock = FakeClock()
    transport = make(center, clock=clock)
    transport.fetch_order()
    clock.now += 29
    transport.fetch_order()
    assert [grant for grant, _ in center.auth_calls] == ["password"]
    clock.now += 1
    transport.fetch_order()
    assert [grant for grant, _ in center.auth_calls] == ["password", "refresh_token"]


def test_fake_center_refuses_wrong_argument_names(center):
    """PostgREST finds a function by its argument names: the fake does too,
    so the body keys checked above are the ones the server takes."""
    transport = make(center)
    with pytest.raises(TransportError) as err:
        transport._rpc("robot_ack_order", {"ack": vector("order_ack.accepted.json")})
    assert (err.value.status, err.value.code) == (404, "PGRST202")
    with pytest.raises(TransportError) as err:
        transport._rpc("robot_fetch_order", {"p_x": 1})
    assert err.value.code == "PGRST202" and err.value.retryable


def test_login_failure_is_retryable(center):
    """A refused login is not the message's fault: the caller keeps it."""
    transport = SupabaseTransport(center.url, center.anon_key, center.email, "wrong", live=False)
    with pytest.raises(TransportError) as err:
        transport.fetch_order()
    assert err.value.retryable and err.value.status == 400
    assert center.calls == []


def test_robot_id_learned_from_fetch(center):
    transport = make(center, live=True, realtime_factory=FakeRealtime)
    assert transport.robot_id is None
    assert core(transport.fetch_order()) == {"order": None, "commands": []}
    assert transport.robot_id is None and FakeRealtime.made == []
    assert not transport.live_connected()

    center.put_order(vector("order.json"))
    transport.fetch_order()
    assert transport.robot_id == ROBOT
    (channel,) = FakeRealtime.made
    assert channel.started and channel.topic == "robot:" + ROBOT

    transport.fetch_order()                       # learned once, one channel
    assert len(FakeRealtime.made) == 1


def test_robot_id_learned_from_a_command(center):
    center.add_command(vector("instant_action.pause.json"))
    transport = make(center)
    transport.fetch_order()
    assert transport.robot_id == ROBOT


def test_live_handler_and_publish(center):
    transport = make(center, robot_id=ROBOT, live=True, realtime_factory=FakeRealtime)
    (channel,) = FakeRealtime.made
    seen = []
    channel.on_event("instant_action", {"x": 1})  # no handler yet: dropped
    transport.set_live_handler(lambda event, payload: seen.append((event, payload)))
    channel.on_event("instant_action", {"action_id": ACTION})
    assert seen == [("instant_action", {"action_id": ACTION})]

    channel.connected = True
    assert transport.live_connected()
    transport.publish_live(vector("state.running.json"))
    assert channel.sent == [("state", vector("state.running.json"))]
    channel.fail_send = True
    transport.publish_live(vector("state.running.json"))   # swallowed

    off = make(center, robot_id=ROBOT, live=False)
    off.publish_live(vector("state.running.json"))          # no channel: nothing
    assert not off.live_connected()
    assert off.live_joins() == 0


def test_live_joins_counts_the_channel_joins(center):
    """The node fetches whenever this changes: a reconnect may have missed broadcasts."""
    transport = make(center, robot_id=ROBOT, live=True, realtime_factory=FakeRealtime)
    (channel,) = FakeRealtime.made
    assert transport.live_joins() == 0
    channel.joins = 2
    assert transport.live_joins() == 2
    transport.close()
    assert transport.live_joins() == 0


def test_fake_center_checks_state_ts_like_the_server(center):
    transport = make(center)
    for ts in ("yesterday", "2026-12-02 08:00:00Z", "2026-13-02T08:00:00Z", 1733126400, None):
        state = dict(vector("state.running.json"), ts=ts)
        with pytest.raises(TransportError) as err:
            transport.report_state(state)
        assert (err.value.code, err.value.details, err.value.retryable) == (
            "22023", "state", False), ts
    assert center.states == []
    transport.report_state(dict(vector("state.running.json"), ts="2026-12-02T08:00:00.123+03:00"))
    assert [s["seq"] for s in center.states] == [42]


def test_fake_center_checks_track_points_like_the_server(center):
    center.put_order(vector("order.json"))
    transport = make(center)
    bad_points = (
        [[0, 37.06, 37.38]],                    # three fields
        [[0, 37.06, 37.38, True, 1]],           # five
        [["0", 37.06, 37.38, True]],            # t not a number
        [[True, 37.06, 37.38, True]],           # t a boolean
        [[0, 90.5, 37.38, True]],               # lat out of range
        [[0, 37.06, -180.5, True]],             # lon out of range
        [[0, 37.06, 37.38, 1]],                 # work not a boolean
        [{"t": 0}],                             # not an array
    )
    for points in bad_points:
        chunk = dict(vector("track_chunk.json"), points=points)
        with pytest.raises(TransportError) as err:
            transport.append_track(chunk)
        assert (err.value.code, err.value.details, err.value.retryable) == (
            "22023", "track", False), points
    assert center.chunks == {}
    transport.append_track(dict(vector("track_chunk.json"),
                                points=[[1733126400.5, -90, 180, False], [1, 90, -180, True]]))
    assert list(center.chunks) == [(ORDER, 0)]


# --- Realtime frames ----------------------------------------------------------

def test_realtime_join_message_shape():
    assert join_frame("robot:" + ROBOT, "jwt-1", "1") == {
        "topic": "realtime:robot:" + ROBOT,
        "event": "phx_join",
        "payload": {
            "config": {
                "broadcast": {"self": False, "ack": False},
                "presence": {"key": ""},
                "private": True},
            "access_token": "jwt-1"},
        "ref": "1"}
    assert broadcast_frame("robot:" + ROBOT, "state", {"seq": 1}, "2") == {
        "topic": "realtime:robot:" + ROBOT,
        "event": "broadcast",
        "payload": {"type": "broadcast", "event": "state", "payload": {"seq": 1}},
        "ref": "2"}
    assert heartbeat_frame("3") == {
        "topic": "phoenix", "event": "heartbeat", "payload": {}, "ref": "3"}
    assert access_token_frame("robot:" + ROBOT, "jwt-2", "4") == {
        "topic": "realtime:robot:" + ROBOT,
        "event": "access_token",
        "payload": {"access_token": "jwt-2"},
        "ref": "4"}
    assert websocket_url("http://127.0.0.1:54321", "anon") == (
        "ws://127.0.0.1:54321/realtime/v1/websocket?apikey=anon&vsn=1.0.0")
    assert websocket_url("https://x.supabase.co/", "a b") == (
        "wss://x.supabase.co/realtime/v1/websocket?apikey=a+b&vsn=1.0.0")


# --- Realtime client against a local Phoenix stand-in -------------------------

class PhoenixStandIn:
    """A websockets server on 127.0.0.1 that answers like Supabase Realtime
    enough for the client: join replies, heartbeats, broadcasts."""

    def __init__(self, refuse_first_join=False, answer_heartbeats=True,
                 close_after_join=False):
        self.frames = []          # every frame received, in order
        self.joins = 0
        self.join_times = []
        self.refuse_first_join = refuse_first_join
        self.close_after_join = close_after_join
        self.answer_heartbeats = answer_heartbeats
        self.port = None
        self._sockets = []
        self._ready = threading.Event()
        self._loop = asyncio.new_event_loop()
        self._thread = threading.Thread(target=self._run, daemon=True)

    def __enter__(self):
        self._thread.start()
        assert self._ready.wait(5)
        return self

    def __exit__(self, *exc):
        self._loop.call_soon_threadsafe(self._stop.set)
        self._thread.join(5)

    def _run(self):
        asyncio.set_event_loop(self._loop)
        self._loop.run_until_complete(self._serve())

    async def _serve(self):
        import websockets
        self._stop = asyncio.Event()
        async with websockets.serve(self._handle, "127.0.0.1", 0) as server:
            self.port = server.sockets[0].getsockname()[1]
            self._ready.set()
            await self._stop.wait()

    async def _handle(self, socket, path):
        self._sockets.append(socket)
        self.path = path
        async for raw in socket:
            frame = json.loads(raw)
            self.frames.append(frame)
            if frame["event"] == "phx_join":
                self.joins += 1
                if self.refuse_first_join and self.joins == 1:
                    reply = {"status": "error", "response": {"reason": "Unauthorized"}}
                else:
                    reply = {"status": "ok", "response": {"postgres_changes": []}}
                await socket.send(json.dumps({
                    "topic": frame["topic"], "event": "phx_reply", "payload": reply,
                    "ref": frame["ref"]}))
                self.join_times.append(time.monotonic())
                if self.close_after_join:            # a flapping server
                    await socket.close()
                    return
            elif frame["event"] == "access_token" or (
                    frame["event"] == "heartbeat" and self.answer_heartbeats):
                await socket.send(json.dumps({
                    "topic": frame["topic"], "event": "phx_reply",
                    "payload": {"status": "ok", "response": {}}, "ref": frame["ref"]}))

    def push(self, topic, event, payload):
        frame = {"topic": "realtime:" + topic, "event": "broadcast",
                 "payload": {"type": "broadcast", "event": event, "payload": payload}, "ref": None}
        socket = self._sockets[-1]
        asyncio.run_coroutine_threadsafe(socket.send(json.dumps(frame)), self._loop).result(5)

    def drop(self):
        socket = self._sockets[-1]
        asyncio.run_coroutine_threadsafe(socket.close(), self._loop).result(5)

    def events(self, name):
        return [f for f in self.frames if f["event"] == name]


def wait_until(predicate, timeout=5.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if predicate():
            return True
        time.sleep(0.02)
    return predicate()


def test_realtime_client_joins_receives_sends_and_reconnects():
    pytest.importorskip("websockets")
    tokens = ["jwt-1"]
    seen = []
    with PhoenixStandIn() as server:
        client = RealtimeClient(
            "http://127.0.0.1:%d" % server.port, "anon", "robot:" + ROBOT,
            token=lambda: tokens[-1], on_event=lambda e, p: seen.append((e, p)))
        assert client.send("state", {"seq": 0}) is False        # not joined yet
        client.start()
        try:
            assert wait_until(lambda: client.connected)
            assert client.joins == 1
            assert server.path == "/realtime/v1/websocket?apikey=anon&vsn=1.0.0"
            (join,) = server.events("phx_join")
            assert join == join_frame("robot:" + ROBOT, "jwt-1", join["ref"])

            server.push("robot:" + ROBOT, "instant_action", {"action_id": ACTION})
            assert wait_until(lambda: seen == [("instant_action", {"action_id": ACTION})])

            assert client.send("state", {"seq": 1}) is True
            assert wait_until(lambda: server.events("broadcast"))
            (sent,) = server.events("broadcast")
            assert sent == broadcast_frame("robot:" + ROBOT, "state", {"seq": 1}, sent["ref"])

            tokens.append("jwt-2")
            client.update_token()
            assert wait_until(lambda: server.events("access_token"))
            (update,) = server.events("access_token")
            assert update == access_token_frame("robot:" + ROBOT, "jwt-2", update["ref"])

            server.drop()                                        # back after ~1 s
            assert wait_until(lambda: not client.connected, 2)
            assert wait_until(lambda: server.joins == 2 and client.connected, 5)
            assert client.joins == 2
            assert server.events("phx_join")[-1]["payload"]["access_token"] == "jwt-2"
        finally:
            client.stop()
        assert not client.connected


def test_realtime_client_refused_join_retries_and_keeps_reason():
    pytest.importorskip("websockets")
    with PhoenixStandIn(refuse_first_join=True) as server:
        client = RealtimeClient(
            "http://127.0.0.1:%d" % server.port, "anon", "robot:" + ROBOT,
            token=lambda: "jwt", on_event=lambda e, p: None)
        client.start()
        try:
            assert wait_until(lambda: client.last_error is not None, 3)
            assert "Unauthorized" in client.last_error
            assert not client.connected
            assert client.joins == 0                             # a refused join is none
            assert wait_until(lambda: client.connected, 5)       # second join after 1 s
            assert client.joins == 1
        finally:
            client.stop()


def test_realtime_client_heartbeats_and_reconnects_when_unanswered(monkeypatch):
    pytest.importorskip("websockets")
    from robot_fleet_agent import realtime
    monkeypatch.setattr(realtime, "HEARTBEAT_S", 0.2)
    with PhoenixStandIn(answer_heartbeats=False) as server:
        client = RealtimeClient(
            "http://127.0.0.1:%d" % server.port, "anon", "robot:" + ROBOT,
            token=lambda: "jwt", on_event=lambda e, p: None)
        client.start()
        try:
            assert wait_until(lambda: client.connected)
            assert wait_until(lambda: server.events("heartbeat"), 2)
            assert server.events("heartbeat")[0] == heartbeat_frame(
                server.events("heartbeat")[0]["ref"])
            # The second beat finds the first unanswered: reconnect (1 s later).
            assert wait_until(lambda: client.last_error and "heartbeat" in client.last_error, 3)
            assert wait_until(lambda: server.joins == 2 and client.connected, 5)
        finally:
            client.stop()


def test_realtime_client_stop_is_prompt_while_unreachable():
    client = RealtimeClient(
        "http://127.0.0.1:9", "anon", "robot:" + ROBOT,
        token=lambda: "jwt", on_event=lambda e, p: None)
    client.start()
    time.sleep(0.3)
    started = time.monotonic()
    client.stop()
    assert time.monotonic() - started < 2.0
    assert not client.connected


def test_realtime_backoff_resets_only_after_a_stable_session(monkeypatch):
    """T14: a server that drops every join at once must not get a connection
    (and the agent a fetch) every second: the backoff resets only after a
    session stayed joined for STABLE_S."""
    pytest.importorskip("websockets")
    from robot_fleet_agent import realtime
    monkeypatch.setattr(realtime, "BACKOFF_FIRST_S", 0.05)
    with PhoenixStandIn(close_after_join=True) as server:
        client = RealtimeClient(
            "http://127.0.0.1:%d" % server.port, "anon", "robot:" + ROBOT,
            token=lambda: "jwt", on_event=lambda e, p: None)
        client.start()
        try:
            time.sleep(1.3)
        finally:
            client.stop()
        # 0.05, 0.1, 0.2, 0.4, 0.8 s: at most 5 joins in 1.3 s (reset: ~20).
        gaps = [b - a for a, b in zip(server.join_times, server.join_times[1:])]
        assert 2 <= len(server.join_times) <= 5, server.join_times
        assert gaps == sorted(gaps), gaps


def test_realtime_backoff_after_a_stable_session_starts_again(monkeypatch):
    pytest.importorskip("websockets")
    from robot_fleet_agent import realtime
    monkeypatch.setattr(realtime, "BACKOFF_FIRST_S", 0.05)
    monkeypatch.setattr(realtime, "STABLE_S", 0.0)      # every session counts as stable
    with PhoenixStandIn(close_after_join=True) as server:
        client = RealtimeClient(
            "http://127.0.0.1:%d" % server.port, "anon", "robot:" + ROBOT,
            token=lambda: "jwt", on_event=lambda e, p: None)
        client.start()
        try:
            assert wait_until(lambda: len(server.join_times) >= 8, 2.0), server.join_times
        finally:
            client.stop()


def test_realtime_backoff_rule():
    from robot_fleet_agent.realtime import BACKOFF_FIRST_S, STABLE_S, backoff_after
    assert backoff_after(8.0, None) == 8.0                      # never joined
    assert backoff_after(8.0, STABLE_S - 0.1) == 8.0            # joined, dropped soon
    assert backoff_after(8.0, STABLE_S) == BACKOFF_FIRST_S      # a session that held
