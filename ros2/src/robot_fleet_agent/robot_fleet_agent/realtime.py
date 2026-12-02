"""A minimal Supabase Realtime client: one private broadcast channel.

Phoenix protocol, serializer vsn 1.0.0 (JSON objects
{topic, event, payload, ref}) over `websockets`' asyncio API, in its own
thread with its own event loop; the rest of the agent only sees start(),
stop(), send(), update_token(), `connected`, `joins` and the on_event callback.

    start ──▶ connect ──▶ phx_join (private, access_token) ──ok──▶ joined
                 ▲                                                  │
                 └── 1, 2, 4 … 30 s ◀── closed / refused / heartbeat lost

  * The topic in frames is "realtime:<topic>"; Realtime Authorization (RLS on
    realtime.messages) decides the private join with the access token.
  * A heartbeat (topic "phoenix") goes every 25 s; one still unanswered when
    the next is due counts as a lost connection.
  * The token is asked for (token(), may block: run in the default executor)
    on every join, on update_token() and on every heartbeat; when it changed
    the channel gets an access_token frame, so it outlives the first JWT.
  * on_event(event, payload) runs on this client's thread for each broadcast
    on the channel. Exceptions in it are logged, not raised.
  * The backoff restarts at 1 s only after a session stayed joined for
    STABLE_S: a server that accepts the join and drops it at once would
    otherwise get a connection — and the agent a fetch, a new join means
    one — every second.
  * `joins` counts the successful joins. Broadcasts sent while the channel
    was down are lost, so the agent fetches whenever it changes.

The frame builders are plain functions so the message shapes are testable
without a socket.
"""

from __future__ import annotations

import asyncio
import itertools
import json
import logging
import threading
from typing import Any, Callable, Dict, Optional
from urllib.parse import quote_plus, urlsplit

import websockets

_LOG = logging.getLogger(__name__)

HEARTBEAT_S = 25.0
BACKOFF_FIRST_S = 1.0
BACKOFF_MAX_S = 30.0
# A session joined at least this long resets the backoff.
STABLE_S = 30.0
OPEN_TIMEOUT_S = 10.0
JOIN_TIMEOUT_S = 10.0
# Live frames waiting for the socket; the oldest go first when full.
SEND_QUEUE_MAX = 100


# --- frames -------------------------------------------------------------------

def websocket_url(url: str, anon_key: str) -> str:
    """The Realtime socket for a Supabase URL (http -> ws, https -> wss)."""
    parts = urlsplit(url.rstrip("/"))
    scheme = "wss" if parts.scheme == "https" else "ws"
    return "%s://%s%s/realtime/v1/websocket?apikey=%s&vsn=1.0.0" % (
        scheme, parts.netloc, parts.path, quote_plus(anon_key))


def join_frame(topic: str, token: str, ref: str) -> Dict[str, Any]:
    return {
        "topic": "realtime:" + topic,
        "event": "phx_join",
        "payload": {
            "config": {
                "broadcast": {"self": False, "ack": False},
                "presence": {"key": ""},
                "private": True},
            "access_token": token},
        "ref": ref}


def broadcast_frame(topic: str, event: str, payload: Dict[str, Any], ref: str) -> Dict[str, Any]:
    return {
        "topic": "realtime:" + topic,
        "event": "broadcast",
        "payload": {"type": "broadcast", "event": event, "payload": payload},
        "ref": ref}


def heartbeat_frame(ref: str) -> Dict[str, Any]:
    return {"topic": "phoenix", "event": "heartbeat", "payload": {}, "ref": ref}


def access_token_frame(topic: str, token: str, ref: str) -> Dict[str, Any]:
    return {
        "topic": "realtime:" + topic,
        "event": "access_token",
        "payload": {"access_token": token},
        "ref": ref}


def backoff_after(delay: float, joined_for_s: Optional[float]) -> float:
    """The wait before the next connection, after a session that was joined
    for joined_for_s (None: it never joined) and the current delay."""
    if joined_for_s is not None and joined_for_s >= STABLE_S:
        return BACKOFF_FIRST_S
    return delay


# --- client -------------------------------------------------------------------

class _Lost(Exception):
    """The connection or the channel is gone; reconnect."""


class RealtimeClient:
    def __init__(self, url: str, anon_key: str, topic: str, token: Callable[[], str],
                 on_event: Callable[[str, dict], None]):
        self._ws_url = websocket_url(url, anon_key)
        self._topic = topic
        self._channel = "realtime:" + topic
        self._token = token
        self._on_event = on_event
        self._refs = itertools.count(1)
        self._connected = False
        # Successful joins so far (a change means: fetch, broadcasts may be lost).
        self.joins = 0
        # Why the last join or connection failed (None after a good join).
        self.last_error: Optional[str] = None
        self._stopping = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._loop: Optional[asyncio.AbstractEventLoop] = None
        self._task: Optional[asyncio.Task] = None

    @property
    def connected(self) -> bool:
        """Joined to the channel right now."""
        return self._connected

    def start(self) -> None:
        if self._thread is not None:
            return
        self._queue: "asyncio.Queue[Dict[str, Any]]" = asyncio.Queue(SEND_QUEUE_MAX)
        self._token_wanted = asyncio.Event()
        self._send_lock = asyncio.Lock()
        self._thread = threading.Thread(target=self._run, name="realtime", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stopping.set()
        loop, task = self._loop, self._task
        if loop is not None and task is not None:
            try:
                loop.call_soon_threadsafe(task.cancel)
            except RuntimeError:  # loop already closed
                pass
        if self._thread is not None:
            self._thread.join(5.0)
        self._connected = False

    def send(self, event: str, payload: dict) -> bool:
        """Queue a broadcast; False when not joined (nothing is queued)."""
        loop = self._loop
        if not self._connected or loop is None:
            return False
        frame = broadcast_frame(self._topic, event, payload, self._ref())
        try:
            loop.call_soon_threadsafe(self._enqueue, frame)
        except RuntimeError:
            return False
        return True

    def update_token(self) -> None:
        """Ask for the token again and hand a new one to the channel."""
        loop = self._loop
        if loop is None:
            return
        try:
            loop.call_soon_threadsafe(self._token_wanted.set)
        except RuntimeError:
            pass

    # --- the loop's thread ------------------------------------------------------

    def _ref(self) -> str:
        return str(next(self._refs))

    def _enqueue(self, frame: Dict[str, Any]) -> None:
        if self._queue.full():
            self._queue.get_nowait()
        self._queue.put_nowait(frame)

    def _run(self) -> None:
        loop = asyncio.new_event_loop()
        asyncio.set_event_loop(loop)
        task = loop.create_task(self._main())
        self._task = task
        self._loop = loop
        try:
            loop.run_until_complete(task)
        except asyncio.CancelledError:
            pass
        finally:
            self._connected = False
            self._loop = None
            loop.close()

    async def _main(self) -> None:
        delay = BACKOFF_FIRST_S
        loop = asyncio.get_running_loop()
        while not self._stopping.is_set():
            joined: list = [None]            # loop.time() of the join
            try:
                await self._session(joined)
            except asyncio.CancelledError:
                raise
            except Exception as err:  # noqa: BLE001 — every failure means reconnect
                self.last_error = "%s: %s" % (type(err).__name__, err)
                _LOG.warning("realtime %s: %s", self._topic, self.last_error)
            finally:
                self._connected = False
            if self._stopping.is_set():
                break
            delay = backoff_after(
                delay, None if joined[0] is None else loop.time() - joined[0])
            await asyncio.sleep(delay)
            delay = min(delay * 2, BACKOFF_MAX_S)

    async def _fetch_token(self) -> str:
        return await asyncio.get_running_loop().run_in_executor(None, self._token)

    async def _session(self, joined: list) -> None:
        token = await self._fetch_token()
        async with websockets.connect(
                self._ws_url, open_timeout=OPEN_TIMEOUT_S, close_timeout=2.0,
                max_size=2 ** 20) as ws:
            ref = self._ref()
            await ws.send(json.dumps(join_frame(self._topic, token, ref)))
            reply = await asyncio.wait_for(self._join_reply(ws, ref), JOIN_TIMEOUT_S)
            if reply.get("status") != "ok":
                raise _Lost("join refused: %s" % json.dumps(reply.get("response"), sort_keys=True))
            self._sent_token = token
            self._heartbeat_ref: Optional[str] = None
            while not self._queue.empty():   # live frames from before: stale
                self._queue.get_nowait()
            # A token change during the join may already have set this; the
            # pusher checks once now (cheap when the token is still fresh).
            self._token_wanted.set()
            joined[0] = asyncio.get_running_loop().time()
            self.last_error = None
            self.joins += 1
            self._connected = True
            _LOG.info("realtime joined %s", self._topic)
            tasks = [asyncio.ensure_future(c) for c in (
                self._reader(ws), self._writer(ws), self._heartbeat(ws), self._token_pusher(ws))]
            try:
                done, _ = await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
            finally:
                self._connected = False
                for task in tasks:
                    task.cancel()
                await asyncio.gather(*tasks, return_exceptions=True)
            for task in done:
                task.result()  # raises the reason
            raise _Lost("connection ended")

    async def _join_reply(self, ws, ref: str) -> Dict[str, Any]:
        async for raw in ws:
            frame = _parse(raw)
            if frame and frame.get("event") == "phx_reply" and frame.get("ref") == ref:
                payload = frame.get("payload")
                return payload if isinstance(payload, dict) else {}
        raise _Lost("closed before the join reply")

    async def _send(self, ws, frame: Dict[str, Any]) -> None:
        async with self._send_lock:
            await ws.send(json.dumps(frame))

    async def _reader(self, ws) -> None:
        async for raw in ws:
            frame = _parse(raw)
            if not frame:
                continue
            event, payload = frame.get("event"), frame.get("payload")
            if event == "phx_reply":
                if frame.get("ref") == self._heartbeat_ref:
                    self._heartbeat_ref = None
                elif isinstance(payload, dict) and payload.get("status") == "error":
                    self.last_error = "error reply: %s" % json.dumps(payload.get("response"))
                    _LOG.warning("realtime %s: %s", self._topic, self.last_error)
                continue
            if frame.get("topic") != self._channel:
                continue
            if event in ("phx_close", "phx_error"):
                raise _Lost("channel %s by the server: %s" % (event, json.dumps(payload)))
            if event == "system" and isinstance(payload, dict) \
                    and payload.get("status") == "error":
                self.last_error = "system: %s" % payload.get("message")
                _LOG.warning("realtime %s: %s", self._topic, self.last_error)
            elif event == "broadcast" and isinstance(payload, dict):
                inner_event, inner = payload.get("event"), payload.get("payload")
                if isinstance(inner_event, str) and isinstance(inner, dict):
                    try:
                        self._on_event(inner_event, inner)
                    except Exception:  # noqa: BLE001 — the channel must survive the handler
                        _LOG.exception("realtime handler failed on %s", inner_event)
        raise _Lost("socket closed")

    async def _writer(self, ws) -> None:
        while True:
            frame = await self._queue.get()
            await self._send(ws, frame)

    async def _heartbeat(self, ws) -> None:
        while True:
            await asyncio.sleep(HEARTBEAT_S)
            if self._heartbeat_ref is not None:
                raise _Lost("heartbeat not answered")
            self._heartbeat_ref = self._ref()
            await self._send(ws, heartbeat_frame(self._heartbeat_ref))
            self._token_wanted.set()

    async def _token_pusher(self, ws) -> None:
        while True:
            await self._token_wanted.wait()
            self._token_wanted.clear()
            try:
                token = await self._fetch_token()
            except Exception as err:  # noqa: BLE001 — keep the channel, try on the next beat
                _LOG.warning("realtime %s: no token: %s", self._topic, err)
                continue
            if token != self._sent_token:
                await self._send(ws, access_token_frame(self._topic, token, self._ref()))
                self._sent_token = token


def _parse(raw: Any) -> Optional[Dict[str, Any]]:
    try:
        frame = json.loads(raw)
    except (TypeError, ValueError):
        return None
    return frame if isinstance(frame, dict) else None
