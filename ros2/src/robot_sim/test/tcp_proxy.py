"""A local TCP proxy that can cut the network. ROS-free, stdlib only.

    fleet_agent ──► 127.0.0.1:<port> (TcpProxy) ──► orchadOS (Supabase: HTTP + Realtime)

test_fleet_e2e.py points the agent's ORCHADOS_SUPABASE_URL at the proxy and
calls cut() / restore() to take the robot's network away for a while.

A cut is a BLACK HOLE, the way a lost Wi-Fi or 4G link looks to the robot:
nothing comes back. Bytes in either direction are read and dropped, new
connections are accepted and left hanging, so the client sees timeouts — not
a quick "connection refused" — and a request that reached the server just
before the cut loses its answer (the client then sends it again: the server's
idempotency is part of what is tested). restore() closes every connection
that lived through the cut, as a NAT or the peer's timeouts would have, and
forwards again from then on.
"""

from __future__ import annotations

import select
import socket
import threading
from typing import Optional, Set, Tuple

_BUF = 65536


class TcpProxy:
    def __init__(self, target: Tuple[str, int], listen_host: str = "127.0.0.1",
                 listen_port: int = 0):
        self._target = target
        self._server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self._server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._server.bind((listen_host, listen_port))
        self._server.listen(64)
        self.host, self.port = self._server.getsockname()
        self._lock = threading.Lock()
        self._cut = False
        self._closing = False
        self._pairs: Set["_Pair"] = set()
        self.cuts = 0
        self.dropped_bytes = 0
        self._thread: Optional[threading.Thread] = None

    @property
    def url(self) -> str:
        return f"http://{self.host}:{self.port}"

    @property
    def is_cut(self) -> bool:
        return self._cut

    def start(self) -> "TcpProxy":
        self._thread = threading.Thread(target=self._accept_loop, name="tcp-proxy", daemon=True)
        self._thread.start()
        return self

    def cut(self) -> None:
        with self._lock:
            self._cut = True
            self.cuts += 1
            for pair in self._pairs:
                pair.doomed = True

    def restore(self) -> None:
        with self._lock:
            doomed = [p for p in self._pairs if p.doomed]
            self._cut = False
        for pair in doomed:
            pair.close()

    def close(self) -> None:
        self._closing = True
        try:
            self._server.close()
        except OSError:
            pass
        with self._lock:
            pairs = list(self._pairs)
        for pair in pairs:
            pair.close()

    def __enter__(self) -> "TcpProxy":
        return self.start()

    def __exit__(self, *exc) -> None:
        self.close()

    # --- internals ------------------------------------------------------------

    def _accept_loop(self) -> None:
        while not self._closing:
            try:
                client, _ = self._server.accept()
            except OSError:
                return
            with self._lock:
                cut = self._cut
            if cut:
                # Left hanging: the client waits for an answer that never comes.
                pair = _Pair(self, client, None)
                pair.doomed = True
            else:
                try:
                    upstream = socket.create_connection(self._target, timeout=5.0)
                    upstream.settimeout(None)
                except OSError:
                    client.close()
                    continue
                pair = _Pair(self, client, upstream)
            with self._lock:
                self._pairs.add(pair)
            pair.start()

    def _forget(self, pair: "_Pair") -> None:
        with self._lock:
            self._pairs.discard(pair)


class _Pair:
    """One client connection and its upstream; one thread pumps both ways."""

    def __init__(self, proxy: TcpProxy, client: socket.socket,
                 upstream: Optional[socket.socket]):
        self._proxy = proxy
        self._client = client
        self._upstream = upstream
        self.doomed = False
        self._closed = threading.Event()

    def start(self) -> None:
        threading.Thread(target=self._pump, name="tcp-proxy-pair", daemon=True).start()

    def close(self) -> None:
        if self._closed.is_set():
            return
        self._closed.set()
        for sock in (self._client, self._upstream):
            if sock is None:
                continue
            try:
                sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            try:
                sock.close()
            except OSError:
                pass
        self._proxy._forget(self)

    def _pump(self) -> None:
        socks = [s for s in (self._client, self._upstream) if s is not None]
        try:
            while not self._closed.is_set():
                try:
                    readable, _, _ = select.select(socks, [], [], 0.5)
                except (OSError, ValueError):
                    break
                for sock in readable:
                    try:
                        data = sock.recv(_BUF)
                    except OSError:
                        data = b""
                    if not data:
                        if self.doomed and self._proxy.is_cut:
                            # Nothing would tell the other side during a cut.
                            socks = [s for s in socks if s is not sock]
                            continue
                        return
                    if self.doomed or self._proxy.is_cut:
                        self._proxy.dropped_bytes += len(data)
                        continue
                    other = self._upstream if sock is self._client else self._client
                    if other is None:
                        continue
                    try:
                        other.sendall(data)
                    except OSError:
                        return
                if not socks:
                    self._closed.wait(0.5)
        finally:
            self.close()
