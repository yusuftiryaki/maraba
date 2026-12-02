"""tcp_proxy.TcpProxy, the network cut of test_fleet_e2e.py. ROS-free."""

import socket
import threading

import pytest

from tcp_proxy import TcpProxy


@pytest.fixture
def echo():
    server = socket.socket()
    server.bind(("127.0.0.1", 0))
    server.listen(8)

    def serve():
        while True:
            try:
                conn, _ = server.accept()
            except OSError:
                return

            def one(c):
                with c:
                    while True:
                        data = c.recv(4096)
                        if not data:
                            return
                        c.sendall(data)
            threading.Thread(target=one, args=(conn,), daemon=True).start()

    threading.Thread(target=serve, daemon=True).start()
    yield server.getsockname()
    server.close()


def talk(sock, data=b"ping"):
    sock.sendall(data)
    return sock.recv(4096)


def test_forwards_then_black_holes_then_recovers(echo):
    with TcpProxy(echo) as proxy:
        before = socket.create_connection((proxy.host, proxy.port), timeout=2.0)
        assert talk(before) == b"ping"

        proxy.cut()
        before.settimeout(0.5)
        with pytest.raises(socket.timeout):
            talk(before)                       # no answer, no error: a black hole
        during = socket.create_connection((proxy.host, proxy.port), timeout=2.0)
        during.settimeout(0.5)
        with pytest.raises(socket.timeout):
            talk(during)
        assert proxy.dropped_bytes >= 8

        proxy.restore()
        # What lived through the cut is gone; new connections work.
        for sock in (before, during):
            sock.settimeout(2.0)
            try:
                assert sock.recv(4096) == b""
            except ConnectionResetError:
                pass
            sock.close()
        after = socket.create_connection((proxy.host, proxy.port), timeout=2.0)
        assert talk(after, b"pong") == b"pong"
        after.close()
        before.close()
