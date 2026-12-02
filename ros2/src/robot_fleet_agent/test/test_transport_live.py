"""The transport against a real (local) orchadOS Supabase. Skipped unless
ORCHADOS_TEST_SUPABASE_URL and ORCHADOS_TEST_SUPABASE_ANON_KEY are set, e.g.
for orchadOS's `pnpm db:start && pnpm db:reset` (Realtime on):

    ORCHADOS_TEST_SUPABASE_URL=http://127.0.0.1:54321 \\
    ORCHADOS_TEST_SUPABASE_ANON_KEY=<ANON_KEY from `supabase status -o env`> \\
    python3 -m pytest test/test_transport_live.py -q -s

Uses the seed users robot@example.com and ops@example.com (orchados-dev) and
the seed robot below. Read-only on the database: fetch_order and broadcasts.
"""

import json
import os
import time
import urllib.request

import pytest

from robot_fleet_agent.realtime import RealtimeClient
from robot_fleet_agent.transport import SupabaseTransport

URL = os.environ.get("ORCHADOS_TEST_SUPABASE_URL")
ANON_KEY = os.environ.get("ORCHADOS_TEST_SUPABASE_ANON_KEY")
ROBOT = "92000000-0000-4000-8000-000000000001"
PASSWORD = "orchados-dev"

pytestmark = pytest.mark.skipif(
    not (URL and ANON_KEY),
    reason="ORCHADOS_TEST_SUPABASE_URL / ORCHADOS_TEST_SUPABASE_ANON_KEY not set")


def wait_until(predicate, timeout):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if predicate():
            return True
        time.sleep(0.05)
    return predicate()


def ops_token():
    request = urllib.request.Request(
        URL.rstrip("/") + "/auth/v1/token?grant_type=password",
        data=json.dumps({"email": "ops@example.com", "password": PASSWORD}).encode(),
        headers={"apikey": ANON_KEY, "Content-Type": "application/json"}, method="POST")
    with urllib.request.urlopen(request, timeout=10) as response:
        return json.loads(response.read())["access_token"]


def ops_broadcast(token, event, payload):
    """What the web app's server code does: Realtime's REST broadcast."""
    body = {"messages": [{"topic": "robot:" + ROBOT, "event": event, "payload": payload,
                          "private": True}]}
    request = urllib.request.Request(
        URL.rstrip("/") + "/realtime/v1/api/broadcast", data=json.dumps(body).encode(),
        headers={"apikey": ANON_KEY, "Authorization": "Bearer " + token,
                 "Content-Type": "application/json"}, method="POST")
    with urllib.request.urlopen(request, timeout=10) as response:
        return response.status


def test_live_fetch_join_and_broadcasts_both_ways():
    transport = SupabaseTransport(URL, ANON_KEY, "robot@example.com", PASSWORD, robot_id=ROBOT)
    received = []
    transport.set_live_handler(lambda event, payload: received.append((event, payload)))
    ops_seen = []
    token = ops_token()
    ops = RealtimeClient(URL, ANON_KEY, "robot:" + ROBOT, token=lambda: token,
                         on_event=lambda event, payload: ops_seen.append((event, payload)))
    ops.start()
    try:
        fetched = transport.fetch_order()
        print("fetch_order ->", json.dumps(fetched)[:300])
        assert set(fetched) == {"order", "commands"}

        joined = wait_until(transport.live_connected, 15)
        print("robot joined:", joined, "last_error:", transport._realtime.last_error)
        assert joined, transport._realtime.last_error
        assert wait_until(lambda: ops.connected, 15), ops.last_error
        print("ops joined:", ops.connected)

        # ops -> robot, over the REST broadcast endpoint.
        action = {"schema": "orchados.robot/1", "robot_id": ROBOT, "action": "pause",
                  "action_id": "33333333-3333-4333-8333-333333333333",
                  "order_id": "22222222-2222-4222-8222-222222222222",
                  "ts": "2026-12-02T08:00:00Z"}
        status = ops_broadcast(token, "instant_action", action)
        print("REST broadcast status:", status)
        assert wait_until(lambda: received, 10), "no broadcast reached the robot"
        print("robot received:", received)
        assert received[0] == ("instant_action", action)

        # robot -> ops, over the channel (publish_live).
        state = {"schema": "orchados.robot/1", "robot_id": ROBOT, "seq": 1,
                 "mission_state": "idle", "ts": "2026-12-02T08:00:01Z"}
        transport.publish_live(state)
        # (ops also saw its own REST broadcast: "self" is about channel sends.)
        states = lambda: [p for e, p in ops_seen if e == "state"]  # noqa: E731
        assert wait_until(states, 10), "the robot's state did not reach ops"
        print("ops received:", ops_seen)
        assert states() == [state]
        # The robot does not get its own broadcast back (broadcast.self false).
        time.sleep(0.5)
        assert [e for e, _ in received] == ["instant_action"]
    finally:
        ops.stop()
        transport.close()
