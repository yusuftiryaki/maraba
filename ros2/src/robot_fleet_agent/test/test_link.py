"""Link: the agent's one thread for orchadOS (fetches and the outbox), against
FakeCenter; and the small ROS-free helpers the node uses. ROS-free."""

import json
import os
import threading
import time

from robot_fleet_agent.fake_center import FakeCenter
from robot_fleet_agent.link import Link, clock_synced, read_config, split_fetch
from robot_fleet_agent.outbox import Outbox
from robot_fleet_agent.protocol import PROTOCOL_DIR
from robot_fleet_agent.transport import SupabaseTransport

import pytest

ROBOT = "11111111-1111-4111-8111-111111111111"
ORDER = "22222222-2222-4222-8222-222222222222"
ACTION = "33333333-3333-4333-8333-333333333333"


def vector(name):
    with open(os.path.join(PROTOCOL_DIR, "vectors", "valid", name), encoding="utf-8") as handle:
        return json.load(handle)


def wait_until(predicate, timeout=5.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if predicate():
            return True
        time.sleep(0.02)
    return predicate()


@pytest.fixture
def center():
    with FakeCenter(robot_id=ROBOT) as fake:
        yield fake


class Recorder:
    """on_fetch: records every delivered result and its generation; the thread
    it ran on too."""

    def __init__(self):
        self.results = []
        self.generations = []
        self.threads = set()

    def __call__(self, result, generation):
        self.threads.add(threading.current_thread().name)
        self.results.append(result)
        self.generations.append(generation)


class JoiningTransport:
    """A SupabaseTransport whose live_joins() the test sets."""

    def __init__(self, inner):
        self._inner = inner
        self.joins = 0

    def __getattr__(self, name):
        return getattr(self._inner, name)

    def live_joins(self):
        return self.joins


def make_link(center, tmp_path, transport=None, **kw):
    transport = transport or SupabaseTransport(
        center.url, center.anon_key, center.email, center.password, live=False)
    outbox = Outbox(str(tmp_path / "outbox"))
    recorder = Recorder()
    kw.setdefault("poll_s", 60.0)
    kw.setdefault("backoff_first_s", 0.1)
    link = Link(transport, outbox, recorder, **kw)
    return link, outbox, recorder


def rpc_names(center):
    return [name for name, _, _ in center.calls]


def test_fetches_at_start_then_on_request_and_on_the_poll(center, tmp_path):
    center.put_order(vector("order.json"))
    link, _, recorder = make_link(center, tmp_path, poll_s=0.5)
    link.start()
    try:
        assert wait_until(lambda: len(recorder.results) == 1)
        assert recorder.results[0]["order"]["order_id"] == ORDER
        assert recorder.threads == {"fleet-link"}
        link.fetch()
        assert wait_until(lambda: len(recorder.results) == 2)
        # Nothing asked: the next one comes with the poll.
        assert wait_until(lambda: len(recorder.results) == 3, 2.0)
    finally:
        link.stop()
    assert set(rpc_names(center)) == {"robot_fetch_order"}


def test_failed_fetch_is_not_delivered_and_is_retried(center, tmp_path):
    center.fail_next(2, 503)
    link, _, recorder = make_link(center, tmp_path)
    link.start()
    try:
        # 0.1 s, then 0.2 s of backoff: the third try goes through.
        assert wait_until(lambda: len(recorder.results) == 1, 3.0)
    finally:
        link.stop()
    assert rpc_names(center) == ["robot_fetch_order"] * 3
    assert [{k: r[k] for k in ("order", "commands")} for r in recorder.results] == [
        {"order": None, "commands": []}]


def test_outbox_goes_in_order_and_a_refused_message_is_dropped(center, tmp_path):
    center.put_order(vector("order.json"))
    link, outbox, recorder = make_link(center, tmp_path)
    outbox.put("ack", vector("order_ack.accepted.json"))
    outbox.put("state", vector("state.running.json"))
    # Not an order the centre knows: P0002, refused for good — dropped.
    outbox.put("result", dict(vector("order_result.done.json"), order_id="no-such-order"))
    outbox.put("chunk", vector("track_chunk.json"))
    link.start()
    try:
        assert wait_until(lambda: outbox.pending() == [])
    finally:
        link.stop()
    assert rpc_names(center) == [
        "robot_fetch_order", "robot_ack_order", "robot_report_state", "robot_finish_order",
        "robot_append_track"]
    assert center.order_status(ORDER) == "running"
    assert list(center.chunks) == [(ORDER, 0)]


def test_retryable_failure_keeps_the_message_and_stops_the_queue(center, tmp_path):
    center.put_order(vector("order.json"))
    link, outbox, _ = make_link(center, tmp_path)
    link.start()
    try:
        assert wait_until(lambda: rpc_names(center) == ["robot_fetch_order"])
        center.fail_next(1, 503)
        outbox.put("ack", vector("order_ack.accepted.json"))
        outbox.put("state", vector("state.running.json"))
        link.wake()
        assert wait_until(lambda: outbox.pending() == [], 3.0)
    finally:
        link.stop()
    # The 503'd ack went again before the state behind it.
    assert rpc_names(center)[1:] == ["robot_ack_order", "robot_ack_order", "robot_report_state"]
    assert center.order_status(ORDER) == "running"


def test_a_new_live_join_means_a_fetch(center, tmp_path):
    transport = JoiningTransport(SupabaseTransport(
        center.url, center.anon_key, center.email, center.password, live=False))
    link, _, recorder = make_link(center, tmp_path, transport=transport)
    link.start()
    try:
        assert wait_until(lambda: len(recorder.results) == 1)
        time.sleep(0.3)
        assert len(recorder.results) == 1
        transport.joins = 1                      # (re)joined: broadcasts may be lost
        assert wait_until(lambda: len(recorder.results) == 2, 3.0)
    finally:
        link.stop()


def test_on_fetch_failing_does_not_stop_the_link(center, tmp_path):
    link, outbox, _ = make_link(center, tmp_path)
    calls = []

    def broken(result, generation):
        calls.append(result)
        raise RuntimeError("boom")

    link._on_fetch = broken
    link.start()
    try:
        assert wait_until(lambda: calls)
        center.put_order(vector("order.json"))
        outbox.put("ack", vector("order_ack.accepted.json"))
        link.wake()
        assert wait_until(lambda: outbox.pending() == [])
    finally:
        link.stop()


def test_split_fetch_keeps_what_parses():
    good = vector("instant_action.pause.json")
    bad_command = dict(good, action="explode")
    order, actions, problems = split_fetch(
        {"order": vector("order.json"), "commands": [bad_command, good]})
    assert order.order_id == ORDER
    assert [a.action_id for a in actions] == [ACTION]
    assert len(problems) == 1 and problems[0][0] is None and "explode" in problems[0][1]

    broken_order = dict(vector("order.json"))
    del broken_order["site"]
    order, actions, problems = split_fetch({"order": broken_order, "commands": [good]})
    assert order is None
    assert [a.action_id for a in actions] == [ACTION]
    assert [p[0] for p in problems] == [ORDER]

    assert split_fetch({"order": None, "commands": None}) == (None, [], [])
    assert split_fetch("nonsense")[2]


def test_read_config_reports_what_is_missing():
    full = {"ORCHADOS_SUPABASE_URL": "http://x", "ORCHADOS_SUPABASE_ANON_KEY": "k",
            "ORCHADOS_ROBOT_EMAIL": "r@x", "ORCHADOS_ROBOT_PASSWORD": "p",
            "ORCHADOS_ROBOT_ID": ROBOT}
    values, missing = read_config(full)
    assert missing == [] and values["ORCHADOS_ROBOT_ID"] == ROBOT
    values, missing = read_config(dict(full, ORCHADOS_ROBOT_ID=" "), robot_id="from-param")
    assert missing == [] and values["ORCHADOS_ROBOT_ID"] == "from-param"
    _, missing = read_config(dict(full, ORCHADOS_ROBOT_PASSWORD=""))
    assert missing == ["ORCHADOS_ROBOT_PASSWORD"]
    _, missing = read_config({})
    assert len(missing) == 5


def test_clock_synced_answers():
    # Whatever this machine says: True, False, or None when it cannot tell.
    assert clock_synced() in (True, False, None)


class FlakyTransport(JoiningTransport):
    """fetch_order and report_state raise a non-TransportError once each."""

    def __init__(self, inner):
        super().__init__(inner)
        self.fetch_failures = 1
        self.state_failures = 1

    def fetch_order(self):
        if self.fetch_failures:
            self.fetch_failures -= 1
            raise RuntimeError("something unexpected")
        return self._inner.fetch_order()

    def report_state(self, m):
        if self.state_failures:
            self.state_failures -= 1
            raise RuntimeError("something else unexpected")
        return self._inner.report_state(m)


def test_an_unexpected_error_does_not_end_the_link(center, tmp_path):
    transport = FlakyTransport(SupabaseTransport(
        center.url, center.anon_key, center.email, center.password, live=False))
    center.put_order(vector("order.json"))
    link, outbox, recorder = make_link(center, tmp_path, transport=transport)
    outbox.put("state", vector("state.running.json"))
    link.start()
    try:
        # The fetch that raised is tried again and delivered ...
        assert wait_until(lambda: len(recorder.results) == 1, 3.0)
        # ... and the message whose send raised was kept and sent later.
        assert wait_until(lambda: outbox.pending() == [], 3.0)
        assert link._thread.is_alive()
    finally:
        link.stop()
    assert center.order_status(ORDER) == "running"


def test_an_outbox_error_does_not_end_the_link(center, tmp_path, monkeypatch):
    link, outbox, recorder = make_link(center, tmp_path)
    real = outbox.pending
    failures = [OSError("disk gone")]

    def pending():
        if failures:
            raise failures.pop()
        return real()

    monkeypatch.setattr(outbox, "pending", pending)
    center.put_order(vector("order.json"))
    outbox.put("ack", vector("order_ack.accepted.json"))
    link.start()
    try:
        assert wait_until(lambda: real() == [], 3.0)
        assert link._thread.is_alive()
    finally:
        link.stop()
    assert center.order_status(ORDER) == "accepted"


class BlockingTransport(JoiningTransport):
    """fetch_order waits for `release` (the first one only)."""

    def __init__(self, inner):
        super().__init__(inner)
        self.entered = threading.Event()
        self.release = threading.Event()

    def fetch_order(self):
        if not self.entered.is_set():
            self.entered.set()
            assert self.release.wait(5)
        return self._inner.fetch_order()


def test_a_fetch_reports_the_generation_asked_for_before_it_started(center, tmp_path):
    """I2: a poll already running when a command was parked must not count
    as the server check for it."""
    transport = BlockingTransport(SupabaseTransport(
        center.url, center.anon_key, center.email, center.password, live=False))
    link, _, recorder = make_link(center, tmp_path, transport=transport)
    link.start()
    try:
        assert transport.entered.wait(5)          # the start-up fetch is under way
        link.fetch(3)                             # the policy parks a command: gen 3
        transport.release.set()
        assert wait_until(lambda: len(recorder.results) == 2, 3.0)
        assert recorder.generations == [0, 3]
        link.fetch(1)                             # an older request changes nothing
        assert wait_until(lambda: len(recorder.results) == 3, 3.0)
        assert recorder.generations[2] == 3
    finally:
        link.stop()


@pytest.mark.parametrize("status,code", [(403, "42501"), (404, "PGRST202"), (400, "PGRST100")])
def test_an_error_about_the_robot_or_the_server_keeps_the_backlog(center, tmp_path,
                                                                    status, code):
    """I3: only the message's own refusals (22023, P0001, P0002) drop it; a
    deactivated robot or a schema reload stops the pass and keeps everything."""
    center.put_order(vector("order.json"))
    link, outbox, _ = make_link(center, tmp_path)
    link.start()
    try:
        assert wait_until(lambda: rpc_names(center) == ["robot_fetch_order"])
        center.fail_next(1, status, code=code, message="x")
        outbox.put("ack", vector("order_ack.accepted.json"))
        outbox.put("state", vector("state.running.json"))
        outbox.put("chunk", vector("track_chunk.json"))
        link.wake()
        assert wait_until(lambda: outbox.pending() == [], 3.0)
    finally:
        link.stop()
    # The refused ack stopped the pass; it went again, then the rest in order.
    assert rpc_names(center)[1:] == [
        "robot_ack_order", "robot_ack_order", "robot_report_state", "robot_append_track"]
    assert center.order_status(ORDER) == "running"
    assert list(center.chunks) == [(ORDER, 0)]
