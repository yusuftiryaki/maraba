"""Outbox: ordered, atomic, durable queue on disk. ROS-free."""

import os

from robot_fleet_agent.outbox import Outbox


def test_outbox_preserves_order_across_instances(tmp_path):
    box = Outbox(str(tmp_path / "out"))
    box.put("ack", {"n": 1})
    box.put("state", {"n": 2})
    again = Outbox(str(tmp_path / "out"))
    again.put("result", {"n": 3})
    items = again.pending()
    assert [kind for _, kind, _ in items] == ["ack", "state", "result"]
    assert [message["n"] for _, _, message in items] == [1, 2, 3]


def test_outbox_done_removes(tmp_path):
    box = Outbox(str(tmp_path / "out"))
    box.put("chunk", {"n": 1})
    box.put("chunk", {"n": 2})
    path = box.pending()[0][0]
    box.done(path)
    box.done(path)  # idempotent
    assert [message["n"] for _, _, message in box.pending()] == [2]


def test_outbox_survives_partial_write(tmp_path):
    box = Outbox(str(tmp_path / "out"))
    box.put("ack", {"n": 1})
    with open(os.path.join(str(tmp_path / "out"), "xyz.tmp"), "w") as handle:
        handle.write('{"half')
    assert len(box.pending()) == 1
    box.put("state", {"n": 2})
    assert len(Outbox(str(tmp_path / "out")).pending()) == 2
