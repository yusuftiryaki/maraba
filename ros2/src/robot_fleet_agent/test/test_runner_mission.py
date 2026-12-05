"""What the agent hands mission_runner: orchadOS's mission, made one maraba's
parse_mission accepts. ROS-free (robot_missions from the source tree)."""

import json
import os
import sys

import pytest

from robot_fleet_agent.protocol import PROTOCOL_DIR, parse_order, runner_mission

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "robot_missions"))
from robot_missions.mission import MissionError, parse_mission  # noqa: E402
from robot_missions.site import parse_site  # noqa: E402


def vector(name):
    with open(os.path.join(PROTOCOL_DIR, "vectors", "valid", name), encoding="utf-8") as h:
        return json.load(h)


def test_the_suspicion_holds_maraba_refuses_work_width_m():
    """orchadOS sends params.work_width_m (vector order.json). maraba's
    parse_mission refuses an unknown parameter on purpose (a typo must not
    run on the default), so mission_runner/start refused every such order and
    the agent answered start_refused."""
    order = parse_order(vector("order.json"))
    assert order.mission["params"] == {"work_width_m": 1.2}
    with pytest.raises(MissionError, match="work_width_m"):
        parse_mission(order.mission, parse_site(order.site))


@pytest.mark.parametrize("name", ["order.json", "order.coverage_dock.json"])
def test_runner_mission_drops_work_width_and_maraba_accepts_it(name):
    order = parse_order(vector(name))
    mission = runner_mission(order.mission)
    assert "work_width_m" not in mission["params"]
    parsed = parse_mission(mission, parse_site(order.site))
    assert parsed.type.name == "coverage"
    # The order itself is not changed (it is persisted as received).
    assert order.mission["params"] == {"work_width_m": 1.2}


def test_runner_mission_keeps_everything_else():
    mission = {"type": "coverage", "area": "A", "params": {"overlap": 0.3, "work_width_m": 1}}
    assert runner_mission(mission) == {"type": "coverage", "area": "A",
                                       "params": {"overlap": 0.3}}
    assert runner_mission({"type": "goto", "target": [1, 2]}) == {"type": "goto",
                                                                   "target": [1, 2]}
