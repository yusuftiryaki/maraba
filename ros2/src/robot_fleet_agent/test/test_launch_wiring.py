"""How robot.launch.py starts the fleet agent, read from the file (ROS-free)."""

import ast
import os

LAUNCH = os.path.join(os.path.dirname(__file__), "..", "..", "robot_bringup", "launch",
                      "robot.launch.py")


def fleet_agent_node():
    with open(LAUNCH, encoding="utf-8") as handle:
        tree = ast.parse(handle.read())
    for node in ast.walk(tree):
        if isinstance(node, ast.Call) and getattr(node.func, "id", None) == "Node":
            keywords = {k.arg: k.value for k in node.keywords}
            executable = keywords.get("executable")
            if isinstance(executable, ast.Constant) and executable.value == "fleet_agent":
                return keywords
    raise AssertionError("no fleet_agent Node in robot.launch.py")


def test_fleet_agent_is_respawned_and_only_on_request():
    keywords = fleet_agent_node()
    # M5: a crash must not leave an order without its agent until the next boot.
    assert ast.literal_eval(keywords["respawn"]) is True
    assert ast.literal_eval(keywords["respawn_delay"]) == 5.0
    condition = keywords["condition"]
    assert isinstance(condition, ast.Call) and condition.func.id == "IfCondition"
    assert [a.id for a in condition.args] == ["use_fleet_agent"]
