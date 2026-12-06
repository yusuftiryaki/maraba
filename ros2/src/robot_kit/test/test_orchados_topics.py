"""orchadOS recording topics (orchados_topics.py + its wiring). ROS-free.

The contract is orchadOS docs/arayuzler.md "Robot kaydı"; its decoder
(services/pipeline/src/orchados_pipeline/field/run.py) reads velocity by the
names wheel_left/wheel_right, P = V x (-I) from /battery_state, and pairs jam
start/end by their `state`.
"""

import ast
import json
import math
import os
import re

import pytest

from robot_kit import orchados_topics as ot

HERE = os.path.dirname(__file__)
SRC = os.path.join(HERE, "..", "..")
LAUNCH = os.path.join(SRC, "robot_bringup", "launch", "robot.launch.py")
NODE = os.path.join(HERE, "..", "robot_kit", "orchados_topics_node.py")
BRIDGE = os.path.join(SRC, "hoverboard_bridge", "hoverboard_bridge", "bridge_node.py")
BRIDGE_CONFIG = os.path.join(SRC, "robot_bringup", "config", "hoverboard_bridge.yaml")


def events(bodies):
    return [json.loads(b) for b in bodies]


# --- wheels ---------------------------------------------------------------------------

def test_wheels_are_renamed_and_ordered_left_right():
    pos, vel = ot.wheel_state(["right_wheel_joint", "left_wheel_joint"], [2.0, 1.0], [6.0, 5.0])
    assert vel == [5.0, 6.0] and pos == [1.0, 2.0]


def test_wheel_velocity_is_passed_through_unscaled():
    # The bridge already publishes rad/s at the wheel: 0.4 m/s on 0.0825 m wheels is
    # 4.848 rad/s and must stay that, not become rpm or m/s.
    w = 0.4 / 0.0825
    _, vel = ot.wheel_state(list(ot.BRIDGE_WHEEL_NAMES), [0.0, 0.0], [w, w])
    assert vel == pytest.approx([4.8485, 4.8485], abs=1e-4)


def test_a_missing_wheel_publishes_nothing():
    assert ot.wheel_state(["left_wheel_joint"], [0.0], [1.0]) is None
    assert ot.wheel_state(list(ot.BRIDGE_WHEEL_NAMES), [], [1.0]) is None


def test_missing_positions_become_nan_not_a_shift():
    pos, vel = ot.wheel_state(list(ot.BRIDGE_WHEEL_NAMES), [], [1.0, 2.0])
    assert vel == [1.0, 2.0] and all(math.isnan(p) for p in pos)


def test_bridge_still_publishes_the_names_and_units_we_read():
    """If the bridge renames its joints or changes units, this adapter goes silent
    or wrong without an error. Pin what we rely on in its source."""
    with open(BRIDGE, encoding="utf-8") as f:
        source = f.read()
    assert 'joints.name = ["left_wheel_joint", "right_wheel_joint"]' in source
    assert "joints.velocity = [w_l, w_r]" in source
    # w_* is hall rpm x the per-side sign x RPM_TO_RAD_S: rad/s, forward positive
    # once invert_left/right are calibrated (the same signs /odom's v uses).
    assert re.search(r"w_l = fb\.speed_l \* self\._left_sign \* RPM_TO_RAD_S", source)
    assert re.search(r"w_r = fb\.speed_r \* self\._right_sign \* RPM_TO_RAD_S", source)
    assert "v = 0.5 * (v_l + v_r)" in source


def test_bridge_cmd_vel_is_a_plain_twist():
    with open(BRIDGE_CONFIG, encoding="utf-8") as f:
        assert re.search(r"^\s*use_stamped_cmd_vel:\s*false", f.read(), re.M)


# --- events ---------------------------------------------------------------------------

def test_jam_start_and_end_pair_with_the_kind():
    t = ot.EventTracker()
    assert t.jam(False, None) == []
    start = events(t.jam(True, "stall", "wheels 0.4 m/s, ground 0.0"))
    assert start == [{"type": "jam", "state": "start", "reason": "stall",
                      "detail": "wheels 0.4 m/s, ground 0.0"}]
    assert t.jam(True, "stall", "still") == []
    assert events(t.jam(False, None)) == [{"type": "jam", "state": "end", "reason": "stall"}]


def test_estop_edges_and_a_robot_booting_latched():
    t = ot.EventTracker()
    assert events(t.estop(True)) == [{"type": "estop", "state": "start",
                                      "reason": "esp32_latch"}]
    assert t.estop(True) == []
    assert t.estop(None) == []                     # no feedback yet: unknown, not cleared
    assert events(t.estop(False))[0]["state"] == "end"


def test_estop_first_seen_clear_is_silent():
    t = ot.EventTracker()
    assert t.estop(False) == []


def test_bumper_is_a_stop():
    t = ot.EventTracker()
    assert t.bumper(False) == []
    assert events(t.bumper(True)) == [{"type": "stop", "state": "start", "reason": "bumper"}]
    assert t.bumper(True) == []
    assert events(t.bumper(False)) == [{"type": "stop", "state": "end", "reason": "bumper"}]


def test_link_is_silent_until_it_has_been_up():
    t = ot.EventTracker(link_timeout_s=0.5)
    assert t.tick(0.0) == [] and t.tick(10.0) == []      # ESP32 never answered


def test_link_lost_on_feedback_timeout_and_restored():
    t = ot.EventTracker(link_timeout_s=0.5)
    t.feedback(0.0)
    assert t.tick(0.1) == []
    assert t.tick(0.5) == []                             # exactly the timeout: still up
    lost = events(t.tick(0.6))
    assert lost == [{"type": "link_lost", "state": None, "reason": "esp32_feedback_timeout"}]
    assert t.tick(1.0) == []
    t.feedback(2.0)
    assert events(t.tick(2.0)) == [{"type": "link_restored", "state": None,
                                    "reason": "esp32_feedback_timeout"}]


def test_link_lost_when_the_esp32_watchdog_fired():
    t = ot.EventTracker()
    t.feedback(0.0)
    t.tick(0.0)
    t.watchdog(False)
    t.feedback(0.1)
    assert events(t.tick(0.1))[0]["reason"] == "esp32_watchdog"
    t.watchdog(None)                                     # unknown: keeps the last
    assert t.tick(0.1) == []
    t.watchdog(True)
    assert events(t.tick(0.2))[0]["type"] == "link_restored"


def test_event_json_rejects_what_the_decoder_would_drop():
    with pytest.raises(ValueError):
        ot.event_json("collision", "start")
    with pytest.raises(ValueError):
        ot.event_json("jam", "begin")
    # Exactly the decoder's set (orchadOS field/run.py _EVENT_TYPES).
    assert set(ot.EVENT_TYPES) == {"jam", "estop", "stop", "link_lost", "link_restored"}


def test_jam_state_parsing():
    assert ot.parse_jam_state('{"jammed": true, "kind": "turn", "forward": false, '
                              '"detail": "x"}') == (True, "turn", "x")
    assert ot.parse_jam_state('{"jammed": false, "kind": null, "detail": ""}') == (False, None, "")
    assert ot.parse_jam_state("not json") is None
    assert ot.parse_jam_state('{"kind": "turn"}') is None


def test_link_status_parsing_matches_the_bridge():
    values = {"estop": "True", "watchdog_ok": "False", "bump": "False"}
    assert ot.parse_link_status(ot.BRIDGE_LINK_STATUS, values) == {"estop": True,
                                                                   "watchdog_ok": False}
    assert ot.parse_link_status(ot.BRIDGE_LINK_STATUS, {}) is None   # no feedback yet
    assert ot.parse_link_status("battery_monitor: batarya", values) is None
    with open(BRIDGE, encoding="utf-8") as f:
        source = f.read()
    assert f'name="{ot.BRIDGE_LINK_STATUS}"' in source
    assert 'KeyValue(key="estop", value=str(fb.estop))' in source
    assert 'KeyValue(key="watchdog_ok", value=str(fb.watchdog_ok))' in source


# --- the node and its launch ----------------------------------------------------------

COMMAND_TOPICS = re.compile(r"cmd_vel|clear_estop|nav_lock|joy")


def test_the_node_publishes_only_contract_topics():
    """Read-only: never a command topic, never a name a maraba node subscribes to."""
    with open(NODE, encoding="utf-8") as f:
        source = f.read()
    published = re.findall(r'create_publisher\(\s*\w+,\s*"([^"]+)"', source)
    assert sorted(published) == ["/battery_state", "/maraba/events", "/maraba/wheel_state"]
    assert "create_client" not in source and "create_service" not in source
    assert not any(COMMAND_TOPICS.search(t) for t in published)


def launch_node(executable):
    with open(LAUNCH, encoding="utf-8") as handle:
        tree = ast.parse(handle.read())
    for node in ast.walk(tree):
        if isinstance(node, ast.Call) and getattr(node.func, "id", None) == "Node":
            keywords = {k.arg: k.value for k in node.keywords}
            exe = keywords.get("executable")
            if isinstance(exe, ast.Constant) and exe.value == executable:
                return keywords, tree
    raise AssertionError(f"no {executable} Node in robot.launch.py")


def test_robot_launch_runs_it_by_default_without_remaps():
    keywords, tree = launch_node("orchados_topics")
    assert keywords["package"].value == "robot_kit"
    assert "remappings" not in keywords and "namespace" not in keywords
    condition = keywords["condition"]
    assert condition.func.id == "IfCondition"
    assert [a.id for a in condition.args] == ["use_orchados_topics"]
    defaults = {}
    for node in ast.walk(tree):
        if isinstance(node, ast.Call) and getattr(node.func, "id", None) == "DeclareLaunchArgument":
            kw = {k.arg: k.value for k in node.keywords}
            if "default_value" in kw and isinstance(kw["default_value"], ast.Constant):
                defaults[node.args[0].value] = kw["default_value"].value
    assert defaults["use_orchados_topics"] == "true"


def test_its_inputs_keep_their_launch_names():
    """The node subscribes by absolute name; the launch must still produce them."""
    with open(LAUNCH, encoding="utf-8") as f:
        launch = f.read()
    # battery_monitor is the authoritative /battery; the bridge's own goes to battery_raw.
    assert 'remappings=[("battery", "battery_raw")]' in launch
    assert 'executable="jam_monitor"' in launch and 'name="jam_monitor"' in launch
