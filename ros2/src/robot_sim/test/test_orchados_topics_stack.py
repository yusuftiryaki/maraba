"""The orchadOS recording contract on a running sim stack. SKIPs without ROS, ~1 min.

orchadOS's kit records five robot topics (orchadOS docs/arayuzler.md "Robot
kaydı"; docs/kit-soketi.md here). This starts sim_node + robot.launch.py exactly
as the other stacks do (orchados_topics is on by default) and checks, on the
graph and in the messages, what orchadOS's decoder will read:

  * all five names exist with the contract's types;
  * driving forward: both wheel velocities > 0 in rad/s (0.4 m/s on 0.0825 m
    wheels ~ 4.8 rad/s), /cmd_vel linear.x is the command, /battery_state
    current < 0 (discharging, ROS convention), the IMU's z reads +g;
  * /maraba/events: the ESP32 boots E-stopped and clear_estop is an estop
    end (its start went out before we subscribed: the topic is not latched);
    the bumper is a stop start/end; no link_lost on a healthy link.
"""

import json
import os
import threading
import time

import pytest

pytest.importorskip("rclpy", reason="ROS 2 not sourced")

import rclpy                                            # noqa: E402
from geometry_msgs.msg import Twist                     # noqa: E402
from rclpy.executors import SingleThreadedExecutor      # noqa: E402
from sensor_msgs.msg import BatteryState, Imu, JointState  # noqa: E402
from std_msgs.msg import String                         # noqa: E402
from std_srvs.srv import Trigger                        # noqa: E402

from conftest import SimStack                           # noqa: E402

CONTRACT = {
    "/maraba/wheel_state": "sensor_msgs/msg/JointState",
    "/cmd_vel": "geometry_msgs/msg/Twist",
    "/battery_state": "sensor_msgs/msg/BatteryState",
    "/imu/data_raw": "sensor_msgs/msg/Imu",
    "/maraba/events": "std_msgs/msg/String",
}
WHEEL_RADIUS_M = 0.0825         # config/hoverboard_bridge.yaml, hoverbot.sdf
SPEED = 0.4


class ContractStack(SimStack):
    """SimStack with the fake INA228 fed by sim_node's pack model, so
    /battery_state carries a current (without it battery_monitor is voltage-only
    and current is NaN, which the contract allows but cannot check a sign on)."""

    LAUNCH_ARGS = (*SimStack.LAUNCH_ARGS, "fake_battery:=true")


@pytest.fixture
def contract_stack(ros, tmp_path):
    bump = str(tmp_path / "bump")
    stack = ContractStack("--ros-args", "-p", "estop:=true", "-p", f"bump_file:={bump}")
    stack.bump_file = bump
    try:
        yield stack
    finally:
        stack.close()


class Watcher:
    def __init__(self):
        self.node = rclpy.create_node("orchados_contract_watcher")
        self.wheels, self.cmd, self.battery, self.imu, self.events = [], [], [], [], []
        sub = self.node.create_subscription
        sub(JointState, "/maraba/wheel_state", self.wheels.append, 50)
        sub(Twist, "/cmd_vel", self.cmd.append, 50)
        sub(BatteryState, "/battery_state", self.battery.append, 50)
        sub(Imu, "/imu/data_raw", self.imu.append, 200)
        sub(String, "/maraba/events", lambda m: self.events.append(json.loads(m.data)), 50)
        self.teleop = self.node.create_publisher(Twist, "/cmd_vel_teleop", 10)
        self.clear = self.node.create_client(Trigger, "/hoverboard_bridge/clear_estop")
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

    def wait(self, predicate, timeout, what):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if predicate():
                return
            time.sleep(0.1)
        raise AssertionError(f"{what} within {timeout} s; events so far {self.events}")

    def drive(self, seconds, linear):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            msg = Twist()
            msg.linear.x = linear
            self.teleop.publish(msg)
            time.sleep(0.05)

    def topics(self):
        return {name: types for name, types in self.node.get_topic_names_and_types()}

    def close(self):
        self.executor.shutdown()
        self.thread.join(timeout=5)
        self.node.destroy_node()


def has_event(events, kind, state):
    return any(e["type"] == kind and e["state"] == state for e in events)


def test_the_five_contract_topics_with_sane_values(contract_stack):
    w = Watcher()
    try:
        w.wait(lambda: w.wheels and w.battery and w.imu, 30.0, "wheel, battery and IMU topics")

        # Booted E-stopped. Its `start` went out during bring-up, before this
        # watcher subscribed: /maraba/events is deliberately not latched (a
        # recorder joining late must not log an old edge at its own receive
        # time). The `end` below proves the node saw the latch.
        time.sleep(2.0)                    # >= one 1 Hz bridge diagnostic
        assert w.clear.wait_for_service(timeout_sec=10.0)
        w.clear.call_async(Trigger.Request())
        w.wait(lambda: has_event(w.events, "estop", "end"), 10.0, "estop end")

        topics = w.topics()
        for name, mtype in CONTRACT.items():
            assert topics.get(name) == [mtype], f"{name}: {topics.get(name)}"

        start = len(w.wheels)
        w.drive(3.0, SPEED)
        wheels = w.wheels[start:]
        last = wheels[-1]
        print(f"\nMEASURED wheel_state {list(last.name)} velocity {list(last.velocity)} "
              f"battery V {w.battery[-1].voltage:.2f} I {w.battery[-1].current:.2f} "
              f"imu az {w.imu[-1].linear_acceleration.z:.2f}")
        assert list(last.name) == ["wheel_left", "wheel_right"]
        assert list(last.effort) == []
        expected = SPEED / WHEEL_RADIUS_M
        for v in last.velocity:
            assert v > 0.0
            assert v == pytest.approx(expected, rel=0.2), "rad/s, not rpm or m/s"
        assert max(m.linear.x for m in w.cmd) == pytest.approx(SPEED, abs=1e-6)

        battery = w.battery[-1]
        assert 30.0 < battery.voltage < 42.5
        assert battery.current < 0.0, "discharging must be negative (ROS)"

        imu = w.imu[-1]
        assert imu.linear_acceleration.z == pytest.approx(9.81, abs=0.5), "z up, +g at rest"

        # The bumper: a stop, with an end.
        with open(contract_stack.bump_file, "w", encoding="utf-8"):
            pass
        w.wait(lambda: has_event(w.events, "stop", "start"), 5.0, "stop start (bumper)")
        os.remove(contract_stack.bump_file)
        w.wait(lambda: has_event(w.events, "stop", "end"), 5.0, "stop end (bumper)")

        assert not any(e["type"] == "link_lost" for e in w.events), w.events
        for e in w.events:
            assert set(e) >= {"type", "state", "reason"}
    finally:
        w.close()
