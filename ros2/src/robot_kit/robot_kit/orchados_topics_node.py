"""orchados_topics: the robot's topics under the names orchadOS records.

orchadOS's scan kit adds the robot's own topics to its `ros2 bag record` while
it rides on the robot, and derives ground physics (slip, rolling resistance,
roughness, jams) from them (orchadOS docs/arayuzler.md, "Robot kaydı";
docs/kit-soketi.md here). This node adapts maraba's existing topics to that
contract; the conversions and edges are in orchados_topics.py (ROS-free).

    /joint_states        -> /maraba/wheel_state  (names wheel_left/right, rad/s)
    /battery             -> /battery_state       (verbatim; current < 0 discharging)
    /jam_monitor/state, /diagnostics, /bumper, /joint_states age
                         -> /maraba/events       (JSON, start/end edges)
    /cmd_vel, /imu/data_raw: already the contract, not republished.

⚠️ READ-ONLY. It subscribes to state topics and publishes only names that no
maraba node subscribes to. It never touches a command topic, the bridge, the
mux or any limit: losing this node loses the recording, never the robot.
"""

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import BatteryState, JointState
from std_msgs.msg import Bool, String

from robot_kit import orchados_topics as ot


class OrchadosTopics(Node):
    def __init__(self, **kwargs):
        super().__init__("orchados_topics", **kwargs)
        self.declare_parameter("link_timeout_s", 0.5)
        self._events = ot.EventTracker(
            link_timeout_s=float(self.get_parameter("link_timeout_s").value))

        self._wheel_pub = self.create_publisher(JointState, "/maraba/wheel_state", 20)
        self._battery_pub = self.create_publisher(BatteryState, "/battery_state", 10)
        self._event_pub = self.create_publisher(String, "/maraba/events", 20)

        self.create_subscription(JointState, "/joint_states", self._on_joints, 20)
        self.create_subscription(BatteryState, "/battery", self._battery_pub.publish, 10)
        self.create_subscription(Bool, "/bumper", self._on_bumper, 10)
        self.create_subscription(DiagnosticArray, "/diagnostics", self._on_diagnostics, 50)
        self.create_subscription(
            String, "/jam_monitor/state", self._on_jam,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_timer(0.1, self._tick)

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _emit(self, bodies) -> None:
        for body in bodies:
            self.get_logger().info(f"event {body}")
            self._event_pub.publish(String(data=body))

    def _on_joints(self, msg: JointState) -> None:
        mapped = ot.wheel_state(msg.name, msg.position, msg.velocity)
        if mapped is None:
            return
        self._events.feedback(self._now())
        out = JointState()
        out.header = msg.header
        out.name = list(ot.WHEEL_NAMES)
        out.position, out.velocity = mapped
        out.effort = []          # no per-wheel current on the hoverboard board
        self._wheel_pub.publish(out)

    def _on_bumper(self, msg: Bool) -> None:
        self._emit(self._events.bumper(msg.data))

    def _on_jam(self, msg: String) -> None:
        parsed = ot.parse_jam_state(msg.data)
        if parsed is None:
            self.get_logger().warn(f"unreadable jam_monitor state: {msg.data!r}")
            return
        self._emit(self._events.jam(*parsed))

    def _on_diagnostics(self, msg: DiagnosticArray) -> None:
        for status in msg.status:
            link = ot.parse_link_status(status.name, {kv.key: kv.value for kv in status.values})
            if link is None:
                continue
            self._emit(self._events.estop(link["estop"]))
            self._events.watchdog(link["watchdog_ok"])

    def _tick(self) -> None:
        self._emit(self._events.tick(self._now()))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = OrchadosTopics()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
