"""The station network's acceptance drives (docs/missions.md "İstasyon ağı"):
two AprilTag stations, an approved route between them, the site's dock (what
the fleet agent writes from orchadOS's order.dock).

  1. transit A -> B: the robot leaves A's staging point along the route,
     follows it as a line (follow_path in `map`, off_route watched), stops at
     B's staging point, the supervisor docks AT B (not at A, not at
     docks.yaml's placeholder), the mission is DONE on charging current, and
     battery_supervisor/docked_at says B.
  2. a low battery during a coverage order: the supervisor takes the robot
     to the ORDER's dock station along its route (free Nav2 to the route's
     start inside the parcel, then the route), charges, leaves along the same
     route reversed, and the mission finishes.

The site's dock is written into the site file after the stack is up and both
nodes are reloaded — the same two calls the fleet agent makes.

    A (0, -3) facing south            B (12, -3) facing south
         │ staging (0, -1.5)               │ staging (12, -1.5)
         └──── (0, 0) ───── route ───── (12, 0) ┘

Quiet GPS: this proves the chain; the NEO-6M's effect on the 3 m off-route
limit is the field's question (orchadOS spec §12). Two GPS + Nav2 + battery
stacks, ~15 min. CI stage `dock`. NOT RUN in the cloud session that wrote it
(no ROS there): see the PR.
"""

import json
import math
import subprocess

import pytest

pytest.importorskip("rclpy", reason="ROS 2 not sourced")

from rclpy.qos import DurabilityPolicy, QoSProfile      # noqa: E402
from std_msgs.msg import Bool, String                   # noqa: E402
from std_srvs.srv import Trigger                        # noqa: E402

from test_mission_coverage import (                     # noqa: E402
    CUT_WIDTH, LAWN, QUIET_GPS, Watcher, lawn_feature, lonlat, start_mission)

A = (0.0, -3.0, -math.pi / 2)
B = (12.0, -3.0, -math.pi / 2)
STATION_A, STATION_B = "ST-aaaaaaaa", "ST-bbbbbbbb"
CAPACITY_AH = 0.1
MONITOR = {"capacity_ah": CAPACITY_AH}
TIMEOUT_S = 1200.0


def sim_args(initial_soc):
    return (*QUIET_GPS,
            "-p", f"dock_pose:=[{A[0]}, {A[1]}, {A[2]}]",
            "-p", f"extra_dock_poses:=[{B[0]}, {B[1]}, {B[2]}]",
            "-p", f"battery_capacity_ah:={CAPACITY_AH}",
            "-p", f"battery_initial_soc:={initial_soc}",
            "-p", "battery_idle_current_a:=0.0")


def station(name, pose):
    return {"type": "Feature",
            "geometry": {"type": "Point", "coordinates": lonlat(pose[0], pose[1])},
            "properties": {"kind": "station", "name": name, "heading_deg": 180.0}}


def route(name, points, step=4.0):
    dense = [points[0]]
    for (x0, y0), (x1, y1) in zip(points, points[1:]):
        n = max(1, math.ceil(math.hypot(x1 - x0, y1 - y0) / step))
        dense += [(x0 + (x1 - x0) * k / n, y0 + (y1 - y0) * k / n) for k in range(1, n + 1)]
    return {"type": "Feature",
            "geometry": {"type": "LineString", "coordinates": [lonlat(x, y) for x, y in dense]},
            "properties": {"kind": "route", "name": name}}, dense


ROUTE_AB, ROUTE_AB_XY = route("E-ab", [(0.0, -3.0), (0.0, 0.0), (12.0, 0.0), (12.0, -3.0)])
# From the lawn's east edge (its "entry") to B.
ROUTE_LAWN_B, ROUTE_LAWN_B_XY = route("E-lawn-b", [(6.0, 0.0), (12.0, 0.0), (12.0, -3.0)])


def offset_from(xy, line):
    best = float("inf")
    for (x0, y0), (x1, y1) in zip(line, line[1:]):
        dx, dy = x1 - x0, y1 - y0
        t = max(0.0, min(1.0, ((xy[0] - x0) * dx + (xy[1] - y0) * dy) / (dx * dx + dy * dy)))
        best = min(best, math.hypot(xy[0] - x0 - t * dx, xy[1] - y0 - t * dy))
    return best


class NetworkWatcher(Watcher):
    def __init__(self):
        super().__init__()
        self.phases = []
        self.contact_at = []          # ground truth (x, y) while the contacts touch
        self.docked_at = []
        latched = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, "/battery_supervisor/state", self._on_phase, latched)
        self.create_subscription(String, "/battery_supervisor/docked_at", self._on_docked,
                                 latched)
        self.create_subscription(Bool, "/dock_contact_truth", self._on_contact, 10)

    def _on_phase(self, message):
        if not self.phases or self.phases[-1] != message.data:
            self.phases.append(message.data)

    def _on_docked(self, message):
        self.docked_at.append(message.data)

    def _on_contact(self, message):
        if message.data and self.track:
            self.contact_at.append(self.track[-1][:2])

    def call(self, service):
        client = self.create_client(Trigger, service)
        assert client.wait_for_service(timeout_sec=20.0), f"no {service}"
        future = client.call_async(Trigger.Request())
        assert self.spin_for(20.0, future.done), f"{service} did not answer"
        return future.result()


def with_dock(stack, watcher, features, station_name, route_name):
    """What the fleet agent does with order.dock: the site's "dock" member,
    then site_map_server/reload and battery_supervisor/reload_site."""
    with open(stack.site_file, "w", encoding="utf-8") as handle:
        json.dump({"type": "FeatureCollection", "features": features,
                   "dock": {"station": station_name, "route": route_name}}, handle)
    for service in ("/site_map_server/reload", "/battery_supervisor/reload_site"):
        answer = watcher.call(service)
        assert answer.success, f"{service}: {answer.message}"


def run_runner(stack, tmp_path):
    log_path = tmp_path / "mission_runner.log"
    log = open(log_path, "w", encoding="utf-8")
    runner = subprocess.Popen(
        ["ros2", "run", "robot_missions", "mission_runner", "--ros-args",
         "-p", f"site_file:={stack.site_file}",
         "-p", f"state_file:={tmp_path / 'mission_state.json'}",
         "-p", f"cut_width:={CUT_WIDTH}"],
        stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    stack._procs.append(runner)
    return log_path


def tail(path, n=30):
    return "".join(open(path, encoding="utf-8").readlines()[-n:])


def test_transit_between_two_stations_docks_at_the_second(site_dock_stack, tmp_path):
    features = [station(STATION_A, A), station(STATION_B, B), ROUTE_AB]
    stack = site_dock_stack(features, sim_args(0.9), monitor=MONITOR,
                            supervisor={"last_dock_file": str(tmp_path / "last_dock.json")})
    log_path = run_runner(stack, tmp_path)
    watcher = NetworkWatcher()
    try:
        assert watcher.spin_for(30.0, lambda: watcher.status is not None
                                and watcher.phases and watcher.phases[-1] == "NORMAL"), \
            f"no runner status or supervisor not NORMAL: {watcher.phases}"
        with_dock(stack, watcher, features, STATION_B, "E-ab")
        start_mission(watcher, {"type": "transit", "route": "E-ab",
                                "params": {"dock": True, "max_offset_m": 3.0}})
        finished = watcher.spin_for(
            TIMEOUT_S, lambda: watcher.status and watcher.status["state"] in ("DONE", "FAILED"))
        assert finished, f"not done: {watcher.status}; {watcher.phases}\n{tail(log_path)}"
        assert watcher.status["state"] == "DONE", f"{watcher.status}\n{tail(log_path)}"
        it = iter(watcher.phases)
        assert all(p in it for p in ("RETURNING", "DOCKING", "CHARGING")), watcher.phases
        assert "SAFE_STOP" not in watcher.phases
        # Ground truth: docked AT B, and on the route all the way there.
        assert watcher.contact_at, "the contacts never touched"
        x, y = watcher.contact_at[-1]
        assert math.hypot(x - B[0], y - B[1]) < 0.3, f"docked at ({x:.2f}, {y:.2f}), not B"
        worst = max(offset_from((px, py), ROUTE_AB_XY) for px, py, _ in watcher.track)
        print(f"transit A->B: worst ground-truth offset from the route {worst:.2f} m, "
              f"supervisor {watcher.phases}")
        assert worst < 1.0
        assert watcher.spin_for(5.0, lambda: watcher.docked_at
                                and watcher.docked_at[-1] == STATION_B), watcher.docked_at
        assert json.loads((tmp_path / "last_dock.json").read_text())["name"] == STATION_B
        # The order ends: the agent puts the robot's own site back — one with
        # its own `home` station, far from B. The robot is still at B, so B
        # stays its dock and its state.dock (review of PR #64, item 1).
        own = [station("home", (-5.0, 5.0, math.pi / 2))]
        with open(stack.site_file, "w", encoding="utf-8") as handle:
            json.dump({"type": "FeatureCollection", "features": own}, handle)
        for service in ("/site_map_server/reload", "/battery_supervisor/reload_site"):
            answer = watcher.call(service)
            assert answer.success, f"{service}: {answer.message}"
        assert "memory" in answer.message and STATION_B in answer.message, answer.message
        watcher.spin_for(3.0, lambda: False)
        assert watcher.docked_at[-1] == STATION_B, watcher.docked_at
    finally:
        watcher.destroy_node()


def test_low_battery_returns_to_the_orders_dock_along_its_route(site_dock_stack, tmp_path):
    features = [lawn_feature(), station(STATION_A, A), station(STATION_B, B), ROUTE_LAWN_B]
    stack = site_dock_stack(features, sim_args(0.33), monitor=MONITOR,
                            supervisor={"return_soc": 0.30, "critical_soc": 0.05,
                                        "last_dock_file": str(tmp_path / "last_dock.json")})
    log_path = run_runner(stack, tmp_path)
    watcher = NetworkWatcher()
    try:
        assert watcher.spin_for(30.0, lambda: watcher.status is not None
                                and watcher.phases and watcher.phases[-1] == "NORMAL"), \
            f"no runner status or supervisor not NORMAL: {watcher.phases}"
        with_dock(stack, watcher, features, STATION_B, "E-lawn-b")
        start_mission(watcher, {"type": "coverage", "area": "cim", "params": {"overlap": 0.2}})
        finished = watcher.spin_for(
            TIMEOUT_S, lambda: watcher.status and watcher.status["state"] in ("DONE", "FAILED"))
        assert finished, f"not done: {watcher.status}; {watcher.phases}\n{tail(log_path)}"
        assert watcher.status["state"] == "DONE", f"{watcher.status}\n{tail(log_path)}"
        trip = ["RETURNING", "DOCKING", "CHARGING", "DOCKED_IDLE", "UNDOCKING", "NORMAL"]
        it = iter(watcher.phases)
        assert all(p in it for p in trip), watcher.phases
        assert "SAFE_STOP" not in watcher.phases
        # Charged at the ORDER's station B — not A, the sim's first station.
        assert watcher.contact_at, "the contacts never touched"
        x, y = watcher.contact_at[-1]
        assert math.hypot(x - B[0], y - B[1]) < 0.3, f"docked at ({x:.2f}, {y:.2f}), not B"
        # Beyond the lawn's east edge (where the route runs to B) the robot
        # kept to the route, there and back. Not west of it: the robot starts
        # at the origin, 2 m west of the lawn, 6 m from the route (CI, PR #64).
        off_lawn = [(px, py) for px, py, _ in watcher.track if px > LAWN[1][0] + 0.5]
        assert off_lawn, "the robot never left the lawn"
        worst = max(offset_from(p, ROUTE_LAWN_B_XY) for p in off_lawn)
        print(f"low battery to the order's dock: worst off-lawn offset {worst:.2f} m, "
              f"supervisor {watcher.phases}")
        assert worst < 1.0
    finally:
        watcher.destroy_node()
