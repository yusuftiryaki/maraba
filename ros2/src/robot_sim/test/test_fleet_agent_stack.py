"""The fleet agent on the simulated robot, against a fake orchadOS. Skips without ROS.

    FakeCenter (this process, robot_fleet_agent.fake_center)
        ▲  robot_* RPCs over HTTP (live off: the agent polls)
        ▼
    fleet_agent ─► site file swap ─► site_map_server/reload, battery_supervisor/reload_site
                ─► /diagnostics (survey map drawn) ─► mission_runner/start, pause, resume
                ◄─ mission_runner/status, battery_supervisor/state, /gps/filtered

What an order from orchadOS has to survive on the real stack: the site file
swapped for the order's and put back afterwards, the coverage run reported as
states, a track and a result; a pause from the centre reaching the runner; a
restart of the robot mid-mission, after which the agent reports `paused` and
never resumes on its own; a robot that waits full on its station, which
the agent takes off the dock before the order; and the fleet planner's
evening pause, which sends the robot home to charge, where it stays until
the morning resume takes it off the dock to finish (docs/missions.md,
"Filo ajanı").

Quiet GPS, the 4 x 3 m lawn of test_mission_coverage. Spawns one GPS + Nav2
stack per test (with the battery and the station for the docked one) plus
mission_runner and fleet_agent, ~2-8 min each. CI stage `agent` (its own job:
in `mission` it took that job to its 45 min).
"""

import datetime
import math
import os
import signal
import subprocess
import time
import uuid

import pytest

pytest.importorskip("rclpy", reason="ROS 2 not sourced")

from rclpy.qos import DurabilityPolicy, QoSProfile      # noqa: E402
from std_msgs.msg import Bool, String                   # noqa: E402

from robot_fleet_agent.fake_center import FakeCenter    # noqa: E402
from robot_sim.sim_node import EARTH_RADIUS_M           # noqa: E402
from test_mission_coverage import (                     # noqa: E402
    CUT_WIDTH, DATUM_LAT, DATUM_LON, LAWN, QUIET_GPS, Watcher, lonlat)

SCHEMA = "orchados.robot/1"
ORDER_AREA = "H-2026-000001"
# The site the robot had before the order: another lawn, west of the start.
OLD_LAWN = [(-6.0, -1.5), (-2.0, -1.5), (-2.0, 1.5), (-6.0, 1.5)]
# Fast polling keeps the tests short; the default (15 s) is what the spec's
# "applied at the next poll" criterion is measured against.
POLL_S = 5.0
ORDER_DONE_S = 300.0
# How far outside the lawn a work=true point may lie: the reported position is
# /gps/filtered (quiet GPS, 2 cm noise) and the runner's `work` flag is sampled
# about once a second while the robot turns at the row ends.
WORK_MARGIN_M = 0.3

# The docked start (test_order_on_the_dock_undocks_then_runs_to_done): the robot
# boots ON the station, facing east — docks.yaml's own placeholder pose (0, 0, 0),
# which is right exactly for a robot that boots on the dock (`map` is anchored
# on the first fix). The station body is just east of it, so the order's lawn is
# WEST, where the undock (1.5 m straight back) leaves it: an orchadOS site
# carries no station, and a station off the survey map is one the planner
# drives into (docks.yaml).
DOCKED_SIM_ARGS = (*QUIET_GPS,
                   "-p", "dock_pose:=[0.0, 0.0, 0.0]",
                   # Large enough that the charge outlasts the stack's start-up:
                   # battery_supervisor goes CHARGING only on a current it hears.
                   "-p", "battery_capacity_ah:=1.0",
                   "-p", "battery_initial_soc:=0.93",
                   "-p", "battery_idle_current_a:=0.0")
# The monitor's belief matches the pack; FULL sooner than the real 0.3 A / 30 s
# (the taper is minutes long on a 1 Ah pack). charging_current_a low: the
# supervisor must still hear "charging" late in the taper if the stack is slow.
DOCKED_MONITOR = {"capacity_ah": 1.0, "taper_current_a": 1.0, "full_hold_s": 5.0}
DOCKED_SUPERVISOR = {"charging_current_a": 0.05}
WEST_LAWN = OLD_LAWN
DOCKED_IDLE_S = 400.0


def area_feature(name, corners):
    ring = [lonlat(*c) for c in corners] + [lonlat(*corners[0])]
    return {"type": "Feature", "geometry": {"type": "Polygon", "coordinates": [ring]},
            "properties": {"kind": "area", "name": name}}


def iso_now():
    return datetime.datetime.now(datetime.timezone.utc).isoformat(
        timespec="milliseconds").replace("+00:00", "Z")


def station_feature():
    # Compass heading: 90 = facing east, the docked yaw 0 (test_mission_dock).
    return {"type": "Feature", "geometry": {"type": "Point", "coordinates": lonlat(0.0, 0.0)},
            "properties": {"kind": "station", "name": "home", "heading_deg": 90.0}}


def order_message(center, lawn=LAWN):
    return {"schema": SCHEMA, "robot_id": center.robot_id, "ts": iso_now(),
            "order_id": str(uuid.uuid4()), "order_update": 0,
            "site": {"type": "FeatureCollection",
                     "features": [area_feature(ORDER_AREA, lawn)]},
            "mission": {"type": "coverage", "area": ORDER_AREA, "params": {"overlap": 0.2}},
            "issued_at": iso_now()}


def command_message(center, order_id, action, reason=None):
    message = {"schema": SCHEMA, "robot_id": center.robot_id, "ts": iso_now(),
               "action_id": str(uuid.uuid4()), "order_id": order_id, "action": action}
    if reason is not None:
        message["reason"] = reason
    return message


def east_north(lat, lon):
    north = math.radians(lat - DATUM_LAT) * EARTH_RADIUS_M
    east = math.radians(lon - DATUM_LON) * EARTH_RADIUS_M * math.cos(math.radians(DATUM_LAT))
    return east, north


def outside_lawn_m(east, north, lawn=LAWN):
    (x0, y0), (x1, y1) = lawn[0], lawn[2]
    return math.hypot(max(x0 - east, 0.0, east - x1), max(y0 - north, 0.0, north - y1))


class AgentWatcher(Watcher):
    """The coverage Watcher (runner status, ground truth) plus the supervisor's
    phase (and every phase seen, in order), every runner state seen, and
    whether the station's contacts touch (the sim's ground truth)."""

    def __init__(self):
        super().__init__()
        self.supervisor = None
        self.phases = []
        self.states = []
        self.contact = None
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, "/battery_supervisor/state", self._on_phase, latched)
        self.create_subscription(Bool, "/dock_contact_truth", self._on_contact, 10)

    def _on_status(self, message):
        super()._on_status(message)
        self.states.append(self.status["state"])

    def _on_phase(self, message):
        self.supervisor = message.data
        if not self.phases or self.phases[-1] != message.data:
            self.phases.append(message.data)

    def _on_contact(self, message):
        self.contact = message.data


class Robot:
    """The simulated robot with mission_runner and the fleet agent, talking to
    `center`. Both extra processes are the stack's (killed with it)."""

    def __init__(self, stack, tmp_path, center):
        self.stack = stack
        with open(self.stack.site_file, "rb") as handle:
            self.original_site = handle.read()
        self.tmp = tmp_path
        self.center = center
        self.state_dir = str(tmp_path / "fleet")
        self.runner = self.start_runner()
        self.agent = self.start_agent()
        self.watcher = AgentWatcher()

    def _spawn(self, name, cmd, env=None):
        log = open(self.tmp / f"{name}.log", "a", encoding="utf-8")
        proc = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT,
                                start_new_session=True, env=env)
        log.close()
        self.stack._procs.append(proc)
        return proc

    def start_runner(self):
        return self._spawn("mission_runner", [
            "ros2", "run", "robot_missions", "mission_runner", "--ros-args",
            "-p", f"site_file:={self.stack.site_file}",
            "-p", f"state_file:={self.tmp / 'mission_state.json'}",
            "-p", f"cut_width:={CUT_WIDTH}"])

    def start_agent(self):
        env = dict(os.environ,
                   ORCHADOS_SUPABASE_URL=self.center.url,
                   ORCHADOS_SUPABASE_ANON_KEY=self.center.anon_key,
                   ORCHADOS_ROBOT_EMAIL=self.center.email,
                   ORCHADOS_ROBOT_PASSWORD=self.center.password,
                   ORCHADOS_ROBOT_ID=self.center.robot_id)
        return self._spawn("fleet_agent", [
            "ros2", "run", "robot_fleet_agent", "fleet_agent", "--ros-args",
            "-p", f"site_file:={self.stack.site_file}",
            "-p", f"state_dir:={self.state_dir}",
            "-p", "live:=false",
            "-p", f"poll_s:={POLL_S}",
            "-p", f"work_width_m:={CUT_WIDTH}"], env=env)

    def kill(self, proc):
        os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
        proc.wait(timeout=15)
        self.stack._procs.remove(proc)

    def log(self, name, lines=30):
        try:
            with open(self.tmp / f"{name}.log", encoding="utf-8") as handle:
                return "".join(handle.readlines()[-lines:])
        except FileNotFoundError:
            return "(no log)"

    def logs(self):
        return (f"\nfleet_agent's log:\n{self.log('fleet_agent')}"
                f"\nmission_runner's log:\n{self.log('mission_runner')}")

    def wait_ready(self):
        """The runner and the supervisor have spoken: an order is not `busy`."""
        assert self.watcher.spin_for(
            60.0, lambda: self.watcher.status is not None
            and self.watcher.supervisor == "NORMAL"), (
            f"runner {self.watcher.status}, supervisor {self.watcher.supervisor}" + self.logs())

    def dispatch(self, lawn=LAWN):
        order = order_message(self.center, lawn)
        self.center.put_order(order)
        return order["order_id"]

    def wait_running(self, order_id, timeout_s=90.0):
        """The order was accepted and the runner is driving it."""
        assert self.watcher.spin_for(
            timeout_s, lambda: self.watcher.status
            and self.watcher.status["state"] == "RUNNING"), (
            f"runner {self.watcher.status}, acks {self.center.acks}" + self.logs())
        # The ack follows StartMission's answer, so the runner can be RUNNING
        # a moment before the centre has it.
        assert self.spin_until_center(lambda c: c.acks, 10.0) is not None, (
            "no ack while the runner is RUNNING" + self.logs())
        assert [(a["order_id"], a["accepted"]) for a in self.center.acks] == [(order_id, True)]

    def spin_until_center(self, predicate, timeout_s):
        """Spin the watcher (it records the runner) until FakeCenter's
        predicate holds; the elapsed seconds, or None."""
        started = time.monotonic()
        if self.watcher.spin_for(timeout_s, lambda: predicate(self.center)):
            return time.monotonic() - started
        return None

    def close(self):
        self.watcher.destroy_node()


@pytest.fixture
def center():
    with FakeCenter() as fake:
        yield fake


@pytest.fixture
def robot(site_nav2_stack, tmp_path, center):
    made = Robot(site_nav2_stack([area_feature("eski", OLD_LAWN)], *QUIET_GPS),
                 tmp_path, center)
    yield made
    made.close()


@pytest.fixture
def docked_robot(site_dock_stack, tmp_path, center):
    """Booted on its station with the battery nearly full: the supervisor goes
    CHARGING, then DOCKED_IDLE. Its own site has the station and a lawn east."""
    stack = site_dock_stack([area_feature("eski", LAWN), station_feature()],
                            DOCKED_SIM_ARGS, monitor=DOCKED_MONITOR,
                            supervisor=DOCKED_SUPERVISOR)
    made = Robot(stack, tmp_path, center)
    yield made
    made.close()


def test_order_runs_to_done_and_reports_track(robot, center):
    robot.wait_ready()
    order_id = robot.dispatch()
    started = time.monotonic()
    took = robot.spin_until_center(lambda c: c.results, ORDER_DONE_S)
    assert took is not None, (
        f"no order_result in {ORDER_DONE_S:.0f} s: runner {robot.watcher.status}, "
        f"acks {center.acks}" + robot.logs())
    (result,) = center.results
    assert (result["order_id"], result["outcome"]) == (order_id, "done"), result
    assert center.order_status(order_id) == "done"
    assert [(a["order_id"], a["accepted"], a["work_width_m"]) for a in center.acks] == [
        (order_id, True, CUT_WIDTH)]

    # The whole track arrived: every chunk up to last_chunk_seq.
    seqs = sorted(seq for oid, seq in center.chunks if oid == order_id)
    assert seqs, "no track chunk"
    assert seqs == list(range(result["last_chunk_seq"] + 1)), seqs
    points = [p for seq in seqs for p in center.chunks[(order_id, seq)]["points"]]
    work = [east_north(lat, lon) for _, lat, lon, cutting in points if cutting]
    assert len(work) >= 30, f"only {len(work)} work points"
    worst = max(outside_lawn_m(e, n) for e, n in work)
    assert worst <= WORK_MARGIN_M, f"a work point {worst:.2f} m outside the lawn"
    times = [p[0] for p in points]
    assert times == sorted(times)

    # States went through the order: received ... running ... done.
    seen = [s["mission_state"] for s in center.states if s["order_id"] == order_id]
    assert seen[0] == "received" and "running" in seen and seen[-1] == "done", seen

    # The site is the one from before the order again.
    assert robot.watcher.spin_for(
        20.0, lambda: open(robot.stack.site_file, "rb").read() == robot.original_site), (
        "the site file was not put back" + robot.logs())
    print(f"fleet order: done in {time.monotonic() - started:.0f} s, {len(seqs)} chunk(s), "
          f"{len(points)} points ({len(work)} work), worst work point {worst:.2f} m "
          f"outside, {len(center.states)} states")


def test_pause_command_pauses_runner(robot, center):
    robot.wait_ready()
    order_id = robot.dispatch()
    robot.wait_running(order_id)

    pause = command_message(center, order_id, "pause")
    center.add_command(pause)
    started = time.monotonic()
    paused = robot.watcher.spin_for(
        20.0, lambda: robot.watcher.status["state"] == "PAUSED"
        and center.command_status(pause["action_id"]) == "ok")
    took = time.monotonic() - started
    assert paused, (f"runner {robot.watcher.status['state']}, command "
                    f"{center.command_status(pause['action_id'])}" + robot.logs())
    (answer,) = [r for r in center.action_results if r["action_id"] == pause["action_id"]]
    assert answer["ok"] is True
    # The centre hears about it as a state too.
    assert robot.spin_until_center(lambda c: any(
        s["order_id"] == order_id and s["mission_state"] == "paused" for s in c.states),
        POLL_S + 5.0) is not None
    print(f"fleet pause: runner PAUSED and command ok {took:.1f} s after it was queued "
          f"(poll {POLL_S:.0f} s)")


def test_agent_restart_does_not_resume(robot, center):
    robot.wait_ready()
    order_id = robot.dispatch()
    robot.wait_running(order_id)
    robot.watcher.spin_for(10.0)                 # a few waypoints in

    # The robot restarts mid-mission: the agent and the runner both go down.
    robot.kill(robot.agent)
    robot.kill(robot.runner)
    before = len(center.states)
    robot.watcher.status = None
    robot.runner = robot.start_runner()
    assert robot.watcher.spin_for(30.0, lambda: robot.watcher.status is not None), \
        "mission_runner did not come back" + robot.logs()
    assert robot.watcher.status["state"] == "PAUSED", robot.watcher.status
    robot.agent = robot.start_agent()

    took = robot.spin_until_center(lambda c: any(
        s["order_id"] == order_id and s["mission_state"] == "paused"
        for s in c.states[before:]), 60.0)
    assert took is not None, (
        f"no `paused` state after the restart: {center.states[before:]}" + robot.logs())

    # And it stays that way: nobody resumes but an operator.
    robot.watcher.states = []
    robot.watcher.spin_for(30.0)
    assert robot.watcher.status["state"] == "PAUSED"
    assert set(robot.watcher.states) <= {"PAUSED"}, robot.watcher.states
    after = [s["mission_state"] for s in center.states[before:] if s["order_id"] == order_id]
    assert after and set(after) == {"paused"}, after
    assert center.order_status(order_id) == "paused"
    assert center.results == []
    print(f"fleet restart: `paused` reported {took:.1f} s after the agent restarted; "
          f"runner PAUSED for 30 s, {len(after)} state(s) since")


def test_order_on_the_dock_undocks_then_runs_to_done(docked_robot, center):
    """A full robot waiting on its station (DOCKED_IDLE) takes the order: the
    agent calls battery_supervisor/resume, the robot backs off the dock, and
    only once the supervisor is NORMAL does the usual setup run — the ack still
    comes after the start, so orchadOS sees one accepted order and `done`."""
    robot = docked_robot
    watcher = robot.watcher
    assert watcher.spin_for(
        DOCKED_IDLE_S, lambda: watcher.status is not None
        and watcher.supervisor == "DOCKED_IDLE"), (
        f"runner {watcher.status}, supervisor went {watcher.phases}" + robot.logs())
    assert watcher.spin_for(5.0, lambda: watcher.contact is not None)
    assert watcher.contact is True, "DOCKED_IDLE, but the contacts do not touch"

    order_id = robot.dispatch(WEST_LAWN)
    started = time.monotonic()
    assert watcher.spin_for(90.0, lambda: watcher.supervisor == "NORMAL"
                            and "UNDOCKING" in watcher.phases), (
        f"no undock: supervisor went {watcher.phases}, acks {center.acks}" + robot.logs())
    undocked = time.monotonic() - started
    assert watcher.contact is False, "NORMAL again, but the contacts still touch"

    took = robot.spin_until_center(lambda c: c.results, ORDER_DONE_S)
    assert took is not None, (
        f"no order_result in {ORDER_DONE_S:.0f} s after the undock: runner "
        f"{watcher.status}, supervisor {watcher.phases}, acks {center.acks}" + robot.logs())
    (result,) = center.results
    assert (result["order_id"], result["outcome"]) == (order_id, "done"), result
    # One ack, accepted: the undock is not a refusal and not a second ack.
    assert [(a["order_id"], a["accepted"]) for a in center.acks] == [(order_id, True)]
    seen = [s["mission_state"] for s in center.states if s["order_id"] == order_id]
    assert seen[0] == "received" and "running" in seen and seen[-1] == "done", seen
    # The supervisor: on the dock, off it, and never stopped.
    it = iter(watcher.phases)
    assert all(phase in it for phase in ["DOCKED_IDLE", "UNDOCKING", "NORMAL"]), \
        watcher.phases
    assert "SAFE_STOP" not in watcher.phases, watcher.phases

    # The lawn was cut where the order said, west of the station.
    seqs = sorted(seq for oid, seq in center.chunks if oid == order_id)
    points = [p for seq in seqs for p in center.chunks[(order_id, seq)]["points"]]
    work = [east_north(lat, lon) for _, lat, lon, cutting in points if cutting]
    assert len(work) >= 30, f"only {len(work)} work points"
    worst = max(outside_lawn_m(e, n, WEST_LAWN) for e, n in work)
    assert worst <= WORK_MARGIN_M, f"a work point {worst:.2f} m outside the lawn"
    assert robot.watcher.spin_for(
        20.0, lambda: open(robot.stack.site_file, "rb").read() == robot.original_site), (
        "the site file was not put back" + robot.logs())
    print(f"fleet order on the dock: undocked (supervisor NORMAL) {undocked:.0f} s after "
          f"the order, done {time.monotonic() - started:.0f} s after it; supervisor went "
          f"{watcher.phases}; {len(points)} points ({len(work)} work), worst work point "
          f"{worst:.2f} m outside")


def test_evening_pause_docks_and_charges_then_the_morning_resume_undocks_to_done(
        docked_robot, center):
    """orchadOS's planner pauses a job in the evening (planner_evening): the
    agent pauses the runner and sends the robot home; it docks, charges and
    stays PAUSED on the dock — full, it does NOT undock by itself. The
    morning resume (planner_morning) takes it off the dock and the job runs
    on to `done`, one order and one result."""
    robot = docked_robot
    watcher = robot.watcher
    assert watcher.spin_for(
        DOCKED_IDLE_S, lambda: watcher.status is not None
        and watcher.supervisor == "DOCKED_IDLE"), (
        f"runner {watcher.status}, supervisor went {watcher.phases}" + robot.logs())
    order_id = robot.dispatch(WEST_LAWN)
    robot.wait_running(order_id, timeout_s=180.0)
    watcher.spin_for(15.0)                       # some of the lawn cut

    evening = command_message(center, order_id, "pause", "planner_evening")
    center.add_command(evening)
    started = time.monotonic()
    watcher.phases = [watcher.supervisor]
    assert watcher.spin_for(
        30.0, lambda: center.command_status(evening["action_id"]) == "ok"), (
        f"evening pause: {center.command_status(evening['action_id'])}" + robot.logs())
    assert watcher.status["state"] == "PAUSED", watcher.status
    assert watcher.spin_for(
        DOCKED_IDLE_S, lambda: watcher.supervisor == "DOCKED_IDLE" and watcher.contact), (
        f"not home and full: supervisor went {watcher.phases}, contact {watcher.contact}"
        + robot.logs())
    home = time.monotonic() - started
    it = iter(watcher.phases)
    assert all(phase in it for phase in ["RETURNING", "DOCKING", "CHARGING", "DOCKED_IDLE"]), \
        watcher.phases
    assert "SAFE_STOP" not in watcher.phases, watcher.phases

    # Full on the dock, and it stays: no undock, the runner PAUSED.
    watcher.states = []
    watcher.spin_for(30.0)
    assert watcher.supervisor == "DOCKED_IDLE" and watcher.contact is True, watcher.phases
    assert set(watcher.states) <= {"PAUSED"}, watcher.states
    assert center.results == []
    assert robot.spin_until_center(lambda c: any(
        s["order_id"] == order_id and s["mission_state"] == "paused" for s in c.states),
        POLL_S + 5.0) is not None

    morning = command_message(center, order_id, "resume", "planner_morning")
    center.add_command(morning)
    resumed = time.monotonic()
    watcher.phases = [watcher.supervisor]
    assert watcher.spin_for(
        120.0, lambda: center.command_status(morning["action_id"]) == "ok"), (
        f"morning resume: {center.command_status(morning['action_id'])}, supervisor went "
        f"{watcher.phases}" + robot.logs())
    it = iter(watcher.phases)
    assert all(phase in it for phase in ["UNDOCKING", "NORMAL"]), watcher.phases
    assert watcher.contact is False, "resumed, but the contacts still touch"

    took = robot.spin_until_center(lambda c: c.results, ORDER_DONE_S)
    assert took is not None, (
        f"no order_result in {ORDER_DONE_S:.0f} s after the morning resume: runner "
        f"{watcher.status}, supervisor {watcher.phases}" + robot.logs())
    (result,) = center.results
    assert (result["order_id"], result["outcome"]) == (order_id, "done"), result
    assert [(a["order_id"], a["accepted"]) for a in center.acks] == [(order_id, True)]
    answers = {r["action_id"]: r for r in center.action_results}
    assert answers[evening["action_id"]]["ok"] is True
    assert answers[morning["action_id"]]["ok"] is True
    assert robot.watcher.spin_for(
        20.0, lambda: open(robot.stack.site_file, "rb").read() == robot.original_site), (
        "the site file was not put back" + robot.logs())
    print(f"fleet evening/morning: home and full {home:.0f} s after the evening pause; "
          f"done {time.monotonic() - resumed:.0f} s after the morning resume; "
          f"supervisor after it went {watcher.phases}")
