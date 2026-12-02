"""The simulated robot against the REAL local orchadOS, end to end. Skips
without ROS or without ORCHADOS_E2E_URL / _ANON_KEY / _SERVICE_KEY.

    orchadOS (local Supabase: PostgREST + Auth + Realtime)
       ▲  testing.seed_robot_sim, ops_dispatch_robot_mission, ops_robot_command,
       │  ops_service_coverage (this test, as service_role and as ops)
       │
       ├── TcpProxy (tcp_proxy.py: the robot's network, cut for 60 s) ◄── fleet_agent
       │                                                                   │ order site
       └── ops on the live channel robot:<id> (this test)                  ▼
                                 sim_node (obstacles from the order's site: site_to_sim)
                                 + GPS + Nav2 stack + mission_runner, /ground_truth

The acceptance criteria of the robot bridge (orchadOS
docs/superpowers/specs/2026-12-02-robot-koprusu-design.md §7), measured:

  1. quiet GPS: the order ends `done`; coverage-v1 (orchadOS, from the
     robot's own track) is within 5 points of the coverage maraba measures on
     ground truth (coverage_truth.measure);
  2. pause / resume with the live channel open: applied within 2 s;
     (without it: at the next poll — the restart run, live off, measures it);
  3. agent restart mid-mission: `paused`, nothing resumes for 30 s, ops
     `resume` finishes it and coverage is computed;
  4. a 60 s network cut: no chunk and no state lost, coverage on the whole track;
  6. NEO-6M wander: the same order, the numbers reported (no threshold).
(5, what the owner sees, is orchadOS's: pgTAP and its web e2e.)

1, 2 and 4 are ONE run (quiet_run, module scope): pause and resume early, the
cut in the middle, the coverage at the end. 3 and 6 are a run each. Each run
reseeds the fixture (testing.seed_robot_sim), so the order is always the same
20 x 15 m parcel with six trees and a keepout, and the robot starts at its
entry point (the simulator's datum). Cut width 0.5 m (mission_runner
cut_width, agent work_width_m) (MISSION_TIMEOUT_S says how long that really is).

Manual only (scripts/fleet_e2e.sh, ci.sh stage `fleet`; docs/missions.md
"Uçtan uca: gerçek orchadOS'a karşı"). ~1.5-2 h a run, ~5 h for the three.
"""

import datetime
import json
import os
import shlex
import signal
import subprocess
import time
import urllib.error
import urllib.request

import pytest

pytest.importorskip("rclpy", reason="ROS 2 not sourced")

E2E_ENV = ("ORCHADOS_E2E_URL", "ORCHADOS_E2E_ANON_KEY", "ORCHADOS_E2E_SERVICE_KEY")
_MISSING = [name for name in E2E_ENV if not os.environ.get(name)]
# ⚠️ A mark, NOT pytest.skip(allow_module_level=True): with ROS sourced (the
# launch_testing plugin loaded) a module-level skip here took every OTHER file
# of the same pytest run with it — "collected 0 items / 1 skipped".
pytestmark = pytest.mark.skipif(
    bool(_MISSING),
    reason=f"no local orchadOS: {', '.join(_MISSING)} not set (scripts/fleet_e2e.sh)")

from rclpy.qos import DurabilityPolicy, QoSProfile      # noqa: E402
from shapely.geometry import Polygon                    # noqa: E402
from std_msgs.msg import String                         # noqa: E402

from conftest import SiteNav2Stack                      # noqa: E402
from robot_fleet_agent.realtime import RealtimeClient   # noqa: E402
from robot_sim.coverage_truth import measure            # noqa: E402
from robot_sim.site_world import to_lonlat, to_world    # noqa: E402
from tcp_proxy import TcpProxy                          # noqa: E402
from test_mission_coverage import QUIET_GPS, Watcher    # noqa: E402

OPS_EMAIL = os.environ.get("ORCHADOS_E2E_OPS_EMAIL", "ops@example.com")
ROBOT_EMAIL = os.environ.get("ORCHADOS_E2E_ROBOT_EMAIL", "robot@example.com")
PASSWORD = os.environ.get("ORCHADOS_E2E_PASSWORD", "orchados-dev")
NEO6M_GPS = ()                       # sim_node's defaults: 2 m wander (tau 60 s) + 1 m noise
CUT_WIDTH = 0.5
# MEASURED: 20-30 s a waypoint (311 of them; rows through the tree bands are
# split round every tree), so the quiet run took ~2.5 h, not the half hour a
# 20 x 15 m lawn at 0.5 m looks like. The brief's "stack + 3600 s" was too short.
MISSION_TIMEOUT_S = 12600.0
COVERAGE_WAIT_S = 60.0
DB_POLL_S = 2.0
# The site the robot had before the order: a small lawn west of the parcel.
OLD_LAWN = [(-6.0, -1.5), (-2.0, -1.5), (-2.0, 1.5), (-6.0, 1.5)]
LIVE_APPLY_S = 2.0                   # criterion 2, live channel open
POLL_S = 15.0                        # the agent's default poll
POLL_APPLY_SLACK_S = 3.0             # RPC + service call on top of one poll interval
TRUTH_TOLERANCE = 0.05               # criterion 1
# A floor under the ground truth of the quiet and restart runs: two numbers
# that agree near zero (an order that mowed nothing) prove nothing. MEASURED:
# 0.67-0.68.
TRUTH_FLOOR = 0.5
CUT_S = 60.0                         # criterion 4
NO_RESUME_S = 30.0                   # criterion 3
OPEN = ("dispatched", "accepted", "running", "paused")
# MEASURED (first quiet run): next to the keepout the runner paused itself,
# "3 waypoints in a row failed — Nav2 is not driving; resume to retry", and an
# operator's resume went on mowing. The test plays that operator.
SELF_PAUSE_WAIT_S = 10.0
# mission_runner's max_skips_in_a_row, passed to it explicitly (start_runner),
# and the start of the reason it pauses with after that many skips
# (runner_policy: f"{max_skips_in_a_row} waypoints in a row failed — ...").
# The stand-in resumes ONLY that pause; any other reason ("paused by request",
# "restored after a restart", SAFE_STOP, a goal cancelled by someone else,
# "would not undock") fails the run: a replayed bridge `pause` or an
# unexpected restart must not be papered over.
RUNNER_MAX_SKIPS = 3
SELF_PAUSE_REASON = f"{RUNNER_MAX_SKIPS} waypoints in a row failed"
MAX_OPERATOR_RESUMES = 20
# The NEO-6M run is a measurement: its map is metres off, the robot meets the
# trees far more often (6 self-pauses by waypoint 44 of 311, MEASURED), and a
# cap that ends the run would leave nothing to report. MISSION_TIMEOUT_S bounds it.
NEO6M_MAX_OPERATOR_RESUMES = 200


def iso_to_epoch(text):
    return datetime.datetime.fromisoformat(text.replace("Z", "+00:00")).timestamp()


# --- orchadOS ------------------------------------------------------------------

class Orchados:
    """The local orchadOS over REST: service_role for the testing fixture, ops
    for everything an operator does. The ops token is renewed every 20 min
    (a run outlives the local 1 h expiry)."""

    def __init__(self):
        self.url = os.environ["ORCHADOS_E2E_URL"].rstrip("/")
        self.anon = os.environ["ORCHADOS_E2E_ANON_KEY"]
        self.service = os.environ["ORCHADOS_E2E_SERVICE_KEY"]
        self._token = None
        self._token_at = 0.0

    def _http(self, method, path, body=None, key=None, token=None, profile=None):
        headers = {"apikey": key or self.anon,
                   "Authorization": f"Bearer {token or key or self.anon}",
                   "Content-Type": "application/json"}
        if profile:
            headers["Content-Profile" if method == "POST" else "Accept-Profile"] = profile
        data = None if body is None else json.dumps(body).encode()
        request = urllib.request.Request(self.url + path, data=data, headers=headers,
                                         method=method)
        try:
            with urllib.request.urlopen(request, timeout=30) as response:
                raw = response.read()
        except urllib.error.HTTPError as err:
            raise AssertionError(f"{method} {path}: HTTP {err.code} "
                                 f"{err.read().decode(errors='replace')}") from None
        return json.loads(raw) if raw else None

    def token(self):
        if self._token is None or time.monotonic() - self._token_at > 1200.0:
            answer = self._http("POST", "/auth/v1/token?grant_type=password",
                                {"email": OPS_EMAIL, "password": PASSWORD})
            self._token, self._token_at = answer["access_token"], time.monotonic()
        return self._token

    def ops_rpc(self, name, body):
        return self._http("POST", f"/rest/v1/rpc/{name}", body, token=self.token())

    def ops_get(self, query):
        return self._http("GET", f"/rest/v1/{query}", token=self.token())

    def seed(self):
        return self._http("POST", "/rest/v1/rpc/seed_robot_sim", {}, key=self.service,
                          profile="testing")

    def dispatch(self, seed):
        return self.ops_rpc("ops_dispatch_robot_mission",
                            {"p_request_id": seed["request_id"], "p_robot_id": seed["robot_id"]})

    def mission(self, mission_id):
        (row,) = self.ops_get(f"robot_mission?id=eq.{mission_id}&select=*")
        return row

    def chunks(self, mission_id):
        return self.ops_get(f"robot_track_chunk?mission_id=eq.{mission_id}"
                            "&select=chunk_seq,points,created_at&order=chunk_seq")

    def chunk_seqs(self, mission_id):
        return [r["chunk_seq"] for r in self.ops_get(
            f"robot_track_chunk?mission_id=eq.{mission_id}&select=chunk_seq&order=chunk_seq")]

    def robot_state(self, robot_id):
        rows = self.ops_get(f"robot_state?robot_id=eq.{robot_id}&select=*")
        return rows[0] if rows else None

    def command(self, mission_id, action):
        return self.ops_rpc("ops_robot_command", {"p_mission_id": mission_id, "p_action": action})

    def commands(self, mission_id):
        return self.ops_get(f"robot_mission_command?mission_id=eq.{mission_id}"
                            "&select=id,action,status&order=requested_at")

    def command_status(self, action_id):
        (row,) = self.ops_get(f"robot_mission_command?id=eq.{action_id}&select=status,message")
        return row["status"]

    def coverage(self, seed, mission_id):
        """ops_service_coverage (done missions only), else the newest
        robot_mission_coverage row of the mission (a failed NEO-6M run)."""
        rows = self.ops_rpc("ops_service_coverage", {"p_request_id": seed["request_id"]})
        rows = [r for r in rows or [] if r["mission_id"] == mission_id and r["coverage_id"]]
        if rows:
            return rows[0]
        rows = self.ops_get(f"robot_mission_coverage?mission_id=eq.{mission_id}"
                            "&select=id,ratio,mowable_area_m2,covered_area_m2,params"
                            "&order=computed_at.desc&limit=1")
        return rows[0] if rows else None


class LiveListener:
    """ops on the robot's private live channel (what the web's live card
    joins): every broadcast the agent sends, with the monotonic time it came."""

    def __init__(self, center, robot_id):
        self.events = []
        self._client = RealtimeClient(center.url, center.anon, f"robot:{robot_id}",
                                      token=center.token, on_event=self._on_event)
        self._client.start()

    def _on_event(self, event, payload):
        self.events.append((time.monotonic(), event, payload))

    def states_between(self, start, end):
        return [p for t, e, p in self.events if e == "state" and start <= t <= end]

    def states_since(self, since):
        return [p for t, e, p in self.events if e == "state" and t >= since]

    def first_state_after(self, since):
        times = [t for t, e, _ in self.events if e == "state" and t >= since]
        return times[0] if times else None

    def close(self):
        self._client.stop()


# --- the robot -------------------------------------------------------------------

class E2EWatcher(Watcher):
    """The coverage Watcher (runner status, cutting ground truth) plus the
    supervisor's phase and every runner state seen, with its time."""

    def __init__(self):
        super().__init__()
        self.supervisor = None
        self.states = []
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, "/battery_supervisor/state", self._on_phase, latched)

    def _on_status(self, message):
        super()._on_status(message)
        self.states.append((time.monotonic(), self.status["state"]))

    def _on_phase(self, message):
        self.supervisor = message.data

    @property
    def state(self):
        return self.status["state"] if self.status else None


def lonlat_feature(kind, name, corners, datum):
    ring = [list(to_lonlat(x, y, datum["lat"], datum["lon"])) for x, y in corners]
    return {"type": "Feature", "geometry": {"type": "Polygon", "coordinates": [ring + ring[:1]]},
            "properties": {"kind": kind, "name": name}}


def sim_obstacles(site_path, datum):
    """site_to_sim's sim_node arguments for the order's site, and the same
    obstacles as (x, y, r) circles (the ground truth leaves them out)."""
    out = subprocess.run(["ros2", "run", "robot_sim", "site_to_sim", site_path,
                          "--datum", f"{datum['lat']!r},{datum['lon']!r}"],
                         capture_output=True, text=True, timeout=60, check=True).stdout
    args = shlex.split(out)
    values = {}
    for token in args:
        if ":=" in token:
            key, value = token.split(":=", 1)
            values[key] = json.loads(value)
    centers, radii = values.get("obstacle_centers", []), values.get("obstacle_radii", [])
    circles = [(centers[2 * i], centers[2 * i + 1], r) for i, r in enumerate(radii)]
    return args, circles


class Run:
    """One order on the simulated robot: seeded, dispatched, the stack up with
    the order's obstacles, mission_runner and fleet_agent talking to orchadOS
    (through `proxy` when given)."""

    def __init__(self, workdir, center, gps_args, live, poll_s=POLL_S, proxy=None):
        self.workdir = workdir
        self.center = center
        self.proxy = proxy
        self.live = live
        self.poll_s = poll_s
        self.stack = None
        self.listener = None
        self.watcher = None
        self.seed = center.seed()
        self.datum = self.seed["datum"]
        self.robot_id = self.seed["robot_id"]
        self.mission_id = center.dispatch(self.seed)
        self.site = center.mission(self.mission_id)["site"]
        site_path = os.path.join(workdir, "order_site.geojson")
        with open(site_path, "w", encoding="utf-8") as handle:
            json.dump(self.site, handle)
        (area,) = [f for f in self.site["features"] if f["properties"]["kind"] == "area"]
        self.lawn = Polygon([to_world(lon, lat, self.datum["lat"], self.datum["lon"])
                             for lon, lat in area["geometry"]["coordinates"][0]])
        obstacle_args, self.exclude = sim_obstacles(site_path, self.datum)
        self.state_dir = os.path.join(workdir, "fleet")
        self.operator_resumes = []
        self.issued = []                 # (action_id, action) of every ops command sent
        try:
            self.stack = SiteNav2Stack(
                workdir, [lonlat_feature("area", "eski", OLD_LAWN, self.datum)],
                "-p", f"datum_lat:={self.datum['lat']!r}", "-p", f"datum_lon:={self.datum['lon']!r}",
                *obstacle_args, *gps_args)
            self.listener = LiveListener(center, self.robot_id)
            self.watcher = E2EWatcher()
            self.runner = self.start_runner()
            self.wait_ready()
            self.agent = self.start_agent()
        except BaseException:
            self.close()
            raise

    # processes ---------------------------------------------------------------

    def _spawn(self, name, cmd, env=None):
        log = open(os.path.join(self.workdir, f"{name}.log"), "a", encoding="utf-8")
        proc = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT,
                                start_new_session=True, env=env)
        log.close()
        self.stack._procs.append(proc)          # killed with the stack
        return proc

    def start_runner(self):
        return self._spawn("mission_runner", [
            "ros2", "run", "robot_missions", "mission_runner", "--ros-args",
            "-p", f"site_file:={self.stack.site_file}",
            "-p", f"state_file:={os.path.join(self.workdir, 'mission_state.json')}",
            "-p", f"cut_width:={CUT_WIDTH}",
            "-p", f"max_skips_in_a_row:={RUNNER_MAX_SKIPS}"])

    def start_agent(self):
        # Not the test's own ORCHADOS_E2E_* (the service key above all).
        env = dict({k: v for k, v in os.environ.items() if not k.startswith("ORCHADOS_E2E_")},
                   ORCHADOS_SUPABASE_URL=self.proxy.url if self.proxy else self.center.url,
                   ORCHADOS_SUPABASE_ANON_KEY=self.center.anon,
                   ORCHADOS_ROBOT_EMAIL=ROBOT_EMAIL,
                   ORCHADOS_ROBOT_PASSWORD=PASSWORD,
                   ORCHADOS_ROBOT_ID=self.robot_id)
        return self._spawn("fleet_agent", [
            "ros2", "run", "robot_fleet_agent", "fleet_agent", "--ros-args",
            "-p", f"site_file:={self.stack.site_file}",
            "-p", f"state_dir:={self.state_dir}",
            "-p", f"live:={'true' if self.live else 'false'}",
            "-p", f"poll_s:={self.poll_s}",
            "-p", f"work_width_m:={CUT_WIDTH}"], env=env)

    def kill(self, proc):
        os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
        proc.wait(timeout=15)
        self.stack._procs.remove(proc)

    def log(self, name, lines=30):
        try:
            with open(os.path.join(self.workdir, f"{name}.log"), encoding="utf-8") as handle:
                return "".join(handle.readlines()[-lines:])
        except FileNotFoundError:
            return "(no log)"

    def logs(self):
        return (f"\nfleet_agent's log:\n{self.log('fleet_agent')}"
                f"\nmission_runner's log:\n{self.log('mission_runner')}")

    def close(self):
        if self.listener is not None:
            self.listener.close()
        if self.watcher is not None:
            self.watcher.destroy_node()
            self.watcher = None
        if self.stack is not None:
            self.stack.close()

    # waiting -------------------------------------------------------------------

    def spin(self, seconds, until=None):
        return self.watcher.spin_for(seconds, until)

    def spin_db(self, seconds, probe):
        """Spin the watcher until probe() (a DB read, every DB_POLL_S) is truthy;
        its last value."""
        last = [None, 0.0]

        def check():
            if time.monotonic() - last[1] >= DB_POLL_S:
                last[1] = time.monotonic()
                last[0] = probe()
            return bool(last[0])
        self.spin(seconds, check)
        return last[0]

    def wait_ready(self):
        assert self.spin(90.0, lambda: self.watcher.status is not None
                         and self.watcher.supervisor == "NORMAL"), (
            f"runner {self.watcher.status}, supervisor {self.watcher.supervisor}" + self.logs())

    def status(self):
        return self.center.mission(self.mission_id)["status"]

    def wait_running(self, timeout_s=180.0):
        assert self.spin(timeout_s, lambda: self.watcher.state == "RUNNING"), (
            f"runner {self.watcher.status}, order {self.status()}" + self.logs())
        assert self.spin_db(30.0, lambda: self.status() == "running"), (
            f"order {self.status()} with the runner RUNNING" + self.logs())

    def wait_finished(self, timeout_s=MISSION_TIMEOUT_S, max_resumes=MAX_OPERATOR_RESUMES):
        """Until the order is closed (its status, every DB_POLL_S). An order the
        RUNNER paused on its own after RUNNER_MAX_SKIPS skips
        (SELF_PAUSE_REASON) is resumed as an operator would, SELF_PAUSE_WAIT_S
        after the pause, at most `max_resumes` times; each one is recorded in
        self.operator_resumes and reported. A pause for ANY other reason fails."""
        deadline = time.monotonic() + timeout_s
        paused_since = None
        while time.monotonic() < deadline:
            status = self.status()
            if status not in OPEN:
                return status
            if self.watcher.state == "PAUSED" and status == "paused":
                reason = (self.watcher.status or {}).get("reason") or ""
                assert reason.startswith(SELF_PAUSE_REASON), (
                    f"order paused, runner PAUSED for another reason than its own skips: "
                    f"{reason!r}" + self.logs())
                paused_since = paused_since or time.monotonic()
                if time.monotonic() - paused_since >= SELF_PAUSE_WAIT_S:
                    assert len(self.operator_resumes) < max_resumes, (
                        f"the runner paused itself {len(self.operator_resumes)} times: "
                        f"{self.operator_resumes}" + self.logs())
                    self.operator_resumes.append(reason)
                    print(f"operator resume #{len(self.operator_resumes)}: runner paused "
                          f"itself ({reason}), progress {self.watcher.status.get('index')}"
                          f"/{self.watcher.status.get('total')}")
                    self.issued.append((self.center.command(self.mission_id, "resume"),
                                        "resume"))
                    paused_since = None
                    self.spin(10.0, lambda: self.watcher.state != "PAUSED")
            else:
                paused_since = None
            self.spin(DB_POLL_S)
        raise AssertionError(f"order still {self.status()} after {timeout_s:.0f} s, runner "
                             f"{self.watcher.status}" + self.logs())

    def command(self, action, until_state, timeout_s):
        """ops_robot_command; seconds from the call until the runner is in
        `until_state` (None if not within timeout_s) and the action_id."""
        started = time.monotonic()
        action_id = self.center.command(self.mission_id, action)
        self.issued.append((action_id, action))
        ok = self.spin(timeout_s, lambda: self.watcher.state == until_state)
        return (time.monotonic() - started if ok else None), action_id

    def wait_command_ok(self, action_id, timeout_s=60.0):
        assert self.spin_db(timeout_s, lambda: self.center.command_status(action_id) != "pending"), \
            f"command {action_id} still pending" + self.logs()
        assert self.center.command_status(action_id) == "ok"

    # measuring -----------------------------------------------------------------

    def coverage(self):
        return self.spin_db(COVERAGE_WAIT_S, lambda: self.center.coverage(self.seed, self.mission_id))

    def track(self):
        """The robot's reported track: [t, lat, lon, work] of every chunk, in
        chunk order, and the chunk seqs."""
        chunks = self.center.chunks(self.mission_id)
        return [p for c in chunks for p in c["points"]], [c["chunk_seq"] for c in chunks]

    def truth(self):
        return measure(self.watcher.track, self.lawn, CUT_WIDTH, exclude=self.exclude)

    def reported(self, points):
        """coverage_truth.measure on the robot's OWN track: the same input as
        coverage-v1, so it separates the position error from the arithmetic."""
        track = [(*to_world(lon, lat, self.datum["lat"], self.datum["lon"]), bool(work))
                 for _, lat, lon, work in points]
        return measure(track, self.lawn, CUT_WIDTH, exclude=self.exclude)

    def dump(self, name, extra):
        with open(os.path.join(self.workdir, f"{name}.json"), "w", encoding="utf-8") as handle:
            json.dump(dict(extra, truth_track=self.watcher.track,
                           lawn=list(self.lawn.exterior.coords), exclude=self.exclude),
                      handle)


def finish(run, result):
    """After the order closed: the track (complete?), coverage-v1, ground truth."""
    mission = run.center.mission(run.mission_id)
    points, seqs = run.track()
    last = mission["last_chunk_seq"]
    result["status"] = mission["status"]
    result["operator_resumes"] = list(run.operator_resumes)
    # The mission's commands are exactly the ones this test sent (its pause /
    # resume and the stand-in's resumes), and every one was answered ok.
    rows = run.center.commands(run.mission_id)
    result["commands"] = [(r["action"], r["status"]) for r in rows]
    result["commands_as_issued"] = (
        sorted((r["id"], r["action"]) for r in rows) == sorted(run.issued)
        and all(r["status"] == "ok" for r in rows))
    skipped = (run.watcher.status or {}).get("skipped")
    result["skipped_waypoints"] = len(skipped) if isinstance(skipped, list) else skipped
    result["last_chunk_seq"] = last
    result["chunk_seqs_complete"] = last is not None and seqs == list(range(last + 1))
    result["chunks"] = len(seqs)
    result["points"] = len(points)
    result["work_points"] = sum(1 for p in points if p[3])
    times = [p[0] for p in points]
    result["times_sorted"] = times == sorted(times)
    result["max_point_gap_s"] = max((b - a for a, b in zip(times, times[1:])), default=None)
    result["points_by_time"] = times
    coverage = run.coverage()
    result["coverage"] = coverage and {k: coverage[k] for k in
                                       ("ratio", "mowable_area_m2", "covered_area_m2")}
    truth, overrun = run.truth()
    result["truth"], result["truth_overrun_m"] = truth, overrun
    result["reported_measure"], _ = run.reported(points)
    result["ratio"] = coverage["ratio"] if coverage else None
    return result


def summary(result):
    keys = ("status", "elapsed_s", "chunks", "last_chunk_seq", "chunk_seqs_complete", "points",
            "work_points", "max_point_gap_s", "ratio", "reported_measure", "truth",
            "truth_overrun_m", "skipped_waypoints", "operator_resumes")
    return ", ".join(f"{k} {result.get(k)!r}" if not isinstance(result.get(k), float)
                     else f"{k} {result[k]:.4f}" for k in keys)


# --- 1, 2, 4: one quiet-GPS run ----------------------------------------------------

@pytest.fixture(scope="module")
def quiet_run(ros, tmp_path_factory):
    """The quiet-GPS order with live channel, pause/resume early and a 60 s
    cut in the middle. Runs to the end and closes the stack BEFORE yielding:
    the tests read the numbers (a module-scoped stack would still be up when
    the next run's stack starts)."""
    center = Orchados()
    workdir = str(tmp_path_factory.mktemp("quiet"))
    result = {"error": None}
    host, port = center.url.split("//", 1)[1].split(":")
    proxy = TcpProxy((host, int(port.split("/")[0]))).start()
    run = None
    try:
        run = Run(workdir, center, QUIET_GPS, live=True, proxy=proxy)
        started = time.monotonic()
        run.wait_running()
        result["running_after_s"] = time.monotonic() - started
        run.spin(20.0)

        # 2: pause and resume with the live channel open.
        live_before = run.listener.first_state_after(time.monotonic() - 5.0)
        result["live_states_before_pause"] = live_before is not None
        took, pause_id = run.command("pause", "PAUSED", 20.0)
        result["pause_s"] = took
        run.wait_command_ok(pause_id)
        assert run.spin_db(30.0, lambda: run.status() == "paused"), run.status()
        run.spin(5.0)
        took, resume_id = run.command("resume", "RUNNING", 20.0)
        result["resume_s"] = took
        run.wait_command_ok(resume_id)
        print(f"quiet run: pause {result['pause_s']}, resume {result['resume_s']} s")

        # 4: a 60 s cut, mid-run.
        run.spin(120.0)
        result["chunks_before_cut"] = len(center.chunk_seqs(run.mission_id))
        before = center.robot_state(run.robot_id)
        result["cut_at"] = time.time()
        cut_mono = time.monotonic()
        proxy.cut()
        run.spin(CUT_S)
        result["runner_states_during_cut"] = sorted({s for t, s in run.watcher.states
                                                     if t >= cut_mono})
        result["runner_state_at_restore"] = run.watcher.state
        result["chunks_during_cut"] = len(center.chunk_seqs(run.mission_id))
        result["state_seq_during_cut"] = (center.robot_state(run.robot_id) or {}).get("seq")
        proxy.restore()
        restore_mono = time.monotonic()
        # The agent's WebSocket went through the proxy too: nothing it sent
        # live may have reached ops while it was cut (1 s for what was in flight).
        result["live_states_during_cut"] = len(run.listener.states_between(
            cut_mono + 1.0, restore_mono))
        result["restored_at"] = time.time()
        result["dropped_bytes"] = proxy.dropped_bytes
        # The first state the server got after the cut, and the live channel back.
        took = run.spin_db(180.0, lambda: (lambda s: s and s["seq"] != result[
            "state_seq_during_cut"] and s)(center.robot_state(run.robot_id)))
        result["state_back_s"] = (time.monotonic() - restore_mono) if took else None
        result["state_seq_before_cut"] = before and before["seq"]
        run.spin(90.0, lambda: run.listener.first_state_after(restore_mono) is not None)
        back = run.listener.first_state_after(restore_mono)
        result["live_back_s"] = back - restore_mono if back else None
        result["chunks_after_restore"] = len(center.chunk_seqs(run.mission_id))
        print(f"quiet run: cut {CUT_S:.0f} s, chunks {result['chunks_before_cut']} -> "
              f"{result['chunks_during_cut']} -> {result['chunks_after_restore']}, "
              f"state back {result['state_back_s']}, live back {result['live_back_s']}")

        # 1: to the end.
        result["final"] = run.wait_finished()
        result["elapsed_s"] = time.monotonic() - started
        finish(run, result)
        cut_points = [t for t in result["points_by_time"]
                      if result["cut_at"] <= t <= result["restored_at"]]
        result["points_in_cut"] = len(cut_points)
        near = [t for t in result["points_by_time"]
                if result["cut_at"] - 10.0 <= t <= result["restored_at"] + 10.0]
        result["cut_max_gap_s"] = max((b - a for a, b in zip(near, near[1:])), default=None)
        print("quiet run: " + summary(result))
        run.dump("quiet_run", {k: v for k, v in result.items() if k != "points_by_time"})
    except Exception as err:              # noqa: BLE001 — the tests report it
        result["error"] = f"{type(err).__name__}: {err}" + (run.logs() if run else "")
    finally:
        if run is not None:
            run.close()
        proxy.close()
    yield result


def _need(result, *keys):
    missing = [k for k in keys if result.get(k) is None]
    assert not missing, f"the quiet run did not get to {missing}: {result['error']}"


def test_e2e_pause_resume_live(quiet_run, record_property):
    _need(quiet_run, "pause_s", "resume_s")
    for key in ("pause_s", "resume_s"):
        record_property(key, round(quiet_run[key], 2))
    assert quiet_run["live_states_before_pause"], "no live state from the robot before the pause"
    assert quiet_run["pause_s"] <= LIVE_APPLY_S, f"pause took {quiet_run['pause_s']:.2f} s"
    assert quiet_run["resume_s"] <= LIVE_APPLY_S, f"resume took {quiet_run['resume_s']:.2f} s"


def test_e2e_network_cut_60s_loses_nothing(quiet_run, record_property):
    _need(quiet_run, "chunks_after_restore", "final", "ratio")
    for key in ("chunks_before_cut", "chunks_during_cut", "chunks_after_restore", "points_in_cut",
                "cut_max_gap_s", "state_back_s", "live_back_s", "max_point_gap_s",
                "dropped_bytes"):
        record_property(key, quiet_run.get(key))
    # The cut was real: the robot mowed on and nothing reached the server
    # (one chunk may have been on its way when it began).
    assert quiet_run["runner_state_at_restore"] == "RUNNING", quiet_run["runner_state_at_restore"]
    assert set(quiet_run["runner_states_during_cut"]) <= {"RUNNING"}, \
        quiet_run["runner_states_during_cut"]
    assert quiet_run["chunks_during_cut"] <= quiet_run["chunks_before_cut"] + 1
    assert quiet_run["dropped_bytes"] > 0
    assert quiet_run["live_states_during_cut"] == 0, (
        f"{quiet_run['live_states_during_cut']} live states reached ops during the cut: "
        "the agent's live channel did not go through the proxy")
    # ... and once it came back, nothing was missing.
    assert quiet_run["state_back_s"] is not None, "no state reached the server after the cut"
    assert quiet_run["chunk_seqs_complete"], (
        f"chunks missing: {quiet_run['chunks']} of last_chunk_seq {quiet_run['last_chunk_seq']}")
    assert quiet_run["times_sorted"]
    # ~1 point a second while the network was down, all of them delivered.
    assert quiet_run["points_in_cut"] >= 0.9 * CUT_S, quiet_run["points_in_cut"]
    assert quiet_run["cut_max_gap_s"] <= 5.0, quiet_run["cut_max_gap_s"]
    assert quiet_run["ratio"] is not None


def test_e2e_quiet_gps_coverage_close_to_truth(quiet_run, record_property):
    _need(quiet_run, "final", "ratio", "truth")
    for key in ("ratio", "truth", "reported_measure", "truth_overrun_m", "elapsed_s"):
        record_property(key, round(quiet_run[key], 4))
    record_property("operator_resumes", json.dumps(quiet_run["operator_resumes"]))
    record_property("skipped_waypoints", quiet_run["skipped_waypoints"])
    assert quiet_run["final"] == "done", quiet_run["final"]
    diff = abs(quiet_run["ratio"] - quiet_run["truth"])
    record_property("difference", round(diff, 4))
    assert quiet_run["commands_as_issued"], quiet_run["commands"]
    assert quiet_run["truth"] >= TRUTH_FLOOR, f"ground truth only {quiet_run['truth']:.1%}"
    assert diff <= TRUTH_TOLERANCE, (
        f"coverage-v1 {quiet_run['ratio']:.1%} vs ground truth {quiet_run['truth']:.1%} "
        f"(robot's own track measured here: {quiet_run['reported_measure']:.1%})")


# --- 3: the robot restarts mid-mission (live off: commands come with the poll) -----

def test_e2e_restart_mid_mission(ros, tmp_path, record_property):
    center = Orchados()
    run = Run(str(tmp_path), center, QUIET_GPS, live=False)
    try:
        started = time.monotonic()
        run.wait_running()
        run.spin(60.0)                                 # a few rows in

        # The robot restarts: the agent and the runner go down together.
        run.kill(run.agent)
        run.kill(run.runner)
        killed = time.time()
        run.watcher.status = None
        run.runner = run.start_runner()
        assert run.spin(60.0, lambda: run.watcher.status is not None), \
            "mission_runner did not come back" + run.logs()
        assert run.watcher.state == "PAUSED", run.watcher.status
        run.agent = run.start_agent()
        agent_up = time.monotonic()
        state = run.spin_db(120.0, lambda: (lambda s: s if s and s["mission_state"] == "paused"
                                            and iso_to_epoch(s["received_at"]) > killed
                                            else None)(center.robot_state(run.robot_id)))
        assert state, f"no `paused` after the restart: {center.robot_state(run.robot_id)}" + run.logs()
        paused_s = time.monotonic() - agent_up
        assert run.spin_db(30.0, lambda: run.status() == "paused"), run.status()

        # Nobody resumes but an operator.
        quiet_from = time.monotonic()
        run.spin(NO_RESUME_S)
        seen = {s for t, s in run.watcher.states if t >= quiet_from}
        assert run.watcher.state == "PAUSED" and seen <= {"PAUSED"}, seen
        assert run.status() == "paused"
        assert center.robot_state(run.robot_id)["mission_state"] == "paused"

        # ops resumes; without the live channel it comes with the next poll.
        took, resume_id = run.command("resume", "RUNNING", POLL_S + 30.0)
        assert took is not None, f"resume not applied: {run.watcher.status}" + run.logs()
        run.wait_command_ok(resume_id)
        status = run.wait_finished()
        result = finish(run, {"elapsed_s": time.monotonic() - started})
        result.update(restart_paused_s=paused_s, resume_poll_s=took)
        print(f"restart run: `paused` {paused_s:.1f} s after the agent came back, runner "
              f"PAUSED {NO_RESUME_S:.0f} s, resume (poll {POLL_S:.0f} s, live off) applied "
              f"in {took:.1f} s; " + summary(result))
        for key in ("restart_paused_s", "resume_poll_s", "ratio", "truth", "reported_measure",
                    "elapsed_s"):
            record_property(key, result[key] if result[key] is None else round(result[key], 4))
        record_property("operator_resumes", json.dumps(result["operator_resumes"]))
        record_property("skipped_waypoints", result["skipped_waypoints"])
        run.dump("restart_run", {k: v for k, v in result.items() if k != "points_by_time"})
        assert took <= POLL_S + POLL_APPLY_SLACK_S, f"resume took {took:.1f} s with live off"
        assert status == "done", status
        assert result["chunk_seqs_complete"], (result["chunks"], result["last_chunk_seq"])
        assert result["ratio"] is not None, "no coverage after the resumed order"
        assert result["commands_as_issued"], result["commands"]
        assert result["truth"] >= TRUTH_FLOOR, f"ground truth only {result['truth']:.1%}"
    finally:
        run.close()


# --- 6: the NEO-6M's price, measured ----------------------------------------------

def test_e2e_neo6m_wander_report(ros, tmp_path, record_property):
    center = Orchados()
    run = Run(str(tmp_path), center, NEO6M_GPS, live=True)
    try:
        started = time.monotonic()
        run.wait_running()
        status = run.wait_finished(max_resumes=NEO6M_MAX_OPERATOR_RESUMES)
        result = finish(run, {"elapsed_s": time.monotonic() - started})
        print("NEO-6M run: " + summary(result) + f", jams {run.watcher.jams}")
        for key in ("ratio", "truth", "reported_measure", "truth_overrun_m", "elapsed_s"):
            record_property(key, result[key] if result[key] is None else round(result[key], 4))
        record_property("status", status)
        record_property("operator_resumes", json.dumps(result["operator_resumes"]))
        record_property("skipped_waypoints", result["skipped_waypoints"])
        run.dump("neo6m_run", {k: v for k, v in result.items() if k != "points_by_time"})
        # A measurement, not a threshold: only that it ran and was measured.
        assert result["ratio"] is not None, f"no coverage ({status})"
        assert result["commands_as_issued"], result["commands"]
    finally:
        run.close()
