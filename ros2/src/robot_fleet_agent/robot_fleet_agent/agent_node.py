"""fleet_agent — runs orchadOS orders on mission_runner (docs/missions.md, "Filo ajanı").

The glue around agent_policy.AgentPolicy, which makes every decision; read its
docstring first, this node keeps that contract.

    orchadOS ◄──── link.Link (thread fleet-link) ◄──── outbox (state_dir/outbox)
       │ fetch, live instant_action / order_available             ▲
       ▼                                                          │ Send*
    AgentPolicy (one lock) ◄── mission_runner/status, battery_supervisor/state,
       │                        /gps/filtered, /diagnostics, /battery, 1 Hz tick
       ▼ InstallSite, RestoreSite, ReloadSite, StartMission, CallRunner, CallSupervisor
    thread fleet-calls: site_file swap, site_map_server/reload +
       battery_supervisor/reload_site, mission_runner/start|pause|resume|abort,
       battery_supervisor/resume (undock for an order or the planner's
       morning resume) and return_home (also the planner's evening pause)

Threads, and why:
  * The executor (MultiThreadedExecutor(2), web_ui's pattern) only runs the
    subscriptions, the tick and service responses. Callbacks take the policy
    lock, decide, write the snapshot/outbox and queue; nothing here waits on
    the network or on a service.
  * fleet-calls does the robot-side effects one at a time, in the order the
    policy emitted them (ReloadSite answers are matched by position), and
    ALWAYS answers the policy: a service that is not up within 1 s is skipped
    for the reloads (web_ui's reload_site rule) and a failure for the rest; a
    service that never answers is a failure after call_timeout_s; anything
    that raises is answered as a failure by the loop's last resort
    (node_rules.failure_answer) — a start after aborting it, as below.
  * Write-ahead: InstallSite, StartMission, CallRunner("resume") and
    CallSupervisor("resume") (the undock) run only if the Persist before them
    was written (node_rules.run_batch). With the disk full they are not run
    but answered to the policy as failures: a robot that moves without its
    intent on disk would be unknown after a restart. ⚠️ abort, pause and
    return_home ALWAYS run: a full disk must not keep the robot mowing, nor
    out in the field.
  * ⚠️ A START THAT NEVER ANSWERED IS ABORTED BEFORE IT IS REPORTED. The
    policy refuses the order on it (start_refused) and puts the old site back;
    a mission_runner that accepted the start late would then mow, untracked,
    with the other orchard's site. So after call_timeout_s without an answer
    the node calls mission_runner/abort, waits for that answer (again at most
    call_timeout_s), and only then gives the policy start_result(False).
  * fleet-link (link.py) makes every transport call: Supabase RPCs can block
    for several timeouts with the auth lock held.
  * The Realtime thread (live:=true) hands instant_action to the policy and
    turns order_available into a fetch.
  * Camera (orchadOS docs/arayuzler.md "Kamera"; camera:=true): every state
    gets state.camera from what the robot has now (a front frame within
    12 s, the kit's 360° camera connected, aiortc installed); a frame older
    than 2 s is not used (front_frames.py: black live frames, no photo);
    camera_request (live or in the fetch answer) goes through camera_policy
    to the photo worker (thread fleet-camera: capture, upload, report), and
    so do the automatic photos (the robot pausing itself, a new error). The
    live view (video.py, thread fleet-video) answers video_signal offers.
    ⚠️ None of it is on the mission's path: the executor callbacks only
    store the latest image or queue a job (never waiting; a full queue
    refuses), the camera decisions have their own lock, and the policy
    never hears of the camera. The raw image subscription has its own
    callback group and exists only while frames are wanted (a live
    session, a photo, a probe every 5 s for state.camera: front_frames.py),
    so the mission's callbacks never wait behind an image.

⚠️ map_ready is "the survey map drawn from the site we just reloaded"
(node_rules.MapGate, checked under the policy lock): a /diagnostics status
for site_map_server whose `published` is True, stamped strictly after our
reload answered — and only if site_map_server's OWN reload said yes. A
skipped one (service not found within 1 s) leaves the gate shut and the
order runs into map_timeout: site_map_server would otherwise go on reporting
the previous site's map as published. Its level may be WARN: site_map_server
warns when docks.yaml has a station the site lacks, and orchadOS sites (v1)
carry no station — the map is drawn all the same. An OK from before the
reload must not count: site_map_server keeps its old status until the new
map is out.

Start-up: nothing until the clock is synchronised (the policy's seq floor is
the clock), then restore() from state_dir/agent.json ({} when there is
none), then the subscriptions — so the latched runner and supervisor states
reach a restored policy — then the link (first fetch at once).

Not configured (no ORCHADOS_* variables, ~/robot.env): a warning and an idle node.
"""

from __future__ import annotations

import json
import math
import os
import queue
import threading
import time
import traceback
from typing import Any, Callable, Dict, Optional, Tuple

import rclpy
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy)
from rclpy.time import Time
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from sensor_msgs.msg import BatteryState, Image, NavSatFix, NavSatStatus
from std_msgs.msg import String
from std_srvs.srv import Trigger

from robot_missions_interfaces.srv import StartMission as StartMissionSrv

from robot_fleet_agent.agent_policy import (
    FULL_CHARGE_MIN, UNDOCK_TIMEOUT_S, AgentPolicy, CallRunner, CallSupervisor, FetchNow, InstallSite,
    Persist, ReloadSite, RestoreSite, SendAck, SendActionResult, SendChunk, SendResult,
    SendState, StartMission)
from robot_fleet_agent import video
from robot_fleet_agent.camera_policy import (
    CAMERA_BUSY, CAMERA_UNAVAILABLE, CameraPolicy, Capture, Refuse)
from robot_fleet_agent.camera_worker import CameraWorker, CaptureError, Job
from robot_fleet_agent.front_frames import FrontFrames
from robot_fleet_agent.fsutil import atomic_write
from robot_fleet_agent.link import (
    ENV, Link, clock_synced, read_config, split_camera, split_fetch)
from robot_fleet_agent.node_rules import (
    NOT_RUNNING, MapGate, failure_answer, reload_outcome, run_batch, start_or_abort)
from robot_fleet_agent.outbox import Outbox
from robot_fleet_agent.protocol import (
    ProtocolError, camera_result, order_ack, parse_camera_request, parse_instant_action,
    parse_video_signal, video_signal)
from robot_fleet_agent.site_swap import SiteSwap
from robot_fleet_agent.transport import SupabaseTransport

SNAPSHOT = "agent.json"
OUTBOX = "outbox"
SURVEY_MAP = "site_map_server: survey map"     # site_map_server.DIAG_NAME
SERVICE_UP_S = 1.0
CLOCK_LOG_S = 30.0
INVALID_ORDER = "invalid_order"
SNAPSHOT_NOT_WRITTEN = "snapshot not written"
# Camera: how often the image subscription is (un)made, and how long frames
# are wanted after an offer (until its track takes frames) or a photo request
# (until the worker gets to it; it then waits for a fresh frame itself).
CAMERA_GATE_S = 0.25
LIVE_SETUP_LEASE_S = 20.0
PHOTO_LEASE_S = 10.0
# The raw images: best effort, only the newest kept.
_IMAGE_QOS = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                        reliability=ReliabilityPolicy.BEST_EFFORT,
                        durability=DurabilityPolicy.VOLATILE)

# Outbox kinds (outbox.py; link.py maps them to the RPCs).
_KINDS = {SendAck: "ack", SendActionResult: "action_result", SendChunk: "chunk",
          SendResult: "result"}


def _agent_version() -> str:
    try:
        from importlib.metadata import version
        return version("robot_fleet_agent")
    except Exception:  # noqa: BLE001 — a version string is not worth failing for
        return "0.1.0"


def _iso_now() -> str:
    from datetime import datetime, timezone
    return datetime.now(timezone.utc).isoformat(timespec="milliseconds").replace("+00:00", "Z")


class FleetAgent(Node):
    def __init__(self, **kwargs):
        super().__init__("fleet_agent", **kwargs)
        self.declare_parameter("site_file", "")
        self.declare_parameter("work_width_m", 0.30)
        self.declare_parameter("state_dir", "~/.robot/fleet")
        self.declare_parameter("poll_s", 15.0)
        self.declare_parameter("live", True)
        self.declare_parameter("map_timeout_s", 30.0)
        # An order taken on the dock (DOCKED_IDLE) is refused `undock_failed`
        # when the supervisor is not NORMAL this long after battery_supervisor/resume.
        self.declare_parameter("undock_timeout_s", UNDOCK_TIMEOUT_S)
        # A charging refusal's ready_at: the model's empty-to-full charge
        # (orchadOS robot_model.charge_min), with the charge current's guess.
        self.declare_parameter("full_charge_min", FULL_CHARGE_MIN)
        # orchadOS's robot id; empty: ORCHADOS_ROBOT_ID from the environment.
        self.declare_parameter("robot_id", "")
        # A service that never answers counts as a failure after this.
        self.declare_parameter("call_timeout_s", 10.0)
        # Restore and seq need a true clock (chrony); false only for a bench.
        self.declare_parameter("wait_clock_sync", True)
        # Robot camera: photos on request and on a self-pause or error, state.camera.
        self.declare_parameter("camera", True)
        self.declare_parameter("camera_topic", "camera/image_raw")
        self.declare_parameter("kit_photo_service", "kit_camera/photo")
        # Live view (needs aiortc; without it state.camera says live=false).
        self.declare_parameter("video", True)

        self._lock = threading.Lock()
        self._policy: Optional[AgentPolicy] = None
        self._transport: Optional[SupabaseTransport] = None
        self._link: Optional[Link] = None
        self._outbox: Optional[Outbox] = None
        self._calls: "queue.Queue[Any]" = queue.Queue()
        self._stopping = threading.Event()
        self._map_gate = MapGate()                 # under self._lock
        self._refused_orders: set = set()
        self._answered = False                     # fleet-calls: _perform answered
        # Camera (set up in start(); None: off or not yet).
        self._camera: Optional[CameraPolicy] = None
        self._camera_policy: Optional[CameraPolicy] = None   # self._camera once all is up
        self._camera_lock = threading.Lock()
        self._camera_worker: Optional[CameraWorker] = None
        self._video: Optional[video.VideoManager] = None
        self._frames = FrontFrames()               # the latest front frame and its time
        self._last_state: Dict[str, Any] = {}
        self._snapshot_prefix: Optional[str] = None
        self.configured = self._configure()

    # --- start-up -------------------------------------------------------------

    def _configure(self) -> bool:
        p = self.get_parameter
        config, missing = read_config(os.environ, str(p("robot_id").value))
        if len(missing) == len(ENV):
            self.get_logger().warn(
                "not configured: no ORCHADOS_* settings (~/robot.env, docs/deployment.md); "
                "the fleet agent stays idle")
            return False
        if missing:
            self.get_logger().error(f"missing {', '.join(missing)} (~/robot.env); idle")
            return False
        site_file = os.path.expanduser(str(p("site_file").value))
        if not site_file:
            self.get_logger().error("no site_file: an order brings a site, it needs a "
                                    "place to go (robot.launch.py site_file:=...); idle")
            return False
        self._config = config
        self._site_file = site_file
        self._state_dir = os.path.expanduser(str(p("state_dir").value))
        return True

    def start(self) -> None:
        """Clock, restore, subscriptions, link — in that order (module docstring)."""
        p = self.get_parameter
        config = self._config
        os.makedirs(self._state_dir, exist_ok=True)
        self._swap = SiteSwap(self._site_file, self._state_dir)
        self._outbox = Outbox(os.path.join(self._state_dir, OUTBOX))
        self._snapshot_path = os.path.join(self._state_dir, SNAPSHOT)
        self._work_width_m = float(p("work_width_m").value)
        self._agent_version = _agent_version()
        self._policy = AgentPolicy(config["ORCHADOS_ROBOT_ID"], self._work_width_m,
                                   self._agent_version,
                                   map_timeout_s=float(p("map_timeout_s").value),
                                   undock_timeout_s=float(p("undock_timeout_s").value),
                                   full_charge_min=float(p("full_charge_min").value))

        self._start = self.create_client(StartMissionSrv, "mission_runner/start")
        self._runner = {name: self.create_client(Trigger, f"mission_runner/{name}")
                        for name in ("pause", "resume", "abort")}
        self._reloads = [self.create_client(Trigger, "site_map_server/reload"),
                         self.create_client(Trigger, "battery_supervisor/reload_site")]
        self._supervisor_calls = {
            name: self.create_client(Trigger, f"battery_supervisor/{name}")
            for name in ("resume", "return_home")}
        threading.Thread(target=self._calls_loop, name="fleet-calls", daemon=True).start()

        if p("wait_clock_sync").value:
            self._await_clock()
        with self._lock:
            self._execute(self._policy.restore(self._read_snapshot(), now=time.time()))
        self.get_logger().info(
            f"robot {config['ORCHADOS_ROBOT_ID']}, site {self._site_file}, "
            f"state {self._state_dir}, agent {self._agent_version}")

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, "mission_runner/status", self._on_runner, latched)
        self.create_subscription(String, "battery_supervisor/state", self._on_supervisor,
                                 latched)
        # The orchadOS station the robot is docked at (state.dock, station network).
        self.create_subscription(String, "battery_supervisor/docked_at",
                                 lambda message: self._event("docked_at", message.data),
                                 latched)
        # The supervisor driving a dock route (the morning undock waits on it).
        self.create_subscription(String, "battery_supervisor/route_progress",
                                 self._on_route_progress, 10)
        self.create_subscription(NavSatFix, "gps/filtered", self._on_fix, 10)
        self.create_subscription(DiagnosticArray, "/diagnostics", self._on_diagnostics, 10)
        self.create_subscription(BatteryState, "battery", self._on_battery, 10)
        self.create_timer(1.0, lambda: self._event("tick"))

        self._transport = SupabaseTransport(
            config["ORCHADOS_SUPABASE_URL"], config["ORCHADOS_SUPABASE_ANON_KEY"],
            config["ORCHADOS_ROBOT_EMAIL"], config["ORCHADOS_ROBOT_PASSWORD"],
            robot_id=config["ORCHADOS_ROBOT_ID"], live=bool(p("live").value))
        self._transport.set_live_handler(self._on_live)
        self._camera_start(config["ORCHADOS_ROBOT_ID"])
        self._link = Link(self._transport, self._outbox, self._on_fetch,
                          poll_s=float(p("poll_s").value))
        self._link.start()

    def _await_clock(self) -> None:
        logged = None
        while not self._stopping.is_set() and rclpy.ok():
            synced = clock_synced()
            if synced is not False:
                if synced is None:
                    self.get_logger().warn("cannot tell whether the clock is synchronised; "
                                           "going on")
                return
            if logged is None or time.monotonic() - logged >= CLOCK_LOG_S:
                logged = time.monotonic()
                self.get_logger().warn("waiting for the clock to be synchronised (chrony): "
                                       "seq and timestamps come from it")
            time.sleep(1.0)

    def _read_snapshot(self) -> Dict[str, Any]:
        try:
            with open(self._snapshot_path, encoding="utf-8") as handle:
                snapshot = json.load(handle)
        except FileNotFoundError:
            return {}
        except (OSError, ValueError) as exc:
            self.get_logger().error(f"{self._snapshot_path} unreadable ({exc}): starting "
                                    "without it")
            return {}
        return snapshot if isinstance(snapshot, dict) else {}

    def start_in_background(self) -> None:
        """start() off the executor's thread: restore's reload needs the
        executor spinning for its answers, and the clock wait may be long."""
        def run():
            try:
                self.start()
            except Exception:  # noqa: BLE001
                self.get_logger().fatal(f"start-up failed; idle:\n{traceback.format_exc()}")
        threading.Thread(target=run, name="fleet-start", daemon=True).start()

    def shutdown(self) -> None:
        self._stopping.set()
        if self._video is not None:
            self._video.stop()
        if self._camera_worker is not None:
            self._camera_worker.stop()
        if self._link is not None:
            self._link.stop()
        if self._transport is not None:
            self._transport.close()

    # --- the policy -----------------------------------------------------------

    def _event(self, name: str, *args: Any, first: Optional[Callable[[], Any]] = None) -> None:
        """Feed one event to the policy and carry out what it says, in order.
        first(), under the same lock, runs before; a falsy answer drops the event."""
        with self._lock:
            if self._policy is None:
                return
            if first is not None and not first():
                return
            try:
                actions = getattr(self._policy, name)(*args, now=time.time())
            except Exception:  # noqa: BLE001 — a bad message must not take the node down
                self.get_logger().error(f"policy {name} failed:\n{traceback.format_exc()}",
                                        throttle_duration_sec=10.0)
                return
            self._execute(actions)

    def _execute(self, actions) -> None:
        """Under the lock. Persist and the outbox are written here, before any
        later side effect is queued: that is the write-ahead. An effect that
        starts the robot whose Persist failed is not queued; the policy hears
        it failed, after the batch (as it would from fleet-calls)."""
        skipped = run_batch(actions, self._persist, self._do_action)
        for action in skipped:
            self.get_logger().error(f"{type(action).__name__} not done: the snapshot before "
                                    "it was not written")
            name, args = failure_answer(action, SNAPSHOT_NOT_WRITTEN)
            self._execute(getattr(self._policy, name)(*args, now=time.time()))

    def _do_action(self, action) -> None:
        if isinstance(action, SendState):
            message = self._with_camera(action.message)
            if action.persist:
                self._post("state", message)
            if self._transport is not None:
                self._transport.publish_live(message)
        elif type(action) in _KINDS:
            self._post(_KINDS[type(action)], action.message)
        elif isinstance(action, FetchNow):
            if self._link is not None:
                # (the link fetches at start anyway, at generation 0)
                self._link.fetch(action.generation)
        else:
            if isinstance(action, CallRunner) and action.action == "pause" \
                    and self._camera is not None:
                with self._camera_lock:            # ours: not the robot pausing itself
                    self._camera.pause_applied(time.time())
            self._calls.put(action)

    def _persist(self) -> bool:
        try:
            atomic_write(self._snapshot_path,
                         json.dumps(self._policy.snapshot()).encode("utf-8"))
        except OSError as exc:
            self.get_logger().error(f"snapshot not written ({exc}): a restart now "
                                    "would not know this order")
            return False
        return True

    def _post(self, kind: str, message: Dict[str, Any]) -> None:
        try:
            self._outbox.put(kind, message)
        except OSError as exc:
            self.get_logger().error(f"outbox: {kind} lost ({exc})")
            return
        if self._link is not None:
            self._link.wake()

    # --- orchadOS (fleet-link and Realtime threads) ---------------------------

    def _on_fetch(self, result: Dict[str, Any], generation: int) -> None:
        order, actions, problems = split_fetch(result)
        for order_id, why in problems:
            self.get_logger().error(f"from orchadOS, not understood: {why}")
            if order_id is not None and order_id not in self._refused_orders:
                # Unreadable: it cannot run, and left alone it stays open forever.
                self._refused_orders.add(order_id)
                with self._lock:
                    self._post("ack", order_ack(
                        self._policy.robot_id, _iso_now(), order_id, False, INVALID_ORDER,
                        self._work_width_m, self._agent_version))
        self._event("fetch_result", order, actions, generation)
        prefix, requests, camera_problems = split_camera(result)
        if prefix is not None:
            self._snapshot_prefix = prefix
        for why in camera_problems:
            self.get_logger().error(f"from orchadOS, camera request not understood: {why}")
        for request in requests:
            self._camera_request(request.request_id, request.kind)

    def _on_live(self, event: str, payload: Dict[str, Any]) -> None:
        if event == "instant_action":
            try:
                action = parse_instant_action(payload)
            except ProtocolError as exc:
                self.get_logger().error(f"live instant_action not understood: {exc}")
                return
            self._event("instant_action", action)
        elif event == "order_available" and self._link is not None:
            self._link.fetch()
        elif event == "camera_request":
            try:
                request = parse_camera_request(payload)
            except ProtocolError as exc:
                self.get_logger().error(f"live camera_request not understood: {exc}")
                return
            self._camera_request(request.request_id, request.kind)
        elif event == "video_signal":
            try:
                signal = parse_video_signal(payload)
            except ProtocolError as exc:
                self.get_logger().warn(f"live video_signal not understood: {exc}")
                return
            if signal.type == "answer":               # our own answers come back too
                return
            if self._video is not None:
                if signal.type == "offer":            # frames ready when the track starts
                    self._frames.want("live", time.time(), LIVE_SETUP_LEASE_S)
                self._video.on_signal(signal)
            elif signal.type == "offer" and self._transport is not None:
                # No live view here (video:=false, camera:=false or no aiortc;
                # state.camera says live=false): say so at once, so the
                # screen does not wait out its connect timeout.
                self._transport.publish_signal(video_signal(
                    self._config["ORCHADOS_ROBOT_ID"], _iso_now(), signal.video_session_id,
                    "bye", reason="no_connection"))

    # --- the robot (fleet-calls thread) ----------------------------------------

    def _calls_loop(self) -> None:
        while not self._stopping.is_set():
            try:
                action = self._calls.get(timeout=0.5)
            except queue.Empty:
                continue
            self._answered = False
            try:
                self._perform(action)
            except Exception as exc:  # noqa: BLE001 — _perform answers; this is a last resort
                self.get_logger().error(f"{type(action).__name__} failed unexpectedly:\n"
                                        f"{traceback.format_exc()}")
                if not self._answered:
                    self._answer_failed(action, f"unexpected {type(exc).__name__}: {exc}")

    def _answer_failed(self, action: Any, message: str) -> None:
        """The last resort's answer: the policy's gates and its ReloadSite
        queue must not wait for an answer that will not come."""
        if isinstance(action, StartMission):
            try:            # it may have been accepted: never leave it running untracked
                self._abort_unanswered_start()
            except Exception:  # noqa: BLE001
                self.get_logger().error(f"abort after a failed start:\n{traceback.format_exc()}")
        answer = failure_answer(action, message)
        if answer is None:
            return
        name, args = answer
        if isinstance(action, ReloadSite):
            def disarm():
                self._map_gate.reloaded(False, 0)
                return True
            self._event(name, *args, first=disarm)
        else:
            self._event(name, *args)

    def _answer_call(self, name: str, *args: Any,
                     first: Optional[Callable[[], Any]] = None) -> None:
        """_perform's answer to the policy (the last resort does not answer twice)."""
        self._answered = True
        self._event(name, *args, first=first)

    def _perform(self, action: Any) -> None:
        if isinstance(action, InstallSite):
            try:
                self._swap.install(action.order_id, action.document)
            except Exception as exc:  # noqa: BLE001 — SiteError, OSError …: all a refusal
                self.get_logger().error(f"order {action.order_id}: site not installed: {exc}")
                self._answer_call("site_installed", False, str(exc))
                return
            self.get_logger().info(f"order {action.order_id}: its site is in place")
            self._answer_call("site_installed", True, "")
        elif isinstance(action, RestoreSite):
            try:
                self._swap.restore()
                self.get_logger().info("the site from before the order is back")
            except Exception as exc:  # noqa: BLE001
                self.get_logger().error(f"site not put back: {exc}")
        elif isinstance(action, ReloadSite):
            ok, message, site_map_ok = self._reload_site()
            stamp = self.get_clock().now().nanoseconds
            (self.get_logger().info if ok else self.get_logger().warn)(f"reload: {message}")

            def arm():
                self._map_gate.reloaded(site_map_ok, stamp)
                return True
            self._answer_call("reload_result", ok, message, first=arm)
        elif isinstance(action, StartMission):
            request = StartMissionSrv.Request()
            request.mission = action.mission_json
            accepted, message = start_or_abort(
                lambda: self._call(self._start, request), self._abort_unanswered_start)
            self.get_logger().info(f"start: {accepted} {message}")
            self._answer_call("start_result", accepted, message)
        elif isinstance(action, CallRunner):
            client = self._runner.get(action.action)
            response = None if client is None else self._call(client, Trigger.Request())[1]
            if response is None:
                self._answer_call("runner_call_result", action.action_id, False,
                                  "mission_runner did not answer")
            else:
                self.get_logger().info(f"{action.action}: {response.success} "
                                       f"{response.message}")
                self._answer_call("runner_call_result", action.action_id,
                                  bool(response.success), str(response.message))
        elif isinstance(action, CallSupervisor):
            client = self._supervisor_calls.get(action.action)
            response = None if client is None else self._call(client, Trigger.Request())[1]
            if response is None:
                self.get_logger().error(f"battery_supervisor/{action.action}: no answer")
                self._answer_call("supervisor_call_result", action.action, False,
                                  "battery_supervisor did not answer")
            else:
                (self.get_logger().info if response.success else self.get_logger().warn)(
                    f"battery_supervisor/{action.action}: {response.success} "
                    f"{response.message}")
                self._answer_call("supervisor_call_result", action.action,
                                  bool(response.success), str(response.message))
        else:
            self.get_logger().error(f"unknown action {action!r}")

    def _reload_site(self):
        """(ok, message, site_map_ok): node_rules.reload_outcome."""
        answers = []
        for client in self._reloads:
            if not client.wait_for_service(timeout_sec=SERVICE_UP_S):
                answers.append((client.srv_name, NOT_RUNNING))
                continue
            response = self._call(client, Trigger.Request())[1]
            answers.append((client.srv_name, None if response is None
                            else (bool(response.success), str(response.message))))
        return reload_outcome(answers)

    def _abort_unanswered_start(self):
        result = self._call(self._runner["abort"], Trigger.Request())
        sent, response = result
        self.get_logger().warn(
            "start got no answer: aborted it in case mission_runner takes it late — "
            + ("abort: not running" if not sent else "abort: no answer either"
               if response is None else f"abort: {response.success} {response.message}"))
        return result

    def _call(self, client, request):
        """(sent, response): sent False when the service was not up; response
        None when it did not answer within call_timeout_s."""
        timeout = float(self.get_parameter("call_timeout_s").value)
        if not client.wait_for_service(timeout_sec=min(timeout, 2.0)):
            return False, None
        future = client.call_async(request)
        deadline = time.monotonic() + timeout
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.02)
        if not future.done():
            client.remove_pending_request(future)
            return True, None
        return True, future.result()

    # --- what the robot reports (executor threads) ------------------------------

    def _on_runner(self, message: String) -> None:
        try:
            status = json.loads(message.data)
        except ValueError:
            return
        self._event("runner_status", status)

    def _on_route_progress(self, message: String) -> None:
        try:
            step = json.loads(message.data).get("step")
        except (ValueError, AttributeError):
            return
        self._event("route_progress", str(step))

    def _on_supervisor(self, message: String) -> None:
        self._event("supervisor", message.data)

    def _on_fix(self, message: NavSatFix) -> None:
        lat, lon = message.latitude, message.longitude
        if (message.status.status < NavSatStatus.STATUS_FIX
                or not (math.isfinite(lat) and math.isfinite(lon))):
            self._event("position", 0.0, 0.0, "none", None, None)
            return
        sigma = None
        if message.position_covariance_type != NavSatFix.COVARIANCE_TYPE_UNKNOWN:
            variance = max(message.position_covariance[0], message.position_covariance[4])
            if math.isfinite(variance) and variance >= 0.0:
                sigma = round(math.sqrt(variance), 3)
        # navsat_transform's output does not carry the receiver's fix kind
        # (RTK or not): "gps" is the honest name for a filtered position.
        self._event("position", lat, lon, "gps", sigma, None)

    def _on_battery(self, message: BatteryState) -> None:
        self._event("battery", float(message.percentage), float(message.current),
                    float(message.charge), float(message.capacity))

    def _on_diagnostics(self, message: DiagnosticArray) -> None:
        stamp = Time.from_msg(message.header.stamp).nanoseconds
        for status in message.status:
            if status.name != SURVEY_MAP:
                continue
            values = {kv.key: kv.value for kv in status.values}
            published = values.get("published") == "True"
            level_ok = status.level in (DiagnosticStatus.OK, DiagnosticStatus.WARN)
            if published and level_ok:
                self._event("map_ready", first=lambda: self._map_gate.drawn(
                    published, level_ok, stamp))


    # --- camera (executor, Realtime, fleet-link and fleet-camera threads) ------------

    def _camera_start(self, robot_id: str) -> None:
        p = self.get_parameter
        if not p("camera").value:
            self.get_logger().info("camera off (camera:=false): no state.camera, no photos")
            return
        live = bool(p("video").value) and video.available()
        policy = CameraPolicy()
        policy.video_library(live)
        self._kit_photo = self.create_client(Trigger, str(p("kit_photo_service").value))
        self._camera_worker = CameraWorker(
            robot_id, self._transport, self._post, self._front_jpeg, self._pano_jpeg,
            lambda: self._snapshot_prefix, self._camera_finished)
        self._camera_worker.start()
        if live:
            self._video = video.VideoManager(robot_id, self._transport, self._front_rgb)
            self._video.start()
        self._camera_policy = policy
        # The raw image topic: its own callback group (the mission's
        # subscriptions, the tick and the service answers never wait behind
        # an image), depth 1, and subscribed only while frames are wanted
        # (front_frames.FrontFrames.wanted: a live session, a photo, or the
        # slow probe for state.camera), checked by a timer in that group.
        self._camera_group = MutuallyExclusiveCallbackGroup()
        self._camera_topic = str(p("camera_topic").value)
        self._image_sub = None
        self.create_timer(CAMERA_GATE_S, self._camera_gate, callback_group=self._camera_group)
        self.create_subscription(String, "kit/camera/status", self._on_kit_camera, 10)
        # Last: the tick (under the policy lock) and the requests read
        # self._camera as "the camera is on", and then use the worker.
        self._camera = policy
        self.get_logger().info(
            "camera on: photos" + (", live view (aiortc)" if live else
                                   "; live view off (video:=false or aiortc not installed)"))

    def _with_camera(self, message: Dict[str, Any]) -> Dict[str, Any]:
        """Under the policy lock: the state with state.camera, and the
        automatic photos it calls for (queued, never waited for)."""
        if self._camera is None:
            return message
        now = time.time()
        frame_at = self._frames.last_at
        with self._camera_lock:
            if frame_at is not None:
                self._camera.front_frame(frame_at)
            caps = self._camera.caps(now)
            captures = self._camera.state(message, now)
        message = dict(message, camera=caps)
        self._last_state = message
        for capture in captures:
            self._submit(capture)
        return message

    def _camera_request(self, request_id: str, kind: str) -> None:
        if self._camera is None:
            # Camera off: answered, so the screen does not wait out the minute.
            self._post("camera_result", camera_result(
                self._config["ORCHADOS_ROBOT_ID"], _iso_now(), request_id, CAMERA_UNAVAILABLE))
            return
        frame_at = self._frames.last_at
        with self._camera_lock:
            if frame_at is not None:
                self._camera.front_frame(frame_at)
            actions = self._camera.request(request_id, kind, time.time())
        for action in actions:
            if isinstance(action, Refuse):
                self._post("camera_result", camera_result(
                    self._config["ORCHADOS_ROBOT_ID"], _iso_now(), action.request_id,
                    action.message))
            elif isinstance(action, Capture):
                self.get_logger().info(f"camera: {action.kind} photo asked for")
                self._submit(action)

    def _submit(self, capture: Capture) -> None:
        if capture.kind == "front":                # subscribe now, the worker may come later
            self._frames.want("photo", time.time(), PHOTO_LEASE_S)
        state = self._last_state
        self._camera_worker.submit(Job(capture, state.get("order_id"), state.get("position"),
                                       state.get("heading_deg")))

    def _camera_finished(self, kind: str) -> None:
        with self._camera_lock:
            self._camera.finished(kind)

    def _camera_gate(self) -> None:
        """Camera group: subscribe to the raw images only while wanted."""
        wanted = self._frames.wanted(time.time())
        if wanted and self._image_sub is None:
            self._image_sub = self.create_subscription(
                Image, self._camera_topic, self._on_image, _IMAGE_QOS,
                callback_group=self._camera_group)
        elif not wanted and self._image_sub is not None:
            self.destroy_subscription(self._image_sub)
            self._image_sub = None

    def _on_image(self, message: Image) -> None:
        # Camera group. Only the reference and its arrival time, no lock
        # shared with the mission: encoding happens in the photo or video
        # thread, state.camera reads the time from self._frames.
        self._frames.put(message, time.time())

    def _on_kit_camera(self, message: String) -> None:
        try:
            status = json.loads(message.data)
        except ValueError:
            return
        with self._camera_lock:
            self._camera_policy.pano_connected(bool(status.get("connected")))

    def _front_jpeg(self, quality: int) -> Tuple[bytes, float]:
        """fleet-camera: the latest front frame as JPEG, with its arrival
        time (taken_at); none in the last FRONT_MAX_AGE_S is no photo."""
        from robot_missions.camera import jpeg_from_image
        got = self._frames.wait_fresh()
        if got is None:
            raise CaptureError(CAMERA_UNAVAILABLE, "no front camera frame in the last "
                               f"{self._frames.max_age_s:.0f} s")
        image, at = got
        data = jpeg_from_image(image.encoding, image.width, image.height, image.step,
                               bytes(image.data), quality=quality)
        if data is None:
            raise CaptureError(CAMERA_UNAVAILABLE, f"encoding {image.encoding}")
        return data, at

    def _front_rgb(self):
        """fleet-video: the latest front frame as an RGB array, or None (a
        black frame) when there is none younger than FRONT_MAX_AGE_S. Each
        call keeps the image subscription up while the session takes frames."""
        now = time.time()
        self._frames.want("live", now)
        return self._frames.rgb(now)

    def _pano_jpeg(self) -> bytes:
        """fleet-camera: a 360° still from kit_camera/photo; the file is removed
        once read (it goes to orchadOS, the robot keeps no copy)."""
        client = self._kit_photo
        if not client.wait_for_service(timeout_sec=2.0):
            raise CaptureError(CAMERA_UNAVAILABLE, "kit_camera/photo not running")
        future = client.call_async(Trigger.Request())
        deadline = time.monotonic() + 40.0
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.05)
        if not future.done():
            client.remove_pending_request(future)
            raise CaptureError(CAMERA_UNAVAILABLE, "kit_camera/photo did not answer")
        response = future.result()
        if not response.success:
            busy = response.message.startswith(CAMERA_BUSY)
            raise CaptureError(CAMERA_BUSY if busy else CAMERA_UNAVAILABLE, response.message)
        path = response.message
        try:
            with open(path, "rb") as handle:
                data = handle.read()
        except OSError as exc:
            raise CaptureError(CAMERA_UNAVAILABLE, str(exc)) from None
        try:
            os.remove(path)
        except OSError:
            pass
        return data


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = FleetAgent()
        executor = MultiThreadedExecutor(num_threads=2)
        executor.add_node(node)
        if node.configured:
            node.start_in_background()
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.shutdown()
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
