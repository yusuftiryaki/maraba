"""Drive an approved route precisely, from inside any node (battery_supervisor's
dock route; route_follow.py has the geometry and the why).

    drive(line, max_offset_m, on_done, approach=None)
      approach  navigate_to_pose to the route first (its start, or its nearest
                point; free Nav2, inside the parcel), when the robot is not on
                it — not watched for off_route
      line      follow_path in `map`, in pieces of route_follow.CHUNK_M, each
                from the robot's nearest point on the line to the piece's end
      watch     5 Hz: the cross-track offset over max_offset_m for hold_s →
                the goal is cancelled and on_done(False, "off_route: …");
                a piece over its time budget (60 s + 10 s per metre, the
                runner's leg budget), a goal not accepted within
                ACCEPT_TIMEOUT_S, or the whole drive over drive_budget()
                (length at MIN_SPEED_MPS + a margin) fails too, so whoever
                waits on the driver (UNDOCKING) always hears an end
      progress  progress(remaining_m), 5 Hz while driving (the supervisor
                publishes it: the fleet agent waits on a LEAVE_ROUTE only
                while it moves)
    on_done(ok, detail) is called exactly once, unless cancel() came first or
    still_wanted() turned False (superseded: the caller has moved on).

⚠️ Servers are waited for (server_wait_s) before a goal counts as failed: a
node that just started has not discovered Nav2's servers yet (the reason
battery_supervisor's _send waits too).
"""

from __future__ import annotations

import math
from typing import Callable, List, Optional, Sequence, Tuple

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import FollowPath, NavigateToPose
from nav_msgs.msg import Path
from rclpy.action import ActionClient
from rclpy.time import Time
from tf2_ros import TransformException

from robot_missions import route_follow as rf

XY = Tuple[float, float]


class RouteDriver:
    def __init__(self, node, tf_buffer, controller_id: str = "FollowPath",
                 goal_checker_id: str = "goal_checker", path_step: float = 0.25,
                 hold_s: float = rf.OFF_ROUTE_HOLD_S, chunk_m: float = rf.CHUNK_M,
                 server_wait_s: float = 10.0):
        self._node = node
        self._tf = tf_buffer
        self._follow = ActionClient(node, FollowPath, "follow_path")
        self._nav = ActionClient(node, NavigateToPose, "navigate_to_pose")
        self._controller = controller_id
        self._checker = goal_checker_id
        self._step = path_step
        self._hold_s = hold_s
        self._chunk_m = chunk_m
        self._server_wait_s = server_wait_s
        self._run = 0                    # bumped by every drive() and cancel()
        self._handle = None
        self._accept_by: Optional[float] = None   # a goal sent, not yet accepted
        self._timers: List = []

    # --- public ------------------------------------------------------------------

    def drive(self, line: Sequence[XY], max_offset_m: float,
              on_done: Callable[[bool, str], None], approach: Optional[XY] = None,
              still_wanted: Callable[[], bool] = lambda: True,
              progress: Optional[Callable[[float], None]] = None) -> None:
        self.cancel()
        run = self._run
        line = [tuple(p) for p in line]

        def done(ok: bool, detail: str) -> None:
            if run != self._run:
                return
            self._stop_timers()
            self._handle = None
            self._accept_by = None
            self._run += 1               # nothing of this run may call back again
            if still_wanted():
                on_done(ok, detail)

        if len(line) < 2 or rf.length(line) < 0.05:
            done(True, "")
            return
        stops = rf.chunks(0.0, rf.length(line), self._chunk_m)
        watch = rf.OffsetWatch(max_offset_m, self._hold_s)
        deadline = [None]                # the piece in flight's time budget
        following = [False]              # the free approach is not watched
        here0 = self.robot_xy()
        gap = (math.hypot(approach[0] - here0[0], approach[1] - here0[1])
               if approach is not None and here0 is not None else 0.0)
        overall = self._now() + rf.drive_budget(rf.length(line) + gap)

        def follow(i: int) -> None:
            if run != self._run:
                return
            if not still_wanted():
                self.cancel()
                return
            if i >= len(stops):
                done(True, "")
                return
            here = self.robot_xy()
            if here is None:
                done(False, "no map->base_link")
                return
            joined = rf.project(here, line, 0.0, stops[i])
            if joined.offset > max_offset_m:
                done(False, f"{rf.OFF_ROUTE}: {joined.offset:.1f} m from the route "
                            f"(max {max_offset_m:g} m)")
                return
            piece = rf.slice_between(line, joined.s, stops[i])
            if rf.length(piece) < 0.05:
                follow(i + 1)
                return
            watch.reset()
            following[0] = True
            deadline[0] = self._now() + 60.0 + 10.0 * rf.length(piece)
            self._send(self._follow, self._path_goal(piece), run,
                       on_ok=lambda: follow(i + 1),
                       on_fail=lambda why: done(False, f"follow_path: {why}"))

        def check() -> None:
            if run != self._run:
                return
            now = self._now()
            if now > overall or (self._accept_by is not None and now > self._accept_by):
                why = ("the route drive overran its overall time budget" if now > overall
                       else f"a goal was not accepted within {rf.ACCEPT_TIMEOUT_S:g} s")
                if self._handle is not None:
                    self._handle.cancel_goal_async()
                done(False, why)
                return
            here = self.robot_xy()
            if here is not None and progress is not None:
                p = rf.project(here, line)
                progress(rf.length(line) - p.s + (0.0 if following[0] else gap))
            if self._handle is None or not following[0] or here is None:
                return
            offset = rf.project(here, line).offset
            if watch.update(offset, self._now()):
                handle, self._handle = self._handle, None
                handle.cancel_goal_async()
                done(False, f"{rf.OFF_ROUTE}: {offset:.1f} m from the route "
                            f"(max {max_offset_m:g} m)")
            elif deadline[0] is not None and self._now() > deadline[0]:
                handle, self._handle = self._handle, None
                handle.cancel_goal_async()
                done(False, "a piece of the route overran its time budget (jammed?)")

        self._timers.append(self._node.create_timer(0.2, check))
        if approach is None:
            follow(0)
            return
        a, b = line[0], line[1]
        goal = NavigateToPose.Goal()
        goal.pose = self._pose(approach[0], approach[1], math.atan2(b[1] - a[1], b[0] - a[0]))
        self._send(self._nav, goal, run, on_ok=lambda: follow(0),
                   on_fail=lambda why: done(False, f"to the route's start: {why}"))

    def cancel(self) -> None:
        """Stop what this driver runs; no on_done."""
        self._run += 1
        self._accept_by = None
        self._stop_timers()
        if self._handle is not None:
            self._handle.cancel_goal_async()
            self._handle = None

    def robot_xy(self) -> Optional[XY]:
        try:
            tf = self._tf.lookup_transform("map", "base_link", Time())
        except TransformException:
            return None
        return (tf.transform.translation.x, tf.transform.translation.y)

    # --- internals ---------------------------------------------------------------

    def _now(self) -> float:
        return self._node.get_clock().now().nanoseconds * 1e-9

    def _stop_timers(self) -> None:
        for timer in self._timers:
            timer.cancel()
            self._node.destroy_timer(timer)
        self._timers = []

    def _pose(self, x: float, y: float, yaw: float) -> PoseStamped:
        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.header.stamp = self._node.get_clock().now().to_msg()
        pose.pose.position.x, pose.pose.position.y = float(x), float(y)
        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)
        return pose

    def _path_goal(self, piece: Sequence[XY]):
        dense = rf.densify(piece, self._step)
        goal = FollowPath.Goal()
        goal.path = Path()
        goal.path.header.frame_id = "map"
        goal.path.header.stamp = self._node.get_clock().now().to_msg()
        poses = []
        for k, (x, y) in enumerate(dense):
            a, b = ((dense[k - 1], (x, y)) if k == len(dense) - 1 else ((x, y), dense[k + 1]))
            poses.append(self._pose(x, y, math.atan2(b[1] - a[1], b[0] - a[0])))
        goal.path.poses = poses
        goal.controller_id = self._controller
        goal.goal_checker_id = self._checker
        return goal

    def _send(self, client: ActionClient, goal, run: int, on_ok, on_fail) -> None:
        deadline = self._now() + self._server_wait_s
        timer = None

        def accepted(future):
            handle = future.result()
            self._accept_by = None
            if run != self._run:
                if handle is not None and handle.accepted:
                    handle.cancel_goal_async()
                return
            if handle is None or not handle.accepted:
                on_fail(f"{client._action_name} rejected the goal")
                return
            self._handle = handle
            handle.get_result_async().add_done_callback(finished)

        def finished(future):
            if run != self._run:
                return
            self._handle = None
            response = future.result()
            status = response.status if response is not None else None
            if status == GoalStatus.STATUS_SUCCEEDED:
                on_ok()
            else:
                on_fail(f"status {status}")

        def poll():
            if run != self._run:
                stop()
                return
            if client.server_is_ready():
                stop()
                self._accept_by = self._now() + rf.ACCEPT_TIMEOUT_S
                client.send_goal_async(goal).add_done_callback(accepted)
            elif self._now() > deadline:
                stop()
                on_fail(f"{client._action_name} server not available after "
                        f"{self._server_wait_s:g} s")

        def stop():
            timer.cancel()
            self._node.destroy_timer(timer)
            if timer in self._timers:
                self._timers.remove(timer)
        timer = self._node.create_timer(0.1, poll)
        self._timers.append(timer)
        poll()
