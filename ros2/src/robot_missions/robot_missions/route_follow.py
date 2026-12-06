"""Following an approved route precisely: the geometry. ROS-free, no shapely.

The station network (docs/missions.md "İstasyon ağı") sends the robot along
routes ops approved — field tracks, other people's land on either side — so a
route is driven as a LINE, not as a string of loose goals:

  * the robot joins it where it is nearest (`project`), or at its start;
  * it is driven in pieces (`slice_between`, `chunks`) handed to the
    controller's follow_path in `map` (route_driver.py, mission_runner.py);
  * the cross-track offset is watched all the way (`OffsetWatch`): more than
    max_offset_m for longer than hold_s and the robot stops — off_route.

Everything is in `map` metres, already converted from lat/lon through
navsat_transform (docs/missions.md decision 4). A polyline is a sequence of
(x, y); `s` is the arc length along it from its first point.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

XY = Tuple[float, float]

# The robot may join a route this far from its start (or a station's route
# from its staging point); further away it must be inside the transit's
# area, or the order is refused transit_far (docs/arayuzler.md).
JOIN_RADIUS_M = 15.0
# A GPS sample is not a decision: the offset must stay over the limit this long.
OFF_ROUTE_HOLD_S = 2.0
# The mission's failure code when the robot left the route (docs/arayuzler.md).
OFF_ROUTE = "off_route"
# Pieces of a route handed to follow_path at a time: progress is counted in
# them, and each is short enough for a stop-and-resume to pick up cleanly.
CHUNK_M = 25.0


@dataclass(frozen=True)
class Projection:
    s: float                 # arc length of the nearest point
    offset: float            # distance from the point to the route
    point: XY                # the nearest point on the route
    segment: int             # index of the segment it lies on


def length(line: Sequence[XY]) -> float:
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(line, line[1:]))


def cumulative(line: Sequence[XY]) -> List[float]:
    out = [0.0]
    for a, b in zip(line, line[1:]):
        out.append(out[-1] + math.hypot(b[0] - a[0], b[1] - a[1]))
    return out


def project(point: XY, line: Sequence[XY], s_min: float = 0.0,
            s_max: Optional[float] = None) -> Projection:
    """The nearest point of `line` to `point`, searched only between arc
    lengths s_min and s_max (a route that comes back near itself must not
    snap the robot to its other leg)."""
    if len(line) < 2:
        raise ValueError("a route has at least two points")
    cum = cumulative(line)
    s_max = cum[-1] if s_max is None else s_max
    best: Optional[Projection] = None
    px, py = point
    for i, (a, b) in enumerate(zip(line, line[1:])):
        seg = cum[i + 1] - cum[i]
        if cum[i + 1] < s_min - 1e-9 or cum[i] > s_max + 1e-9:
            continue
        if seg < 1e-12:
            t = 0.0
        else:
            t = ((px - a[0]) * (b[0] - a[0]) + (py - a[1]) * (b[1] - a[1])) / (seg * seg)
        lo = max(0.0, (s_min - cum[i]) / seg) if seg > 1e-12 else 0.0
        hi = min(1.0, (s_max - cum[i]) / seg) if seg > 1e-12 else 0.0
        t = min(max(t, lo), hi)
        q = (a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t)
        d = math.hypot(px - q[0], py - q[1])
        if best is None or d < best.offset - 1e-12:
            best = Projection(cum[i] + seg * t, d, q, i)
    assert best is not None
    return best


def point_at(line: Sequence[XY], s: float) -> XY:
    cum = cumulative(line)
    s = min(max(s, 0.0), cum[-1])
    for i in range(len(line) - 1):
        if s <= cum[i + 1] or i == len(line) - 2:
            seg = cum[i + 1] - cum[i]
            t = 0.0 if seg < 1e-12 else (s - cum[i]) / seg
            a, b = line[i], line[i + 1]
            return (a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t)
    return line[-1]


def slice_between(line: Sequence[XY], s0: float, s1: float) -> List[XY]:
    """The route from arc length s0 to s1, both ends included; reversed when
    s1 < s0 (leaving a station along the route it came in on)."""
    if s1 < s0:
        return list(reversed(slice_between(line, s1, s0)))
    cum = cumulative(line)
    s0, s1 = max(0.0, s0), min(cum[-1], s1)
    out = [point_at(line, s0)]
    for i, p in enumerate(line):
        if s0 + 1e-9 < cum[i] < s1 - 1e-9:
            out.append(tuple(p))
    end = point_at(line, s1)
    if math.hypot(end[0] - out[-1][0], end[1] - out[-1][1]) > 1e-9 or len(out) == 1:
        out.append(end)
    return out


def densify(line: Sequence[XY], step: float) -> List[XY]:
    """At most `step` between consecutive points (follow_path wants a dense path)."""
    if step <= 0.0:
        raise ValueError("step must be > 0")
    out = [tuple(line[0])]
    for a, b in zip(line, line[1:]):
        n = max(1, int(math.ceil(math.hypot(b[0] - a[0], b[1] - a[1]) / step - 1e-9)))
        for k in range(1, n + 1):
            out.append((a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n))
    return out


def chunks(s0: float, s1: float, chunk_m: float = CHUNK_M) -> List[float]:
    """The arc lengths each piece from s0 to s1 ends at (s1 last), every piece
    at most chunk_m. Works backwards too (s1 < s0)."""
    span = abs(s1 - s0)
    if span < 1e-9:
        return [s1]
    n = max(1, int(math.ceil(span / chunk_m - 1e-9)))
    return [s0 + (s1 - s0) * k / n for k in range(1, n + 1)]


def staging_point(station: XY, yaw: float, staging_distance: float) -> XY:
    """Where docking starts: staging_distance in front of the station (behind
    the docked robot) — battery_supervisor's GO_TO_STAGING pose."""
    return (station[0] - staging_distance * math.cos(yaw),
            station[1] - staging_distance * math.sin(yaw))


FAR_FROM_ROUTE = "far_from_route"


class RouteError(ValueError):
    """The robot cannot get onto the route by the rules (the message says why)."""


def inside(point: XY, polygons: Sequence[Sequence[Sequence[XY]]]) -> bool:
    """Even-odd point in any of the polygons (each a list of rings: exterior,
    then holes; implicitly closed)."""
    px, py = point
    for rings in polygons:
        hit = False
        for ring in rings:
            n = len(ring)
            for i in range(n):
                (ax, ay), (bx, by) = ring[i], ring[(i + 1) % n]
                if (ay > py) != (by > py) and px < ax + (py - ay) * (bx - ax) / (by - ay):
                    hit = not hit
        if hit:
            return True
    return False


def dock_stretch(line: Sequence[XY], robot: Optional[XY], staging: XY,
                 join_radius: float = JOIN_RADIUS_M, on_route: float = 3.0,
                 areas: Sequence[Sequence[Sequence[XY]]] = ()
                 ) -> Tuple[Optional[XY], float, float]:
    """The part of a station's route the robot drives to dock: (approach,
    s_from, s_to).

    s_to is where the route passes nearest the staging point (the route ends
    at the station itself; the robot stops at staging, docking does the rest).
    Within `on_route` of the route (before s_to) the robot joins at its
    nearest point and approach is None. Within join_radius, approach is that
    nearest point (driven to freely first: following from further off than
    the off-route limit would stop at once). Further away the robot drives
    freely to the route's start ONLY from inside one of `areas` (the parcel:
    free Nav2 is for inside the parcel); anywhere else RouteError
    (far_from_route) — it stops rather than cross land nobody approved."""
    s_to = project(staging, line).s
    if robot is None:
        raise RouteError(f"{FAR_FROM_ROUTE}: the robot's position in map is not known")
    here = project(robot, line, 0.0, s_to)
    if here.offset <= on_route:
        return None, here.s, s_to
    if here.offset <= join_radius:
        return here.point, here.s, s_to
    if inside(robot, areas):
        return tuple(line[0]), 0.0, s_to
    raise RouteError(f"{FAR_FROM_ROUTE}: the robot is {here.offset:.1f} m from the dock route "
                     f"and not inside the parcel (at most {join_radius:g} m)")


def leave_stretch(line: Sequence[XY], robot: Optional[XY], staging: XY) -> Tuple[float, float]:
    """Leaving the station along the same route, reversed: from the robot's
    nearest point (it stands at staging after the undock) back to the start."""
    s_from = project(robot if robot is not None else staging, line).s
    return s_from, 0.0


# Slower than this along a route and something is wrong (a jam, a dead
# controller): the whole drive is bounded by length / MIN_SPEED + margin.
MIN_SPEED_MPS = 0.1
BUDGET_MARGIN_S = 120.0
# A goal the server has not accepted within this is a failure.
ACCEPT_TIMEOUT_S = 15.0


def drive_budget(length_m: float, min_speed: float = MIN_SPEED_MPS,
                 margin_s: float = BUDGET_MARGIN_S) -> float:
    """The most a whole route drive (approach included) may take, in seconds."""
    return max(0.0, length_m) / min_speed + margin_s


class OffsetWatch:
    """The off_route rule: True from update() once the offset has stayed over
    max_offset_m for hold_s. A single wild GPS sample does not stop the robot;
    a robot really off the line does, within hold_s."""

    def __init__(self, max_offset_m: float, hold_s: float = OFF_ROUTE_HOLD_S):
        if not max_offset_m > 0.0:
            raise ValueError("max_offset_m must be > 0")
        self.max_offset_m = max_offset_m
        self.hold_s = hold_s
        self._over_since: Optional[float] = None
        self.worst = 0.0

    def reset(self) -> None:
        self._over_since = None

    def update(self, offset: float, now: float) -> bool:
        self.worst = max(self.worst, offset)
        if offset <= self.max_offset_m:
            self._over_since = None
            return False
        if self._over_since is None:
            self._over_since = now
        return now - self._over_since >= self.hold_s
