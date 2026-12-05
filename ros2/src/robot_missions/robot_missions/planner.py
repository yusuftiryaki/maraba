"""Mission geometry -> waypoints, in `map` metres. ROS-free.

Every planner here takes shapes already in `map` (mission.py converts the
site's lat/lon through navsat_transform first, docs/missions.md decision 4) and
returns a Plan: the poses to drive through, in order. Nav2 does the driving
BETWEEN poses — it routes around the survey map's obstacles on its own — so a
plan only says where to be, not how to get there.

    coverage   boustrophedon rows across the free region, then (optionally) a
               pass round its edges
    patrol     the free region's perimeter, or random points inside it
    route      a recorded / drawn line of points
    goto       one point

⚠️ The free region is computed ONCE, here, for every type: the area shrunk by
boundary_margin, minus every keep-out, obstacle and station body grown by
`clearance`. A planner that drew its own idea of "free" would send Nav2 goals
inside an obstacle's inflation, and Nav2 rejects or abandons those — the robot
would skip rows with nothing in the log but a failed goal.
"""

from __future__ import annotations

import math
import random
from dataclasses import dataclass, field
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

from shapely import affinity
from shapely.geometry import LineString, MultiPoint, MultiPolygon, Point, Polygon
from shapely.geometry.base import BaseGeometry
from shapely.ops import unary_union

XY = Tuple[float, float]

# Rings are simplified this much before edge passes are sampled: a buffered
# circle has a vertex every few centimetres, and every vertex would become a
# Nav2 goal. ⚠️ A simplified ring's chords cut INSIDE a hole's ring, i.e.
# toward the obstacle, by up to this much — it eats into the clearance. 0.1
# was tried first and put the robot's body 2 cm from a tree
# (test_survey_obstacles_are_cut_out_of_the_coverage); 0.02 stays well inside
# RobotSpec.obstacle_margin (0.1) and still turns a 1 m circle into ~16 poses.
RING_TOLERANCE = 0.02


class PlanError(ValueError):
    """The mission cannot be planned as given. The message says why."""


@dataclass(frozen=True)
class Waypoint:
    x: float
    y: float
    yaw: float                  # rad, `map`, REP-103
    # True = the leg ARRIVING here is work (cutting, patrolling); False = a
    # transit to the start of the next piece of work. Phase 3 switches the
    # trimmer on these, and progress is counted in work legs.
    work: bool = True


@dataclass(frozen=True)
class TransitInfo:
    """A transit's route and where each waypoint ends along it
    (route_follow.py): the runner drives waypoint i as the route from the
    robot's nearest point to stops[i]; stops[i] None = the free approach to
    the route's start (navigate_to_pose, inside the transit's area)."""

    route: Tuple[XY, ...]
    stops: Tuple[Optional[float], ...]
    dock: bool = False
    max_offset_m: float = 3.0


@dataclass(frozen=True)
class Plan:
    kind: str
    waypoints: Tuple[Waypoint, ...]
    # How many times to run the waypoints: 1 = once, 0 = until stopped.
    repeat: int = 1
    info: Dict[str, float] = field(default_factory=dict)
    # Drive work legs as rows: straight FollowPath goals in `odom` on the
    # precise profile (mission_runner.py), not loose navigate_to_pose goals.
    # Coverage needs it — rows 0.2-0.4 m apart; patrol and routes do not.
    precise: bool = False
    # A transit (station network): driven along its route, not by waypoints.
    transit: Optional[TransitInfo] = None


# --- the free region ------------------------------------------------------------

def free_region(area: Polygon, obstacles: Iterable[BaseGeometry],
                boundary_margin: float, clearance: float) -> BaseGeometry:
    """The part of `area` the robot's CENTRE may be planned through.

    The area shrinks by boundary_margin with MITRED corners — a rectangular
    lawn stays rectangular, where round joins would leave its corners uncut.
    Obstacles grow by `clearance` with round joins: the robot is round.
    """
    if boundary_margin < 0 or clearance < 0:
        raise PlanError("boundary_margin and clearance must be >= 0")
    if not area.is_valid:
        raise PlanError("the area polygon intersects itself — redraw it")
    region = area.buffer(-boundary_margin, join_style="mitre") if boundary_margin else area
    blocked = [g.buffer(clearance) if clearance else g for g in obstacles]
    if blocked:
        region = region.difference(unary_union(blocked))
    region = region.buffer(0)
    if region.is_empty or region.area < 1e-6:
        raise PlanError(
            f"nothing of the area is left to drive in after a {boundary_margin} m "
            f"margin and {clearance} m clearance round obstacles")
    return region


def polygons_of(region: BaseGeometry) -> List[Polygon]:
    if isinstance(region, Polygon):
        return [region]
    if isinstance(region, MultiPolygon):
        return list(region.geoms)
    return [g for g in getattr(region, "geoms", []) if isinstance(g, Polygon)]


# --- coverage -------------------------------------------------------------------

def auto_angle(region: BaseGeometry) -> float:
    """Rows along the long side of the region's minimum rotated rectangle:
    fewest rows, so fewest turns — turning in place is where a diff-drive robot
    loses the most time and scuffs the most grass. In (-pi/2, pi/2]."""
    corners = list(region.minimum_rotated_rectangle.exterior.coords)[:4]
    (x0, y0), (x1, y1), (x2, y2) = corners[0], corners[1], corners[2]
    if math.hypot(x1 - x0, y1 - y0) >= math.hypot(x2 - x1, y2 - y1):
        angle = math.atan2(y1 - y0, x1 - x0)
    else:
        angle = math.atan2(y2 - y1, x2 - x1)
    while angle <= -math.pi / 2:
        angle += math.pi
    while angle > math.pi / 2:
        angle -= math.pi
    return angle


def row_offsets(low: float, high: float, spacing: float) -> List[float]:
    """Row centre lines across [low, high], `spacing` apart and centred, so the
    two outer rows sit the same distance (<= spacing / 2) from the edges:
    height 5, spacing 1 -> 0.5, 1.5, ..., 4.5; height 4.6 -> 0.3, ..., 4.3."""
    height = high - low
    count = max(1, int(math.ceil(height / spacing - 1e-9)))
    first = low + (height - (count - 1) * spacing) / 2.0
    return [first + k * spacing for k in range(count)]


def coverage(region: BaseGeometry, spacing: float, angle: Optional[float] = None,
             start: Optional[XY] = None, min_segment: float = 0.3,
             perimeter_pass: bool = True, perimeter_step: float = 2.0) -> Plan:
    """Boustrophedon rows across `region`, `spacing` apart, along `angle`
    (rad in `map`; None = auto_angle).

    Rows are cut out of the region, so a row crossing a hole becomes two
    segments. The segments are then chained greedily: from wherever the robot
    is, the nearest unvisited segment end, entered there, driven to its other
    end. On a plain rectangle that is exactly the serpentine; round a hole it
    finishes one side before crossing — Nav2 routes the crossing.

    perimeter_pass: afterwards, once round every edge of the region (outer
    boundary and every hole), at the same centre-line offset as the rows.
    Rows end where they meet a slanted edge at a slant; this trims the strip
    they leave.
    """
    if spacing <= 0:
        raise PlanError(f"row spacing must be > 0, got {spacing}")
    angle = auto_angle(region) if angle is None else angle
    # Rotate the region so rows run along +x; rotate the answer back.
    flat = affinity.rotate(region, -angle, origin=(0.0, 0.0), use_radians=True)
    min_x, min_y, max_x, max_y = flat.bounds

    segments: List[Tuple[int, XY, XY]] = []
    for row, y in enumerate(row_offsets(min_y, max_y, spacing)):
        line = LineString([(min_x - 1.0, y), (max_x + 1.0, y)])
        for piece in _lines_of(flat.intersection(line)):
            (ax, ay), (bx, by) = piece.coords[0], piece.coords[-1]
            if piece.length >= min_segment:
                segments.append((row, (min(ax, bx), ay), (max(ax, bx), by)))
    if not segments:
        raise PlanError(f"no row of the area is longer than {min_segment} m")

    here = _rotate(start, -angle) if start is not None else segments[0][1]
    flat_waypoints, rows_used, _ = _chain(segments, here)
    waypoints = [Waypoint(*_rotate((x, y), angle), yaw + angle, work)
                 for x, y, yaw, work in flat_waypoints]
    work_length = sum(math.hypot(r[0] - l[0], r[1] - l[1]) for _, l, r in segments)
    info = {"rows": float(len(rows_used)), "segments": float(len(segments)),
            "row_length_m": work_length, "angle_rad": angle, "spacing_m": spacing,
            "region_area_m2": region.area}
    if perimeter_pass:
        edge = _perimeter_waypoints(region, perimeter_step, (waypoints[-1].x, waypoints[-1].y))
        if edge:
            edge[0] = Waypoint(edge[0].x, edge[0].y, edge[0].yaw, work=False)
            waypoints.extend(edge)
            info["perimeter_m"] = sum(p.exterior.length + sum(i.length for i in p.interiors)
                                      for p in polygons_of(region))
    return Plan("coverage", tuple(_wrap_yaws(waypoints)), repeat=1, info=info, precise=True)


def _chain(segments: Sequence[Tuple[int, XY, XY]], here: XY):
    """Greedy chaining (coverage's): from `here`, the nearest unvisited segment
    end, entered there, driven to the other end. Returns the (x, y, yaw, work)
    waypoints, the rows used, and where it ends."""
    flat_waypoints: List[Tuple[float, float, float, bool]] = []
    remaining = list(range(len(segments)))
    rows_used = set()
    while remaining:
        best = min(remaining, key=lambda i: (
            min(_dist(here, segments[i][1]), _dist(here, segments[i][2])),
            segments[i][0], segments[i][1][0]))
        remaining.remove(best)
        row, left, right = segments[best]
        rows_used.add(row)
        enter, leave = (left, right) if _dist(here, left) <= _dist(here, right) else (right, left)
        heading = math.atan2(leave[1] - enter[1], leave[0] - enter[0])
        flat_waypoints.append((enter[0], enter[1], heading, False))
        flat_waypoints.append((leave[0], leave[1], heading, True))
        here = leave
    return flat_waypoints, rows_used, here


# --- orchard grid scan ------------------------------------------------------------

def tree_rows(values: Sequence[float], gap: float) -> List[float]:
    """1-D clustering: sorted coordinates split wherever the jump exceeds `gap`;
    the mean of each cluster. A planted row wanders a few decimetres, its
    neighbour is metres away."""
    ordered = sorted(values)
    if not ordered:
        return []
    rows, current = [], [ordered[0]]
    for value in ordered[1:]:
        if value - current[-1] > gap:
            rows.append(sum(current) / len(current))
            current = []
        current.append(value)
    rows.append(sum(current) / len(current))
    return rows


def corridor_offsets(rows: Sequence[float], outer: bool) -> List[float]:
    """Midway between neighbouring tree rows; with `outer`, also half a typical
    spacing outside the first and last row (so the outermost trees are seen
    from their outer side too)."""
    if len(rows) < 2:
        return list(rows) if outer else []
    lines = [(a + b) / 2.0 for a, b in zip(rows, rows[1:])]
    if outer:
        spacing = sorted(b - a for a, b in zip(rows, rows[1:]))[(len(rows) - 1) // 2]
        lines = [rows[0] - spacing / 2.0, *lines, rows[-1] + spacing / 2.0]
    return lines


def orchard_grid(region: BaseGeometry, trees: Sequence[XY], angle: Optional[float] = None,
                 directions: str = "both", outer: bool = True, start: Optional[XY] = None,
                 min_segment: float = 1.0, row_gap: Optional[float] = None) -> Plan:
    """The orchadOS grid scan (docs/kit-soketi.md): corridors midway between the
    tree rows, along the rows and — with directions "both" — across them too,
    so every tree is passed on all four sides and seen by the 360° camera from
    each. The kit's camera does the work; the robot only drives the corridors.

    angle: the rows' direction in `map` (rad); None = the long side of the
    trees' minimum rotated rectangle (an orchard is planted square to itself).
    Corridors are clipped to `region` (the area minus every tree grown by the
    robot's clearance), so a corridor that a missing tree's neighbours narrow
    still comes out right; segments under `min_segment` are dropped.
    """
    if len(trees) < 2:
        raise PlanError(f"an orchard grid needs the trees (got {len(trees)}): mark them as "
                        "'ağaç' points in the site")
    if directions not in ("both", "one"):
        raise PlanError(f"directions must be 'both' or 'one', got {directions!r}")
    if angle is None:
        hull = MultiPoint(list(trees)).convex_hull
        if isinstance(hull, Polygon):
            angle = _refine_angle(trees, auto_angle(hull))
        else:                              # one straight row of trees
            (x0, y0), (x1, y1) = hull.coords[0], hull.coords[-1]
            angle = math.atan2(y1 - y0, x1 - x0)
    passes = [angle] if directions == "one" else [angle, angle + math.pi / 2]
    segments: List[Tuple[int, XY, XY]] = []
    corridors = 0
    for k, a in enumerate(passes):
        flat_trees = [_rotate(t, -a) for t in trees]
        ys = [y for _, y in flat_trees]
        gap = row_gap if row_gap is not None else max(1.0, _typical_gap(ys) / 2.0)
        lines = corridor_offsets(tree_rows(ys, gap), outer)
        flat = affinity.rotate(region, -a, origin=(0.0, 0.0), use_radians=True)
        min_x, _min_y, max_x, _max_y = flat.bounds
        for line_no, y in enumerate(lines):
            line = LineString([(min_x - 1.0, y), (max_x + 1.0, y)])
            pieces = [p for p in _lines_of(flat.intersection(line)) if p.length >= min_segment]
            corridors += 1 if pieces else 0
            for piece in pieces:
                (ax, ay), (bx, by) = piece.coords[0], piece.coords[-1]
                left, right = (ax, ay), (bx, by)
                if ax > bx:
                    left, right = right, left
                segments.append((k * 10000 + line_no, _rotate(left, a), _rotate(right, a)))
    if not segments:
        raise PlanError("no corridor between the tree rows is inside the area")
    # Chain in map coordinates: segments of both passes, nearest end first.
    here = start if start is not None else segments[0][1]
    flat_waypoints, _rows, _end = _chain(segments, here)
    waypoints = [Waypoint(x, y, yaw, work) for x, y, yaw, work in flat_waypoints]
    length = sum(_dist(l, r) for _, l, r in segments)
    info = {"corridors": float(corridors), "segments": float(len(segments)),
            "corridor_length_m": length, "angle_rad": angle, "trees": float(len(trees))}
    return Plan("orchard_grid", tuple(_wrap_yaws(waypoints)), repeat=1, info=info, precise=True)


def _row_scatter(trees: Sequence[XY], angle: float) -> Tuple[int, float]:
    """How well the trees line up at `angle`: (rows + columns found, their
    summed within-row variance). Fewest rows first — at a wrong angle every
    tree is a "row" of its own, which has no variance at all."""
    count, total = 0, 0.0
    for a in (angle, angle + math.pi / 2):
        ys = sorted(_rotate(t, -a)[1] for t in trees)
        gap = max(1.0, _typical_gap(ys) / 2.0)
        cluster = [ys[0]]
        for y in ys[1:] + [math.inf]:
            if y - cluster[-1] > gap:
                mean = sum(cluster) / len(cluster)
                total += sum((v - mean) ** 2 for v in cluster)
                count += 1
                cluster = []
            cluster.append(y)
    return count, total


def _refine_angle(trees: Sequence[XY], guess: float, span_deg: float = 10.0,
                  step_deg: float = 0.25) -> float:
    """The hull's rectangle is only a guess: one tree planted half a metre off
    tilts it by a degree, and over a 100 m corridor a degree is 1.7 m — a
    corridor that starts midway ends against a trunk. The rows' own direction
    is the angle at which the trees line up best."""
    steps = int(span_deg / step_deg)
    best = min((guess + math.radians(k * step_deg) for k in range(-steps, steps + 1)),
               key=lambda a: _row_scatter(trees, a))
    while best <= -math.pi / 2:
        best += math.pi
    while best > math.pi / 2:
        best -= math.pi
    return best


def _typical_gap(values: Sequence[float]) -> float:
    """The row spacing hidden in projected tree coordinates: the median of the
    jumps that are clearly not within-row scatter."""
    ordered = sorted(values)
    jumps = sorted(b - a for a, b in zip(ordered, ordered[1:]) if b - a > 0.5)
    return jumps[len(jumps) // 2] if jumps else 2.0


# --- patrol ---------------------------------------------------------------------

def patrol_perimeter(region: BaseGeometry, step: float = 2.0, laps: int = 1,
                     start: Optional[XY] = None) -> Plan:
    """Round the region's outer boundary (each piece, if the region is split),
    counter-clockwise, starting at the corner nearest `start`; closed, so a
    lap ends where it began. Waypoints at every corner and at most `step` apart."""
    if laps < 0:
        raise PlanError(f"laps must be >= 0 (0 = until stopped), got {laps}")
    waypoints: List[Waypoint] = []
    here = start
    for polygon in _nearest_first(polygons_of(region), start):
        ring = _sampled_ring(polygon.exterior.coords, step, counter_clockwise=True)
        ring = _starting_nearest(ring, here)
        ring.append(ring[0])
        waypoints.extend(_poses_along(ring, first_is_work=False))
        here = ring[-1]
    return Plan("patrol", tuple(waypoints), repeat=laps,
                info={"lap_m": sum(p.exterior.length for p in polygons_of(region))})


def patrol_random(region: BaseGeometry, points: int = 10, seed: int = 0,
                  min_separation: float = 3.0, laps: int = 1,
                  start: Optional[XY] = None) -> Plan:
    """`points` random points inside the region, each at least min_separation
    from the one before (so every leg actually moves the robot). Seeded and
    deterministic: phase 3 re-plans each lap with seed + lap for variety."""
    if points < 1 or laps < 0:
        raise PlanError("points must be >= 1 and laps >= 0")
    rng = random.Random(seed)
    min_x, min_y, max_x, max_y = region.bounds
    chosen: List[XY] = []
    previous = start
    attempts = 0
    while len(chosen) < points:
        attempts += 1
        if attempts > 10000 * points:
            raise PlanError(f"could not place {points} points {min_separation} m apart "
                            "inside the area — lower min_separation")
        candidate = (rng.uniform(min_x, max_x), rng.uniform(min_y, max_y))
        if not region.contains(Point(candidate)):
            continue
        if previous is not None and _dist(candidate, previous) < min_separation:
            continue
        chosen.append(candidate)
        previous = candidate
    # With a start, the first pose faces away from it; the start itself is not
    # a waypoint.
    path = [start, *chosen] if start is not None else chosen
    poses = _poses_along(path, first_is_work=True)
    if start is not None:
        poses = poses[1:]
    return Plan("patrol", tuple(poses), repeat=laps, info={"points": float(points)})


# --- route / goto -----------------------------------------------------------------

def route(points: Sequence[XY], repeat: int = 1, back_and_forth: bool = False) -> Plan:
    """Through `points` in order. back_and_forth: then back the same way, so a
    repeated route does not need a jump from its end to its start."""
    if len(points) < 2:
        raise PlanError("a route needs at least two points")
    if repeat < 0:
        raise PlanError(f"repeat must be >= 0 (0 = until stopped), got {repeat}")
    path = list(points)
    if back_and_forth:
        path += list(reversed(path[:-1]))
    waypoints = _poses_along(path, first_is_work=False)
    return Plan("route", tuple(waypoints), repeat=repeat,
                info={"length_m": sum(_dist(a, b) for a, b in zip(path, path[1:]))})


TRANSIT_FAR = "transit_far"


def transit(route_points: Sequence[XY], start: Optional[XY], area: Optional[Polygon] = None,
            staging: Optional[XY] = None, dock: bool = False, max_offset_m: float = 3.0,
            join_radius: float = 15.0, chunk_m: float = 25.0) -> Plan:
    """An approved route, driven precisely (docs/missions.md "İstasyon ağı").

    The robot joins the route at its nearest point when within join_radius of
    it (a re-plan after a pause or a restart picks up where it stopped; an
    order from a station starts at its staging point); otherwise it must be
    inside `area` and drives freely to the route's start first. Anything else
    is refused "transit_far". With `staging` (docking at the end) the route
    is cut where it passes nearest the staging point: the station itself is
    docking's, not the route's."""
    from robot_missions import route_follow as rf
    route = [tuple(p) for p in route_points]
    if len(route) < 2:
        raise PlanError("a route needs at least two points")
    if start is None:
        raise PlanError(f"{TRANSIT_FAR}: the robot's position in map is not known")
    s_end = rf.project(staging, route).s if staging is not None else rf.length(route)
    here = rf.project(start, route, 0.0, s_end)
    waypoints: List[Waypoint] = []
    stops: List[Optional[float]] = []
    if here.offset <= max_offset_m:
        s0 = here.s
    elif here.offset <= join_radius:
        # Near, but further off than the off-route limit: drive freely to
        # the route's nearest point first (following from here would stop
        # off_route at once).
        s0 = here.s
        nxt = rf.point_at(route, min(s_end, s0 + 0.5))
        waypoints.append(Waypoint(here.point[0], here.point[1],
                                  math.atan2(nxt[1] - here.point[1], nxt[0] - here.point[0]),
                                  work=False))
        stops.append(None)
    elif area is not None and area.contains(Point(start)):
        s0 = 0.0
        a, b = route[0], route[1]
        waypoints.append(Waypoint(a[0], a[1], math.atan2(b[1] - a[1], b[0] - a[0]), work=False))
        stops.append(None)
    else:
        where = "" if area is None else " and not inside its area"
        raise PlanError(f"{TRANSIT_FAR}: the robot is {here.offset:.1f} m from the route"
                        f"{where} (at most {join_radius:g} m)")
    for s in rf.chunks(s0, s_end, chunk_m):
        x, y = rf.point_at(route, s)
        ahead = rf.point_at(route, min(s_end, s + 0.5)) if s < s_end - 1e-6 else None
        behind = rf.point_at(route, max(0.0, s - 0.5))
        if ahead is not None:
            yaw = math.atan2(ahead[1] - y, ahead[0] - x)
        else:
            yaw = math.atan2(y - behind[1], x - behind[0])
        waypoints.append(Waypoint(x, y, yaw, work=False))
        stops.append(s)
    return Plan("transit", tuple(waypoints), info={"length_m": s_end - s0},
                transit=TransitInfo(tuple(route), tuple(stops), dock, max_offset_m))


def goto(target: XY, yaw: Optional[float] = None, start: Optional[XY] = None) -> Plan:
    """One pose. Without a yaw, face the way the robot drove to get there."""
    if yaw is None:
        yaw = math.atan2(target[1] - start[1], target[0] - start[0]) if start else 0.0
    return Plan("goto", (Waypoint(target[0], target[1], yaw, work=True),))


# --- clipping a row round obstacles found mid-mission --------------------------------

def free_intervals(a: XY, b: XY, circles: Sequence[Tuple[float, float, float]],
                   min_length: float = 0.3) -> List[Tuple[float, float]]:
    """The parts of segment a->b outside every circle (x, y, r), as (t0, t1)
    fractions along it, in order, each at least min_length long.

    For obstacles the robot found AFTER the plan was made (the bumper): the
    row is cut around them rather than driven into them again. Fractions, not
    points, so the caller can apply them to the same row in another frame.
    """
    length = _dist(a, b)
    if length < 1e-9:
        return []
    line = LineString([a, b])
    blocked = unary_union([Point(x, y).buffer(r) for x, y, r in circles]) if circles else None
    free = line.difference(blocked) if blocked is not None else line
    out = []
    for piece in _lines_of(free):
        ts = sorted(line.project(Point(c)) / length for c in (piece.coords[0], piece.coords[-1]))
        if (ts[1] - ts[0]) * length >= min_length:
            out.append((ts[0], ts[1]))
    return sorted(out)


# --- helpers ------------------------------------------------------------------------

def _lines_of(geometry: BaseGeometry) -> List[LineString]:
    if geometry.is_empty:
        return []
    if isinstance(geometry, LineString):
        return [geometry]
    return [g for g in getattr(geometry, "geoms", []) if isinstance(g, LineString)]


def _rotate(point: XY, angle: float) -> XY:
    c, s = math.cos(angle), math.sin(angle)
    return (c * point[0] - s * point[1], s * point[0] + c * point[1])


def _dist(a: XY, b: XY) -> float:
    return math.hypot(a[0] - b[0], a[1] - b[1])


def _wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _wrap_yaws(waypoints: Iterable[Waypoint]) -> List[Waypoint]:
    return [Waypoint(w.x, w.y, _wrap(w.yaw), w.work) for w in waypoints]


def _sampled_ring(coords, step: float, counter_clockwise: bool) -> List[XY]:
    ring = list(LineString(coords).simplify(RING_TOLERANCE).coords)
    if ring[0] == ring[-1]:
        ring = ring[:-1]
    signed = sum(x0 * y1 - x1 * y0 for (x0, y0), (x1, y1) in zip(ring, ring[1:] + ring[:1]))
    if (signed > 0) != counter_clockwise:
        ring.reverse()
    out: List[XY] = []
    for a, b in zip(ring, ring[1:] + ring[:1]):
        pieces = max(1, int(math.ceil(_dist(a, b) / step - 1e-9)))
        for k in range(pieces):
            out.append((a[0] + (b[0] - a[0]) * k / pieces, a[1] + (b[1] - a[1]) * k / pieces))
    return out


def _starting_nearest(ring: List[XY], point: Optional[XY]) -> List[XY]:
    if point is None:
        return ring
    index = min(range(len(ring)), key=lambda i: (_dist(ring[i], point), i))
    return ring[index:] + ring[:index]


def _nearest_first(polygons: List[Polygon], start: Optional[XY]) -> List[Polygon]:
    if start is None:
        return polygons
    return sorted(polygons, key=lambda p: p.exterior.distance(Point(start)))


def _poses_along(path: Sequence[XY], first_is_work: bool) -> List[Waypoint]:
    """A pose per point, each facing the next (the last keeps the previous
    heading). The first leg is a transit unless first_is_work."""
    poses = []
    for i, (x, y) in enumerate(path):
        if i + 1 < len(path):
            yaw = math.atan2(path[i + 1][1] - y, path[i + 1][0] - x)
        elif i > 0:
            yaw = math.atan2(y - path[i - 1][1], x - path[i - 1][0])
        else:
            yaw = 0.0
        poses.append(Waypoint(x, y, yaw, work=first_is_work or i > 0))
    return poses


def _perimeter_waypoints(region: BaseGeometry, step: float, here: XY) -> List[Waypoint]:
    waypoints: List[Waypoint] = []
    for polygon in _nearest_first(polygons_of(region), here):
        rings = [polygon.exterior, *polygon.interiors]
        for ring_coords in rings:
            ring = _starting_nearest(_sampled_ring(ring_coords.coords, step, True), here)
            ring.append(ring[0])
            poses = _poses_along(ring, first_is_work=False)
            waypoints.extend(poses)
            here = ring[-1]
    return waypoints
