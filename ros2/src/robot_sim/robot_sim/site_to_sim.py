"""A site file (GeoJSON) as sim_node's obstacle parameters. ROS-free.

sim_node takes obstacles only as parameters (`obstacle_centers`, a flat
[x0, y0, x1, y1, ...], and `obstacle_radii`), in sim_world metres: x east, y
north of the datum. This converts a site's obstacles to them, so the simulator
can run the very site orchadOS produced:

  * circle obstacles (trees, pois with a radius): centre via
    site_world.to_world — the exact inverse of the simulator's GPS — radius as is
  * keepouts and polygon obstacles: filled with small circles on a grid

    site_to_sim site.geojson --datum 37.06,37.38 [--format args|yaml]

Keepout circles (r 0.3 on a 0.4 m grid) overhang the polygon by up to 0.3 m,
so a ground-truth coverage comparison must pass the same circle union as
`exclude` to coverage_truth.measure, not the bare keepout polygon.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
from typing import Dict, List

from shapely.geometry import Point
from shapely.geometry import Polygon as ShapelyPolygon

from robot_sim.site_world import to_world

try:
    from robot_missions.site import parse_site
except ImportError:      # ONLY for the ROS-free unit stage (CI `unit` strips the workspace):
    # use the source tree. An installed robot_sim gets robot_missions via package.xml.
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                    "..", "..", "robot_missions"))
    from robot_missions.site import parse_site


def _world_polygon(polygon, datum_lat: float, datum_lon: float) -> ShapelyPolygon:
    def ring(points):
        return [to_world(p.lon, p.lat, datum_lat, datum_lon) for p in points]
    return ShapelyPolygon(ring(polygon.exterior), [ring(h) for h in polygon.holes])


def _fill(polygon: ShapelyPolygon, grid_m: float) -> List[Point]:
    """Grid points (anchored at the bounds' corner) inside or on the polygon."""
    x0, y0, x1, y1 = polygon.bounds
    points = [Point(x0 + i * grid_m, y0 + j * grid_m)
              for i in range(int(math.floor((x1 - x0) / grid_m + 1e-6)) + 1)
              for j in range(int(math.floor((y1 - y0) / grid_m + 1e-6)) + 1)]
    grown = polygon.buffer(1e-6)          # edge points survive float round trips
    points = [p for p in points if grown.covers(p)]
    return points or [polygon.representative_point()]


def site_to_sim(document: dict, datum_lat: float, datum_lon: float,
                keepout_circle_r: float = 0.3, keepout_grid_m: float = 0.4) -> Dict[str, List[float]]:
    site = parse_site(document)
    centers: List[float] = []
    radii: List[float] = []
    for circle in site.circle_obstacles:
        x, y = to_world(circle.center.lon, circle.center.lat, datum_lat, datum_lon)
        centers += [x, y]
        radii.append(circle.radius_m)
    for item in (*site.keepouts, *site.polygon_obstacles):
        for point in _fill(_world_polygon(item.polygon, datum_lat, datum_lon), keepout_grid_m):
            centers += [point.x, point.y]
            radii.append(keepout_circle_r)
    return {"obstacle_centers": centers, "obstacle_radii": radii}


def to_args(params: Dict[str, List[float]]) -> str:
    """`-p "obstacle_centers:=[...]" -p "obstacle_radii:=[...]"`; empty when there
    are no obstacles (an empty list would be read as a BYTE_ARRAY)."""
    return " ".join(f'-p "{key}:=[{", ".join(repr(float(v)) for v in values)}]"'
                    for key, values in params.items() if values)


def to_yaml(params: Dict[str, List[float]]) -> str:
    lines = ['"/**":', "  ros__parameters:"]
    given = {k: v for k, v in params.items() if v}
    if not given:
        lines[-1] += " {}"
    for key, values in given.items():
        lines.append(f"    {key}: [{', '.join(repr(float(v)) for v in values)}]")
    return "\n".join(lines) + "\n"


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("site", help="site.geojson")
    parser.add_argument("--datum", required=True, help="LAT,LON of the simulator's origin")
    parser.add_argument("--format", choices=("args", "yaml"), default="args")
    parser.add_argument("--keepout-circle-r", type=float, default=0.3)
    parser.add_argument("--keepout-grid-m", type=float, default=0.4)
    args = parser.parse_args(argv)
    lat, lon = (float(v) for v in args.datum.split(","))
    with open(args.site, encoding="utf-8") as handle:
        document = json.load(handle)
    params = site_to_sim(document, lat, lon, args.keepout_circle_r, args.keepout_grid_m)
    print((to_args if args.format == "args" else to_yaml)(params).rstrip("\n"))
    return 0


if __name__ == "__main__":
    sys.exit(main())
