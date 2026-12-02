"""Ground-truth coverage of a lawn by the cutting part of a driven track.
ROS-free.

The one measurement shared by the mission tests and the orchadOS comparison
(coverage-v1: covered = the work track buffered by cut_width / 2, mowable =
lawn minus obstacles, ratio = covered inside mowable / mowable). Here it is
sampled on a grid of cell centres rather than built from polygons, so it is an
independent check of that polygon arithmetic.
"""

from __future__ import annotations

import math
from collections import defaultdict
from typing import Dict, List, Sequence, Tuple, Union

from shapely.geometry import Point, Polygon
from shapely.geometry.base import BaseGeometry
from shapely.prepared import prep

Excluded = Union[BaseGeometry, Tuple[float, float, float]]   # a shape, or an (x, y, r) circle


def measure(track: Sequence[Tuple[float, float, bool]], lawn: Polygon, cut_width: float,
            step: float = 0.05, exclude: Sequence[Excluded] = ()) -> Tuple[float, float]:
    """(coverage, overrun) of `lawn` by the CUTTING part of `track`.

    track: (x, y, cutting) samples, metres. Only cutting samples count.
    coverage: the share of the lawn's grid cells (cell centres, `step` apart)
      within cut_width / 2 of a cutting sample.
    overrun: how far the farthest cutting sample is outside the lawn (m).
    exclude: shapes (or (x, y, r) circles) left out of the lawn — both the cut
      and the total — e.g. trees and keepouts, or the clearance a mission
      deliberately keeps round a detection, so what is measured is how well it
      mowed what it meant to."""
    cut = [(x, y) for x, y, c in track if c]
    reach = cut_width / 2
    buckets: Dict[Tuple[int, int], List[Tuple[float, float]]] = defaultdict(list)
    for px, py in cut:
        buckets[(math.floor(px / reach), math.floor(py / reach))].append((px, py))

    shapes = [prep(e) for e in exclude if isinstance(e, BaseGeometry)]
    circles = [e for e in exclude if not isinstance(e, BaseGeometry)]
    inside = prep(lawn)
    x0, y0, x1, y1 = lawn.bounds
    covered = total = 0
    for i in range(int((x1 - x0) / step)):
        x = x0 + step / 2 + i * step
        bx = math.floor(x / reach)
        for j in range(int((y1 - y0) / step)):
            y = y0 + step / 2 + j * step
            if any((x - ex) ** 2 + (y - ey) ** 2 <= er * er for ex, ey, er in circles):
                continue
            cell = Point(x, y)
            if not inside.covers(cell) or any(s.covers(cell) for s in shapes):
                continue
            total += 1
            by = math.floor(y / reach)
            if any((px - x) ** 2 + (py - y) ** 2 <= reach * reach
                   for dx in (-1, 0, 1) for dy in (-1, 0, 1)
                   for px, py in buckets.get((bx + dx, by + dy), ())):
                covered += 1
    overrun = max((lawn.distance(Point(x, y)) for x, y in cut), default=0.0)
    return covered / max(total, 1), overrun
