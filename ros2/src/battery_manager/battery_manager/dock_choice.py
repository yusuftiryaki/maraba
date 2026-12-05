"""Which station battery_supervisor docks at, and the last one it docked at.
ROS-free, no I/O beyond the small memory file.

In order (docs/missions.md "İstasyon ağı"):

  1. "order"      the site's dock (site.dock: orchadOS's order.dock, written
                  into the order's site by the fleet agent): that station, and
                  the approved route to it — followed precisely home and, in
                  reverse, out again.
  2. "memory"     the orchadOS station it last docked at (through 1 or 2).
                  The order's site is gone once the order ends, and the robot
                  is still THERE — kilometres from its own site's home,
                  possibly: an offline low battery goes back to the station
                  it knows it can reach, and state.dock keeps saying where it
                  is. No route: Nav2 to staging, as before.
  3. "site"       the site's station named dock_id (3b, unchanged).
  4. "docks.yaml" the dock database's dock_id (unchanged).

A robot that never had an order dock has no memory, so 3 and 4 behave
exactly as before. The memory lasts until the robot docks somewhere else:
docking (a DOCK sequence) at 3 or 4 forgets it, at another orchadOS station
replaces it — and charging that starts WITHOUT a dock sequence (put on a
charger by hand, carried to another station by truck, booted on a dock)
forgets it too: where it stands is then unknown, so state.dock says null
(orchadOS keeps its own value) and an offline return does not head for a
station it may have left.
"""

from __future__ import annotations

import json
import math
import os
from dataclasses import dataclass
from typing import Optional

from robot_missions.site import LatLon, Route, Site, Station

ORDER = "order"
SITE = "site"
MEMORY = "memory"
DOCKS_YAML = "docks.yaml"
# Sources whose station name came from orchadOS: state.dock reports these.
NAMED_BY_SERVER = (ORDER, MEMORY)


@dataclass(frozen=True)
class DockTarget:
    source: str
    name: str
    station: Optional[Station] = None   # lat/lon (not for docks.yaml)
    route: Optional[Route] = None       # the approved route to it (order only)


def choose(site: Optional[Site], dock_id: str, memory: Optional[Station]) -> DockTarget:
    if site is not None and site.dock is not None:
        station = next(st for st in site.stations if st.name == site.dock.station)
        route = next(r for r in site.routes if r.name == site.dock.route)
        return DockTarget(ORDER, station.name, station, route)
    if memory is not None:
        return DockTarget(MEMORY, memory.name, memory)
    if site is not None:
        station = next((st for st in site.stations if st.name == dock_id), None)
        if station is not None:
            return DockTarget(SITE, station.name, station)
    return DockTarget(DOCKS_YAML, dock_id)


def read_memory(path: str) -> Optional[Station]:
    """The last station docked at, or None (no file, or one that is not right:
    a bad memory is no memory — docks.yaml still works)."""
    if not path:
        return None
    try:
        with open(path, encoding="utf-8") as handle:
            raw = json.load(handle)
        lat, lon, heading = float(raw["lat"]), float(raw["lon"]), float(raw["heading_deg"])
        name = raw["name"]
    except (OSError, ValueError, KeyError, TypeError):
        return None
    if (not isinstance(name, str) or not name or not all(map(math.isfinite, (lat, lon, heading)))
            or not -90.0 <= lat <= 90.0 or not -180.0 <= lon <= 180.0
            or not 0.0 <= heading < 360.0):
        return None
    return Station(name, LatLon(lat=lat, lon=lon), heading)


def write_memory(path: str, station: Station) -> None:
    """Atomically: a power cut mid-write leaves the old memory, not half."""
    if not path:
        return
    os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as handle:
        json.dump({"name": station.name, "lat": station.position.lat,
                   "lon": station.position.lon, "heading_deg": station.heading_deg}, handle)
        handle.flush()
        os.fsync(handle.fileno())
    os.replace(tmp, path)


def forget_memory(path: str) -> None:
    if not path:
        return
    try:
        os.remove(path)
    except FileNotFoundError:
        pass


def after_docking(target: DockTarget, path: str) -> None:
    """Docked (charging): remember an orchadOS station, forget it at home."""
    if target.source in NAMED_BY_SERVER and target.station is not None:
        write_memory(path, target.station)
    elif target.source in (SITE, DOCKS_YAML):
        forget_memory(path)


def reported_name(target: DockTarget, docked: bool, known: bool = True) -> Optional[str]:
    """state.dock: the station's name while docked, only when orchadOS named it
    and the robot got there by docking (known: not a charge that started
    without a dock sequence)."""
    if not (docked and known):
        return None
    return target.name if target.source in NAMED_BY_SERVER else None
