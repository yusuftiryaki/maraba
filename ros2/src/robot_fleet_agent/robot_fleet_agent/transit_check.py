"""The agent's own look at a transit order before it takes it. ROS-free.

docs/arayuzler.md "İstasyon ağı": a robot further than 15 m from the route's
start and not inside the transit's area refuses the order `transit_far`. The
agent knows where the robot is (/gps/filtered, lat/lon) and the order's site
(lat/lon), so it answers before touching the site or leaving the dock. This is
a SANITY CHECK on lat/lon (haversine, a point-in-polygon on degrees over a
field), never navigation geometry — that goes through navsat_transform, and
mission_runner checks again when it plans (planner.transit), on the robot's
`map` pose: a robot that drifted away between the two is refused there.
"""

from __future__ import annotations

from typing import Optional

from robot_missions.site import LatLon, Polygon, SiteError, distance_m, parse_site

FAR_M = 15.0


def _inside(point: LatLon, polygon: Polygon) -> bool:
    """Even-odd, holes included, on (lon, lat) — fine over a parcel."""
    inside = False
    for ring in polygon.rings():
        n = len(ring)
        for i in range(n):
            a, b = ring[i], ring[(i + 1) % n]
            if (a.lat > point.lat) != (b.lat > point.lat):
                x = a.lon + (point.lat - a.lat) * (b.lon - a.lon) / (b.lat - a.lat)
                if point.lon < x:
                    inside = not inside
    return inside


def transit_far(mission: dict, site_document: dict, lat: float, lon: float) -> Optional[str]:
    """Why the robot at (lat, lon) is too far for this transit, or None.

    None also when the order is not a transit or its site cannot be read
    (the site check at install says why)."""
    if mission.get("type") != "transit":
        return None
    try:
        site = parse_site(site_document)
    except SiteError:
        return None
    route = next((r for r in site.routes if r.name == mission.get("route")), None)
    if route is None:
        return None
    here = LatLon(lat=lat, lon=lon)
    gap = distance_m(here, route.points[0])
    if gap <= FAR_M:
        return None
    area = next((a for a in site.areas if a.name == mission.get("area")), None)
    if area is not None and _inside(here, area.polygon):
        return None
    where = "" if area is None else f" and outside area {area.name}"
    return f"{gap:.0f} m from the start of route {route.name}{where}"
