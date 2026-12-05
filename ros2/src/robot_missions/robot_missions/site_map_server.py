"""site_map_server — the site file's keep-outs, obstacles and station as the
latched /obstacle_map Nav2's costmaps read (nav2.yaml static_layer).

    site.geojson ──load──► Site (lat/lon) ──/fromLLArray──► map metres ──► /obstacle_map

Until this node, only robot_sim published /obstacle_map: on the real robot
nothing did, and a StaticLayer with no map never readies its costmap — every
goal aborts, with healthy-looking logs (A3c trap 1). So:

  * An EMPTY or absent site is published IMMEDIATELY as an all-free map: there
    is nothing to convert, and silence would mean "the planner never started",
    not "nothing in the way".
  * A site WITH geometry is published only once navsat_transform's
    /fromLLArray converts it. Before that `map` does not exist either (map->odom
    comes from ekf_global, whose GPS input comes from navsat_transform), so
    there is no window in which Nav2 could plan on an empty map.
  * ⚠️ /fromLLArray does not fail while navsat_transform has no transform — it
    answers an EMPTY list (and /fromLL answers (0, 0, 0) for every point on
    Earth). A short answer is treated as "not ready", asked again a second
    later, and never drawn. docs/missions.md decision 5.
  * The map is built once and latched (transient_local), like robot_sim's.
    navsat_transform computes its transform once (wait_for_datum: false), so
    the conversion cannot go stale under it.
  * A site too large for one grid (max_cells; a station network order's
    stations and routes span kilometres, docs/missions.md "İstasyon ağı") is
    drawn as a WINDOW of max_cells round the robot, re-centred and republished
    once the robot is within `margin` of its edge. The costmaps only ever read
    the part under their rolling window (60 m), so nothing they could see is
    missing. A site that fits is drawn whole, as before.

A malformed site file stops this node at startup with the reason. Nav2 then has
no map, plans nothing and the robot stays put — the failure is loud and safe,
where reading half a file would be quiet and dangerous.
"""

from __future__ import annotations

import json
import math
import os
import time
from typing import Optional

import rclpy
import yaml
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geographic_msgs.msg import GeoPoint
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image
from robot_localization.srv import FromLLArray, ToLL
from rclpy.time import Time
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from geometry_msgs.msg import Point
from tf2_ros import Buffer, TransformException, TransformListener

from robot_missions.camera import jpeg_from_image
from robot_missions.detected import DetectedStore, contact_point, images_dir
from robot_missions.occupancy import Circle, GridTooLarge, occupied_cells
from robot_missions.site import LatLon, Site, describe, load_site
from robot_missions.site_map import (
    STATION_BODY_OFFSET, STATION_BODY_RADIUS, MapGeometry, NotReady, assemble,
    build_grid, needs_conversion, positions_to_convert)

DIAG_NAME = "site_map_server: survey map"


class SiteMapServer(Node):
    def __init__(self, **kwargs):
        super().__init__("site_map_server", **kwargs)
        # "" = no site yet: an all-free map, published at once.
        self.declare_parameter("site_file", "")
        self.declare_parameter("resolution", 0.1)
        # Half of global_costmap's 60 m rolling window — see covering_grid.
        self.declare_parameter("margin", 30.0)
        # 3000 x 3000 cells = 300 x 300 m at 0.1 m: ~9 MB per message.
        self.declare_parameter("max_cells", 9_000_000)
        self.declare_parameter("station_body_offset", STATION_BODY_OFFSET)
        self.declare_parameter("station_body_radius", STATION_BODY_RADIUS)
        # docks.yaml: only to notice a station that is NOT on the site (_check_docks).
        self.declare_parameter("dock_database", "")
        self.declare_parameter("retry_period", 1.0)
        # Bumper contacts -> detected obstacles (detected.py, missions.md).
        self.declare_parameter("record_contacts", True)
        self.declare_parameter("detected_file",
                               os.path.expanduser("~/.robot/detected_obstacles.json"))
        # The bumper's reach ahead of base_link: nav2.yaml robot_radius + 5 cm.
        self.declare_parameter("contact_offset", 0.45)
        # Drawn this wide (the costmap's inflation adds the robot on top).
        self.declare_parameter("contact_radius", 0.25)
        # <= 0: a press merges only when it lands on a detection's own circle
        # (detected.py says why anything wider loses half the rock).
        self.declare_parameter("merge_distance", 0.0)
        # The bumper's snapshot: the newest camera frame at the press, kept
        # with the detection (detected.py). "" = no camera.
        self.declare_parameter("camera_topic", "camera/image_raw")
        self.declare_parameter("snapshot_max_age_s", 2.0)

        p = self.get_parameter
        path = p("site_file").value
        self._site: Site = load_site(path, missing_ok=True) if path else Site()
        if not path:
            # Fine in the simulator; on the robot it is robot.service missing
            # site_file:= (deploy/robot.service) — and nothing the web page
            # saves would survive a restart.
            self.get_logger().warn("no site_file: empty site — free map, no missions")
        self._status = (DiagnosticStatus.WARN, "waiting for navsat_transform")
        self._problems: list[str] = []
        self._published = False
        self._pending = None
        self._geometry: Optional[MapGeometry] = None
        # A site too large for one grid: (centre, half side) of the window drawn.
        self._window = None
        merge = p("merge_distance").value
        self._store = DetectedStore(p("detected_file").value, merge if merge > 0.0 else None)
        try:
            self._store.load()
        except (OSError, ValueError) as exc:
            self.get_logger().error(f"ignoring unreadable {p('detected_file').value}: {exc}")
        self._bump_was = False

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self._map_pub = self.create_publisher(OccupancyGrid, "obstacle_map", latched)
        self._diag_pub = self.create_publisher(DiagnosticArray, "/diagnostics", 10)
        self._detected_pub = self.create_publisher(String, "~/detected", latched)
        self.create_timer(1.0, self._publish_diagnostics)
        self.create_timer(2.0, self._follow_window)
        self._tf = Buffer()
        self._tf_listener = TransformListener(self._tf, self)
        self._to_ll = self.create_client(ToLL, "toLL")
        if p("record_contacts").value:
            self.create_subscription(Bool, "bumper", self._on_bumper, 10)
            # A forward stall (jam_monitor) is a contact the bumper missed — a
            # stone under its edge, a root: recorded the same way, so the
            # runner backs off it and cuts round it. ⚠️ CI, 2026-10-24: without
            # it the runner, told only "jammed", re-sent legs straight back
            # into the stone and each one ran out its time budget.
            self.create_subscription(String, "jam_monitor/state", self._on_jam,
                                     QoSProfile(depth=1,
                                                durability=DurabilityPolicy.TRANSIENT_LOCAL))
            self._jammed = False
        self._frame = None               # (receive time, Image)
        if p("camera_topic").value:
            # Keep only a reference to the newest frame; it is encoded only
            # when the bumper presses.
            self.create_subscription(Image, p("camera_topic").value,
                                     lambda m: setattr(self, "_frame", (time.time(), m)),
                                     qos_profile_sensor_data)

        self._from_ll = self.create_client(FromLLArray, "fromLLArray")
        self._asked = []
        self._generation = 0            # bumped by ~/reload; stale answers are dropped
        self._retry = self.create_timer(p("retry_period").value, self._try_convert)
        # The web page (web_ui) edits the site and the detections, then asks
        # for this: re-read both files, convert, republish.
        self.create_service(Trigger, "~/reload", self._on_reload)
        self.get_logger().info(f"site {path or '(none)'}: {describe(self._site)}")
        self._rebuild()

    def _rebuild(self) -> None:
        self._generation += 1
        self._pending = None
        self._published = False
        if not needs_conversion(self._site) and not self._store.items:
            self._retry.cancel()
            self._publish(MapGeometry())
            return
        self._retry.reset()
        self._try_convert()

    def _on_reload(self, _request, response):
        path = self.get_parameter("site_file").value
        try:
            site = load_site(path, missing_ok=True) if path else Site()
            self._store.load()
        except (OSError, ValueError) as exc:
            # A broken file leaves the map as it was — never half a site.
            response.success, response.message = False, f"not reloaded: {exc}"
            return response
        self._site = site
        self.get_logger().info(f"reloaded site {path or '(none)'}: {describe(site)}, "
                               f"{len(self._store.items)} detection(s)")
        self._rebuild()
        response.success, response.message = True, describe(site)
        return response

    # --- conversion ---------------------------------------------------------

    def _try_convert(self) -> None:
        if self._published or self._pending is not None:
            return
        if not self._from_ll.service_is_ready():
            self._status = (DiagnosticStatus.WARN,
                            "waiting for navsat_transform's /fromLLArray service")
            return
        asked = positions_to_convert(self._site) + [
            LatLon(lat=d.lat, lon=d.lon) for d in self._store.items]
        request = FromLLArray.Request()
        request.ll_points = [GeoPoint(latitude=q.lat, longitude=q.lon, altitude=0.0)
                             for q in asked]
        self._asked = asked
        self._pending = self._from_ll.call_async(request)
        generation = self._generation
        self._pending.add_done_callback(lambda f: self._on_answer(f, generation))

    def _on_answer(self, future, generation: int) -> None:
        if generation != self._generation:
            return                       # asked before a reload: not this site
        self._pending = None
        response = future.result()
        answer = [(pt.x, pt.y) for pt in response.map_points] if response else []
        detected = len(self._store.items)
        try:
            if len(answer) != len(self._asked):
                raise NotReady(f"asked {len(self._asked)}, got {len(answer)}")
            own = answer[len(answer) - detected:] if detected else []
            geometry = assemble(self._site, answer[:len(answer) - detected], *self._body())
        except NotReady as exc:
            self._status = (DiagnosticStatus.WARN,
                            f"navsat_transform has no transform yet ({exc})")
            self.get_logger().info(
                "navsat_transform not ready yet — /fromLLArray gave "
                f"{len(answer)} of {len(self._asked)} points; asking again",
                throttle_duration_sec=10.0)
            return
        for item, (x, y) in zip(self._store.items, own):
            item.x, item.y = x, y
        self._publish(geometry)
        self._retry.cancel()

    def _body(self):
        p = self.get_parameter
        return p("station_body_offset").value, p("station_body_radius").value

    # --- output -------------------------------------------------------------

    def _publish(self, geometry: MapGeometry) -> None:
        p = self.get_parameter
        self._geometry = geometry
        drawn = MapGeometry(
            keepouts=geometry.keepouts, obstacle_polygons=geometry.obstacle_polygons,
            circles=geometry.circles + tuple(Circle(d.x, d.y, d.radius_m)
                                             for d in self._store.placed()),
            stations=geometry.stations, station_bodies=geometry.station_bodies)
        try:
            spec, grid = build_grid(drawn, p("resolution").value, p("margin").value,
                                    p("max_cells").value)
            self._window = None
        except GridTooLarge:
            stations = geometry.stations
            center = (self._robot_xy()
                      or ((stations[0].x, stations[0].y) if stations else (0.0, 0.0)))
            spec, grid = build_grid(drawn, p("resolution").value, p("margin").value,
                                    p("max_cells").value, center=center)
            self._window = (center, spec.width * spec.resolution / 2.0)
        message = OccupancyGrid()
        message.header.frame_id = "map"
        message.header.stamp = self.get_clock().now().to_msg()
        message.info.resolution = spec.resolution
        message.info.width = spec.width
        message.info.height = spec.height
        message.info.origin.position.x = spec.origin_x
        message.info.origin.position.y = spec.origin_y
        message.info.origin.orientation.w = 1.0
        message.data = grid
        self._map_pub.publish(message)
        self._published = True
        self._publish_detected()

        occupied = occupied_cells(grid)
        self._problems = self._check_docks()
        for problem in self._problems:
            self.get_logger().warn(problem)
        summary = (f"{spec.width} x {spec.height} cells at {spec.resolution} m, "
                   f"{occupied} occupied")
        if self._window is not None:
            summary += (f", a window round ({self._window[0][0]:.0f}, "
                        f"{self._window[0][1]:.0f}) of a site too large for one grid")
        self.get_logger().info(f"/obstacle_map published: {summary}")
        if self._problems:
            self._status = (DiagnosticStatus.WARN, "; ".join(self._problems))
        else:
            self._status = (DiagnosticStatus.OK, summary)

    def _robot_xy(self):
        try:
            tf = self._tf.lookup_transform("map", "base_link", Time())
        except TransformException:
            return None
        return (tf.transform.translation.x, tf.transform.translation.y)

    def _follow_window(self) -> None:
        """Re-centre the window on the robot before it nears its edge."""
        if self._window is None or self._geometry is None or not self._published:
            return
        here = self._robot_xy()
        if here is None:
            return
        (cx, cy), half = self._window
        reach = half - self.get_parameter("margin").value
        if max(abs(here[0] - cx), abs(here[1] - cy)) > max(reach, half / 2.0):
            self.get_logger().info(f"survey map window re-centred on the robot "
                                   f"({here[0]:.0f}, {here[1]:.0f})")
            self._publish(self._geometry)

    def _check_docks(self) -> list[str]:
        """A station in docks.yaml that the site lacks is NOT on this map.

        A site station is the one source of home (battery_supervisor reads it
        too, docs/missions.md 3b), so there is nothing to compare then. But a
        robot running on docks.yaml alone has a station the survey never drew
        — and measured (test_docking_sweep.py), a robot heading past an
        undrawn station drives straight into it."""
        path = self.get_parameter("dock_database").value
        if not path or self._site.stations:
            return []
        with open(path, encoding="utf-8") as handle:
            docks = (yaml.safe_load(handle) or {}).get("docks", {})
        if not docks:
            return []
        return [f"docks.yaml has station(s) {sorted(docks)} but the site has none: the "
                "survey map does not draw it — record the station in the site "
                "(kind: station)"]

    # --- bumper contacts ----------------------------------------------------

    def _on_jam(self, message: String) -> None:
        state = json.loads(message.data)
        was, self._jammed = self._jammed, bool(state.get("jammed"))
        if self._jammed and not was and state.get("kind") == "stall" and state.get("forward"):
            self.get_logger().warn(f"forward stall ({state.get('detail')}): recording a "
                                   "contact the bumper missed")
            self._record_contact("forward stall")

    def _on_bumper(self, message: Bool) -> None:
        rising = message.data and not self._bump_was    # one record per press
        self._bump_was = message.data
        if rising:
            self._record_contact("bumper")

    def _record_contact(self, source: str) -> None:
        if self._geometry is None:
            self.get_logger().warn(f"{source}: before the survey map exists, not recorded")
            return
        try:
            tf = self._tf.lookup_transform("map", "base_link", Time())
        except TransformException as exc:
            self.get_logger().warn(f"{source}: no map->base_link ({exc}), not recorded")
            return
        t, q = tf.transform.translation, tf.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        p = self.get_parameter
        x, y = contact_point(t.x, t.y, yaw, p("contact_offset").value)
        item, new = self._store.add_contact(x, y, p("contact_radius").value)
        self.get_logger().warn(
            f"{source}: {'NEW obstacle' if new else 'known obstacle again'} at "
            f"({item.x:.2f}, {item.y:.2f}) in map, {item.count} press(es)")
        if new:
            self._snapshot(item)
            self._publish(self._geometry)     # on the costmaps now
            self._locate(item)
        else:
            self._save()

    def _snapshot(self, item) -> None:
        frame = self._frame
        if frame is None or time.time() - frame[0] > self.get_parameter("snapshot_max_age_s").value:
            return
        image = frame[1]
        try:
            jpeg = jpeg_from_image(image.encoding, image.width, image.height, image.step,
                                   bytes(image.data))
        except Exception as exc:          # noqa: BLE001 — a photo must never lose the obstacle
            self.get_logger().warn(f"bumper snapshot failed: {exc}")
            return
        if jpeg is None:
            self.get_logger().warn(f"bumper snapshot: cannot encode {image.encoding!r}",
                                   throttle_duration_sec=60.0)
            return
        directory = images_dir(self.get_parameter("detected_file").value)
        name = f"{int(item.first_seen * 1000)}.jpg"
        try:
            os.makedirs(directory, exist_ok=True)
            with open(os.path.join(directory, name), "wb") as handle:
                handle.write(jpeg)
        except OSError as exc:
            self.get_logger().warn(f"bumper snapshot not saved: {exc}")
            return
        item.image = name

    def _locate(self, item) -> None:
        """map -> lat/lon for the file. ⚠️ /toLL answers (0, 0) — not an
        error — before navsat_transform has a transform."""
        if not self._to_ll.service_is_ready():
            self._save()
            return
        request = ToLL.Request()
        request.map_point = Point(x=float(item.x), y=float(item.y))

        def done(future):
            response = future.result()
            ll = response.ll_point if response else None
            if ll is not None and (ll.latitude, ll.longitude) != (0.0, 0.0):
                item.lat, item.lon = ll.latitude, ll.longitude
            self._save()
            self._publish_detected()
        self._to_ll.call_async(request).add_done_callback(done)

    def _save(self) -> None:
        try:
            self._store.save()
        except OSError as exc:
            self.get_logger().error(f"could not save detected obstacles: {exc}")

    def _publish_detected(self) -> None:
        self._detected_pub.publish(String(data=json.dumps([
            {"x": d.x, "y": d.y, "radius": d.radius_m, "count": d.count,
             "lat": d.lat, "lon": d.lon, "image": d.image} for d in self._store.placed()])))

    def _publish_diagnostics(self) -> None:
        level, message = self._status
        status = DiagnosticStatus(name=DIAG_NAME, hardware_id="site",
                                  level=level, message=message)
        status.values = [KeyValue(key="site", value=describe(self._site)),
                         KeyValue(key="published", value=str(self._published))]
        array = DiagnosticArray()
        array.header.stamp = self.get_clock().now().to_msg()
        array.status = [status]
        self._diag_pub.publish(array)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = SiteMapServer()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
