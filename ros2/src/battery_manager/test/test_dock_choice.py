"""Which station the supervisor docks at, and the last one it docked at. ROS-free."""

import json
import os
import sys

import pytest

# robot_missions is ROS-free too, but a sibling package: from the source tree,
# so this stays a no-ROS test (the `unit` stage strips PYTHONPATH).
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "robot_missions"))
from robot_missions.site import LatLon, Station, parse_site  # noqa: E402

from battery_manager import dock_choice  # noqa: E402
from battery_manager.dock_choice import DockTarget  # noqa: E402


def feature(kind, name, geometry, **props):
    return {"type": "Feature", "geometry": geometry,
            "properties": {"kind": kind, "name": name, **props}}


def site(dock=None, home=False):
    features = [
        feature("station", "ST-5a000001", {"type": "Point", "coordinates": [37.374, 37.059]},
                heading_deg=90.0),
        feature("route", "E-1", {"type": "LineString",
                                 "coordinates": [[37.375, 37.059], [37.374, 37.059]]}),
    ]
    if home:
        features.append(feature("station", "home", {"type": "Point",
                                                    "coordinates": [37.37, 37.05]},
                                heading_deg=0.0))
    doc = {"type": "FeatureCollection", "features": features}
    if dock:
        doc["dock"] = {"station": "ST-5a000001", "route": "E-1"}
    return parse_site(doc)


MEMORY = Station("ST-5b000002", LatLon(37.064, 37.3765), 180.0)


def test_the_orders_dock_comes_first_with_its_route():
    target = dock_choice.choose(site(dock=True, home=True), "home", MEMORY)
    assert target.source == "order" and target.name == "ST-5a000001"
    assert target.route.name == "E-1" and target.station.heading_deg == 90.0


def test_then_memory_then_the_sites_home_station_then_docks_yaml():
    # After a transit the robot is at the remembered station, maybe km from
    # its own site's home: the memory wins until it docks somewhere else.
    target = dock_choice.choose(site(home=True), "home", MEMORY)
    assert (target.source, target.name) == ("memory", "ST-5b000002")
    assert dock_choice.choose(site(home=True), "home", None).source == "site"
    target = dock_choice.choose(site(), "home", MEMORY)
    assert (target.source, target.name, target.route) == ("memory", "ST-5b000002", None)
    assert dock_choice.choose(site(), "home", None) == DockTarget("docks.yaml", "home")
    assert dock_choice.choose(None, "home", None).source == "docks.yaml"


def test_memory_round_trip_and_a_bad_file_is_no_memory(tmp_path):
    path = str(tmp_path / "sub" / "last_dock.json")
    assert dock_choice.read_memory(path) is None
    dock_choice.write_memory(path, MEMORY)
    assert dock_choice.read_memory(path) == MEMORY
    for bad in ({"name": "x", "lat": 99, "lon": 1, "heading_deg": 0},
                {"name": "", "lat": 1, "lon": 1, "heading_deg": 0},
                {"lat": 1, "lon": 1, "heading_deg": 0}, [1, 2]):
        with open(path, "w") as handle:
            json.dump(bad, handle)
        assert dock_choice.read_memory(path) is None
    with open(path, "w") as handle:
        handle.write("{not json")
    assert dock_choice.read_memory(path) is None


def test_docking_remembers_an_orchados_station_and_home_forgets_it(tmp_path):
    path = str(tmp_path / "last_dock.json")
    order = dock_choice.choose(site(dock=True), "home", None)
    dock_choice.after_docking(order, path)
    assert dock_choice.read_memory(path).name == "ST-5a000001"
    # The order ends, its site is gone: the memory is what is left.
    assert dock_choice.choose(site(), "home", dock_choice.read_memory(path)).source == "memory"
    # A site with a home station still reports the remembered station.
    mem = dock_choice.read_memory(path)
    target = dock_choice.choose(site(home=True), "home", mem)
    assert dock_choice.reported_name(target, docked=True) == "ST-5a000001"
    dock_choice.after_docking(dock_choice.choose(site(home=True), "home", None), path)
    assert not os.path.exists(path)
    dock_choice.after_docking(DockTarget("docks.yaml", "home"), path)   # nothing to forget


@pytest.mark.parametrize("source,docked,expected", [
    ("order", True, "ST-5a000001"), ("memory", True, "ST-5a000001"),
    ("order", False, None), ("site", True, None), ("docks.yaml", True, None)])
def test_state_dock_names_only_orchados_stations_while_docked(source, docked, expected):
    target = DockTarget(source, "ST-5a000001")
    assert dock_choice.reported_name(target, docked) == expected


def test_a_charge_without_a_dock_sequence_reports_no_station():
    target = DockTarget("memory", "ST-5b000002")
    assert dock_choice.reported_name(target, docked=True, known=False) is None
    assert dock_choice.reported_name(target, docked=True, known=True) == "ST-5b000002"
