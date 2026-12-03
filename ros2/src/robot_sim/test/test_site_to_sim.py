"""site_to_sim: a site file as sim_node's obstacle parameters. ROS-free."""

import json
import math
from pathlib import Path

from robot_sim.site_to_sim import main, site_to_sim, to_args, to_yaml
from robot_sim.site_world import to_lonlat

DATUM = (41.0, 29.0)


def circle(name, x, y, r=0.5):
    lon, lat = to_lonlat(x, y, *DATUM)
    return {"type": "Feature", "geometry": {"type": "Point", "coordinates": [lon, lat]},
            "properties": {"kind": "obstacle", "name": name, "radius_m": r}}


def square(kind, name, x0, y0, side):
    pts = [(x0, y0), (x0 + side, y0), (x0 + side, y0 + side), (x0, y0 + side), (x0, y0)]
    return {"type": "Feature",
            "geometry": {"type": "Polygon",
                         "coordinates": [[list(to_lonlat(x, y, *DATUM)) for x, y in pts]]},
            "properties": {"kind": kind, "name": name}}


def doc(*features):
    return {"type": "FeatureCollection", "features": list(features)}


def test_tree_maps_to_world_metres():
    out = site_to_sim(doc(circle("t", 10.0, 0.0, 0.5)), *DATUM)
    assert abs(out["obstacle_centers"][0] - 10.0) < 0.01
    assert abs(out["obstacle_centers"][1]) < 0.01
    assert out["obstacle_radii"] == [0.5]


def test_keepout_square_becomes_circles_covering_it():
    out = site_to_sim(doc(square("keepout", "k", 3.0, 4.0, 2.0)), *DATUM)
    xs, ys, rs = out["obstacle_centers"][0::2], out["obstacle_centers"][1::2], out["obstacle_radii"]
    assert len(rs) >= 16 and set(rs) == {0.3}
    for i in range(6):
        for j in range(6):
            gx, gy = 3.0 + i * 0.4, 4.0 + j * 0.4
            assert any(math.hypot(gx - x, gy - y) <= r + 0.01 for x, y, r in zip(xs, ys, rs))


def test_args_format(tmp_path, capsys):
    out = site_to_sim(doc(circle("t", 3.0, 0.0)), *DATUM)
    line = to_args(out)
    assert line.startswith('-p "obstacle_centers:=[3.0')
    assert '-p "obstacle_radii:=[0.5]"' in line
    assert to_args(site_to_sim(doc(), *DATUM)) == ""          # never an empty array
    assert "obstacle_centers: [" in to_yaml(out)
    site = tmp_path / "s.geojson"
    site.write_text(json.dumps(doc(circle("t", 3.0, 0.0))))
    assert main([str(site), "--datum", "41.0,29.0"]) == 0
    assert capsys.readouterr().out.startswith('-p "obstacle_centers:=[')


def test_order_vector_site():
    vectors = Path(__file__).resolve().parents[2] / "robot_fleet_agent/protocol/v1/vectors/valid/order.json"
    site = json.loads(vectors.read_text())["site"]
    lon, lat = site["features"][0]["geometry"]["coordinates"][0][0]
    out = site_to_sim(site, lat, lon)
    assert len(out["obstacle_radii"]) >= 7                    # 6 trees + the keepout's circles
    assert out["obstacle_radii"][:6] == [0.5] * 6
