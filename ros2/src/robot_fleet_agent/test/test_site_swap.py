"""SiteSwap: backup, atomic install, idempotent restore. ROS-free."""

import json
import os
import sys

import pytest

from robot_fleet_agent.site_swap import SiteSwap

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "robot_missions"))
from robot_missions.site import SiteError  # noqa: E402


def document(name="a"):
    return {
        "type": "FeatureCollection",
        "features": [{
            "type": "Feature",
            "properties": {"kind": "area", "name": name},
            "geometry": {"type": "Polygon", "coordinates": [[
                [37.0, 37.0], [37.001, 37.0], [37.001, 37.001], [37.0, 37.001], [37.0, 37.0]]]},
        }],
    }


def make(tmp_path):
    site = tmp_path / "site" / "site.geojson"
    return site, SiteSwap(str(site), str(tmp_path / "state"))


def test_install_backs_up_and_restore_puts_back(tmp_path):
    site, swap = make(tmp_path)
    site.parent.mkdir()
    site.write_text("original")
    swap.install("o-1", document())
    assert swap.active_order() == "o-1"
    assert json.loads(site.read_text())["features"][0]["properties"]["name"] == "a"
    swap.restore()
    assert site.read_text() == "original"
    assert swap.active_order() is None


def test_install_without_existing_file_restore_removes(tmp_path):
    site, swap = make(tmp_path)
    swap.install("o-1", document())
    assert site.exists()
    swap.restore()
    assert not site.exists()
    assert swap.active_order() is None


def test_invalid_document_leaves_file_untouched(tmp_path):
    site, swap = make(tmp_path)
    site.parent.mkdir()
    site.write_text("original")
    with pytest.raises(SiteError):
        swap.install("o-1", {"type": "nonsense"})
    assert site.read_text() == "original"
    assert swap.active_order() is None


def test_restore_after_crash_uses_marker(tmp_path):
    site, swap = make(tmp_path)
    site.parent.mkdir()
    site.write_text("original")
    swap.install("o-1", document())
    fresh = SiteSwap(str(site), str(tmp_path / "state"))
    assert fresh.active_order() == "o-1"
    fresh.restore()
    assert site.read_text() == "original"
    assert fresh.active_order() is None


def test_restore_without_marker_is_noop(tmp_path):
    site, swap = make(tmp_path)
    site.parent.mkdir()
    site.write_text("current")
    swap.restore()
    assert site.read_text() == "current"


def test_restore_is_idempotent(tmp_path):
    site, swap = make(tmp_path)
    site.parent.mkdir()
    site.write_text("original")
    swap.install("o-1", document())
    swap.restore()
    swap.restore()
    assert site.read_text() == "original"
    # The backup is kept, not consumed.
    assert os.path.exists(os.path.join(str(tmp_path / "state"), "site.before.geojson"))


def test_restore_after_crash_between_copy_and_marker_clear(tmp_path, monkeypatch):
    from robot_fleet_agent import site_swap

    site, swap = make(tmp_path)
    site.parent.mkdir()
    site.write_text("original")
    swap.install("o-1", document())
    assert site.read_text() != "original"
    real_remove = site_swap._remove
    calls = []

    def flaky(path):
        if path.endswith("active_order") and not calls:
            calls.append(path)
            raise OSError("crash")
        real_remove(path)

    monkeypatch.setattr(site_swap, "_remove", flaky)
    with pytest.raises(OSError):
        swap.restore()
    assert site.read_text() == "original"
    assert swap.active_order() == "o-1"
    swap.restore()
    assert swap.active_order() is None
    assert site.read_text() == "original"


def test_second_install_without_restore_keeps_original(tmp_path):
    site, swap = make(tmp_path)
    site.parent.mkdir()
    site.write_text("original")
    swap.install("o-1", document("a"))
    swap.install("o-2", document("b"))
    assert swap.active_order() == "o-2"
    swap.restore()
    assert site.read_text() == "original"


def test_second_install_without_restore_and_no_original(tmp_path):
    site, swap = make(tmp_path)
    swap.install("o-1", document("a"))
    swap.install("o-2", document("b"))
    swap.restore()
    assert not site.exists()


def test_reinstall_overwrites_backup(tmp_path):
    site, swap = make(tmp_path)
    site.parent.mkdir()
    site.write_text("original")
    swap.install("o-1", document("a"))
    swap.restore()
    swap.install("o-2", document("b"))
    swap.restore()
    assert site.read_text() == "original"
