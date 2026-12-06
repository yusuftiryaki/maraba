"""Following an approved route: projection, slicing, chunks, the off_route
watch. ROS-free, hand-computed numbers."""

import math

import pytest

from robot_missions import route_follow as rf

# An L: 30 m east, then 20 m north.
L = [(0.0, 0.0), (30.0, 0.0), (30.0, 20.0)]


def test_length_and_point_at():
    assert rf.length(L) == pytest.approx(50.0)
    assert rf.point_at(L, 10.0) == pytest.approx((10.0, 0.0))
    assert rf.point_at(L, 40.0) == pytest.approx((30.0, 10.0))
    assert rf.point_at(L, -5.0) == pytest.approx((0.0, 0.0))
    assert rf.point_at(L, 99.0) == pytest.approx((30.0, 20.0))


@pytest.mark.parametrize("point,s,offset", [
    ((10.0, 2.0), 10.0, 2.0),       # beside the first leg, left
    ((10.0, -3.5), 10.0, 3.5),      # right
    ((33.0, 15.0), 45.0, 3.0),      # beside the second leg
    ((-4.0, 3.0), 0.0, 5.0),        # before the start: the start
    ((30.0, 25.0), 50.0, 5.0),      # past the end: the end
])
def test_cross_track_offset(point, s, offset):
    p = rf.project(point, L)
    assert p.s == pytest.approx(s)
    assert p.offset == pytest.approx(offset)


def test_projection_window_keeps_a_route_off_its_other_leg():
    # A hairpin: out 20 m east, back 2 m north of it. A robot on the way out
    # must not snap to the way back.
    hairpin = [(0.0, 0.0), (20.0, 0.0), (20.0, 2.0), (0.0, 2.0)]
    near_return = (10.0, 1.6)
    assert rf.project(near_return, hairpin).s == pytest.approx(22.0 + 10.0)
    assert rf.project(near_return, hairpin, 0.0, 20.0).s == pytest.approx(10.0)


def test_slice_forwards_and_backwards():
    assert rf.slice_between(L, 10.0, 40.0) == pytest.approx(
        [(10.0, 0.0), (30.0, 0.0), (30.0, 10.0)])
    back = rf.slice_between(L, 40.0, 10.0)
    assert back == pytest.approx([(30.0, 10.0), (30.0, 0.0), (10.0, 0.0)])
    assert rf.length(back) == pytest.approx(30.0)
    # A slice that starts and ends on one point is still a (degenerate) line.
    assert len(rf.slice_between(L, 5.0, 5.0)) == 2


def test_densify_keeps_every_step_short():
    dense = rf.densify(L, 0.5)
    steps = [math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(dense, dense[1:])]
    assert max(steps) <= 0.5 + 1e-9
    assert dense[0] == (0.0, 0.0) and dense[-1] == pytest.approx((30.0, 20.0))
    assert rf.length(dense) == pytest.approx(50.0)


def test_chunks_end_at_the_target_both_ways():
    assert rf.chunks(0.0, 60.0, 25.0) == pytest.approx([20.0, 40.0, 60.0])
    assert rf.chunks(50.0, 0.0, 25.0) == pytest.approx([25.0, 0.0])
    assert rf.chunks(7.0, 7.0) == [7.0]


def test_staging_is_in_front_of_the_station():
    # Station at (30, 20) facing north (yaw pi/2): staging 1.5 m south of it.
    assert rf.staging_point((30.0, 20.0), math.pi / 2, 1.5) == pytest.approx((30.0, 18.5))


def test_dock_stretch_joins_on_the_route_or_starts_at_its_start():
    staging = rf.staging_point((30.0, 20.0), math.pi / 2, 1.5)
    # On the route (2 m beside it): join at its nearest point, stop at staging.
    approach, s0, s1 = rf.dock_stretch(L, (12.0, 2.0), staging)
    assert approach is None
    assert (s0, s1) == pytest.approx((12.0, 48.5))
    # Near but over the off-route limit (CI, PR #64: 3.8 m from the start
    # with a 3 m limit, SAFE_STOP at once): drive to the nearest point first.
    approach, s0, s1 = rf.dock_stretch(L, (-3.0, 2.5), staging, on_route=1.5)
    assert approach == pytest.approx((0.0, 0.0)) and s0 == pytest.approx(0.0)
    approach, s0, s1 = rf.dock_stretch(L, (20.0, 5.0), staging, on_route=1.5)
    assert approach == pytest.approx((20.0, 0.0)) and s0 == pytest.approx(20.0)
    # Far from it but inside the parcel (40 m away): drive to the start first.
    parcel = [[(-50.0, -10.0), (-30.0, -10.0), (-30.0, 10.0), (-50.0, 10.0)]]
    approach, s0, s1 = rf.dock_stretch(L, (-40.0, 0.0), staging, areas=[parcel])
    assert approach == (0.0, 0.0) and s0 == 0.0 and s1 == pytest.approx(48.5)
    # Far from it and outside the parcel, or position unknown: refused.
    with pytest.raises(rf.RouteError, match="far_from_route"):
        rf.dock_stretch(L, (-40.0, 30.0), staging, areas=[parcel])
    with pytest.raises(rf.RouteError, match="far_from_route"):
        rf.dock_stretch(L, None, staging, areas=[parcel])


def test_inside_respects_holes():
    square = [[(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)],
              [(4.0, 4.0), (6.0, 4.0), (6.0, 6.0), (4.0, 6.0)]]
    assert rf.inside((1.0, 1.0), [square])
    assert not rf.inside((5.0, 5.0), [square])
    assert not rf.inside((11.0, 5.0), [square])
    assert not rf.inside((1.0, 1.0), [])


def test_leave_stretch_goes_back_to_the_start():
    staging = rf.staging_point((30.0, 20.0), math.pi / 2, 1.5)
    assert rf.leave_stretch(L, (30.2, 18.4), staging) == pytest.approx((48.4, 0.0))
    assert rf.leave_stretch(L, None, staging) == pytest.approx((48.5, 0.0))


def test_offset_watch_holds_before_it_stops():
    watch = rf.OffsetWatch(3.0, hold_s=2.0)
    assert not watch.update(2.9, 0.0)
    assert not watch.update(3.5, 1.0)        # one wild sample
    assert not watch.update(1.0, 1.5)        # back on the line: the clock resets
    assert not watch.update(3.2, 2.0)
    assert not watch.update(4.0, 3.9)
    assert watch.update(4.0, 4.0)            # over for 2 s: off_route
    assert watch.worst == pytest.approx(4.0)
    with pytest.raises(ValueError):
        rf.OffsetWatch(0.0)


def test_a_whole_route_drive_is_bounded():
    # 676 m (the vector's entry -> A route) at 0.1 m/s + 2 min: under 2 h.
    assert rf.drive_budget(676.0) == pytest.approx(6880.0)
    assert rf.drive_budget(0.0) == pytest.approx(rf.BUDGET_MARGIN_S)
    assert rf.drive_budget(-5.0) == pytest.approx(rf.BUDGET_MARGIN_S)
