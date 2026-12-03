"""coverage_truth.measure: the mission tests' ground-truth coverage. ROS-free."""

from shapely.geometry import Point, Polygon

from robot_sim.coverage_truth import measure

LAWN = [(2.0, -1.5), (6.0, -1.5), (6.0, 1.5), (2.0, 1.5)]
CUT_WIDTH = 0.5


def old_measure(track, step=0.05, exclude=()):
    """The function as it was in test_mission_coverage.py, verbatim."""
    import math
    cut = [(x, y) for x, y, c in track if c]
    xs = [LAWN[0][0] + step / 2 + i * step
          for i in range(int((LAWN[1][0] - LAWN[0][0]) / step))]
    ys = [LAWN[0][1] + step / 2 + j * step
          for j in range(int((LAWN[2][1] - LAWN[0][1]) / step))]
    reach = CUT_WIDTH / 2
    covered = total = 0
    for x in xs:
        near = [(px, py) for px, py in cut if abs(px - x) <= reach]
        for y in ys:
            if any((x - ex) ** 2 + (y - ey) ** 2 <= er * er for ex, ey, er in exclude):
                continue
            total += 1
            if any((px - x) ** 2 + (py - y) ** 2 <= reach * reach for px, py in near):
                covered += 1
    x0, y0 = LAWN[0]
    x1, y1 = LAWN[2]
    overrun = max((math.hypot(max(x0 - x, 0.0, x - x1), max(y0 - y, 0.0, y - y1))
                   for x, y in cut), default=0.0)
    return covered / max(total, 1), overrun


def sweep(y_from=-1.5, y_to=1.5, x_from=1.9, x_to=6.2, rows=6, skip_row=None):
    track = []
    for r in range(rows):
        if r == skip_row:
            continue
        y = y_from + 0.25 + r * 0.5
        n = int((x_to - x_from) / 0.05)
        track += [(x_from + i * 0.05, y, True) for i in range(n)]
    track.append((0.0, 0.0, False))
    return track


def test_measure_matches_old_values():
    lawn = Polygon(LAWN)
    for track, exclude in [(sweep(), ()), (sweep(skip_row=2), ()), (sweep(rows=3), ()),
                           (sweep(), [(4.0, 0.0, 0.6)]), ([], ())]:
        new = measure(track, lawn, CUT_WIDTH, exclude=exclude)
        old = old_measure(track, exclude=exclude)
        assert new == (old[0], old[1]) or (abs(new[0] - old[0]) < 1e-9
                                           and abs(new[1] - old[1]) < 1e-9)
    coverage, overrun = measure(sweep(), lawn, CUT_WIDTH)
    assert coverage > 0.99 and abs(overrun - 0.15) < 1e-6      # the last sample is at x = 6.15


def test_measure_excludes_trees():
    lawn = Polygon(LAWN)
    track = sweep(skip_row=2)                       # a stripe y in [-0.5, 0] is left uncut
    full, _ = measure(track, lawn, CUT_WIDTH)
    tree = Point(4.0, -0.25).buffer(0.5)
    with_tree, _ = measure(track, lawn, CUT_WIDTH, exclude=[tree])
    assert with_tree > full                          # the uncut tree disc no longer counts
    circle, _ = measure(track, lawn, CUT_WIDTH, exclude=[(4.0, -0.25, 0.5)])
    assert abs(circle - with_tree) < 0.01
