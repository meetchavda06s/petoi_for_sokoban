import math

from sokoban import config
from sokoban.planner import Grid, Obstacle, choose_standoff, dist_to_path


def _grid():
    return Grid(config.load())


def test_astar_goes_around_obstacle():
    g = _grid()
    ob = Obstacle("circle", (750, 500), 70, name="pocketbot")
    g.build([ob], 130)
    path = g.astar((300, 500), (1200, 500))
    assert path is not None and len(path) >= 3
    R = 70 + 130 + g.cfg.planner.margin
    for k in range(len(path) - 1):  # every segment keeps clearance
        assert dist_to_path((750, 500), path[k:k + 2]) >= R - g.res * 1.5


def test_no_path_when_blocked():
    g = _grid()
    wall = Obstacle("capsule", (750, -200), 60, (750, 1200), "wall")
    g.build([wall], 130)
    assert g.astar((300, 500), (1200, 500)) is None


def test_standoff_faces_object_and_is_free():
    g = _grid()
    cyl = (900, 600)
    g.build([Obstacle("circle", cyl, 30, name="cylinder")], 130)
    res = choose_standoff(g, (300, 300), cyl, 150, 120, 12)
    assert res is not None
    path, stand, pre = res
    assert abs(math.dist(stand[:2], cyl) - 150) < 1
    heading_to_obj = math.atan2(cyl[1] - stand[1], cyl[0] - stand[0])
    assert abs(math.remainder(heading_to_obj - stand[2], 2 * math.pi)) < 1e-6
    assert g.free(pre[:2])


def test_start_inside_obstacle_escapes():
    g = _grid()
    g.build([Obstacle("circle", (500, 500), 70, name="pocketbot")], 130)
    path = g.astar((560, 500), (1200, 700))
    assert path is not None


def test_path_that_starts_inside_an_obstacle_zone_is_not_blocked_by_its_start():
    # The planner lets the robot leave an obstacle zone by the nearest free cell; the blocked check must agree,
    # otherwise every new plan is "blocked" at once and the robot replans every 0.5 s (run 2: 34 times).
    g = _grid()
    g.build([Obstacle("circle", (750, 500), 30, name="cup")], 130)
    start, goal = (800, 500), (1300, 500)            # start 50 mm from the cup: inside its zone
    assert not g.free(start)
    path = g.astar(start, goal)
    assert path is not None
    assert not g.path_blocked(path)


def test_new_obstacle_on_the_remaining_path_is_still_detected():
    g = _grid()
    g.build([], 130)
    path = g.astar((300, 500), (1200, 500))
    g.build([Obstacle("circle", (750, 500), 30, name="cup")], 130)
    assert g.path_blocked(path)
    # ... also when the robot itself already stands in the zone of another obstacle
    g.build([Obstacle("circle", (330, 500), 30, name="cup"), Obstacle("circle", (750, 500), 30, name="cup")], 130)
    assert g.path_blocked(path)
