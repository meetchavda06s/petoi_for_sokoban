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
