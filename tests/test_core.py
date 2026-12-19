"""Quick offline checks (no camera, no robot): python -m pytest -q"""
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from sokoban import config, plan
from sokoban.field import Field

CFG = config.load()
F = Field(CFG.field)
PC = CFG.petoi
MARGIN = CFG.cups.radius + PC.half_width_mm + PC.clearance_mm
RECT = F.rect(MARGIN)


def test_nodes_match_the_printed_map():
    assert len(F.nodes()) == 20
    assert F.xy((0, 0)) == (9.3, 24.4)
    assert math.isclose(F.xy((4, 3))[0], 9.3 + 3 * 92.8) and math.isclose(F.xy((4, 3))[1], 24.4 + 4 * 92.8)
    assert math.isclose(297 - F.xy((4, 3))[0], 9.3)          # the map is symmetric


def test_fourteen_border_nodes_are_reachable():
    assert sum(F.reachable(rc) for rc in F.nodes()) == 14
    assert not F.reachable((2, 1)) and F.reachable((2, 0)) and F.reachable((0, 3))
    assert len(F.normals((0, 0))) == 2 and len(F.normals((0, 1))) == 1


def test_standing_spots_are_outside_the_paper():
    for rc in F.nodes():
        for n in F.normals(rc):
            x, y = F.spot(rc, n, PC.pick_reach_mm)
            assert not (0 <= x <= F.w and 0 <= y <= F.h), rc


def test_route_goes_around_the_paper_not_over_it():
    start, goal = (-300.0, 200.0), (F.w + 300.0, 200.0)
    path = plan.route(start, goal, [], RECT)
    assert path and path[-1] == goal and len(path) >= 3
    pts = [start] + path
    assert all(not plan.seg_hits_rect(a, b, RECT) for a, b in zip(pts, pts[1:]))


def test_route_keeps_exact_clearance_to_a_stray_cup():
    cup = (-600.0, 200.0, 15 + PC.half_width_mm + PC.clearance_mm)
    start, goal = (-600.0, 20.0), (-600.0, 380.0)
    path = plan.route(start, goal, [cup], RECT)
    assert path and len(path) >= 2
    pts = [start] + path
    assert all(not plan.seg_hits_circle(a, b, cup) for a, b in zip(pts, pts[1:]))
    assert plan.length(start, path) < 600      # a detour, not a long way round


def test_start_inside_the_keep_out_zone_walks_out_first():
    path = plan.route((-50.0, 200.0), (-400.0, 200.0), [], RECT)
    assert path and path[0][0] < RECT[0]


def test_goal_inside_the_paper_has_no_route():
    assert plan.route((-300.0, 200.0), (100.0, 200.0), [], RECT) is None


def test_pre_spot_of_every_border_node_is_reachable_from_the_parking_side():
    for rc in F.nodes():
        for n in F.normals(rc):
            pre = F.spot(rc, n, PC.pick_reach_mm, PC.slow_zone_mm)
            assert plan.route((F.w / 2, -400.0), pre, [], RECT) is not None, rc


def test_calibration_points_are_the_four_outer_crossings():
    pts = F.calib_points()
    assert pts[0] == F.xy((0, 0)) and pts[1] == F.xy((0, 3)) and pts[2] == F.xy((4, 3)) and pts[3] == F.xy((4, 0))


def test_floor_bounds_force_the_route_around_the_open_side():
    start, goal = (150.0, -300.0), (150.0, 800.0)            # one on each side of the paper
    free = plan.route(start, goal, [], RECT)
    walled = plan.route(start, goal, [], RECT, bounds=(-1000, -1000, 270, 1000))
    assert walled and all(p[0] <= 270 for p in walled) and any(p[0] < 0 for p in walled)
    assert free and any(p[0] > 270 for p in free) or free     # without the wall the other side is allowed


def _petoi_with_cups(nodes):
    from sokoban.mover import Petoi
    from sokoban.robot import NullRobot
    scene = type("S", (), {"calib": type("C", (), {"mirrored": False})(), "other_robots": lambda self, a: []})()
    p = Petoi(CFG, F, scene, NullRobot())
    p._cups = lambda: [(*F.xy(rc), 0, 0) for rc in nodes]
    return p


def test_route_may_cross_the_paper_and_keeps_the_exact_clearances():
    p = _petoi_with_cups([(1, 0), (2, 0), (1, 1), (4, 1)])
    pose = (-250.0, 0.0, 0.0)
    path, goal, n = p._route_to_node((4, 1), PC.pick_reach_mm, False, pose)
    pts = [pose[:2]] + list(path)
    assert any(0 < x < F.w and 0 < y < F.h for x, y in pts[1:]) or plan.length(pose[:2], path) < 450
    for c in p._circles(False, pose, exclude=F.xy((4, 1))):
        assert all(not plan.seg_hits_circle(a, b, c[:3]) for a, b in zip(pts, pts[1:]))      # walking past
        assert all(math.dist(q, c[:2]) >= plan.turn_r(c) - 1e-6 for q in path)            # turning


def test_standing_spot_is_not_chosen_where_the_claw_would_reach_over_another_cup():
    p = _petoi_with_cups([(0, 1), (0, 2)])
    node = F.xy((0, 1))
    circles = p._circles(False, (-400.0, 0.0, 0.0), exclude=node)
    along_row = (1.0, 0.0)                     # standing on (0, 2)'s side: the claw would pass over (0, 2)
    assert not p._approach_ok(node, along_row, PC.pick_reach_mm, circles)
    assert p._approach_ok(node, (0.0, -1.0), PC.pick_reach_mm, circles)       # straight from outside is free


def test_footprint_guard_refuses_a_turn_that_sweeps_the_claw_over_a_cup():
    p = _petoi_with_cups([(1, 1)])
    cup = F.xy((1, 1))
    pose = (cup[0] - 150.0, cup[1] - 60.0, 0.0)          # cup in front and a bit to the left of the claw
    assert p._hits(pose, "spin_left", False)                # turning left swings the claw into it
    assert p._hits(pose, "forward", False)
    assert not p._hits((cup[0] - 400.0, cup[1], 0.0), "forward", False)
    p._target = cup                                          # the cup being picked is not an obstacle
    assert not p._hits((cup[0] - 182.0, cup[1], 0.0), "forward", False)
