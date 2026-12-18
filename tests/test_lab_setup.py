"""Lab set-up without printed markers: clicked field, colour cylinders, other marker family."""
import cv2
import numpy as np

from sokoban import config as C
from sokoban.colour import ColourObjects, find_blobs
from sokoban.planner import Grid
from sokoban.vision import Calibration, MarkerDetector, default_intrinsics
from sokoban.world import World

W, H = 1280, 720
SCALE = 0.5   # px per mm, camera straight down
ORIGIN = np.array([400.0, 600.0])  # image px of field corner 0; image y grows "down" = arena -y


def to_px(x, y):
    return ORIGIN + np.array([x * SCALE, -y * SCALE])


def lab_cfg():
    cfg = C.load()
    cfg.field["calibration"] = "click"
    cfg.field["corners"] = {0: [0, 0], 1: [400, 0], 2: [400, 280], 3: [0, 280]}
    cfg.field["camera_height"] = 2500
    cfg.objects["detect"] = "colour"
    return C.apply_lab_setup(cfg)


def clicked_calibration(cfg):
    K, dist = default_intrinsics(W, H, 70)
    px = {k: tuple(to_px(*cfg.markers.corners[k])) for k in range(4)}
    return Calibration.from_corners(px, cfg.markers.corners, K, dist, (W, H), overhead_height=2500)


def test_click_calibration_maps_floor_points():
    cfg = lab_cfg()
    cal = clicked_calibration(cfg)
    for xy in [(0, 0), (400, 280), (200, 140), (-200, 400)]:
        back = cal.to_floor([to_px(*xy)])[0]
        assert np.allclose(back, xy, atol=0.5)
    assert abs(cal.C[2]) == 2500


def test_colour_cylinders_pick_and_track():
    cfg = lab_cfg()
    cal = clicked_calibration(cfg)
    img = np.full((H, W, 3), (100, 96, 97), np.uint8)
    spots = {"a": (100, 93), "b": (300, 187), "c": (200, 93)}
    blue = (240, 186, 140)  # BGR of the lab cylinders
    for x, y in spots.values():
        cv2.circle(img, tuple(int(v) for v in to_px(x, y)), 8, blue, -1)
    assert len(find_blobs(img, cfg.objects)) == 3
    world = World(cfg)
    for mid in (cfg.markers.cylinder.id, cfg.markers.target.id):
        world.set_height(mid, 0)  # flat dots: no height correction
    objs = ColourObjects(cfg, None)
    objs.update(img, cal, world)
    assert objs.pick("cylinder", to_px(*spots["a"]), cal, world)
    assert objs.pick("target", to_px(*spots["b"]), cal, world)
    assert not objs.pick("target", (5, 5), cal, world)  # nothing there
    obs = objs.update(img, cal, world)
    cyl, tgt = obs[cfg.markers.cylinder.id], obs[cfg.markers.target.id]
    assert np.allclose(cyl[:2], spots["a"], atol=3)
    assert np.allclose(tgt[:2], spots["b"], atol=3)
    assert len(objs.others()) == 1


def test_stacked_cylinder_hides_target():
    cfg = lab_cfg()
    cal = clicked_calibration(cfg)
    world = World(cfg)
    for mid in (cfg.markers.cylinder.id, cfg.markers.target.id):
        world.set_height(mid, 0)
    objs = ColourObjects(cfg, None)
    objs.pos = {"cylinder": (290.0, 180.0), "target": (300.0, 187.0)}  # cylinder carried next to target
    img = np.full((H, W, 3), (100, 96, 97), np.uint8)
    cv2.circle(img, tuple(int(v) for v in to_px(300, 187)), 9, (240, 186, 140), -1)  # one blob: stacked
    obs = objs.update(img, cal, world)
    assert cfg.markers.cylinder.id in obs and cfg.markers.target.id not in obs


def test_second_marker_family():
    canvas = np.full((400, 600), 255, np.uint8)
    a = cv2.aruco
    canvas[50:170, 50:170] = a.generateImageMarker(a.getPredefinedDictionary(a.DICT_4X4_50), 10, 120)
    canvas[50:170, 300:420] = a.generateImageMarker(a.getPredefinedDictionary(a.DICT_ARUCO_ORIGINAL), 50, 120)
    ids = sorted(d.id for d in MarkerDetector("DICT_4X4_50", None, {"DICT_ARUCO_ORIGINAL": [50]}).detect(canvas))
    assert ids == [10, 50]
    roi_ids = [d.id for d in MarkerDetector("DICT_4X4_50", [0, 0, 250, 400], {"DICT_ARUCO_ORIGINAL": [50]}).detect(canvas)]
    assert roi_ids == [10]


def test_grid_uses_work_margin_and_blocks_unseen_floor():
    cfg = lab_cfg()
    cal = clicked_calibration(cfg)
    g = Grid(cfg)
    m = cfg.field.work_margin
    assert g.xmin == -m and g.xmax == 400 + m
    g.set_visible(cal, (W, H), [0, 0, W, int(to_px(0, -100)[1])], 0.0)  # image cut 100 mm below the field
    g.build([], 50)
    assert g.blocked[g.cell((200, -250))]       # floor the camera cannot see
    assert not g.blocked[g.cell((200, 450))]    # free floor beside the field


def test_robot_never_walks_out_of_the_camera_view():
    import math
    from sokoban.logger import RunLogger
    from sokoban.petoi import NullPetoi
    from sokoban.task import Task
    cfg = lab_cfg()
    cal = clicked_calibration(cfg)
    g = Grid(cfg)
    g.set_visible(cal, (W, H), [0, 0, W, int(to_px(0, -100)[1])], 0.0, margin_mm=80)
    world = World(cfg)
    log = RunLogger(cfg, "test", enabled=False)
    task = Task(cfg, world, g, NullPetoi(cfg, log), log)
    world.update({cfg.markers.petoi.id: (200, 20, -math.pi / 2, 30)}, 0.0)   # 2 cm inside, facing the cut edge
    p = world.get(cfg.markers.petoi.id)
    assert task.would_leave_view(p, "forward")          # walking on leaves the picture
    assert not task.would_leave_view(p, "backward")     # walking away from the edge is fine
    assert not task.drive("forward", 0.0) and task.view_block


def test_blocked_turn_near_a_cylinder_backs_off_for_room():
    import math
    from sokoban.logger import RunLogger
    from sokoban.petoi import NullPetoi
    from sokoban.task import Task
    cfg = lab_cfg()
    world = World(cfg)
    log = RunLogger(cfg, "test", enabled=False)
    log.set_time(0.0)
    task = Task(cfg, world, Grid(cfg), NullPetoi(cfg, log), log)
    task.state = "ALIGN"
    # Petoi 120 mm from the cylinder, facing it: turning would sweep the claw into it
    world.update({cfg.markers.petoi.id: (100, 140, 0.0, 30), cfg.markers.cylinder.id: (220, 140, 0.0, 20)}, 0.0)
    p = world.get(cfg.markers.petoi.id)
    assert task._cylinder_danger(p, "turn_left") is not None
    assert task._make_room(0.0, p, "turn_left")
    assert task.pulse is not None and task.pulse[0] == "backward"
    # far from every cylinder nothing is blocked
    world.update({cfg.markers.petoi.id: (100, 140, math.pi, 30), cfg.markers.cylinder.id: (900, 900, 0.0, 20)}, 1.0)
    task.pulse = None
    assert not task._make_room(1.0, world.get(cfg.markers.petoi.id), "turn_left")


def test_cylinder_next_to_the_robot_does_not_hop_to_another_cylinder():
    cfg = lab_cfg()
    cal = clicked_calibration(cfg)
    world = World(cfg)
    for mid in (cfg.markers.cylinder.id, cfg.markers.target.id):
        world.set_height(mid, 0)
    world.update({cfg.markers.petoi.id: (100, 140, 0.0, 30)}, 0.0)      # robot 100 mm away
    objs = ColourObjects(cfg, None)
    objs.pos = {"cylinder": (200.0, 140.0)}
    blue = (240, 186, 140)
    other = np.full((H, W, 3), (100, 96, 97), np.uint8)
    cv2.circle(other, tuple(int(v) for v in to_px(250, 140)), 8, blue, -1)  # another cylinder 50 mm away
    assert cfg.markers.cylinder.id not in objs.update(other, cal, world)
    assert objs.pos["cylinder"] == (200.0, 140.0)                          # kept, not hopped
    same = np.full((H, W, 3), (100, 96, 97), np.uint8)
    cv2.circle(same, tuple(int(v) for v in to_px(208, 140)), 8, blue, -1)   # the same cylinder, 8 mm off
    assert cfg.markers.cylinder.id in objs.update(same, cal, world)


def test_boxed_in_from_behind_steps_forward_for_room():
    from sokoban.logger import RunLogger
    from sokoban.petoi import NullPetoi
    from sokoban.task import Task
    cfg = lab_cfg()
    world = World(cfg)
    log = RunLogger(cfg, "test", enabled=False)
    log.set_time(0.0)
    task = Task(cfg, world, Grid(cfg), NullPetoi(cfg, log), log)
    task.state = "APPROACH"
    # robot faces +x; another group's cylinder 150 mm behind it (blocks turning and backing off)
    world.update({cfg.markers.petoi.id: (100, 140, 0.0, 30)}, 0.0)
    world.other_obstacles = [(-50, 140, 15)]
    p = world.get(cfg.markers.petoi.id)
    assert task._cylinder_danger(p, "turn_left") is not None
    assert task._cylinder_danger(p, "backward") is not None
    assert task._make_room(0.0, p, "turn_left")
    assert task.pulse is not None and task.pulse[0] == "slow_forward"


def test_lost_cylinder_is_chosen_again_by_number_and_the_task_carries_on():
    import time
    from sokoban.app import App, task_keys_step
    from sokoban.colour import Blob
    from sokoban.logger import RunLogger
    from sokoban.petoi import NullPetoi
    from sokoban.task import Task
    cfg = lab_cfg()
    log = RunLogger(cfg, "test", enabled=False)
    log.set_time(0.0)
    app = App.__new__(App)
    app.cfg, app.step, app.log, app.warn = cfg, True, log, None
    app.world = World(cfg)
    app.objects = ColourObjects(cfg, None)
    app.task = Task(cfg, app.world, Grid(cfg), NullPetoi(cfg, log), log)
    app.task.step, app.task.state = True, "APPROACH"
    app.objects.pos = {"cylinder": (200.0, 140.0)}
    app.objects.seen_t = {"cylinder": time.monotonic() - 5.0}       # unseen for 5 s (pushed away)
    app.objects.blobs = [(Blob((500, 300), 200, np.array([[500, 300]])), (290.0, 60.0)),    # where it is now
                         (Blob((700, 300), 200, np.array([[700, 300]])), (380.0, 60.0))]
    assert app._cylinder_lost() and app._choosing() == "cylinder"
    assert task_keys_step(app, ord("1"), 1.0)
    assert app.objects.pos["cylinder"] == (290.0, 60.0)
    assert app.task.state == "APPROACH"                              # not restarted
    assert app.task.need_replan == "cylinder chosen again"
    assert not app._cylinder_lost()                                  # seen again from now on


def test_split_pickup_cylinder_is_not_an_obstacle_and_follows_the_claw():
    cfg = lab_cfg()
    cal = clicked_calibration(cfg)
    world = World(cfg)
    for mid in (cfg.markers.cylinder.id, cfg.markers.target.id):
        world.set_height(mid, 0)
    world.update({cfg.markers.petoi.id: (100, 140, 0.0, 30)}, 0.0)
    objs = ColourObjects(cfg, None)
    objs.pos = {"cylinder": (200.0, 140.0)}
    objs.gripping = True
    objs.ignore_fragments = True                             # the pick / carry phase
    img = np.full((H, W, 3), (100, 96, 97), np.uint8)
    blue = (240, 186, 140)
    for x in (225, 255, 330):                                # lifted part, split part, a real neighbour
        cv2.circle(img, tuple(int(v) for v in to_px(x, 140)), 7, blue, -1)
    obs = objs.update(img, cal, world)
    assert cfg.markers.cylinder.id in obs                    # followed 25 mm while gripping
    others = objs.others()
    assert all(abs(o[0] - 255) > 5 for o in others)          # split part ignored
    assert any(abs(o[0] - 330) < 5 for o in others)          # real neighbour still an obstacle


def test_wrong_corner_click_order_is_rejected():
    from sokoban.app import App
    app = App.__new__(App)
    app.cfg = lab_cfg()                                    # field 400 x 280 mm
    # run38-41 clicks (ceiling camera): 0 BL, 1 TL (wrong), 2 TR, 3 BR
    app.clicks = [(855, 575), (850, 422), (1055, 423), (1060, 573)]
    assert "Wrong corner order" in app._corner_order_problem()
    # the same corners in the right order, and the rotated iPhone view
    app.clicks = [(855, 575), (1060, 573), (1055, 423), (850, 422)]
    assert app._corner_order_problem() is None
    app.clicks = [(780, 477), (337, 478), (330, 160), (787, 153)]
    assert app._corner_order_problem() is None
