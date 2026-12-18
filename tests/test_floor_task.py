import math
from types import SimpleNamespace

import pytest

from sokoban import config
from sokoban.app import App
from sokoban.logger import RunLogger
from sokoban.petoi import NullPetoi
from sokoban.planner import Grid
from sokoban.task import Task
from sokoban.world import World


@pytest.fixture
def task():
    cfg = config.load()
    log = RunLogger(cfg, "test", enabled=False)
    log.set_time(0)
    return Task(cfg, World(cfg), Grid(cfg), NullPetoi(cfg, log), log)


@pytest.mark.parametrize("error,steps", [(-22, 1), (25, 6)])
def test_final_pick_approach_retries_outside_tolerance(task, error, steps):
    task.cfg.petoi.grip_final_drive_enabled = True
    task.enter("GRIP", 0)
    task.sub, task.final_xy, task.final_steps = "final", (700, 500), steps
    x = 700 - task.cfg.petoi.grip_standoff - error
    task.world.update({task.ids["petoi"]: (x, 500, 0, 20),
                       task.ids["cylinder"]: (700, 500, 0, 20)}, 0.1)
    task.s_grip(0.1)
    assert task.state == "ALIGN"
    assert task.robot.last == task.cfg.commands.stop


def test_final_pick_aborts_when_cylinder_moves_or_is_stale(task):
    task.enter("GRIP", 0)
    task.sub, task.final_xy, task.final_steps = "final", (700, 500), 0
    task.world.update({task.ids["petoi"]: (540, 500, 0, 20),
                       task.ids["cylinder"]: (740, 500, 0, 20)}, 0.1)
    task.s_grip(0.1)
    assert task.state == "FAIL"
    assert "cylinder moved" in task.reason
    assert task.robot.last == task.cfg.commands.stop

    task.reset()
    task.enter("GRIP", 0)
    task.world.update({task.ids["petoi"]: (540, 500, 0, 20)}, 1.0)
    task.s_grip(1.0)
    assert task.state == "FAIL"
    assert "not recently visible" in task.reason


def test_final_pick_crawl_is_short_even_after_large_prior_gain(task):
    task.cfg.petoi["grip_final_mm"] = 25          # tests the final crawl, independent of the live config
    task.cfg.petoi.grip_final_drive_enabled = True
    task.enter("GRIP", 0)
    task.sub, task.final_xy, task.final_steps = "final", (700, 500), 0
    task.align_gain["fwd"] = 3.0
    task.world.update({task.ids["petoi"]: (700 - task.cfg.petoi.grip_standoff - 20, 500, 0, 20),
                       task.ids["cylinder"]: (700, 500, 0, 20)}, 0.1)
    task.s_grip(0.1)
    assert task.pulse is not None and task.pulse[0] == "slow_forward"
    assert task.pulse[1] - 0.1 <= task.cfg.petoi.grip_final_pulse_max_s + 1e-9


def test_live_final_pick_does_not_crawl_into_cylinder(task):
    task.cfg.petoi["grip_final_mm"] = 25          # tests the final crawl, independent of the live config
    task.cfg.petoi["grip_final_drive_enabled"] = False
    task.enter("GRIP", 0)
    task.sub, task.final_xy, task.final_steps = "final", (700, 500), 0
    task.world.update({task.ids["petoi"]: (700 - task.cfg.petoi.grip_standoff - 20, 500, 0, 20),
                       task.ids["cylinder"]: (700, 500, 0, 20)}, 0.1)
    task.s_grip(0.1)
    assert task.state == "FAIL"
    assert "Final pickup crawl disabled" in task.reason
    assert task.pulse is None
    assert task.robot.last == task.cfg.commands.stop


def test_frozen_frame_stops_motion_even_if_the_last_image_saw_petoi(task):
    app = App.__new__(App)
    app.sim, app.args, app.cfg, app.world = False, SimpleNamespace(replay=None), task.cfg, task.world
    app.last_capture = None
    assert app._frame_is_new(1.0, 1.0)
    task.world.update({task.ids["petoi"]: (500, 500, 0, 30)}, 1.0)
    assert not app._frame_is_new(1.0, 1.2)
    assert not app.world.camera_stale
    assert not app._frame_is_new(1.0, 1.6)
    task.t0 = 1.0
    task.enter("APPROACH", 1.0)
    task.robot.command("forward")
    task.tick(1.6)
    assert task.robot.last == task.cfg.commands.stop
    assert task.status == "Camera feed stale"
    assert app._frame_is_new(1.7, 1.7) and not app.world.camera_stale


def test_cylinder_blocks_gait_turn_and_floor_target(task):
    world = task.world
    world.update({task.ids["petoi"]: (500, 500, 0, 30)}, 1.0)
    world.other_obstacles = [(680, 500, 25)]
    assert not task.drive("forward", 1.0)
    assert not task.drive("turn_left", 1.0)
    assert task.drive("backward", 1.0)
    assert not task.set_target_spot((700, 500))
    assert task.set_target_spot((760, 500))


def test_floor_placement_never_starts_reverse_and_rejects_tipped_cylinder(task):
    assert task.set_target_spot((700, 500))
    task.cyl_floor_size = 26
    task.world.update({task.ids["cylinder"]: (700, 500, 0, 20)}, 1.0)
    task.world.cylinder_shape = (0.55, 50)
    task.enter("PLACE", 0)
    task.sub = "placing"
    task.s_place(task.cfg.commands.place_duration)
    assert task.state == "CHECK"
    assert task.robot.last != task.cfg.commands.backward
    ok, info = task._placement_checks()
    assert info["pos_ok"] and not info["upright"] and not ok
    task.world.cylinder_shape = (0.95, 54)  # two merged blobs can look round but too large
    assert not task._placement_checks()[0]
    task.world.cylinder_shape = (0.95, 26)
    assert task._placement_checks()[0]


def test_autonomous_start_requires_verified_hardware_backward(task):
    task.robot.backward_ready = False
    task.start(0.0)
    assert task.state == "IDLE"
    assert "Backward gait unverified" in task.status


def test_path_follower_turns_instead_of_cutting_a_cylinder_corner(task):
    task.enter("CARRY", 0)
    task.world.update({task.ids["petoi"]: (835.4, 352.4, math.radians(-36.7), 20)}, 0)
    task.world.attach_to(task.ids["cylinder"], task.ids["petoi"])
    task.world.other_obstacles = [(1050.2, 465.3, 30)]
    task.target_ref = (1250, 300)
    task.path = [(835.4, 352.4), (840, 340), (870, 290), (1026, 171)]
    task.follower.set_path(task.path)
    task.next_plan_t = 5
    task._follow(0.1, task.target_ref, "target_ref", "ALIGN_TARGET")
    assert task.robot.last == task.cfg.commands.turn_right


@pytest.mark.parametrize("cyl_moved,expect", [(85, "HOME"), (0, "ALIGN")])
def test_grip_check_uses_follow_and_distance(task, cyl_moved, expect):
    # robot backs off 118 mm along -x; a gripped cylinder follows (run35: 85 mm seen), a missed one stays
    task.base_xy = (0.0, 0.0)
    task.enter("GRIP", 0)
    task.sub, task.sub_t = "check_settle", -10.0
    task.grip_ref = ((500.0, 500.0), (670.0, 500.0))
    task.world.update({task.ids["petoi"]: (382.0, 500.0, 0.0, 20),
                       task.ids["cylinder"]: (670.0 - cyl_moved, 500.0, 0.0, 20)}, 0.1)
    task.s_grip(0.1)
    assert task.state == expect


@pytest.mark.parametrize("held,expected_from", [(95.0, "held"), (164.0, "held"), (40.0, "fixed"), (None, "fixed")])
def test_put_down_distance_follows_the_held_cylinder(task, held, expected_from):
    # runs 39/40: the cylinder hung 164 / 95 mm ahead of the marker; the fixed 139 mm left it 27 / 48 mm off
    task.held_dist = held
    expected = held if expected_from == "held" else task.cfg.petoi.place_standoff
    assert task._place_standoff() == expected


def test_put_down_distance_can_be_switched_back_to_fixed(task):
    task.held_dist = 164.0
    task.cfg.petoi["place_standoff_measured"] = False
    assert task._place_standoff() == task.cfg.petoi.place_standoff


def test_held_cylinder_on_target_does_not_trigger_a_realign(task):
    # robot exactly held_dist from the target, facing it: the pre-lowering check must accept it
    task.held_dist = 164.0
    task.target_ref = (700.0, 500.0)
    task.world.update({task.ids["petoi"]: (700.0 - 164.0, 500.0, 0.0, 20)}, 0.1)
    p = task.world.get(task.ids["petoi"])
    err = abs(math.dist((p.x, p.y), task.target_ref) - task._place_standoff())
    assert err <= task.cfg.petoi.grip_pos_tol


def test_grip_wait_distance_keeps_the_claw_off_the_cylinder():
    # contact started at ~165 mm marker->cylinder centre (claw tip ~150 mm + 15 mm radius); keep >= 5 mm clearance
    cfg = config.apply_lab_setup(config.load())   # lab cylinders (objects.cylinder), as on the real robot
    closest = cfg.petoi.grip_standoff - cfg.petoi.grip_pos_tol
    assert closest - cfg.markers.cylinder.radius >= 150 + 5


def _robot_at_174(task, cup=(0.0, 0.0)):
    """Robot facing +x, marker 174 mm from the chosen cup at (500, 500) (run 5 geometry)."""
    task.world.update({task.ids["petoi"]: (500.0 - 174.0, 500.0, 0.0, 20)}, 0.1)
    return task.world.get(task.ids["petoi"]), (500.0, 500.0)


def test_neighbour_beside_the_claw_line_does_not_stop_the_pick(task):
    p, cup = _robot_at_174(task)
    # run 5: a cup 84 mm beside the claw line was 174 mm from the marker and halted the pick
    assert task._manip_danger(p, [(500.0 - 20, 500.0 + 84, 15)], cup) is None


def test_cup_in_front_of_the_chosen_one_on_the_claw_line_is_a_danger(task):
    p, cup = _robot_at_174(task)
    msg = task._manip_danger(p, [(500.0 - 46, 500.0 + 8, 15)], cup)      # run 5: 46 mm in front, 16 mm beside
    assert msg and "claw's path" in msg


def test_cup_behind_the_chosen_one_or_far_aside_is_ignored(task):
    p, cup = _robot_at_174(task)
    assert task._manip_danger(p, [(500.0 + 150, 500.0, 15)], cup) is None   # beyond the cup, on the line
    assert task._manip_danger(p, [(500.0 - 100, 500.0 + 120, 15)], cup) is None


def test_cup_touching_the_body_is_a_danger(task):
    p, cup = _robot_at_174(task)
    msg = task._manip_danger(p, [(p.x + 20, p.y + 85, 15)], cup)            # 87 mm from the marker, beside
    assert msg and "body" in msg


def test_a_neighbour_is_an_obstacle_until_the_claw_is_picking():
    import cv2
    import numpy as np
    from sokoban.colour import Blob, ColourObjects
    cfg = config.load()
    objs = ColourObjects(cfg, None)
    objs.pos = {"cylinder": (200.0, 140.0)}
    objs.blobs = [(Blob((1, 1), 200, np.array([[1, 1]])), (246.0, 140.0))]   # 46 mm from the chosen cup, unmatched
    assert objs.others() == [(246.0, 140.0)]                                # before the pick: a real obstacle
    objs.ignore_fragments = True
    assert objs.others() == []                                              # while picking: part of the cup


def test_refused_pick_is_written_to_the_log(task):
    events = []
    task.log.event = lambda t, kind, msg: events.append((kind, msg))
    task._log_refusal(10.0, "pick", "A cup stands in the claw's path (203 mm ahead, 54 mm beside)")
    task._log_refusal(11.0, "pick", "A cup stands in the claw's path (203 mm ahead, 54 mm beside)")   # rate limited
    assert len(events) == 1 and events[0][0] == "SAFETY" and "pick not started" in events[0][1]
    task._log_refusal(16.0, "pick", "A cup stands in the claw's path (203 mm ahead, 54 mm beside)")
    assert len(events) == 2


def _lab_task_aligning(distance_mm, heading_deg):
    """Lab config, ALIGN state, robot `distance_mm` west of a cup at (500, 500), heading off by heading_deg."""
    cfg = config.apply_lab_setup(config.load())
    log = RunLogger(cfg, "test", enabled=False)
    log.set_time(0)
    task = Task(cfg, World(cfg), Grid(cfg), NullPetoi(cfg, log), log)
    task.enter("ALIGN", 0)
    task.world.update({task.ids["petoi"]: (500.0 - distance_mm, 500.0, math.radians(heading_deg), 20),
                       task.ids["cylinder"]: (500.0, 500.0, 0.0, 20)}, 0.1)
    return task


def test_misaligned_robot_inside_the_turn_limit_backs_off_instead_of_turning():
    # 174 mm is inside the stand-off band (172-184) but under the 175 mm turn limit: turning there is refused
    task = _lab_task_aligning(174, 20)
    assert task._cylinder_danger(task.world.get(task.ids["petoi"]), "turn_left")
    events = []
    task.log.event = lambda t, kind, msg: events.append(kind)
    task.s_align(0.1)
    assert task.robot.last == task.cfg.commands.backward
    assert "SAFETY" not in events          # a planned back-off, not the "blocked: backward for room" fallback


def test_misaligned_robot_with_room_turns_toward_the_cup():
    task = _lab_task_aligning(190, 20)
    task.s_align(0.1)
    assert task.robot.last == task.cfg.commands.turn_right      # +20 deg: the cup is to the right
    assert task.safety_msg is None
