"""Step mode: the robot waits before every step until the user confirms it."""
import types

import sokoban.app as appmod
from sokoban import config as C

KEYS = {"APPROACH": "g", "GRIP": "l", "CARRY": "g", "PLACE": "d"}


def test_step_mode_waits_for_user_at_every_step(tmp_path, monkeypatch):
    cfg = C.load()
    cfg.sim["pocketbot_mode"] = "parked"
    cfg.logging["folder"] = str(tmp_path)
    cfg.logging["save_raw_video"] = False
    cfg.logging["save_overlay_video"] = False
    args = types.SimpleNamespace(sim=True, mode="run", headless=True, replay=None, no_log=False, no_robot=False,
                                 auto=True, fast=True, max_time=400, seed=0, step=True)
    approved = []

    class UserTask(appmod.Task):
        waited = 0

        def tick(self, t):
            if self.gate is not None:
                assert self.state != self.gate          # not started before the OK
                UserTask.waited += 1
                if UserTask.waited >= 20:               # the "user" presses the key after 20 frames
                    gate = self.gate
                    assert not self.approve(t, "x")     # a wrong key does nothing
                    assert self.approve(t, KEYS[gate])
                    approved.append(gate)
                    UserTask.waited = 0
            super().tick(t)

    monkeypatch.setattr(appmod, "Task", UserTask)
    app = appmod.App(cfg, args)
    rc = app.run()
    assert approved == ["APPROACH", "GRIP", "CARRY", "PLACE"], approved
    assert app.task.result == "SUCCESS", app.task.reason
    assert rc == 0


def test_empty_spot_target():
    from sokoban.logger import RunLogger
    from sokoban.petoi import NullPetoi
    from sokoban.planner import Grid
    from sokoban.task import Task
    from sokoban.world import World
    cfg = C.load()
    world = World(cfg)
    log = RunLogger(cfg, "test", enabled=False)
    task = Task(cfg, world, Grid(cfg), NullPetoi(cfg, log), log)
    task.step = True
    task.gate = "CARRY"
    assert not task.target_known() and not task.approve(0.0)      # no target chosen yet
    assert task.set_target_spot((700, 400))
    assert task.target_known() and task.target_ref == (700.0, 400.0)
    task._update_obstacles()
    assert not [o for o in task.obstacles if o.name == "target"]  # an empty spot is not an obstacle
    world.update({cfg.markers.cylinder.id: (705, 404, 0.0, 20)}, 1.0)
    world.cylinder_shape = (0.95, 40)
    task.cyl_floor_size = 40
    ok, info = task._placement_checks()
    assert ok and info["upright"]
