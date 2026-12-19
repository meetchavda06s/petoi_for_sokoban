"""End-to-end check of the mover against a tiny simulated robot and camera (about 20 s)."""
import copy
import math
import os
import tempfile
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from sokoban import config
from sokoban.field import Field
from sokoban.mover import Petoi

SPEED, TURN = 300.0, 150.0          # simulated gait speeds (fast, so the test is short)


class Sim:
    """Robot + camera in one: integrates the commanded gait and shows pose and cups like Scene does."""

    def __init__(self, cfg, field, start, mirrored=False):
        self.cfg, self.field, self.reach = cfg, field, cfg.petoi.pick_reach_mm
        self.pose = [start[0], start[1], start[2]]
        self.gait, self.held = "stop", None
        self.cup = {rc: xy for rc, xy in field.nodes().items() if rc in [(0, 1), (2, 0), (4, 2), (1, 3)]}
        self.calib = type("C", (), {"mirrored": mirrored})()
        self.stamp, self.log, self.mirrored = 0.0, [], mirrored
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        t = time.monotonic()
        while True:
            time.sleep(0.01)
            now = time.monotonic()
            dt, t = now - t, now
            x, y, th = self.pose
            g = self.gait
            if g in ("forward", "back"):
                v = SPEED if g == "forward" else -SPEED
                x, y = x + v * dt * math.cos(th), y + v * dt * math.sin(th)
            elif g in ("left", "right"):
                s = TURN * dt * (1 if g == "left" else -1) * (-1 if self.mirrored else 1)
                th += math.radians(s)
            self.pose = [x, y, th]
            if self.held is not None:
                self.cup[self.held] = (x + self.reach * math.cos(th), y + self.reach * math.sin(th))
            self.stamp = now

    # ---- robot side
    def command(self, name):
        self.gait = {"spin_left": "left", "spin_right": "right", "creep": "forward", "back_free": "back"}.get(name, name)
        if self.gait not in ("forward", "back", "left", "right"):
            self.gait = "stop"
        self.log.append(name)

    def stop(self):
        self.gait = "stop"

    def write(self, token):
        self.log.append(token)

    def do(self, name, wait_s=0.0, echo=True):
        self.gait = "stop"
        x, y, th = self.pose
        if name == "pick":
            for k, xy in list(self.cup.items()):
                if math.dist(xy, (x + self.reach * math.cos(th), y + self.reach * math.sin(th))) < 40:
                    self.held = k
        elif name == "place" and self.held is not None:
            k, self.held = self.held, None
            self.cup[("placed", k)] = self.cup.pop(k)
        self.log.append(name)

    def joints(self, timeout=0.8):
        return [0] * 16

    def joint_move(self, targets, seconds, cur, step_s=0.15, check=None, hold=()):
        if targets.get(2, 0) > 0 and self.held is not None:          # claw opened: the cup stays where it is
            k, self.held = self.held, None
            x, y, th = self.pose
            self.cup[("placed", k)] = (x + self.cfg.petoi.place_reach_mm * math.cos(th), y + self.cfg.petoi.place_reach_mm * math.sin(th))   # the real put-down releases farther out than the grip
            self.cup.pop(k)
        for j, a in targets.items():
            cur[j] = a
        self.log.append(f"joints {targets}")

    # ---- scene side
    def snapshot(self):
        x, y, th = self.pose
        return (x, y, th), 0.0, [(cx, cy, 0, 0) for cx, cy in self.cup.values()], self.stamp, None

    def wait_frame_after(self, t, timeout=2.0):
        time.sleep(0.05)
        return True


def make(start, mirrored=False):
    cfg = copy.deepcopy(config.load())
    cfg.control.settle_s, cfg.control.walk_mm_s, cfg.control.turn_deg_s = 0.1, SPEED, TURN
    cfg.control.creep_mm_s = SPEED
    cfg.control.backoff_s = 0.3
    cfg.control.burst_min_s = cfg.control.spin_min_s = cfg.control.creep_min_s = 0.03   # the simulated gait is 5x faster than the real one
    cfg.control.slow_burst_s = 0.15
    cfg.control.gait_lag_s = 0.0             # the simulated gait starts at once
    cfg.commands.pick_wait_s = cfg.commands.place_wait_s = 0.1
    cfg.commands.carry_pose = ""
    cfg.petoi["floor_mm"] = None             # the lab limit (glass edge) does not apply to the simulation
    field = Field(cfg.field)
    sim = Sim(cfg, field, start, mirrored)
    petoi = Petoi(cfg, field, sim, sim)
    petoi.BIAS_FILE = os.path.join(tempfile.mkdtemp(), "place_bias.json")   # never the lab's learned file
    return sim, petoi


def test_move_cup_from_one_border_node_to_another():
    sim, petoi = make((150.0, -450.0, math.radians(90)))       # parked above the paper, facing the field
    res = petoi.move_cup((0, 1), (4, 2))
    assert res == {"status": "failed", "reason": "node (4, 2) is occupied"}
    res = petoi.move_cup((0, 1), (4, 1))
    assert res == {"status": "done"}, res
    placed = [xy for k, xy in sim.cup.items() if isinstance(k, tuple) and k and k[0] == "placed"]
    assert placed and math.dist(placed[0], sim.field.xy((4, 1))) < sim.cfg.cups.place_tol_mm


def test_mirrored_camera_frame_still_turns_the_right_way():
    sim, petoi = make((150.0, -450.0, math.radians(-90)), mirrored=True)
    assert petoi.move_cup((2, 0), (1, 3)) == {"status": "failed", "reason": "node (1, 3) is occupied"}
    assert petoi.move_cup((2, 0), (3, 3))["status"] == "done"


def test_inner_node_and_missing_cup_are_refused():
    sim, petoi = make((150.0, -450.0, math.radians(90)))
    petoi.pc["inner_nodes"] = False
    assert petoi.move_cup((2, 1), (0, 0))["reason"].startswith("node (2, 1) is an inner node")
    petoi.pc["inner_nodes"] = True
    assert petoi.move_cup((3, 0), (0, 0))["reason"] == "cup not at node (3, 0)"
