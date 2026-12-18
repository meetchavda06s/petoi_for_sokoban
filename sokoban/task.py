"""Task state machine + safety layer.

States: LOCATE -> APPROACH -> ALIGN -> GRIP -> CARRY -> ALIGN_TARGET -> PLACE -> CHECK -> DONE
        any state -> FAIL after max_retries or the global timeout.

Every state has one goal, one camera-based success check and a timeout.
Subsumption (Baltes, ICARCV 2000): the safety layer sits above the task and can veto any
motion: e-stop, Petoi marker lost, or the Pocketbot too close in the direction of motion.
"""
import math
import time

from . import planner as pl
from .controller import PathFollower, heading_error_to, motion_direction

ACTIVE = ("LOCATE", "APPROACH", "ALIGN", "GRIP", "HOME", "CARRY", "ALIGN_TARGET", "PLACE", "CHECK", "RETURN")
HOME_STATES = ("HOME", "RETURN")   # drive to the base (the Petoi's start position) around every cylinder

# Step mode: the robot waits before these states until the user confirms (key, prompt)
GATES = {"APPROACH": ("G", "go to the cylinder"),
         "GRIP": ("L", "lift the cylinder"),
         "CARRY": ("G", "carry it to the target"),
         "PLACE": ("D", "set the cylinder upright on the floor target")}


class Task:
    def __init__(self, cfg, world, grid, robot, log, mirrored=False):
        self.cfg, self.world, self.grid, self.robot, self.log = cfg, world, grid, robot, log
        m = cfg.markers
        self.ids = dict(petoi=m.petoi.id, pocketbot=m.pocketbot.id, cylinder=m.cylinder.id, target=m.target.id)
        self.follower = PathFollower(cfg, mirrored)
        self.mirrored = mirrored
        self.step = False   # step mode: wait for the user before every GATES state
        self.reset()

    # ------------------------------------------------------------------ control API
    def reset(self):
        self.state = "IDLE"
        self.status = "Press SPACE to start"
        self.result = None          # "SUCCESS" / "FAIL"
        self.reason = ""
        self.t0 = None
        self.state_t = 0.0
        self.sub = None
        self.sub_t = 0.0
        self.pulse = None
        self.path = None
        self.standoff = None
        self.pre = None
        self.need_replan = None
        self.next_plan_t = 0.0
        self.no_path_since = None
        self.yield_until = 0.0
        self.yield_cmd = None
        self.replans = []           # (t, reason)
        self.safety_events = []     # (t, reason)
        self.retries = {}
        self.cyl_ref = None
        self.final_xy = None
        self.refuse_log_t = -99.0   # last time a refused pick / put-down was written to the log
        self.manip_obstacles = []   # cups seen when the pick / put-down skill started (fragments appearing later are not new cups)
        self.manip_xy = None
        target = (self.cfg.get("field") or {}).get("target_xy")
        self.target_ref = tuple(target) if target is not None else None
        self.cyl_floor_size = None
        self.ok_since = None
        self.release_ok_since = None
        self.check_info = {}
        self.paused = False
        self.estop = getattr(self, "estop", False)
        self.link_estop = False
        self.safety_msg = None
        self._was_halted = False
        self.resume_t = 0.0
        self.last_t = None
        self.obstacles = []
        self.robot_radius = self.cfg.petoi.radius
        self.gate = None            # step mode: state waiting for the user's OK
        self.view_block = False     # last drive() was refused because it would leave the camera view
        self.base_xy = None         # base = Petoi position at task start (HOME / RETURN drive back to it)
        self.held_dist = None       # measured distance marker -> held cylinder (smoothed while carrying)
        self.locate_wait_since = None
        self.base_ref = None
        self.align_cont = None      # align: continuous "turn"/"forward" while far off
        self.align_cont_t = 0.0
        self.align_cmd = None
        self.align_gain = {"turn": 1.0, "fwd": 1.0, "walk": 1.0, "back": 1.0}   # adapted step length per motion
        self.align_last = None      # (axis, error before the last step)
        self._approving = None
        self.world.detach()
        m = self.cfg.markers
        self.world.set_height(m.cylinder.id, m.cylinder.height)

    def start(self, t):
        if self.state in ("IDLE", "DONE", "FAIL"):
            if not getattr(self.robot, "floor_place_ready", True):
                self.status = "Measure floor_place.release_angle before starting"
                return
            if not getattr(self.robot, "backward_ready", True):
                self.status = "Backward gait unverified: test direction in an empty arena"
                return
            if self.state != "IDLE":
                self.reset()
            if not self.step:
                reason = self.floor_target_problem(self.target_ref)
                if reason:
                    self.status = reason
                    return
            p0 = self.world.get(self.ids["petoi"])
            self.base_xy = (p0.x, p0.y) if p0 is not None else None   # "base": where the Petoi starts
            self.base_ref = self.base_xy
            self.t0 = t
            self.log.event(t, "TASK", "start")
            self.enter("LOCATE", t)

    def toggle_pause(self):
        self.paused = not self.paused
        self.robot.stop()

    def toggle_estop(self):
        self.estop = not self.estop
        self.robot.stop()

    @property
    def elapsed(self):
        return 0.0 if self.t0 is None else (self.last_t or self.t0) - self.t0

    # ------------------------------------------------------------------ helpers
    def target_known(self):
        return self.target_ref is not None

    def set_target_spot(self, xy, t=None):
        """Select a floor target with enough room for the cylinder's entire base."""
        if self.floor_target_problem(xy):
            return False
        self.target_ref = (float(xy[0]), float(xy[1]))
        if t is not None:
            self.log.event(t, "TARGET", f"empty spot ({xy[0]:.0f}, {xy[1]:.0f})")
        return True

    def floor_target_problem(self, xy):
        if xy is None:
            return "Click an empty floor target"
        cfg = self.cfg
        r = cfg.markers.cylinder.radius
        cell = self.grid.cell(xy)
        if not self.grid.inside(cell) or self.grid.wall_dist[cell] - self.grid.margin_out < r:
            return "Choose a floor target inside the field, clear of the edge"
        clearance = cfg.safety.get("cylinder_clearance_mm", 10)
        cylinders = self._floor_obstacles()
        if self.world.attach is None:
            c = self.world.get(self.ids["cylinder"])
            if c is not None:
                cylinders.append((c.x, c.y, r))
        if any(math.dist(xy, (x, y)) < r + radius + clearance for x, y, radius in cylinders):
            return "Floor target is too close to a cylinder"
        return None

    def gate_prompt(self):
        """Text for the step the robot is waiting at, or None."""
        if self.gate is None:
            return None
        key, what = GATES[self.gate]
        if self.gate == "CARRY" and not self.target_known():
            return "Cylinder lifted. Click an empty floor target"
        return f"Ready to {what}: press ENTER or {key}"

    def approve(self, t, key=None):
        """User OK for the waiting step. key: the letter pressed (None = ENTER)."""
        if self.gate is None:
            return False
        if key is not None and key.upper() != GATES[self.gate][0]:
            return False
        if self.gate == "CARRY" and self.floor_target_problem(self.target_ref):
            return False
        state, self.gate = self.gate, None
        self._approving = state
        self.log.event(t, "STEP", f"user approved {state}")
        self.enter(state, t, "approved by user")
        self._approving = None
        return True

    def enter(self, state, t, why=""):
        if self.step and state in GATES and self._approving != state:
            if self.gate != state:
                self.gate = state
                self.robot.stop()
                self.log.event(t, "STEP", f"waiting for user before {state}" + (f" ({why})" if why else ""))
            self.status = self.gate_prompt()
            return
        self.log.event(t, "STATE", f"{self.state} -> {state}" + (f" ({why})" if why else ""))
        self.state, self.state_t, self.sub, self.pulse = state, t, None, None
        self.align_cont = None
        if state in ("APPROACH", "CARRY") + HOME_STATES:
            self.need_replan, self.next_plan_t = f"enter {state}", t
            self.path = None
        if state in ("DONE", "FAIL"):
            self.robot.stop()

    def fail(self, t, reason):
        self.result, self.reason = "FAIL", reason
        self.status = f"FAIL: {reason}"
        self.enter("FAIL", t, reason)
        self.log.event(t, "RESULT", f"FAIL {reason}")

    def retry(self, t, reason, goto):
        n = self.retries.get(self.state, 0) + 1
        self.retries[self.state] = n
        self.log.event(t, "RETRY", f"{self.state} retry {n}: {reason}")
        if n > self.cfg.safety.max_retries:
            self.fail(t, f"{reason} ({self.state}, {n - 1} retries)")
        else:
            self.enter(goto, t, f"retry {n}: {reason}")

    def drive(self, cmd, t):
        """Send a motion command through the safety layer."""
        p = self.world.get(self.ids["petoi"])
        if p is None:
            self._halt(t, "Petoi marker lost")
            return False
        danger = self._pocketbot_danger(p, cmd) or self._cylinder_danger(p, cmd)
        if danger:
            self._halt(t, danger)
            return False
        if self.would_leave_view(p, cmd):
            self.view_block = True
            self.robot.stop()
            self.safety_msg = "stopped: that step would take the robot out of the camera view"
            return False
        if self.robot.command(cmd) is False:
            self._halt(t, "Petoi motion command failed")
            return False
        return True

    def _floor_obstacles(self):
        obstacles = list(self.world.other_obstacles)
        marker = self.world.get(self.ids["target"])
        if marker is not None:
            obstacles.append((marker.x, marker.y, self.cfg.markers.target.radius))
        return obstacles

    def _approach_clear(self, start, end):
        cfg = self.cfg
        radius = max(cfg.petoi.radius, cfg.safety.get("cylinder_sweep_mm", 150))
        if self.world.attach is not None:
            radius += cfg.petoi.carry_extra_radius
        clearance = cfg.safety.get("cylinder_clearance_mm", 10)
        return all(pl.dist_to_path((x, y), [start, end]) >= radius + r + clearance
                   for x, y, r in self._floor_obstacles())

    def _turn_clear_dist(self):
        """Closest marker -> cup distance at which a turn on the spot is allowed by _cylinder_danger:
        claw sweep + cup radius + clearance."""
        cfg = self.cfg
        sweep = max(cfg.petoi.radius, cfg.safety.get("cylinder_sweep_mm", 150))
        return sweep + cfg.markers.cylinder.radius + cfg.safety.get("cylinder_clearance_mm", 10)

    def _cylinder_danger(self, p, cmd, include_pickup=True):
        if p is None or cmd == "stop":
            return None
        cfg = self.cfg
        start = (p.x, p.y)
        direction = motion_direction(cmd, p)
        translating = direction is not None
        horizon = cfg.safety.get("cylinder_lookahead_mm", 35)
        sweep = cfg.safety.get("cylinder_sweep_mm", 150)
        carrying = self.world.attach is not None
        envelope = max(cfg.petoi.radius, sweep) + (cfg.petoi.carry_extra_radius if carrying else 0)
        if not translating:
            end = start
        else:
            end = (p.x + horizon * direction[0], p.y + horizon * direction[1])
        clearance = cfg.safety.get("cylinder_clearance_mm", 10)
        obstacles = [(x, y, radius, False) for x, y, radius in self._floor_obstacles()]
        c = self.world.get(self.ids["cylinder"])
        if include_pickup and not carrying and c is not None:
            obstacles.append((c.x, c.y, cfg.markers.cylinder.radius, True))
        for x, y, radius, pickup in obstacles:
            xy = (x, y)
            d = math.dist(start, xy)
            moving_away = translating and (x - p.x) * direction[0] + (y - p.y) * direction[1] < 0
            if moving_away and (pickup or d >= cfg.petoi.radius + radius):
                continue
            yaw_tol = cfg.petoi.get("grip_final_yaw_tol", cfg.petoi.grip_angle_tol) if self.state == "GRIP" \
                else cfg.petoi.grip_angle_tol
            if (pickup and cmd in ("slow_forward", "forward") and self.state in ("ALIGN", "GRIP")
                    and abs(heading_error_to(p, xy)) <= math.radians(yaw_tol)
                    and d > cfg.petoi.grip_standoff + cfg.petoi.get("grip_final_tol", 8)):
                # This is the intended straight-in claw approach; stop before entering the body envelope.
                if d - min(horizon, 15) >= cfg.petoi.radius + radius:
                    continue
            if pl.dist_to_path(xy, [start, end]) < envelope + radius + clearance:
                return "Cylinder too close for this motion"
        return None

    def _make_room(self, t, p, cmd):
        """The cylinder check blocks cmd: back off a little if that is safe, otherwise stop and say so.
        Returns True when it handled the situation (the caller should not move this cycle)."""
        if p is None or self._cylinder_danger(p, cmd) is None:
            return False
        c = self.cfg.control
        near = self._nearest_cylinder(p)
        where = f" (nearest cylinder at ({near[0]:.0f}, {near[1]:.0f}), {near[2]:.0f} mm away)" if near else ""
        # escape moves: back off first; if something is behind, a short slow step forward
        for esc in ("backward", "slow_forward"):
            if esc == "backward" and not getattr(self.robot, "backward_ready", True):
                continue
            if esc == cmd or self._cylinder_danger(p, esc) is not None or self.would_leave_view(p, esc):
                continue
            if t - getattr(self, "room_log_t", -99) > 3.0:
                self.log.event(t, "SAFETY", f"{cmd} blocked by a cylinder{where}: {esc} for room")
                self.room_log_t = t
            self.align_cont = None
            self._pulse(t, esc, c.get("room_backoff_s", 0.6))
            self.status = "moving a little to make room"
            return True
        self.robot.stop()
        self.status = "Boxed in by cylinders: move a cylinder away (or press S)"
        if t - getattr(self, "room_log_t", -99) > 3.0:
            moves = ", ".join(dict.fromkeys([cmd, "backward", "forward"]))
            self.log.event(t, "SAFETY", f"{moves} all blocked by cylinders{where}: waiting")
            self.room_log_t = t
        return True

    def _nearest_cylinder(self, p):
        """(x, y, distance) of the closest blue object (for the log), or None."""
        objs = [(x, y) for x, y, _ in self._floor_obstacles()]
        c = self.world.get(self.ids["cylinder"])
        if c is not None and self.world.attach is None:
            objs.append((c.x, c.y))
        if not objs:
            return None
        x, y = min(objs, key=lambda o: math.dist(o, (p.x, p.y)))
        return x, y, math.dist((x, y), (p.x, p.y))

    def _log_refusal(self, t, what, danger):
        """A refused pick / put-down used to be visible on screen only (run 7: two silent 25 s timeouts)."""
        if danger and t - self.refuse_log_t >= 5.0:
            self.refuse_log_t = t
            self.log.event(t, "SAFETY", f"{what} not started: {danger}")

    def _manip_danger(self, p, obstacles, manip_xy):
        """Claw geometry during a pick / put-down (the robot does not turn): a cup is a danger if it is inside
        the body circle, or inside the corridor the claw sweeps straight ahead up to the manipulated spot.
        (The 175 mm sweep circle of _cylinder_danger is for travelling: run5 halted on a cup 84 mm beside the claw.)"""
        if p is None or manip_xy is None:
            return None
        cfg = self.cfg
        clr = cfg.safety.get("manip_clearance_mm", 10)
        body = cfg.petoi.get("body_radius_mm", 70)
        half = cfg.petoi.get("claw_half_width_mm", 45)
        reach = math.dist((p.x, p.y), manip_xy) + cfg.markers.cylinder.radius + 20
        c, s = math.cos(p.theta), math.sin(p.theta)
        for x, y, r in obstacles:
            dx, dy = x - p.x, y - p.y
            ahead, side, dist = dx * c + dy * s, -dx * s + dy * c, math.hypot(dx, dy)
            if dist < body + r + clr:
                return f"A cup is touching the robot body ({dist:.0f} mm away)"
            if 0 < ahead < reach and abs(side) < half + r + clr:
                return f"A cup stands in the claw's path ({ahead:.0f} mm ahead, {abs(side):.0f} mm beside)"
        return None

    def would_leave_view(self, p, cmd):
        """True if walking with cmd would soon put the robot marker where the camera cannot see it."""
        vis = getattr(self.grid, "visible", None)
        md = motion_direction(cmd, p) if p is not None else None
        if vis is None or md is None:
            return False
        look = self.cfg.safety.get("view_lookahead_mm", 60)
        cell = self.grid.cell((p.x + md[0] * look, p.y + md[1] * look))
        return not self.grid.inside(cell) or not vis[cell]

    def _pocketbot_danger(self, p, cmd):
        pb = self.world.get(self.ids["pocketbot"])
        if p is None or pb is None or cmd == "stop":
            return None
        d = math.dist((p.x, p.y), (pb.x, pb.y))
        stop_d = self.cfg.safety.pocketbot_stop_dist
        if d >= stop_d:
            return None
        # Inside stop_dist:
        #  * the Pocketbot is driving towards us             -> stop (it may not have seen us)
        #  * we would move towards it and are inside the hard limit -> stop
        # A parked Pocketbot further away than the hard limit is left to the planner,
        # which keeps its own clearance; otherwise a parked robot next to the cylinder
        # would block the task forever.
        hard = self.cfg.markers.pocketbot.radius + self.cfg.petoi.radius * 0.6 + 20
        to_pb = ((pb.x - p.x) / max(d, 1), (pb.y - p.y) / max(d, 1))
        md = motion_direction(cmd, p)
        moving_toward = md is not None and (md[0] * to_pb[0] + md[1] * to_pb[1]) > 0.3
        pb_coming = (pb.vx * -to_pb[0] + pb.vy * -to_pb[1]) > 25
        if pb_coming and (md is not None or d < hard):
            return f"Pocketbot too close and approaching ({d:.0f} mm)"
        if moving_toward and d < hard:
            return f"Pocketbot too close ({d:.0f} mm)"
        return None

    def _halt(self, t, msg):
        self.robot.stop()
        key = msg.split(" (")[0]
        last = self.safety_events[-1] if self.safety_events else (-1e9, "")
        if last[1].split(" (")[0] != key or t - last[0] > 3.0:
            self.log.event(t, "SAFETY", msg)
            self.safety_events.append((t, msg))
        self.safety_msg = msg.split(" (")[0]
        self._was_halted = True

    def _plan(self, t, reason):
        w, ids, cfg = self.world, self.ids, self.cfg
        p = w.get(ids["petoi"])
        if p is None:
            return
        if self.state in HOME_STATES:
            return self._plan_home(t, reason, p)
        carrying = self.state == "CARRY"
        obj_name = "target" if carrying else "cylinder"
        if carrying:
            obj = self.target_ref
        else:
            c = w.get(ids["cylinder"])
            obj = None if c is None else (c.x, c.y)
        if obj is None:
            self.status = f"{obj_name} not visible"
            return
        standoff = self._place_standoff() if carrying else self._grip_align_dist()
        # plan with a little extra clearance, check with the normal one (hysteresis, fewer replans)
        self.grid.build(self.obstacles, self.robot_radius + cfg.planner.get("plan_extra_clearance", 30))
        res = pl.choose_standoff(self.grid, (p.x, p.y), (obj[0], obj[1]), standoff,
                                 cfg.petoi.approach_extra, cfg.planner.approach_directions, self._approach_clear)
        self.next_plan_t = t + 0.5
        if res is None:
            # second try with relaxed clearance: Pocketbot as a plain circle, no extra margins
            relaxed = []
            for ob in self.obstacles:
                if ob.name == "pocketbot":
                    relaxed.append(pl.Obstacle("circle", ob.a, cfg.markers.pocketbot.radius + 10, name="pocketbot"))
                elif ob.name != "pocketbot_goal":
                    relaxed.append(ob)
            self.grid.build(relaxed, self.robot_radius)
            res = pl.choose_standoff(self.grid, (p.x, p.y), (obj[0], obj[1]), standoff,
                                     cfg.petoi.approach_extra, cfg.planner.approach_directions, self._approach_clear)
            if res is not None:
                reason += " (relaxed clearance)"
        if res is None:
            if self.no_path_since is None:
                self.no_path_since = t
            self.path = None
            self.status = "No free path - waiting"
            self.log.event(t, "PLAN", f"no path to {obj_name} ({reason})")
            self.next_plan_t = t + 1.0
            return
        self.no_path_since = None
        self.path, self.standoff, self.pre = res
        self.follower.set_path(self.path)
        self.need_replan = None
        self.replans.append((t, reason))
        self.log.event(t, "PLAN", f"{reason}: {len(self.path)} waypoints, {pl.path_length(self.path):.0f} mm "
                                  f"-> {obj_name} stand-off ({self.standoff[0]:.0f},{self.standoff[1]:.0f})")
        self.log.plan(t, self.state, reason, self.path, self.standoff)

    def _plan_home(self, t, reason, p):
        """Path to the base point with the same obstacle grid as every other plan."""
        cfg = self.cfg
        self.next_plan_t = t + 0.5
        path = None
        for extra in (cfg.planner.get("plan_extra_clearance", 30), 0):   # normal, then relaxed clearance
            self.grid.build(self.obstacles, self.robot_radius + extra)
            goal = self.base_xy if self.grid.free(self.base_xy) else self.grid.nearest_free(self.base_xy, 300)
            if goal is not None:
                path = self.grid.astar((p.x, p.y), goal)
            if path is not None:
                if extra == 0:
                    reason += " (relaxed clearance)"
                break
        if path is None:
            if self.no_path_since is None:
                self.no_path_since = t
            self.path = None
            self.status = "No free path to the base - waiting"
            self.log.event(t, "PLAN", f"no path to the base ({reason})")
            self.next_plan_t = t + 1.0
            return
        self.no_path_since = None
        self.path, self.standoff, self.pre = path, (goal[0], goal[1], p.theta), (goal[0], goal[1], p.theta)
        self.follower.set_path(self.path)
        self.need_replan = None
        self.replans.append((t, reason))
        self.log.event(t, "PLAN", f"{reason}: {len(self.path)} waypoints, {pl.path_length(self.path):.0f} mm "
                                  f"-> base ({goal[0]:.0f},{goal[1]:.0f})")
        self.log.plan(t, self.state, reason, self.path, self.standoff)

    def _go_home(self, t, next_state):
        """Drive back to the base, then enter next_state (CARRY waits there for the target click)."""
        p = self.world.get(self.ids["petoi"])
        if self.base_xy is None or p is None:
            self.robot.stop()
            self.enter(next_state, t, "no base known")
            return
        if self.path is None and math.dist((p.x, p.y), self.base_xy) <= self.cfg.control.goal_tol + 20:
            self.robot.stop()
            self.enter(next_state, t, "at the base")
            return
        self.status = "going back to the base"
        self._follow(t, self.base_xy, "base_ref", next_state)

    def s_home(self, t):
        if self._cylinder_fell(t):
            return
        self._go_home(t, "CARRY")

    def s_return(self, t):
        self._go_home(t, "DONE")

    def _cylinder_fell(self, t):
        w, ids, cfg = self.world, self.ids, self.cfg
        p, c = w.get(ids["petoi"]), w.get(ids["cylinder"])
        if c is not None and c.seen and not c.attached and p is not None:
            if math.dist((p.x, p.y), (c.x, c.y)) > cfg.petoi.grip_standoff + 100 and c.speed < 20:
                w.detach()
                w.set_height(ids["cylinder"], cfg.markers.cylinder.height)
                self.retry(t, "cylinder fell", "LOCATE")
                return True
        return False

    def _update_obstacles(self):
        w, ids, cfg = self.world, self.ids, self.cfg
        obs = []
        pb = w.get(ids["pocketbot"])
        obs += pl.pocketbot_obstacle(cfg, pb, w.link_status)
        swept_extra = max(0, cfg.safety.get("cylinder_sweep_mm", 150) - cfg.petoi.radius)
        for x, y, r in self._floor_obstacles():
            obs.append(pl.Obstacle("circle", (x, y), r + swept_extra, name="other"))
        if w.attach is None:
            c = w.get(ids["cylinder"])
            if c is not None:
                obs.append(pl.cylinder_obstacle(cfg, c, "cylinder"))
        self.obstacles = obs
        self.robot_radius = cfg.petoi.radius
        if w.attach is not None:
            self.robot_radius += cfg.petoi.carry_extra_radius

    # ------------------------------------------------------------------ main tick
    def tick(self, t):
        dt = 0.0 if self.last_t is None else t - self.last_t
        self.last_t = t
        self.link_estop = bool((self.world.link_status or {}).get("estop"))
        self._update_obstacles()
        if self.state in ("HOME", "CARRY", "ALIGN_TARGET"):
            self._update_held_dist()
        if self.state not in ACTIVE:
            if self.state in ("DONE", "FAIL", "IDLE"):
                self.robot.stop()
            return

        # ---------- layer 0: stops that freeze the whole task (time does not count)
        in_skill = self.sub in ("picking", "placing")
        halt = None
        if self.estop or self.link_estop:
            halt = "E-STOP" + (" (from Pocketbot link)" if self.link_estop and not self.estop else "")
        elif self.world.camera_stale:
            halt = "Camera feed stale"
        elif self.paused:
            halt = "PAUSED"
        elif in_skill:
            p = self.world.get(self.ids["petoi"])
            halt = self._pocketbot_danger(p, "turn_left") or self._manip_danger(p, self.manip_obstacles, self.manip_xy)
        elif self.world.age(self.ids["petoi"]) > self.cfg.safety.petoi_lost_s and self.state != "LOCATE":
            halt = "Petoi marker lost"
        if halt:
            self.state_t += dt
            self.sub_t += dt
            if self.t0 is not None:
                self.t0 += dt
            if self.pulse:
                self.pulse = None
            self.ok_since = None
            self._halt(t, halt)
            if in_skill:
                self.fail(t, f"{halt}: interrupted manipulation; inspect the cylinder before restarting")
                return
            self.status = halt
            return
        if self._was_halted:
            # Pocketbot halts are cleared by drive() succeeding; others clear here
            self._was_halted = False
            self.safety_msg = None
            self.resume_t = t + 1.0
            if self.state in ("APPROACH", "CARRY"):
                self.need_replan = "resume after safety stop"

        if t < self.resume_t:
            self.robot.stop()
            self.status = "safety stop - waiting 1 s"
            return

        # ---------- step mode: wait for the user (time does not count)
        if self.gate is not None:
            self.state_t += dt
            self.sub_t += dt
            if self.t0 is not None:
                self.t0 += dt
            self.pulse = None
            self.robot.stop()
            self.status = self.gate_prompt()
            return

        # ---------- timeouts
        if t - self.t0 > self.cfg.safety.task_timeout_s:
            self.fail(t, "task timeout" + (" (no free path, Pocketbot blocking)" if self.no_path_since else ""))
            return
        to = self.cfg.safety.state_timeouts.get(self.state)
        if to and t - self.state_t > to:
            if in_skill:
                self.fail(t, f"timeout in {self.state}: inspect the cylinder before restarting")
            elif self.state == "CHECK":
                self._check_timeout(t)
            else:
                back = {"ALIGN": "APPROACH", "ALIGN_TARGET": "CARRY", "GRIP": "ALIGN", "PLACE": "ALIGN_TARGET"}
                why = f"timeout in {self.state}" + (" (no free path)" if self.no_path_since else "")
                self.retry(t, why, back.get(self.state, self.state))
            return

        getattr(self, "s_" + self.state.lower())(t)

    # ------------------------------------------------------------------ states
    def s_locate(self, t):
        w, ids = self.world, self.ids
        need = ("petoi", "cylinder")
        missing = [n for n in need if w.get(ids[n], 0.5) is None]
        if missing:
            self.status = "Looking for: " + ", ".join(missing)
            self.robot.stop()
            return
        c = w.get(ids["cylinder"])
        shape = w.cylinder_shape
        round_ok = shape is not None and shape[0] >= self.cfg.success.get("min_roundness", 0.72)
        if not round_ok:
            # a round top view is only the reference for the later "upright" check: wait a moment for
            # it, then go anyway (the put-down check then uses roundness alone)
            if self.locate_wait_since is None:
                self.locate_wait_since = t
            if t - self.locate_wait_since < self.cfg.safety.get("locate_shape_wait_s", 1.0):
                self.robot.stop()
                self.status = "Looking at the cylinder ..."
                return
            self.log.event(t, "LOCATE", "no round top view of the cylinder: going anyway (upright check by roundness)")
        self.locate_wait_since = None
        self.cyl_ref = (c.x, c.y)
        self.cyl_floor_size = shape[1] if round_ok else None
        pb = w.get(ids["pocketbot"])
        self.log.event(t, "LOCATE", f"cylinder ({c.x:.0f},{c.y:.0f}) target "
                                    f"{'(%.0f,%.0f)' % self.target_ref if self.target_ref else 'chosen later'} "
                                    f"pocketbot {'(%.0f,%.0f)' % (pb.x, pb.y) if pb else 'not seen'}")
        self.enter("APPROACH", t)

    def _follow(self, t, obj_xy, ref_attr, next_state):
        w, ids, cfg = self.world, self.ids, self.cfg
        p = w.get(ids["petoi"])
        if obj_xy is None:
            self.status = "object not visible"
            self.robot.stop()
            return
        ref = getattr(self, ref_attr)
        if ref is not None and math.dist(obj_xy, ref) > cfg.safety.object_moved_replan:
            setattr(self, ref_attr, tuple(obj_xy))
            self.need_replan = self.need_replan or "object moved"
        if self.path is not None and self.need_replan is None:
            self.grid.build(self.obstacles, self.robot_radius)
            if self.grid.path_blocked(self.path, max(0, self.follower.idx - 1)):
                pb = w.get(ids["pocketbot"])
                near = pb is not None and pl.dist_to_path((pb.x, pb.y), self.path, self.follower.idx) < \
                    self.grid.inflate + cfg.markers.pocketbot.radius + cfg.planner.pocketbot_margin + 100
                self.need_replan = "Pocketbot zone overlaps path" if near else "path blocked"
            elif pl.dist_to_path((p.x, p.y), self.path, self.follower.idx) > cfg.safety.drift_replan:
                self.need_replan = "drift off path"
        if self.need_replan and t >= self.next_plan_t:
            self._plan(t, self.need_replan)
        if self.path is None:
            self._maybe_yield(t, p)
            return
        if self._pulse_busy(t):        # a turn step is running or settling
            return
        cmd, arrived = self.follower.step(p, self._approach_clear)
        if cmd in ("forward", "slow_forward") and self._cylinder_danger(p, cmd):
            heading_error = heading_error_to(p, self.path[self.follower.idx])
            # A broad path-following turn threshold can cut a corner near a cylinder.
            # Use a precise turn toward the safe waypoint before attempting to advance.
            if abs(math.degrees(heading_error)) > cfg.petoi.grip_angle_tol:
                turn = self.follower.turn_cmd(heading_error)
                if self._cylinder_danger(p, turn) is None:
                    cmd = turn
        if not arrived and cmd != "stop" and self._make_room(t, p, cmd):
            return                     # blocked by a cylinder: backed off for room (or boxed in)
        if cmd in ("turn_left", "turn_right") and cfg.control.get("path_turn_steps", True):
            # this gait turns while moving in a small circle: turn one sized step, stop, measure again
            wx, wy = self.follower.path[self.follower.idx]
            errd = abs(math.degrees(heading_error_to(p, (wx, wy))))
            c = cfg.control
            self._pulse(t, cmd, min(c.get("path_turn_max_s", 1.2),
                                    self._step_time("turn", errd, c.get("align_turn_rate", 30),
                                                    c.get("align_turn_startup", 0.1))))
            self.status = f"{cmd} step -> waypoint {self.follower.idx}/{len(self.path) - 1}"
            return
        if cmd in ("forward", "slow_forward") and self.state in ("HOME", "CARRY", "ALIGN_TARGET"):
            if cfg.control.get("carry_crawl", True):
                cmd = "slow_forward"   # crawl while carrying: the cylinder swings less and stays upright
        elif cmd == "slow_forward" and cfg.control.get("approach_walk", True):
            cmd = "forward"            # going to the cylinder: normal walk all the way
        if arrived:
            self.robot.stop()
            self.enter(next_state, t)
            return
        if self.drive(cmd, t):
            self.safety_msg = None
            self.status = f"{cmd} -> waypoint {self.follower.idx}/{len(self.path) - 1}"
        else:
            self.status = self.safety_msg
            self.need_replan = self.need_replan or self.safety_msg or "motion blocked"

    def _maybe_yield(self, t, p):
        """Deadlock breaker: if no path exists for a while because the Pocketbot blocks the
        only corridor (and may itself be waiting for us), step away from it to make room."""
        if t < self.yield_until:
            if not self.drive(self.yield_cmd, t):
                self.yield_until = 0.0
            return
        self.robot.stop()
        pb = self.world.get(self.ids["pocketbot"])
        if self.no_path_since is None or pb is None or t - self.no_path_since < 4.0:
            return
        if math.dist((p.x, p.y), (pb.x, pb.y)) > self.cfg.safety.pocketbot_stop_dist + 200:
            self.status = "No free path: Pocketbot blocks the way - waiting for it to move"
            return
        to_pb = math.atan2(pb.y - p.y, pb.x - p.x)
        ahead = math.cos(to_pb - p.theta) > 0
        cand = "backward" if ahead else "forward"
        md = motion_direction(cand, p)
        nxt = (p.x + md[0] * 80, p.y + md[1] * 80)
        if self.grid.wall_dist[self.grid.cell(nxt)] < self.robot_radius * 0.8 if self.grid.inside(self.grid.cell(nxt)) else True:
            cand = self.follower.turn_cmd(1.0)  # cannot move away, turn so a later step can
        self.yield_cmd, self.yield_until = cand, t + 1.5
        self.no_path_since = t
        self.need_replan = "after yielding to Pocketbot"
        self.log.event(t, "YIELD", f"no path for 4 s, Pocketbot at {math.dist((p.x, p.y), (pb.x, pb.y)):.0f} mm: {cand}")

    def _close_enough(self, obj_xy, standoff):
        """Already nearer than the run-in point: aligning directly beats a detour behind it."""
        p = self.world.get(self.ids["petoi"])
        if p is None or obj_xy is None:
            return False
        lim = standoff + self.cfg.petoi.approach_extra + self.cfg.control.get("approach_skip_mm", 60)
        heading = math.atan2(p.y - obj_xy[1], p.x - obj_xy[0])
        stand = (obj_xy[0] + standoff * math.cos(heading), obj_xy[1] + standoff * math.sin(heading))
        return math.dist((p.x, p.y), obj_xy) <= lim and self._approach_clear((p.x, p.y), stand)

    def s_approach(self, t):
        c = self.world.get(self.ids["cylinder"])
        xy = None if c is None else (c.x, c.y)
        if self.path is None and self._close_enough(xy, self._grip_align_dist()):
            self.robot.stop()
            self.log.event(t, "PLAN", "already close to the cylinder: aligning directly (no path)")
            self.enter("ALIGN", t, "already close")
            return
        self._follow(t, xy, "cyl_ref", "ALIGN")

    def s_carry(self, t):
        cfg = self.cfg
        if self._cylinder_fell(t):
            return
        tgt = self.target_ref
        if self.floor_target_problem(tgt):
            self.fail(t, "Floor target is blocked or outside the field")
            return
        if self.path is None and self._close_enough(tgt, self._place_standoff()):
            self.robot.stop()
            self.log.event(t, "PLAN", "already close to the target: aligning directly (no path)")
            self.enter("ALIGN_TARGET", t, "already close")
            return
        self._follow(t, tgt, "target_ref", "ALIGN_TARGET")

    def _align(self, t, obj_xy, standoff, next_state, back_state):
        cfg, w = self.cfg, self.world
        c = cfg.control
        if self._pulse_busy(t):
            return
        p = w.get(self.ids["petoi"])
        if obj_xy is None or not w.seen_now(self.ids["petoi"]):
            self.robot.stop()
            self.status = "waiting for a clear view"
            return
        d = math.dist((p.x, p.y), obj_xy)
        err = heading_error_to(p, obj_xy)
        errd = math.degrees(err)
        derr = d - standoff
        if d > standoff + 1.8 * cfg.petoi.approach_extra + 60:
            self.retry(t, "drifted away during align", back_state)
            return
        self.status = f"align: dist err {derr:+.0f} mm, heading err {errd:+.0f} deg"
        tol_a, tol_d = cfg.petoi.grip_angle_tol, cfg.petoi.grip_pos_tol
        if self.view_block:
            self.view_block = False
            self.retry(t, "stand-off too close to the edge of the camera view", back_state)
            return
        self._adapt_step(errd, derr, tol_a, tol_d)
        if self.state == "ALIGN" and abs(errd) > tol_a:
            # Turning needs more room than the stand-off tolerance band gives: back off to a safe turning
            # distance first (run 8: stand-off band 172-184 mm, but turns were refused below 175 mm).
            turn_d = self._turn_clear_dist() + tol_d
            if d < max(standoff - tol_d, turn_d):
                self.align_cont = None
                back_to = max(standoff, turn_d + tol_d)
                self._pulse(t, "backward", self._step_time("back", back_to - d, c.align_back_speed,
                                                           c.align_back_startup))
                return
        cont_d = c.get("align_continuous_mm", 0)
        cont_a = c.get("align_continuous_deg", 0)
        # Far off: move continuously while the camera watches (short pulses barely start a gait,
        # the robot then only bobs up and down). Close: one measured step, stop, look again.
        if self.align_cont:
            if self.align_cont == "turn" and t - self.align_cont_t > c.get("align_continuous_turn_max_s", 1.2):
                self.align_cont = None                          # never turn blind for long: measure again
                self.pulse = ("stop", t, t + c.pulse_settle)
                self.robot.stop()
                return
            keep = (self.align_cont == "turn" and abs(errd) > 0.5 * cont_a) or \
                   (self.align_cont == "forward" and derr > 0.5 * cont_d and abs(errd) <= 2 * tol_a)
            if keep:
                if not self.drive(self.align_cmd, t):
                    self.align_cont = None
                return
            self.align_cont = None
            self.pulse = ("stop", t, t + c.pulse_settle)   # stop, let it settle, then measure
            self.robot.stop()
            return
        want = None
        if abs(errd) > tol_a:
            want = self.follower.turn_cmd(err)
        elif abs(derr) > tol_d:
            want = self._fwd_cmd() if derr > 0 else "backward"
        if want is not None and self._make_room(t, p, want):
            return
        if cont_a and abs(errd) > cont_a:
            self.align_cont, self.align_cmd = "turn", self.follower.turn_cmd(err)
            self.align_cont_t = t
            self.drive(self.align_cmd, t)
        elif abs(errd) > tol_a:
            self.align_last = ("turn", errd)
            self._pulse(t, self.follower.turn_cmd(err),
                        self._step_time("turn", abs(errd), c.get("align_turn_rate", 30), c.get("align_turn_startup", 0.1)))
        elif cont_d and derr > cont_d:
            self.align_cont, self.align_cmd = "forward", self._fwd_cmd()
            self.drive(self.align_cmd, t)
        elif abs(derr) > tol_d:
            if derr > 0:
                walk = self._fwd_cmd() == "forward"
                axis = "walk" if walk else "fwd"
                self.align_last = (axis, derr)
                dur = self._step_time(axis, derr, c.get("align_walk_speed" if walk else "align_fwd_speed", 80),
                                      c.get("align_walk_startup" if walk else "align_fwd_startup", 0.35))
            else:
                self.align_last = ("back", derr)
                dur = self._step_time("back", -derr, c.get("align_back_speed", 110), c.get("align_back_startup", 0.3))
            self._pulse(t, self._fwd_cmd() if derr > 0 else "backward", dur)
        else:
            self.robot.stop()
            self.log.event(t, "ALIGN", f"reached stand-off: dist {d:.0f} mm, heading err {math.degrees(err):+.1f} deg")
            self.enter(next_state, t)

    def _fwd_cmd(self):
        """Forward gait for the small align steps. The path itself is walked normally
        (approach_walk); the fine steps near an object crawl unless align_walk is true, because a
        single walk step lurches several cm and pushed the cylinder away (run15)."""
        carrying = self.state in ("HOME", "CARRY", "ALIGN_TARGET")
        c = self.cfg.control
        if self.state in ("ALIGN", "ALIGN_TARGET", "GRIP"):
            return "forward" if c.get("align_walk", False) else "slow_forward"
        if carrying:
            return "slow_forward" if c.get("carry_crawl", True) else "forward"
        return "forward" if c.get("approach_walk", True) else "slow_forward"

    def _step_time(self, axis, error, speed, startup):
        """Length of one align step: the gait's start-up time plus 80 % of the time needed to
        cover the error at the measured speed, times a gain learnt from the previous steps."""
        c = self.cfg.control
        dur = self.align_gain[axis] * (startup + 0.8 * error / speed)
        return min(c.get("pulse_max", 1.5), max(c.get("pulse_min", 0.2), dur))

    def _adapt_step(self, errd, derr, tol_a, tol_d):
        """After a step: shorter steps if it overshot, longer ones if it hardly moved."""
        if self.align_last is None:
            return
        axis, e0 = self.align_last
        self.align_last = None
        e1, tol = (errd, tol_a) if axis == "turn" else (derr, tol_d)
        g = self.align_gain[axis]
        if e0 * e1 < 0 and abs(e1) > tol:        # crossed over and now wrong the other way
            g *= 0.6
        elif abs(e1) > 0.75 * abs(e0):           # barely moved
            g *= 1.4
        self.align_gain[axis] = min(3.0, max(0.25, g))

    def _pulse_busy(self, t):
        """Run the current move-then-settle pulse. True while it is still going."""
        if not self.pulse:
            return False
        cmd, t_move, t_settle = self.pulse
        if t < t_move:
            if not self.drive(cmd, t):
                self.pulse = None
                self.status = self.safety_msg
        elif t < t_settle:
            self.robot.stop()
        else:
            self.pulse = None
        return True

    def _pulse(self, t, cmd, dur):
        self.pulse = (cmd, t + dur, t + dur + self.cfg.control.pulse_settle)
        if not self.drive(cmd, t):
            self.pulse = None

    def s_align(self, t):
        c = self.world.get(self.ids["cylinder"])
        self._align(t, None if c is None else (c.x, c.y), self._grip_align_dist(), "GRIP", "APPROACH")

    def _grip_align_dist(self):
        """Align this far from the cylinder: grip_standoff plus a last straight crawl
        (grip_final_mm). Closer than that the claw hides the cylinder from the camera."""
        return self.cfg.petoi.grip_standoff + self.cfg.petoi.get("grip_final_mm", 0)

    def _place_standoff(self):
        """Distance from the robot marker to the target at which the HELD cylinder sits on the target.
        The cylinder hangs 92-164 mm ahead of the marker depending on how it was gripped (runs 39/40:
        the fixed 139 mm left it 27-48 mm off, so the release check refused to open the claw).
        Falls back to petoi.place_standoff when nothing sensible was measured."""
        base = self.cfg.petoi.place_standoff
        d = self.held_dist
        if d is None or not self.cfg.petoi.get("place_standoff_measured", True):
            return base
        lo = self.cfg.petoi.get("place_offset_min_mm", 80)
        hi = self.cfg.petoi.get("place_offset_max_mm", 200)
        return d if lo <= d <= hi else base

    def _update_held_dist(self):
        """While carrying: smooth the measured marker -> cylinder distance (frozen once PLACE starts,
        because lowering the arm moves the cylinder)."""
        w, ids = self.world, self.ids
        p, c = w.get(ids["petoi"]), w.get(ids["cylinder"])
        if w.attach is None or p is None or c is None:
            return
        d = math.dist((p.x, p.y), (c.x, c.y))
        self.held_dist = d if self.held_dist is None else 0.9 * self.held_dist + 0.1 * d

    def s_align_target(self, t):
        self._align(t, self.target_ref, self._place_standoff(), "PLACE", "CARRY")

    def _fresh_pick_object(self, t):
        """Stop a pickup when the cylinder disappeared or shifted under the claw."""
        c = self.world.get(self.ids["cylinder"], self.cfg.safety.get("pick_object_max_age_s", 0.4))
        if c is None:
            self.fail(t, "Pickup stopped: cylinder not recently visible")
            return None
        if (self.final_xy is not None and c.seen and
                math.dist((c.x, c.y), self.final_xy) > self.cfg.safety.get("pick_object_motion_mm", 12)):
            self.fail(t, "Pickup stopped: cylinder moved during final approach")
            return None
        return c

    def s_grip(self, t):
        w, ids, cfg = self.world, self.ids, self.cfg
        final = cfg.petoi.get("grip_final_mm", 0)
        if self.sub is None and final > 0:
            c = w.get(ids["cylinder"], cfg.safety.get("pick_object_max_age_s", 0.4))
            if c is None:
                self.fail(t, "Pickup stopped: cylinder not recently visible")
                return
            self.final_xy = (c.x, c.y)
            self.final_steps = 0
            self.align_last = None
            self.align_gain["fwd"] = self.align_gain["walk"] = 1.0
            self.sub, self.sub_t = "final", t
        if self.sub == "final":
            # Never keep driving toward a saved position after the cylinder moves or disappears.
            if self._fresh_pick_object(t) is None:
                return
            if self._pulse_busy(t):
                return
            p = w.get(ids["petoi"])
            if p is None or not w.seen_now(ids["petoi"]) or self.final_xy is None:
                self.robot.stop()
                self.status = "waiting for a clear view"
                return
            err = math.dist((p.x, p.y), self.final_xy) - cfg.petoi.grip_standoff
            self._adapt_step(0.0, err, 180.0, cfg.petoi.get("grip_final_tol", 8))
            self.status = f"last approach: {err:+.0f} mm to go"
            tol = cfg.petoi.get("grip_final_tol", 8)
            yaw = abs(math.degrees(heading_error_to(p, self.final_xy)))
            if err < -tol or yaw > cfg.petoi.get("grip_final_yaw_tol", cfg.petoi.grip_angle_tol):
                self.robot.stop()
                self.retry(t, f"last approach out of tolerance ({err:+.0f} mm, {yaw:.1f} deg)", "ALIGN")
                return
            if err <= tol:
                self.robot.stop()
                self.log.event(t, "GRIP", f"last approach done: {err:+.0f} mm from the grip distance, "
                                          f"{self.final_steps} steps")
                self.sub, self.sub_t = "final_settle", t
                return
            if not cfg.petoi.get("grip_final_drive_enabled", True):
                self.fail(t, "Final pickup crawl disabled: stage the cylinder at the measured pickup distance")
                return
            if self.final_steps >= cfg.petoi.get("grip_final_max_steps", 6):
                self.robot.stop()
                self.retry(t, "last approach reached its step limit", "ALIGN")
                return
            cc = cfg.control
            cmd = self._fwd_cmd()
            walk = cmd == "forward"
            axis = "walk" if walk else "fwd"
            self.align_last = (axis, err)
            dur = self._step_time(axis, err, cc.get("align_walk_speed" if walk else "align_fwd_speed", 80),
                                  cc.get("align_walk_startup" if walk else "align_fwd_startup", 0.35))
            dur = min(dur, cfg.petoi.get("grip_final_pulse_max_s", 0.45))
            self.final_steps += 1
            self._pulse(t, cmd, dur)
            return
        if self.sub == "final_settle":
            if self._fresh_pick_object(t) is None:
                return
            if t - self.sub_t < cfg.control.pulse_settle:
                return
            p = w.get(ids["petoi"])
            if p is None or not p.seen:
                return
            dist_err = math.dist((p.x, p.y), self.final_xy) - cfg.petoi.grip_standoff
            if (abs(dist_err) > cfg.petoi.get("grip_final_tol", 8)
                    or abs(heading_error_to(p, self.final_xy)) >
                    math.radians(cfg.petoi.get("grip_final_yaw_tol", cfg.petoi.grip_angle_tol))):
                self.retry(t, "Petoi moved outside grip tolerance while settling", "ALIGN")
                return
            self.sub = None
        if self.sub is None:
            if self._fresh_pick_object(t) is None:
                return
            p = w.get(ids["petoi"])
            if p is None or not p.seen:
                return
            c = w.get(ids["cylinder"])
            manip_xy = (c.x, c.y) if c is not None else self.final_xy
            danger = self._manip_danger(p, self._floor_obstacles(), manip_xy)
            if danger or self._pocketbot_danger(p, "turn_left"):
                self.robot.stop()
                self.status = (danger + ": move it or choose the other cup") if danger else "Waiting for clearance around the claw"
                self._log_refusal(t, "pick", danger)
                return
            self.manip_obstacles, self.manip_xy = list(self._floor_obstacles()), manip_xy
            if self.robot.skill("pick") is False:
                self.fail(t, "Petoi could not start the pick skill")
                return
            self.sub, self.sub_t = "picking", t
            self.status = "gripping (pick skill)"
            return
        if self.sub == "picking":
            if t - self.sub_t < cfg.commands.pick_duration or getattr(self.robot, "busy", False):
                return
            if getattr(self.robot, "skill_ok", None) is False:
                self.fail(t, "Petoi pick skill was interrupted")
                return
            if not cfg.control.grip_check:
                return self._gripped(t, "not checked (grip_check off)")
            p, c = w.get(ids["petoi"]), w.get(ids["cylinder"], 0.3)
            self.grip_ref = ((p.x, p.y) if p else None, (c.x, c.y) if c else None)
            if p is not None and self.would_leave_view(p, "backward"):
                self.fail(t, "No room to verify the grip inside the camera view")
                return
            self.sub, self.sub_t = "check_back", t
            return
        if self.sub == "check_back":
            if t - self.sub_t < cfg.control.grip_check_time:
                self.status = "grip check: walking back"
                if not self.drive("backward", t):
                    self.view_block = False
                    self.sub_t = t - cfg.control.grip_check_time   # end the check here
                return
            self.robot.stop()
            self.sub, self.sub_t = "check_settle", t
            return
        if self.sub == "check_settle":
            if t - self.sub_t < cfg.control.pulse_settle:
                return
            p, c = w.get(ids["petoi"]), w.get(ids["cylinder"], 0.3)
            p0, c0 = self.grip_ref
            if p is None or p0 is None:
                self.fail(t, "Grip unverified: Petoi not visible")
                return
            mp = math.dist(p0, (p.x, p.y))
            if c is None or c0 is None:
                self.fail(t, "Grip unverified: cylinder hidden by the arm")
                return
            if mp < 20:
                self.fail(t, f"Grip unverified: Petoi moved only {mp:.0f} mm")
                return
            mc = ((c.x - c0[0]) * (p.x - p0[0]) + (c.y - c0[1]) * (p.y - p0[1])) / mp
            # gripped: the cylinder moved with the robot, so its distance to the robot hardly grew.
            # A lifted cylinder looks like it moved a bit less than the robot (the claw hides part of
            # it): run35 gripped at 72 %, run11 missed at 61 %.
            gap = math.dist((p.x, p.y), (c.x, c.y)) - math.dist(p0, c0)
            if mc >= cfg.control.get("grip_follow_ratio", 0.65) * mp and gap <= 0.6 * mp:
                return self._gripped(t, f"cylinder followed ({mc:.0f} of {mp:.0f} mm, distance +{gap:.0f} mm)")
            self.log.event(t, "GRIP", f"missed: cylinder moved {mc:.0f} mm, Petoi {mp:.0f} mm, distance +{gap:.0f} mm")
            self.retry(t, "grip missed", "ALIGN")

    def _gripped(self, t, how):
        cfg, ids = self.cfg, self.ids
        self.log.event(t, "GRIP", f"gripped, {how}")
        self.world.attach_to(ids["cylinder"], ids["petoi"])
        self.held_dist = None                      # measured again from the first carrying frames
        if self.world.attach is not None:
            self.held_dist = math.hypot(self.world.attach[2], self.world.attach[3])
            self.log.event(t, "GRIP", f"cylinder hangs {self.held_dist:.0f} mm ahead of the marker "
                                      f"(put-down distance follows this)")
        self.world.set_height(ids["cylinder"], cfg.markers.cylinder.get("carry_height", cfg.markers.cylinder.height + 40))
        home = cfg.control.get("return_to_base", True) and self.base_xy is not None
        self.enter("HOME" if home else "CARRY", t)

    def s_place(self, t):
        cfg, ids, w = self.cfg, self.ids, self.world
        if self.sub is None:
            # stand still first, so the cylinder hangs still in the claw before it is released
            self.robot.stop()
            self.sub, self.sub_t = "still", t
            self.status = "standing still before putting down"
            return
        if self.sub == "still":
            if t - self.sub_t < cfg.control.get("place_still_time", 1.5):
                return
            p = w.get(ids["petoi"])
            if p is None or not p.seen:
                return
            if self.floor_target_problem(self.target_ref):
                self.fail(t, "Floor target is blocked or outside the field")
                return
            if (abs(math.dist((p.x, p.y), self.target_ref) - self._place_standoff()) > cfg.petoi.grip_pos_tol
                    or abs(heading_error_to(p, self.target_ref)) > math.radians(cfg.petoi.grip_angle_tol)):
                self.retry(t, "Petoi moved outside placement tolerance", "ALIGN_TARGET")
                return
            danger = self._manip_danger(p, self._floor_obstacles(), self.target_ref)
            if danger or self._pocketbot_danger(p, "turn_left"):
                self.robot.stop()
                self.status = (danger + ": move it") if danger else "Waiting for clearance around the claw"
                self._log_refusal(t, "put-down", danger)
                return
            self.manip_obstacles, self.manip_xy = list(self._floor_obstacles()), self.target_ref
            if self.robot.skill("place", verify_release=True) is False:
                self.fail(t, "Petoi could not start the floor-place skill")
                return
            w.set_height(ids["cylinder"], cfg.markers.cylinder.height)
            self.sub, self.sub_t = "placing", t
            self.release_ok_since = None
            self.status = "placing (put skill)"
            return
        if self.sub == "placing":
            if getattr(self.robot, "floor_release_pending", False):
                ok, info = self._placement_checks()
                self.check_info = info
                self.status = "Checking upright position before release"
                if not ok:
                    self.release_ok_since = None
                elif self.release_ok_since is None:
                    self.release_ok_since = t
                elif t - self.release_ok_since >= cfg.floor_place.get("release_check_s", 0.4):
                    self.robot.confirm_floor_release()
                return
            if t - self.sub_t < cfg.commands.place_duration or getattr(self.robot, "busy", False):
                return
            if getattr(self.robot, "skill_ok", None) is False:
                info = self.check_info or {}
                blocked = [k for k in ("pos_ok", "still", "upright") if info.get(k) is False] or ["no check data"]
                self.log.event(t, "PLACE", f"release refused: {', '.join(blocked)} {info}")
                self.fail(t, f"Floor release did not complete: {', '.join(blocked)} "
                             f"(cylinder {info.get('dist_mm', '?')} mm from the target)")
                return
            w.detach()
            self.ok_since = None
            self.enter("CHECK", t)

    def _placement_checks(self):
        cfg, ids, w = self.cfg, self.ids, self.world
        c = w.get(ids["cylinder"], 0.3)
        info = {"cylinder_seen": c is not None and c.seen}
        if c is None or not c.seen or self.target_ref is None:
            return False, info
        d = math.dist((c.x, c.y), self.target_ref)
        info["dist_mm"] = round(d, 1)
        info["pos_ok"] = d <= cfg.success.position_tol
        info["still"] = c.speed <= cfg.success.get("max_speed_mm_s", 12)
        info["upright"] = False
        if w.cylinder_shape is not None and not self.cyl_floor_size:
            roundness = w.cylinder_shape[0]                  # no reference size: round from above = upright
            info["roundness"] = round(roundness, 2)
            info["upright"] = roundness >= cfg.success.get("min_roundness", 0.72)
        elif w.cylinder_shape is not None and self.cyl_floor_size:
            roundness, size = w.cylinder_shape
            ratio = size / self.cyl_floor_size
            info["roundness"] = round(roundness, 2)
            info["size_ratio"] = round(ratio, 2)
            info["upright"] = (roundness >= cfg.success.get("min_roundness", 0.72)
                               and cfg.success.get("min_size_ratio", 0.65) <= ratio <= cfg.success.get("max_size_ratio", 1.45))
        return info["pos_ok"] and info["still"] and info["upright"], info

    def s_check(self, t):
        self.robot.stop()
        ok, info = self._placement_checks()
        self.check_info = info
        self.status = "checking floor placement: " + ", ".join(f"{k}={v}" for k, v in info.items())
        if ok:
            if self.ok_since is None:
                self.ok_since = t
            if t - self.ok_since >= self.cfg.success.hold_s:
                self.result = "SUCCESS"
                self.status = "SUCCESS: cylinder upright on floor target"
                self.log.event(t, "RESULT", f"SUCCESS {info}")
                home = self.cfg.control.get("return_to_base", True) and self.base_xy is not None
                self.enter("RETURN" if home else "DONE", t)
        else:
            self.ok_since = None

    def _check_timeout(self, t):
        _, info = self._placement_checks()
        self.log.event(t, "CHECK", f"failed checks {info}")
        self.fail(t, f"Floor placement could not be verified {info}")
