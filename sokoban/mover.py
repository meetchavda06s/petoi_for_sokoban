"""Petoi control: walk around the OUTSIDE of the field, pick the cup at one node, put it on another.

move_cup(src, dst) -> {"status": "done"} or {"status": "failed", "reason": "..."}.
Nodes are (row, col). The camera is the only sensor: the route is planned once per leg, the walk is
steered at camera rate, and everything near a cup is done in short bursts (walk, stop, look again).
"""
import json
import math
import os
import threading
import time
import traceback

from . import config, plan
from .log import log
from .robot import put_down, shut_claw, hold_arm


class Aborted(Exception):
    pass


class Failed(Exception):
    pass


def wrap_deg(a):
    return (a + 180.0) % 360.0 - 180.0


class Petoi:
    def __init__(self, cfg, field, scene, robot):
        self.cfg, self.field, self.scene, self.robot = cfg, field, scene, robot
        self.c, self.pc, self.cc = cfg.control, cfg.petoi, cfg.cups
        self.abort = threading.Event()
        self.busy = threading.Lock()
        self.status = "idle"
        self.path = []                 # route being walked (for the display)
        self.speed = float(self.c.walk_mm_s)       # learned from every forward burst
        self.turn_rate = float(self.c.turn_deg_s)  # learned from every spin burst
        self.creep = float(self.c.creep_mm_s)
        self._deadline = math.inf
        self._arm_held = False
        self._target, self._carrying = None, False   # for the footprint guard

    # ------------------------------------------------------------------ small helpers
    def _check(self):
        if self.abort.is_set():
            raise Aborted()
        if time.monotonic() > self._deadline:
            raise Failed("move timed out")

    def _sleep(self, s):
        t_end = time.monotonic() + s
        while time.monotonic() < t_end:
            self._check()
            time.sleep(min(0.05, max(0.0, t_end - time.monotonic())))

    def _say(self, msg):
        self.status = msg
        log(f"[petoi] {msg}")

    def _pose(self):
        """Newest Petoi pose (x, y, heading deg). Stops the robot and waits while the marker is not seen."""
        t_lost = None
        while True:
            self._check()
            pose, age, *_ = self.scene.snapshot()
            if pose and age <= self.c.pose_max_age_s:
                return pose[0], pose[1], math.degrees(pose[2])
            self.robot.stop()
            if t_lost is None:
                log(f"[petoi] marker not seen for {age:.1f} s: standing still")
            t_lost = t_lost or time.monotonic()
            if time.monotonic() - t_lost > self.c.lost_fail_s:
                raise Failed("Petoi marker lost")
            time.sleep(0.05)

    def _pose_avg(self, n=6):
        """Average of several fresh pictures of the standing robot (one marker reading is noisy by a few degrees)."""
        pts, last = [], -1.0
        t_end = time.monotonic() + 1.0
        while len(pts) < n and time.monotonic() < t_end:
            self._check()
            pose, age, _, stamp, _ = self.scene.snapshot()
            if pose and stamp != last and age <= self.c.pose_max_age_s:
                pts.append(pose)
                last = stamp
            time.sleep(0.02)
        if not pts:
            return self._pose()
        x = sum(p[0] for p in pts) / len(pts)
        y = sum(p[1] for p in pts) / len(pts)
        th = math.atan2(sum(math.sin(p[2]) for p in pts), sum(math.cos(p[2]) for p in pts))
        return x, y, math.degrees(th)

    def _cups(self):
        return self.scene.snapshot()[2]

    def _cup_at(self, node, tol):
        """Measured (x, y) of the cup standing within tol of the node, or None."""
        near = [(math.dist((x, y), node), (x, y)) for x, y, _, _ in self._cups()]
        near = [n for n in near if n[0] <= tol]
        return min(near)[1] if near else None

    def _err(self, pose, p):
        """Heading error to point p in degrees; > 0 = the heading has to increase."""
        return wrap_deg(math.degrees(math.atan2(p[1] - pose[1], p[0] - pose[0])) - pose[2])

    def _turn_name(self, err, spin=False):
        """Gait that changes the heading in the wanted direction (the camera frame may be mirrored).
        spin=True turns on the spot (used near cups); False walks an arc (used on the route)."""
        flip = bool(self.scene.calib.mirrored) ^ bool(self.c.swap_turn)
        increase = "right" if flip else "left"
        decrease = "left" if flip else "right"
        name = increase if err > 0 else decrease
        return "spin_" + name if spin else name

    def _stop(self):
        self.robot.stop()
        self._sleep(self.c.settle_s)
        self.scene.wait_frame_after(time.monotonic())

    def _prepare_walk(self):
        if self.cfg.commands.get("carry_pose"):
            self.robot.do("carry_pose", 0.3, echo=False)
            self._arm_held = True

    def _free_arm(self, force=False):
        """Give the arm back to the firmware (bare "i", then kbalance folds it to the standing pose). Needed
        before every pick: after a manual put-down (even in an earlier program run) kpickF starts with the claw
        raised and pushes the cup away. force: do it even if this run did not move the arm by hand."""
        if self._arm_held or force:
            self.robot.do("free_arm", 0.5, echo=False)
            self.robot.do("stop", self.cfg.get("slow_put", {}).get("arm_release_s", 1.5), echo=False)
            self._arm_held = False

    # ------------------------------------------------------------------ obstacles and routes
    def _front(self, carrying):
        """Marker centre -> farthest point in front (claw tip, or the front of the cup in the claw)."""
        return self.pc.carry_front_mm if carrying else self.pc.front_reach_mm

    def _circles(self, carrying, pose, exclude=None):
        """Every cup (on the paper too: the Petoi may walk between them) and every other robot, as
        (x, y, R_pass, R_turn): R_pass = its radius + half the robot's width + clearance (walking past),
        R_turn = its radius + the robot's front reach + clearance (turning on the spot next to it).
        exclude: the cup to be picked (the robot walks up to it)."""
        r, clr, hw, fr = self.cc.radius, self.pc.clearance_mm, self.pc.half_width_mm, self._front(carrying)
        out = []
        for x, y, _, _ in self._cups():
            if carrying and math.dist((x, y), pose[:2]) < self.pc.pick_reach_mm + 40:
                continue                                     # the cup in the claw
            if exclude and math.dist((x, y), exclude) < self.cc.snap_mm:
                continue
            out.append((x, y, r + hw + clr, r + fr + clr))
        ro = self.pc.other_robot_mm                          # other robots (lab 2026-12-19: walked into the other team's Petoi)
        for x, y in self._others():
            out.append((x, y, ro + hw + clr, ro + fr + clr))
        return out

    def _others(self):
        f = getattr(self.scene, "other_robots", None)
        return f(self.c.other_max_age_s) if f else []

    def _on_floor(self, p):
        lim = self.pc.get("floor_mm")
        return not lim or (lim[0] <= p[0] <= lim[2] and lim[1] <= p[1] <= lim[3])

    def _directions(self, rc):
        """Directions (unit vectors, node -> robot) the robot may come from: all around (petoi.approach_dirs),
        or only straight out of the paper's sides when the field must not be entered."""
        if not self.pc.get("cross_field", True):
            return self.field.normals(rc)
        k = int(self.pc.approach_dirs)
        return [(round(math.cos(2 * math.pi * i / k), 6), round(math.sin(2 * math.pi * i / k), 6)) for i in range(k)]

    def _approach_ok(self, node, n, reach, circles):
        """Standing spot and the line in to the node are free: the body walks pre-spot -> spot (R_pass), turns
        at the pre-spot (R_turn), and the claw reaches on from the spot to the node (claw_half_mm)."""
        pre = self.field.spot_xy(node, n, reach, self.pc.slow_zone_mm)
        spot = self.field.spot_xy(node, n, reach)
        claw = self.cc.radius + self.pc.claw_half_mm + self.pc.clearance_mm
        for c in circles:
            # turning at the pre-spot keeps R_turn; where the walk really stops (within waypoint_last_tol_mm) every
            # turn is checked against the robot's outline by the footprint guard (_safe_gait)
            if math.dist(pre, c[:2]) < plan.turn_r(c) or plan.seg_hits_circle(pre, spot, c[:3]) \
                    or plan.seg_hits_circle(spot, node, (c[0], c[1], claw)):
                return False
        return True

    def _route_to_node(self, rc, reach, carrying, pose=None, strict=True, only=None):
        """(path, goal, direction): shortest route from `pose` to the point `slow_zone` before the standing spot
        of node rc, over all free approach directions. None if there is no route and not strict (while walking
        the old route is kept for a moment then)."""
        pose = pose or self._pose()
        node = self.field.xy(rc)
        circles = self._circles(carrying, pose, exclude=None if carrying else node)
        dirs = [only] if only else self._directions(rc)
        best, off_floor, blocked = None, 0, 0
        for n in dirs:
            pre = self.field.spot(rc, n, reach, self.pc.slow_zone_mm)
            if not self._on_floor(self.field.spot(rc, n, reach)) or not self._on_floor(pre):
                off_floor += 1                             # that side has no floor (glass edge, wall)
                continue
            if not self._approach_ok(node, n, reach, circles):
                blocked += 1                               # another cup in the way of the body or the claw
                continue
            path = plan.route(pose[:2], pre, circles, None, bounds=self.pc.get("floor_mm"))
            if path is None:
                continue
            L = plan.length(pose[:2], path)
            if best is None or L < best[0]:
                best = (L, path, pre, n)
        if best is None:
            if not strict:
                return None
            if off_floor == len(dirs):
                raise Failed(f"node {rc} is too close to the glass edge: the Petoi has no floor to stand on "
                             f"(floor limit petoi.floor_mm). Move the paper away from the edge, or pick another node")
            raise Failed(f"no route to a standing spot at node {rc} ({off_floor} directions off the floor, "
                         f"{blocked} blocked by other cups)")
        return best[1], best[2], best[3]

    # ------------------------------------------------------------------ walking
    def _drive(self, plan_fn, carrying=False):
        """Walk to the goal of plan_fn with live planning: every replan_s the shortest collision-free route is
        planned again from where the robot really stands, and the robot steers to its first waypoint. So drift,
        arcs and a nudged cup are corrected within a second and no corner is ever circled.
        plan_fn(pose, strict) -> (path, goal) or None. Ends within waypoint_last_tol_mm of the goal.
        A spin on the spot stops early (spin_off_deg): camera and gait lag, so running on to 5 deg overshoots."""
        if self._arm_held:                       # after a put-down the arm is held up by hand: gaits need it back
            self._free_arm()
            self.robot.arm_up = False
        self._prepare_walk()
        c, turning = self.c, None
        pose = self._pose()
        path, goal = plan_fn(pose, True)[:2]
        log("[petoi] route %d mm: %s" % (plan.length(pose[:2], path),
                                         " -> ".join(f"({x:.0f},{y:.0f})" for x, y in path)))
        now = time.monotonic()
        t_plan = t_log = t_best = now
        t_noroute, key, best = None, None, 0.0
        watch = (None, None, now)               # (gait, pose, since): a gait that does not move the robot is resent
        t_end = now + max(60.0, 8.0 * plan.length(pose[:2], path) / self.speed + 30.0)
        while True:
            self._check()
            now = time.monotonic()
            if now > t_end:
                raise Failed("stuck on the way to the target")
            pose = self._pose()
            if now - t_plan >= c.replan_s:
                t_plan, new = now, plan_fn(pose, False)
                if new:
                    path, goal, t_noroute = new[0], new[1], None
                else:
                    t_noroute = t_noroute or now
                    if now - t_noroute > c.noroute_s:
                        raise Failed("no collision-free route from where the Petoi stands")
            while len(path) > 1 and math.dist(pose[:2], path[0]) < c.waypoint_tol_mm:
                path = path[1:]                                   # corner reached
            self.path = list(path)
            wp = path[0]
            tol = c.waypoint_last_tol_mm if len(path) == 1 else c.waypoint_tol_mm
            d = math.dist(pose[:2], wp)
            k = (round(wp[0] / 10), round(wp[1] / 10))
            if k != key:
                key, best, t_best = k, d, now
            elif d < best - 10:
                best, t_best = d, now
            if d < tol or (d < 1.7 * tol and now - t_best > c.orbit_s):     # reached, or circling next to it
                if len(path) == 1:
                    break
                path = path[1:]
                continue
            err = self._err(pose, wp)
            if turning and abs(err) < (c.spin_off_deg if turning.startswith("spin") else c.turn_off_deg):
                turning = None
            if abs(err) > c.spin_above_deg:
                if not (turning and turning.startswith("spin")):
                    turning = self._turn_name(err, spin=True)       # far off: turn on the spot, never walk an arc
                elif self._turn_name(err, spin=True) != turning and abs(err) > c.spin_above_deg + 20:
                    turning = self._turn_name(err, spin=True)       # clearly the other way round: switch
            elif turning is None and abs(err) > c.turn_on_deg:
                turning = self._turn_name(err)                      # slightly off: correct with an arc
            near_other = any(math.dist(pose[:2], o) < c.slow_near_robot_mm for o in self._others())
            if math.dist(pose[:2], goal) < c.slow_radius_mm or near_other:
                # careful: short step, stand, look again. No arcs here (an arc also walks ~16 cm forward), and a
                # forward step covers at most half the distance left: the picture lags the robot (lab 2026-12-19:
                # it overshot by 11 cm and the claw reached over the cup)
                g = self._turn_name(err, spin=True) if abs(err) > c.turn_on_deg else "forward"
                safe = self._safe_gait(pose, g, carrying)
                if safe is None:
                    raise Failed("every move from here would touch another cup or robot")
                secs = c.spin_min_s if safe.startswith("spin") else (
                    0.6 if safe == "back" else min(c.slow_burst_s, c.gait_lag_s + 0.5 * d / self.speed))
                self._burst(safe, secs)
                turning, t_plan = None, 0.0                   # look again and plan again at once
                continue
            gait = self._safe_gait(pose, turning or "forward", carrying)
            if gait != (turning or "forward"):
                self._stop()
                if gait is None:
                    raise Failed("every move from here would touch another cup or robot")
                self._burst(gait, c.spin_min_s if gait.startswith("spin") else 0.6)
                turning, t_plan = None, 0.0
                continue
            self.robot.command(gait)
            if gait != watch[0]:
                watch = (gait, pose, now)
            elif now - watch[2] > c.stall_s:
                moved = math.dist(pose[:2], watch[1][:2])
                turned = abs(wrap_deg(pose[2] - watch[1][2]))
                if moved < 15 and turned < 5:   # lab 2026-12-19: kvtR lost, robot stood still 25 s, then "stuck"
                    log(f"[walk] {gait} did not move the robot for {c.stall_s:.0f} s: sending it again")
                    self.robot.resend()
                watch = (gait, pose, now)
            if now - t_log > 2.0:
                t_log = now
                log(f"[walk] {len(path)} waypoint(s) left, next {d:.0f} mm, goal {math.dist(pose[:2], goal):.0f} mm, "
                    f"heading error {err:+.0f} deg -> {turning or 'forward'}")
            time.sleep(1.0 / c.rate_hz)
        self.path = []
        self._stop()

    def _go(self, rc, reach, carrying):
        """The side of the node is chosen once (shortest route); live planning then keeps to it. Switching sides
        each second made the robot turn back and forth (lab 2026-12-19, corner node (4, 0))."""
        side = []

        def route(pose, strict):
            r = self._route_to_node(rc, reach, carrying, pose, strict, only=side[0] if side else None)
            if r is None and side and not strict:
                r = self._route_to_node(rc, reach, carrying, pose, False)    # that side is blocked now: any side
                if r:
                    side[0] = r[2]
            elif r and not side:
                side.append(r[2])
            return r
        self._drive(route, carrying)
        return side[0] if side else None

    def _burst(self, name, secs):
        """One short gait burst, then stand still and look again. Learns the real speed."""
        p0 = self._pose_avg()
        self.robot.command(name)
        self._sleep(secs)
        self._stop()
        p1 = self._pose_avg()
        lag = self.c.gait_lag_s
        if secs >= 0.3 + lag:
            secs -= lag                       # a gait needs ~lag s to get going: speed = distance / moving time
            if name == "forward":
                self.speed = min(250.0, max(10.0, 0.5 * self.speed + 0.5 * math.dist(p0[:2], p1[:2]) / secs))
            elif name == "creep":
                self.creep = min(150.0, max(5.0, 0.5 * self.creep + 0.5 * math.dist(p0[:2], p1[:2]) / secs))
            elif name in ("spin_left", "spin_right"):
                rate = abs(wrap_deg(p1[2] - p0[2])) / secs
                self.turn_rate = min(120.0, max(5.0, 0.5 * self.turn_rate + 0.5 * rate))
        return p1

    def _held_cup(self):
        """(forward, sideways) mm of the cup in the claw relative to the marker (left = +), or None if not seen."""
        pose = self._pose_avg()
        hx, hy = math.cos(math.radians(pose[2])), math.sin(math.radians(pose[2]))
        best = None
        for x, y, _, _ in self._cups():
            dx, dy = x - pose[0], y - pose[1]
            f, side = dx * hx + dy * hy, -dx * hy + dy * hx
            if 60 < f < 300 and abs(side) < 80 and (best is None or math.hypot(f, side) < math.hypot(*best)):
                best = (f, side)
        return best

    # ------------------------------------------------------------------ footprint guard (DWA-style check)
    def _footprint(self, carrying):
        """The robot outline in its own frame (x forward, y left), as rectangles (x0, x1, y0, y1):
        the body with the legs, and the arm with the claw (or the cup in it) in front."""
        pc = self.pc
        return [(-pc.rear_mm, pc.body_front_mm, -pc.half_width_mm, pc.half_width_mm),
                (pc.body_front_mm, self._front(carrying), -pc.claw_half_mm, pc.claw_half_mm)]

    def _poses_of(self, pose, gait):
        """Where the next short piece of this gait takes the robot (several poses, so the sweep is covered)."""
        x, y, h = pose
        c = self.c
        flip = bool(self.scene.calib.mirrored) ^ bool(c.swap_turn)
        inc = "right" if flip else "left"                     # the gait that increases the heading
        out = []
        if gait in ("forward", "creep", "back", "back_free"):
            ahead = c.guard_ahead_mm if gait in ("forward", "creep") else -c.guard_ahead_mm
            for k in range(1, 5):
                d = ahead * k / 4
                out.append((x + d * math.cos(math.radians(h)), y + d * math.sin(math.radians(h)), h))
        elif gait.startswith("spin_") or gait in ("left", "right"):
            sign = 1 if gait.endswith(inc) else -1
            for k in range(1, 5):
                a = h + sign * c.guard_turn_deg * k / 4
                d = 0.0 if gait.startswith("spin_") else c.guard_ahead_mm * k / 4    # an arc also walks forward
                out.append((x + d * math.cos(math.radians(a)), y + d * math.sin(math.radians(a)), a))
        return out

    def _hits(self, pose, gait, carrying):
        """(x, y) of the first cup or robot the outline would touch during the next piece of `gait`, or None.
        The cup being picked (self._target) and the cup in the claw are not obstacles."""
        r, clr = self.cc.radius, self.pc.clearance_mm
        obs = []
        for x, y, _, _ in self._cups():
            if carrying and math.dist((x, y), pose[:2]) < self.pc.pick_reach_mm + 40:
                continue
            if self._target and math.dist((x, y), self._target) < self.cc.snap_mm:
                continue
            obs.append((x, y, r + clr))
        obs += [(x, y, self.pc.other_robot_mm + clr) for x, y in self._others()]
        rects = self._footprint(carrying)
        for px, py, ph in [pose] + self._poses_of(pose, gait):
            ch, sh = math.cos(math.radians(ph)), math.sin(math.radians(ph))
            for ox, oy, R in obs:
                lx, ly = (ox - px) * ch + (oy - py) * sh, -(ox - px) * sh + (oy - py) * ch
                for x0, x1, y0, y1 in rects:
                    if math.hypot(max(x0 - lx, 0.0, lx - x1), max(y0 - ly, 0.0, ly - y1)) < R:
                        return (ox, oy)
        return None

    def _safe_gait(self, pose, gait, carrying):
        """The gait itself if it touches nothing; else the other turn direction, or 'back', or None (stand)."""
        if not self._hits(pose, gait, carrying):
            return gait
        hit = self._hits(pose, gait, carrying)
        alt = []
        if gait.startswith("spin_"):
            alt.append("spin_right" if gait == "spin_left" else "spin_left")   # turn the long way round
        alt.append("back")
        for g in alt:
            if not self._hits(pose, g, carrying):
                log(f"[guard] {gait} would touch the object at ({hit[0]:.0f},{hit[1]:.0f}): {g} instead")
                return g
        log(f"[guard] {gait} would touch the object at ({hit[0]:.0f},{hit[1]:.0f}) and so would every way out: standing")
        return None

    def _final(self, target, reach, heading_tol=None):
        """Short bursts until the marker is `reach` from target and faces it. Logs every step."""
        c = self.c
        htol = heading_tol or self.pc.heading_tol_deg
        for k in range(c.max_steps):
            pose = self._pose_avg()
            rem = math.dist(pose[:2], target) - reach
            err = self._err(pose, target)
            tol = htol if rem < 80 else 2 * htol   # far away a few degrees do not matter
            if abs(err) > 30 and rem < 40:
                name, secs = "back", 0.6          # too close to turn: the claw would sweep over the cup (lab 2026-12-19)
            elif abs(err) > tol:
                name = self._turn_name(err, spin=True)
                secs = min(c.burst_max_s, max(c.spin_min_s, 0.8 * abs(err) / self.turn_rate))
            elif rem > self.pc.reach_tol_mm and rem < c.creep_zone_mm:
                name, secs = "creep", min(c.burst_max_s, max(c.creep_min_s, c.gait_lag_s + 0.7 * rem / self.creep))
            elif rem > self.pc.reach_tol_mm:
                name, secs = "forward", min(c.burst_max_s, c.gait_lag_s + 0.6 * rem / self.speed)
            elif rem < -1.5 * self.pc.reach_tol_mm:
                name, secs = "back", min(c.burst_max_s, c.gait_lag_s + 0.6 * -rem / (0.8 * self.speed))
            else:
                self._say(f"in position: {rem:+.0f} mm, heading error {err:+.1f} deg")
                return
            safe = self._safe_gait(pose, name, self._carrying)
            if safe is None:
                raise Failed("every move from here would touch another cup or robot")
            if safe != name:
                name, secs = safe, (0.6 if safe == "back" else secs)
            log(f"[final] step {k}: {rem:+.0f} mm to go, heading error {err:+.1f} deg -> {name} {secs:.2f} s")
            self._burst(name, secs)
        raise Failed("could not reach the grasp position")

    # ------------------------------------------------------------------ pick and place
    def _pick(self, rc):
        node, reach = self.field.xy(rc), self.pc.pick_reach_mm
        for attempt in range(1, self.c.pick_tries + 1):
            cup = self._cup_at(node, self.cc.snap_mm)
            if cup is None:
                raise Failed(f"cup not at node {rc}")
            self._target, self._carrying = node, False
            self._say(f"walking to node {rc} (pick, try {attempt})")
            self._go(rc, reach, False)
            self._say("final approach")
            self._final(cup, reach)
            self._free_arm(force=True)
            self._say("pick")
            self.robot.do("pick", self.cfg.commands.pick_wait_s)
            self._burst("back", self.c.backoff_s)
            held = any(math.dist((x, y), self._pose()[:2]) < reach + 40 for x, y, _, _ in self._cups())
            if self._cup_at(node, self.cc.snap_mm) is None and held:
                held = self._held_cup()
                if held:
                    log(f"[petoi] held cup: {held[0]:.0f} mm forward, {held[1]:+.0f} mm sideways of the marker")
                self._say("cup picked")
                return
            near = [(round(x), round(y)) for x, y, _, _ in self._cups() if math.dist((x, y), node) < 300]
            log(f"[petoi] pick missed: node {tuple(round(v) for v in node)}, cups within 300 mm {near}, "
                f"robot at {tuple(round(v) for v in self._pose()[:2])}")
            self._say("pick missed")
        raise Failed(f"pick missed at node {rc}")

    def _place(self, rc):
        node, reach = self.field.xy(rc), self.pc.place_reach_mm
        self._target, self._carrying = None, True
        self._say(f"walking to node {rc} (place)")
        normal = self._go(rc, reach, True)
        key = f"{rc[0]},{rc[1]} from {normal[0]:+.0f},{normal[1]:+.0f}" if normal else None
        b_along, b_side = self._bias().get(key, (0.0, 0.0))   # learned for this node and side (calibration, floor)
        fwd_corr, side = b_along, b_side
        held = self._held_cup()
        if held:
            log(f"[petoi] held cup: {held[0]:.0f} mm forward, {held[1]:+.0f} mm sideways of the marker")
            hf = self.pc.get("held_fwd_mm")
            if hf is not None:                 # stand so that THIS grip puts the cup on the node (grip depth varies)
                fwd_corr += max(-60.0, min(60.0, held[0] - hf))
                side += held[1] - self.pc.get("held_side_mm", 0.0)
        pose = self._pose()
        ux, uy = node[0] - pose[0], node[1] - pose[1]
        n = math.hypot(ux, uy) or 1.0
        aim = (node[0] + uy / n * side, node[1] - ux / n * side)     # node - left * side
        reach_eff = reach + fwd_corr
        log(f"[petoi] correction: stand {fwd_corr:+.0f} mm back, aim {side:+.0f} mm to the side "
            f"(learned for node {rc} from this side: {b_along:+.0f} along, {b_side:+.0f} sideways)")
        self._say("final approach")
        self._final(aim, reach_eff, self.pc.place_heading_tol_deg)   # each degree is 3.4 mm sideways at the node
        self._free_arm()
        self._say("put down")
        if self.cfg.get("slow_put", {}).get("enabled"):
            self._slow_put()
            self._back_off_open(node)
        else:
            self.robot.do("place", self.cfg.commands.place_wait_s)
            self._burst("back", self.c.backoff_s)
        for _ in range(4):                      # look again a few times: right after the walk back one picture
            if self._cup_at(node, self.cc.place_tol_mm) is not None:     # showed two cups as one blob between
                break                                                    # the nodes (lab 2026-12-19: false FAILED)
            self._sleep(0.8)
            self.scene.wait_frame_after(time.monotonic())
        off = self._log_offset(rc, node)
        if off and key and self._cup_at(node, self.cc.place_tol_mm) is not None:
            self._learn(key, off)
        if self._cup_at(node, self.cc.place_tol_mm) is None:
            pose = self._pose()
            near = [(round(x), round(y)) for x, y, _, _ in self._cups() if math.dist((x, y), node) < 300]
            log(f"[petoi] cup missing at node {rc} {tuple(round(v) for v in node)}: cups within 300 mm {near}; "
                f"robot at {round(pose[0])}, {round(pose[1])}")
            raise Failed(f"cup is not on node {rc} after the put-down")
        self._say(f"cup stands on node {rc}")

    def _slow_put(self):
        """Slow put-down (see robot.put_down); the robot stands still until the claw has opened."""
        put_down(self.robot, self.cfg.slow_put, check=self._check, sleep=self._sleep,
                 say=lambda m: self._say(m.replace("[petoi] ", "")))
        self._arm_held = True                      # the arm now stays where it is until the next _free_arm

    def _back_off_open(self, node):
        """Back away from the placed cup, legs only (kbk), with the claw open and raised. Nothing else is sent
        while walking (every serial command interrupts a gait). The final kbalance folds the arm down to the
        standing pose, whose claw touches the floor `reach` in front of the robot: that is exactly where the cup
        stands now, so the robot must first be `retreat_mm` farther from the cup than `reach`. The camera
        decides when (slow_put.retreat_mm); retreat_s is the time limit."""
        sp, reach = self.cfg.slow_put, self.pc.place_reach_mm
        self.robot.command("back_free")
        t_end, last, d = time.monotonic() + sp.retreat_s, 0.0, 0.0
        while time.monotonic() < t_end:
            self._check()
            pose, age, _, stamp, _ = self.scene.snapshot()
            if pose and stamp != last and age < 0.3:
                last, d = stamp, math.dist(pose[:2], node)
                if d >= reach + sp.retreat_mm:
                    break
            time.sleep(0.03)
        hold_arm(self.robot)                     # stops the gait and keeps the arm up
        self._sleep(0.3)
        shut_claw(self.robot, sp)                # claw shut slowly first ...
        self._stop()                             # ... then kbalance for the legs (nothing left to snap)
        log(f"[petoi] after the put-down the robot is {d:.0f} mm from the node (claw drops at {reach:.0f} mm)")
        self._arm_held = True                    # arm stays up; it is given back only before the next walk (no swing to the front)
        self.robot.arm_up = True                 # and the program end then sends no krest (that also lowers the arm)

    def _log_offset(self, rc, node):
        """Where the nearest cup (within 120 mm) stands relative to the node, seen from the robot. 'along' > 0:
        beyond the node -> add it to petoi.place_reach_mm."""
        near = [(math.dist((x, y), node), (x, y)) for x, y, _, _ in self._cups()]
        near = [n for n in near if n[0] < 120]
        if not near:
            return
        cup, pose = min(near)[1], self._pose()
        hx, hy = math.cos(math.radians(pose[2])), math.sin(math.radians(pose[2]))   # robot heading
        dx, dy = cup[0] - node[0], cup[1] - node[1]
        along, sideways = dx * hx + dy * hy, -dx * hy + dy * hx
        log(f"[petoi] cup set {along:+.0f} mm along (beyond the node = +), "
            f"{sideways:+.0f} mm sideways (left = +) of node {rc}")
        return along, sideways

    BIAS_FILE = "calibration/place_bias.json"

    def _bias(self):
        try:
            with open(config.path(self.BIAS_FILE)) as f:
                return {k: tuple(v) for k, v in json.load(f).items()}
        except (OSError, ValueError):
            return {}

    def _learn(self, key, off):
        """Remember where the cup landed at this node from this side; the next put-down there aims that much
        the other way. A cup beyond the node (+along) means: stand farther back; left (+sideways): aim right."""
        g = self.pc.get("bias_gain", 0.7)
        b = self._bias()
        a0, s0 = b.get(key, (0.0, 0.0))
        clamp = lambda v: max(-40.0, min(40.0, v))
        b[key] = (round(clamp(a0 + g * off[0]), 1), round(clamp(s0 + g * off[1]), 1))
        os.makedirs(os.path.dirname(config.path(self.BIAS_FILE)), exist_ok=True)
        with open(config.path(self.BIAS_FILE), "w") as f:
            json.dump(b, f, indent=1)
        log(f"[petoi] learned for node {key}: {b[key][0]:+.0f} mm along, {b[key][1]:+.0f} mm sideways")

    def _home(self):
        if self.c.home_xy:
            home = tuple(self.c.home_xy)

            def route(pose, strict):
                path = plan.route(pose[:2], home, self._circles(False, pose), None,
                                  bounds=self.pc.get("floor_mm"))
                return (path, home) if path else None
            if route(self._pose(), True):
                self._drive(route)

    # ------------------------------------------------------------------ public
    def _check_node(self, rc):
        if self.scene.calib is None:
            raise Failed("the field is not calibrated")
        if not self.field.valid(rc):
            raise Failed(f"node {rc} does not exist")
        if not self.field.reachable(rc) and not (self.pc.get("cross_field", True) and self.pc.get("inner_nodes")):
            raise Failed(f"node {rc} is an inner node: not reachable from outside the paper")

    def _need_source(self, src):
        self._check_node(src)
        self._pose()
        if self._cup_at(self.field.xy(src), self.cc.snap_mm) is None:
            raise Failed(f"cup not at node {src}")

    def _need_free(self, dst, src=None):
        self._check_node(dst)
        if dst != src and self._cup_at(self.field.xy(dst), self.cc.snap_mm) is not None:
            raise Failed(f"node {dst} is occupied")

    def _run(self, job):
        """Run job() as one move: busy lock, deadline, and the {"status": ...} answer."""
        with self.busy:
            self.abort.clear()
            self._deadline = time.monotonic() + self.c.move_timeout_s
            try:
                job()
                self._say("done")
                return {"status": "done"}
            except Failed as e:
                reason = str(e)
            except Aborted:
                reason = "aborted by the operator"
            except Exception as e:
                log(traceback.format_exc())
                reason = f"internal error: {e}"
            finally:
                self.robot.stop()
                self.path = []
            self._say(f"FAILED: {reason}")
            return {"status": "failed", "reason": reason}

    def move_cup(self, src, dst):
        """Pick the cup at src and put it on dst."""
        src, dst = tuple(src), tuple(dst)

        def job():
            self._need_source(src)
            self._need_free(dst, src)
            self._pick(src)
            self._place(dst)
            self._home()
        return self._run(job)

    def pick_cup(self, src):
        """Pick the cup at src and keep it in the claw (the arm holds it without power)."""
        src = tuple(src)

        def job():
            self._need_source(src)
            self._pick(src)
            self._home()
        return self._run(job)

    def place_cup(self, dst):
        """Put the cup held in the claw on dst."""
        dst = tuple(dst)

        def job():
            self._need_free(dst)
            self._pose()
            self._place(dst)
            self._home()
        return self._run(job)

    def measure(self):
        """Walk and turn for 1.5 s each and print what to put into config.yaml (run.py --measure)."""
        with self.busy:
            self.abort.clear()
            self._deadline = time.monotonic() + 120
            try:
                self._prepare_walk()
                for name in ("forward", "back", "left", "right", "spin_left", "spin_right", "creep"):
                    p0 = self._pose()
                    self.robot.command(name)
                    self._sleep(1.5)
                    self._stop()
                    p1 = self._pose()
                    dx, dy = p1[0] - p0[0], p1[1] - p0[1]
                    h = math.radians(p0[2])
                    along, side = dx * math.cos(h) + dy * math.sin(h), -dx * math.sin(h) + dy * math.cos(h)
                    log(f"[measure] {name:7s} 1.5 s: along heading {along:+6.1f} mm, sideways {side:+6.1f} mm, "
                        f"heading change {wrap_deg(p1[2] - p0[2]):+6.1f} deg")
                    self._sleep(1.0)
                log("[measure] walk_mm_s = forward 'along' / 1.5, creep_mm_s = creep 'along' / 1.5, turn_deg_s = |spin heading change| / 1.5 (all include the start-up lag)")
                flip = bool(self.scene.calib.mirrored) ^ bool(self.c.swap_turn)
                log("[measure] the program believes: 'left' " + ("DEcreases" if flip else "increases") +
                    " the heading. If the 'left' line above shows the other sign, set control.swap_turn to the opposite value.")
            except (Failed, Aborted) as e:
                log(f"[measure] stopped: {e}")
            finally:
                self.robot.stop()
