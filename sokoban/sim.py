"""Simulation for --sim: a fake Petoi, a fake Pocketbot and a fake camera.

The fake camera renders real ArUco markers through a tilted pinhole camera, so the
*real* vision code (detection, calibration, height correction) runs unchanged on the
synthetic images. Only the camera and the Petoi are replaced; planner, controller and
state machine are the same code that runs in the lab.
"""
import math

import cv2
import numpy as np

from .vision import default_intrinsics


class SimState:
    def __init__(self, cfg, seed=0):
        s = cfg.sim
        self.cfg = cfg
        self.rng = np.random.default_rng(seed)
        self.petoi = [float(s.petoi_start[0]), float(s.petoi_start[1]), math.radians(s.petoi_start[2])]
        self.cyl = [float(s.cylinder[0]), float(s.cylinder[1])]
        self.cyl_state = "floor"      # floor | carried | placed
        self.target = list((cfg.get("field") or {}).get("target_xy") or s.target)
        self.obstacle = s.get("obstacle_cylinder")
        self.pb_mode = s.pocketbot_mode
        if self.pb_mode == "parked":
            self.pb = [float(s.pocketbot_parked[0]), float(s.pocketbot_parked[1]), 0.0]
        elif self.pb_mode == "crossing":
            a = s.pocketbot_path[0]
            self.pb = [float(a[0]), float(a[1]), 0.0]
            self.pb_leg = 1
        else:
            self.pb = None
        self.drift_sign = 1.0
        self.collisions = 0
        self.cylinder_contacts = 0

    def claw(self, which="grip"):
        x, y, th = self.petoi
        d = self.cfg.petoi.grip_standoff if which == "grip" else self.cfg.petoi.place_standoff
        return x + d * math.cos(th), y + d * math.sin(th)

    def step_pocketbot(self, dt):
        s = self.cfg.sim
        if self.pb_mode != "crossing":
            return
        goal = s.pocketbot_path[self.pb_leg]
        dx, dy = goal[0] - self.pb[0], goal[1] - self.pb[1]
        d = math.hypot(dx, dy)
        step = s.pocketbot_speed * dt
        if s.get("pocketbot_polite", True):
            # like a real Pocketbot program would: wait if the next step gets too close to the Petoi
            nx, ny = self.pb[0] + dx / max(d, 1e-6) * step, self.pb[1] + dy / max(d, 1e-6) * step
            px, py = self.petoi[0], self.petoi[1]
            lim = self.cfg.markers.pocketbot.radius + self.cfg.petoi.radius + 30
            if math.hypot(nx - px, ny - py) < lim and math.hypot(nx - px, ny - py) < math.hypot(self.pb[0] - px, self.pb[1] - py):
                return
        if d <= step:
            self.pb_leg = 1 - self.pb_leg
        else:
            self.pb[0] += dx / d * step
            self.pb[1] += dy / d * step
            self.pb[2] = math.atan2(dy, dx)


class SimPetoi:
    """Same API as PetoiSerial, but moves SimState instead of a robot."""

    def __init__(self, cfg, state, logger=None):
        self.cfg, self.st, self.log = cfg, state, logger
        self.cmds = cfg.commands
        self.rev = {v: k for k, v in cfg.commands.items() if isinstance(v, str)}
        self.last = None
        self.skill_name = None
        self.skill_left = 0.0

    def _send(self, token):
        if self.log:
            self.log.command(token)
        self.last = token

    def command(self, name):
        tok = self.cmds[name]
        if tok != self.last:
            self._send(tok)

    def skill(self, name, *, verify_release=False):
        self._send(self.cmds[name])
        self.skill_name = name
        self.skill_left = self.cfg.commands[f"{name}_duration"] * 0.9

    def raw(self, token):
        self._send(token)

    def stop(self):
        self.skill_name = None
        self.command("stop")

    @property
    def busy(self):
        return self.skill_name is not None

    def close(self):
        pass

    def step(self, dt):
        st, s = self.st, self.cfg.sim
        st.step_pocketbot(dt)
        if self.skill_name:
            self.skill_left -= dt
            if self.skill_left <= 0:
                self._finish_skill(self.skill_name)
                self.skill_name = None
            return
        name = self.rev.get(self.last, "stop")
        x, y, th = st.petoi
        v, w = 0.0, 0.0
        if name == "forward":
            v = s.walk_speed
        elif name == "slow_forward":
            v = s.slow_speed
        elif name == "backward":
            v = -s.back_speed
        elif name == "turn_left":
            w = math.radians(s.turn_rate)
        elif name == "turn_right":
            w = -math.radians(s.turn_rate)
        if v:
            w += math.radians(s.drift_deg_s) * st.drift_sign
        rng = st.rng
        th += w * dt * (1 + 0.1 * rng.standard_normal())
        x += v * dt * math.cos(th) + (rng.standard_normal() * s.noise_pos if (v or w) else 0)
        y += v * dt * math.sin(th) + (rng.standard_normal() * s.noise_pos if (v or w) else 0)
        st.petoi = [x, y, th]
        if st.cyl_state == "carried":
            st.cyl = list(st.claw())
            if st.obstacle is not None and math.dist(st.cyl, st.obstacle) < self.cfg.markers.cylinder.radius + self.cfg.markers.target.radius:
                st.cylinder_contacts += 1
        elif (v or w) and math.dist((x, y), st.cyl) < 110 + self.cfg.markers.cylinder.radius:
            st.cylinder_contacts += 1
        if (v or w) and st.obstacle is not None and math.dist((x, y), st.obstacle) < 110 + self.cfg.markers.target.radius:
            st.cylinder_contacts += 1
        if st.pb is not None and math.dist((x, y), st.pb[:2]) < self.cfg.markers.pocketbot.radius + 75:
            st.collisions += 1

    def _finish_skill(self, name):
        st, s = self.st, self.cfg.sim
        if name == "pick" and st.cyl_state in ("floor", "placed"):
            cx, cy = st.claw("grip")
            if math.dist((cx, cy), st.cyl) < s.pick_reach:
                st.cyl_state = "carried"
                st.cyl = [cx, cy]
        elif name == "place" and st.cyl_state == "carried":
            # set down where it is held: the real claw lowers it almost straight down (run39: 3 mm shift)
            st.cyl_state = "placed"
            st.cyl = list(st.claw("grip"))


class SimCamera:
    """Renders the arena as a tilted overhead webcam would see it."""

    def __init__(self, cfg, state, width=1280, height=720):
        self.cfg, self.st = cfg, state
        self.W, self.H = width, height
        self.K, self.dist = default_intrinsics(width, height, cfg.camera.hfov_deg)
        pts = np.array(list(cfg.markers.corners.values()), dtype=np.float64)
        cx, cy = pts.mean(axis=0)
        s = cfg.sim
        hc, tilt = s.camera_height, math.radians(s.camera_tilt_deg)
        C = np.array([cx + 40.0, cy - hc * math.tan(tilt), hc])
        look = np.array([cx, cy, 0.0])
        z = look - C
        z /= np.linalg.norm(z)
        x = np.array([1.0, 0, 0]) - z * z[0]
        x /= np.linalg.norm(x)
        y = np.cross(z, x)
        R = np.vstack([x, y, z])
        self.rvec, _ = cv2.Rodrigues(R)
        self.tvec = -R @ C
        self.C = C
        d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, cfg.markers.dictionary))
        self.marker_img = {}
        for mid in list(cfg.markers.corners) + [cfg.markers[n].id for n in ("petoi", "pocketbot", "cylinder", "target")]:
            m = cv2.aruco.generateImageMarker(d, mid, 120)
            self.marker_img[mid] = cv2.copyMakeBorder(m, 20, 20, 20, 20, cv2.BORDER_CONSTANT, value=255)
        self.t = 0.0

    def intrinsics(self):
        return self.K, self.dist

    def project(self, pts3):
        uv, _ = cv2.projectPoints(np.asarray(pts3, dtype=np.float64).reshape(-1, 3), self.rvec, self.tvec, self.K, self.dist)
        return uv.reshape(-1, 2)

    def _poly(self, img, pts3, color):
        cv2.fillPoly(img, [self.project(pts3).astype(np.int32)], color, cv2.LINE_AA)

    def _circle3(self, c, r, h, n=28):
        return [(c[0] + r * math.cos(a), c[1] + r * math.sin(a), h) for a in np.linspace(0, 2 * math.pi, n, endpoint=False)]

    def _marker(self, img, mid, c, th, size, h):
        u = np.array([math.cos(th), math.sin(th)])
        r = np.array([math.sin(th), -math.cos(th)])
        s = size * (1 + 2 / 6) / 2  # include the white quiet zone (1 bit each side)
        corners = [c + (-r + u) * s, c + (r + u) * s, c + (r - u) * s, c + (-r - u) * s]
        dst = self.project([(p[0], p[1], h) for p in corners]).astype(np.float32)
        x0, y0 = np.floor(dst.min(axis=0)).astype(int) - 2
        x1, y1 = np.ceil(dst.max(axis=0)).astype(int) + 2
        x0, y0 = max(x0, 0), max(y0, 0)
        x1, y1 = min(x1, self.W), min(y1, self.H)
        if x1 <= x0 or y1 <= y0:
            return
        src_img = self.marker_img[mid]
        S = src_img.shape[0]
        src = np.float32([[0, 0], [S, 0], [S, S], [0, S]])
        M = cv2.getPerspectiveTransform(src, dst - np.float32([x0, y0]))
        roi = (y1 - y0, x1 - x0)
        warped = cv2.warpPerspective(src_img, M, (roi[1], roi[0]), flags=cv2.INTER_LINEAR, borderValue=0)
        mask = cv2.warpPerspective(np.full_like(src_img, 255), M, (roi[1], roi[0]), flags=cv2.INTER_LINEAR, borderValue=0)
        sub = img[y0:y1, x0:x1]
        a = (mask.astype(np.float32) / 255.0)[..., None]
        sub[:] = (sub * (1 - a) + warped[..., None] * a).astype(np.uint8)

    def read(self):
        cfg, st = self.cfg, self.st
        m = cfg.markers
        img = np.full((self.H, self.W, 3), (70, 75, 80), np.uint8)
        corners = [m.corners[k] for k in sorted(m.corners)]
        pad = 120
        xs, ys = [p[0] for p in corners], [p[1] for p in corners]
        floor = [(min(xs) - pad, min(ys) - pad, 0), (max(xs) + pad, min(ys) - pad, 0),
                 (max(xs) + pad, max(ys) + pad, 0), (min(xs) - pad, max(ys) + pad, 0)]
        self._poly(img, floor, (150, 155, 160))
        for k in sorted(m.corners):
            self._marker(img, k, np.array(m.corners[k], float), 0.0, m.corner_size, 0.0)
        items = []  # (height, draw function)
        self._poly(img, self._circle3(st.target, m.cylinder.radius, 0), (170, 140, 80))
        if st.obstacle is not None:
            items.append((m.target.height, lambda: self._cylinder(img, st.obstacle, m.target.radius, m.target.height,
                                                               (60, 60, 200), m.target.id, m.target.size)))
        # moved cylinder
        if st.cyl_state == "carried":
            ch, base = m.cylinder.get("carry_height", m.cylinder.height + 40), 40
        else:
            ch, base = m.cylinder.height, 0
        items.append((ch, lambda: self._cylinder(img, st.cyl, m.cylinder.radius, ch, (60, 180, 60), m.cylinder.id,
                                                 m.cylinder.size, base)))
        # pocketbot
        if st.pb is not None:
            pb = st.pb
            items.append((m.pocketbot.height, lambda: self._cylinder(img, pb[:2], m.pocketbot.radius, m.pocketbot.height,
                                                                     (180, 120, 40), m.pocketbot.id, m.pocketbot.size,
                                                                     0, pb[2])))
        # petoi (box body)
        x, y, th = st.petoi
        items.append((m.petoi.height, lambda: self._petoi(img, x, y, th)))
        for _, f in sorted(items, key=lambda it: it[0]):
            f()
        img = cv2.GaussianBlur(img, (3, 3), 0.6)
        if cfg.sim.image_noise:
            noise = st.rng.normal(0, cfg.sim.image_noise, img.shape).astype(np.int16)
            img = np.clip(img.astype(np.int16) + noise, 0, 255).astype(np.uint8)
        self.t += 1
        return img, self.t

    def _cylinder(self, img, c, r, h, color, mid, size, base=0, th=0.0):
        self._poly(img, self._circle3(c, r, base), (90, 90, 90))
        self._poly(img, self._circle3(c, r, h), color)
        if mid is not None:
            self._marker(img, mid, np.array(c, float), th, size, h)

    def _petoi(self, img, x, y, th):
        m = self.cfg.markers.petoi
        L, Wd = 200, 110
        u = np.array([math.cos(th), math.sin(th)])
        r = np.array([math.sin(th), -math.cos(th)])
        c = np.array([x, y])
        body = [c + u * L / 2 + r * Wd / 2, c + u * L / 2 - r * Wd / 2, c - u * L / 2 - r * Wd / 2, c - u * L / 2 + r * Wd / 2]
        self._poly(img, [(p[0], p[1], 0) for p in body], (90, 90, 90))
        self._poly(img, [(p[0], p[1], m.height) for p in body], (40, 140, 230))
        claw = c + u * (L / 2 + 25)
        cv2.circle(img, tuple(self.project([(claw[0], claw[1], 60)])[0].astype(int)), 6, (30, 30, 30), -1)
        self._marker(img, m.id, c, th, m.size, m.height)

    def close(self):
        pass
