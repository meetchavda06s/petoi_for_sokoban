"""World model: one filtered track per marker.

Baltes' Ergo idea: predict positions from earlier frames so a pose survives short
occlusions (the arm or the Pocketbot hiding a marker). Each track is an alpha-beta
filter (position + velocity); a hidden marker is predicted for up to track_hold_s.
"""
import math
from dataclasses import dataclass, field

import numpy as np

from .vision import wrap


@dataclass
class Pose:
    id: int
    x: float
    y: float
    theta: float
    vx: float = 0.0
    vy: float = 0.0
    seen: bool = True        # detected in the latest frame
    age: float = 0.0         # seconds since last detection
    size_px: float = 0.0
    attached: bool = False   # pose comes from the Petoi (cylinder in claw, marker hidden)

    @property
    def xy(self):
        return np.array([self.x, self.y])

    @property
    def speed(self):
        return math.hypot(self.vx, self.vy)


@dataclass
class Track:
    id: int
    x: float
    y: float
    theta: float
    t: float
    vx: float = 0.0
    vy: float = 0.0
    last_seen: float = 0.0
    size_px: float = 0.0
    seen: bool = True
    history: list = field(default_factory=list)


class World:
    ALPHA, BETA = 0.7, 0.15

    def __init__(self, cfg):
        self.cfg = cfg
        self.hold = cfg.safety.track_hold_s
        self.tracks = {}
        self.t = 0.0
        m = cfg.markers
        self.heights = {m.petoi.id: m.petoi.height, m.pocketbot.id: m.pocketbot.height,
                        m.cylinder.id: m.cylinder.height, m.target.id: m.target.height}
        for cid in m.corners:
            self.heights[cid] = 0.0
        self.attach = None  # (child_id, parent_id, dx, dy, dth) in parent frame
        self.link_status = None  # last Pocketbot status message (dict) or None
        self.camera_stale = False
        self.cylinder_shape = None  # (roundness, long axis in mm) from the current image
        self.other_obstacles = []  # [(x, y, r)] e.g. other coloured objects seen (objects.detect: colour)
        self._other_cylinders = []

    def height(self, mid):
        return self.heights.get(mid, 0.0)

    def set_height(self, mid, h):
        self.heights[mid] = h

    def observe_other_cylinders(self, visible, selected, t):
        """Keep stationary obstacles through short occlusions by the arm or robot body."""
        hold = []
        for x, y, r, seen_at in self._other_cylinders:
            if t - seen_at > self.hold:
                continue
            if selected is not None and math.dist((x, y), selected[:2]) < r:
                continue
            if not any(math.dist((x, y), (a, b)) < r for a, b, _ in visible):
                hold.append((x, y, r, seen_at))
        self._other_cylinders = hold + [(x, y, r, t) for x, y, r in visible]
        self.other_obstacles = [(x, y, r) for x, y, r, _ in self._other_cylinders]

    # ------------------------------------------------------------- update
    def update(self, observations, t):
        """observations: {id: (x, y, theta, size_px)} in mm/rad from this frame."""
        self.t = t
        for tr in self.tracks.values():
            tr.seen = False
        for mid, (x, y, th, size) in observations.items():
            tr = self.tracks.get(mid)
            if tr is None or t - tr.last_seen > 2.0:
                self.tracks[mid] = Track(mid, x, y, th, t, last_seen=t, size_px=size)
                continue
            dt = max(t - tr.t, 1e-3)
            px, py = tr.x + tr.vx * dt, tr.y + tr.vy * dt
            rx, ry = x - px, y - py
            tr.x, tr.y = px + self.ALPHA * rx, py + self.ALPHA * ry
            tr.vx += self.BETA * rx / dt
            tr.vy += self.BETA * ry / dt
            # clamp crazy velocities from a bad detection
            sp = math.hypot(tr.vx, tr.vy)
            if sp > 500:
                tr.vx, tr.vy = tr.vx * 500 / sp, tr.vy * 500 / sp
            tr.theta = wrap(tr.theta + 0.6 * wrap(th - tr.theta))
            tr.t, tr.last_seen, tr.size_px, tr.seen = t, t, size, True
        # decay velocity of unseen tracks so predictions do not run away
        for tr in self.tracks.values():
            if not tr.seen:
                tr.vx *= 0.8
                tr.vy *= 0.8

    # ------------------------------------------------------------- query
    def get(self, mid, max_age=None):
        """Current pose estimate or None if unseen for longer than max_age (default track_hold_s)."""
        max_age = self.hold if max_age is None else max_age
        if self.attach and self.attach[0] == mid:
            tr = self.tracks.get(mid)
            if tr is None or not tr.seen:
                parent = self.get(self.attach[1])
                if parent is None:
                    return None
                _, _, dx, dy, dth = self.attach
                c, s = math.cos(parent.theta), math.sin(parent.theta)
                return Pose(mid, parent.x + c * dx - s * dy, parent.y + s * dx + c * dy,
                            wrap(parent.theta + dth), parent.vx, parent.vy, False, 0.0, 0.0, True)
        tr = self.tracks.get(mid)
        if tr is None:
            return None
        age = self.t - tr.last_seen
        if age > max_age:
            return None
        dt = self.t - tr.t
        return Pose(mid, tr.x + tr.vx * dt, tr.y + tr.vy * dt, tr.theta, tr.vx, tr.vy, tr.seen, age, tr.size_px)

    def seen_now(self, mid):
        tr = self.tracks.get(mid)
        return tr is not None and tr.seen

    def age(self, mid):
        tr = self.tracks.get(mid)
        return float("inf") if tr is None else self.t - tr.last_seen

    def attach_to(self, child, parent):
        p, c = self.get(parent), self.get(child)
        if p is None or c is None:
            self.attach = (child, parent, self.cfg.petoi.grip_standoff, 0.0, 0.0)
            return
        cth, sth = math.cos(-p.theta), math.sin(-p.theta)
        dx, dy = c.x - p.x, c.y - p.y
        self.attach = (child, parent, cth * dx - sth * dy, sth * dx + cth * dy, wrap(c.theta - p.theta))

    def detach(self):
        self.attach = None

    def snapshot(self):
        out = {}
        for mid in self.tracks:
            p = self.get(mid)
            if p is not None:
                out[mid] = p
        return out
