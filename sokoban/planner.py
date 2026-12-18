"""Path planning: occupancy grid + A* + line-of-sight smoothing + stand-off selection.

Obstacles are grown by the Petoi radius plus a margin (configuration-space trick), so the
Petoi is planned as a point. The Pocketbot zone is a capsule: its radius + margin,
stretched along its velocity for pocketbot_predict_s (Baltes & Hildreth: adaptive
planning in highly dynamic environments -> replan whenever the zone touches the path).
"""
import heapq
import math
from dataclasses import dataclass

import cv2
import numpy as np


@dataclass
class Obstacle:
    kind: str              # "circle" or "capsule"
    a: tuple               # centre / start (x, y)
    r: float               # own radius (not inflated)
    b: tuple = None        # capsule end
    name: str = ""


class Grid:
    def __init__(self, cfg):
        self.cfg = cfg
        self.res = float(cfg.planner.grid_mm)
        pts = np.array(list(cfg.markers.corners.values()), dtype=np.float64)
        # arena_margin: floor around the corner polygon the robot may also use (click-selected
        # fields are often smaller than the robot needs to manoeuvre)
        self.margin_out = float(cfg.planner.get("arena_margin", 0) or 0)
        self.xmin, self.ymin = pts.min(axis=0) - self.margin_out
        self.xmax, self.ymax = pts.max(axis=0) + self.margin_out
        self.nx = int(math.ceil((self.xmax - self.xmin) / self.res)) + 1
        self.ny = int(math.ceil((self.ymax - self.ymin) / self.res)) + 1
        xs = self.xmin + np.arange(self.nx) * self.res
        ys = self.ymin + np.arange(self.ny) * self.res
        self.X, self.Y = np.meshgrid(xs, ys)  # shape (ny, nx)
        # signed distance of each cell centre to the arena polygon (positive inside)
        order = [k for k in sorted(cfg.markers.corners)]
        poly = np.array([cfg.markers.corners[k] for k in order], dtype=np.float32)
        hull = cv2.convexHull(poly)
        self.wall_dist = np.zeros((self.ny, self.nx), dtype=np.float32)
        for j in range(self.ny):
            for i in range(self.nx):
                self.wall_dist[j, i] = cv2.pointPolygonTest(hull, (float(self.X[j, i]), float(self.Y[j, i])), True)
        self.wall_dist += self.margin_out
        self.visible = None  # cells where the camera can see the robot marker (set after calibration)
        self.blocked = None
        self.inflate = 0.0

    def set_visible(self, calib, image_size, roi=None, height=0.0, border_px=20, mask=None, margin_mm=0.0):
        """Block cells where the robot marker (at `height`) would be outside the camera view,
        outside camera.roi, or outside the focus mask, plus margin_mm on top so the whole marker
        stays in the picture while the robot walks and turns."""
        w, h = image_size
        x0, y0, x1, y1 = roi if roi else (0, 0, w, h)
        x0, y0 = max(x0, 0) + border_px, max(y0, 0) + border_px
        x1, y1 = min(x1, w) - border_px, min(y1, h) - border_px
        uv = calib.to_image(np.stack([self.X.ravel(), self.Y.ravel()], axis=1), height)
        u, v = uv[:, 0], uv[:, 1]
        ok = (u >= x0) & (u < x1) & (v >= y0) & (v < y1)
        if mask is not None:
            ui = np.clip(u.astype(int), 0, w - 1)
            vi = np.clip(v.astype(int), 0, h - 1)
            ok &= mask[vi, ui] > 0
        ok = ok.reshape(self.X.shape)
        k = int(round(margin_mm / self.res))
        if k > 0:
            ok = cv2.erode(ok.astype(np.uint8), np.ones((2 * k + 1, 2 * k + 1), np.uint8)).astype(bool)
        self.visible = ok

    def cell(self, xy):
        i = int(round((xy[0] - self.xmin) / self.res))
        j = int(round((xy[1] - self.ymin) / self.res))
        return j, i

    def xy(self, cell):
        j, i = cell
        return (self.xmin + i * self.res, self.ymin + j * self.res)

    def inside(self, cell):
        j, i = cell
        return 0 <= j < self.ny and 0 <= i < self.nx

    def build(self, obstacles, robot_radius):
        """Mark every cell where the robot centre would touch a wall or an obstacle."""
        m = self.cfg.planner.margin
        self.inflate = robot_radius + m
        blocked = self.wall_dist < (robot_radius + self.cfg.planner.wall_margin)
        if self.visible is not None:
            blocked |= ~self.visible
        for ob in obstacles:
            R = ob.r + robot_radius + m
            if ob.kind == "circle":
                d2 = (self.X - ob.a[0]) ** 2 + (self.Y - ob.a[1]) ** 2
                blocked |= d2 < R * R
            else:
                blocked |= _dist_to_segment(self.X, self.Y, ob.a, ob.b) < R
        self.blocked = blocked
        return blocked

    def free(self, xy):
        c = self.cell(xy)
        return self.inside(c) and not self.blocked[c]

    def _samples(self, a, b):
        n = int(max(abs(b[0] - a[0]), abs(b[1] - a[1])) / (self.res * 0.5)) + 1
        for k in range(n + 1):
            t = k / n
            yield (a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t)

    def segment_free(self, a, b):
        return all(self.free(xy) for xy in self._samples(a, b))

    def path_blocked(self, path, start_index=0):
        """True if the remaining path crosses a blocked cell.

        A path that starts inside an obstacle zone (astar leaves it by the nearest free cell) is not
        blocked because of that start: blocked cells before the first free one are ignored. Without this
        every new plan was 'blocked' again at once and the robot replanned every 0.5 s."""
        leaving = True
        for k in range(start_index, len(path) - 1):
            for xy in self._samples(path[k], path[k + 1]):
                if self.free(xy):
                    leaving = False
                elif not leaving:
                    return True
        return False

    def nearest_free(self, xy, max_mm=300):
        j0, i0 = self.cell(xy)
        r = int(max_mm / self.res)
        best, bd = None, 1e18
        for j in range(max(0, j0 - r), min(self.ny, j0 + r + 1)):
            for i in range(max(0, i0 - r), min(self.nx, i0 + r + 1)):
                if not self.blocked[j, i]:
                    d = (j - j0) ** 2 + (i - i0) ** 2
                    if d < bd:
                        best, bd = (j, i), d
        return None if best is None else self.xy(best)

    # ------------------------------------------------------------ A*
    def astar(self, start, goal):
        """Returns list of (x, y) from start to goal, or None. Start may be inside an
        obstacle zone (e.g. after a safety stop): we then first leave by the nearest free cell."""
        prefix = []
        if not self.free(start):
            esc = self.nearest_free(start)
            if esc is None:
                return None
            prefix = [tuple(start)]
            start = esc
        if not self.free(goal):
            return None
        s, g = self.cell(start), self.cell(goal)
        blocked = self.blocked
        nbrs = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
                (-1, -1, 1.4142), (-1, 1, 1.4142), (1, -1, 1.4142), (1, 1, 1.4142)]
        gj, gi = g
        h = lambda c: math.hypot(c[0] - gj, c[1] - gi)
        openq = [(h(s), 0.0, s)]
        came = {s: None}
        cost = {s: 0.0}
        ny, nx = self.ny, self.nx
        while openq:
            _, cg, cur = heapq.heappop(openq)
            if cur == g:
                break
            if cg > cost[cur]:
                continue
            cj, ci = cur
            for dj, di, w in nbrs:
                j, i = cj + dj, ci + di
                if j < 0 or i < 0 or j >= ny or i >= nx or blocked[j, i]:
                    continue
                if dj and di and (blocked[cj, i] or blocked[j, ci]):
                    continue  # no corner cutting
                nc = cg + w
                nxt = (j, i)
                if nc < cost.get(nxt, 1e18):
                    cost[nxt] = nc
                    came[nxt] = cur
                    heapq.heappush(openq, (nc + h(nxt), nc, nxt))
        if g not in came:
            return None
        cells = []
        c = g
        while c is not None:
            cells.append(c)
            c = came[c]
        cells.reverse()
        pts = [tuple(start)] + [self.xy(c) for c in cells[1:-1]] + [tuple(goal)]
        return prefix + self.smooth(pts)

    def smooth(self, pts):
        """Line-of-sight shortcutting: keep only the waypoints that are needed."""
        if len(pts) <= 2:
            return list(pts)
        out = [pts[0]]
        k = 0
        while k < len(pts) - 1:
            nxt = k + 1
            for m in range(len(pts) - 1, k, -1):
                if self.segment_free(pts[k], pts[m]):
                    nxt = m
                    break
            out.append(pts[nxt])
            k = nxt
        # drop waypoints closer than min spacing (except the goal)
        sp = self.cfg.planner.smoothing_min_spacing
        res = [out[0]]
        for i, p in enumerate(out[1:-1], 1):
            if math.dist(p, res[-1]) >= sp or not self.segment_free(res[-1], out[i + 1]):
                res.append(p)
        res.append(out[-1])
        return res


def _dist_to_segment(X, Y, a, b):
    ax, ay = a
    bx, by = b
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    if L2 < 1e-9:
        return np.hypot(X - ax, Y - ay)
    t = np.clip(((X - ax) * dx + (Y - ay) * dy) / L2, 0, 1)
    return np.hypot(X - (ax + t * dx), Y - (ay + t * dy))


def path_length(path):
    return sum(math.dist(path[k], path[k + 1]) for k in range(len(path) - 1))


def dist_to_path(p, path, start_index=0):
    if len(path) < 2:
        return math.dist(p, path[0]) if path else 0.0
    best = 1e18
    for k in range(max(0, start_index - 1), len(path) - 1):
        d = float(_dist_to_segment(np.array(p[0]), np.array(p[1]), path[k], path[k + 1]))
        best = min(best, d)
    return best


# ---------------------------------------------------------------- obstacles
def pocketbot_obstacle(cfg, pb, link_status=None):
    """Capsule along the Pocketbot's velocity (+ optional line to its announced goal)."""
    if pb is None:
        return []
    m = cfg.markers.pocketbot
    r = (link_status or {}).get("radius_mm", m.radius) + cfg.planner.pocketbot_margin
    T = cfg.planner.pocketbot_predict_s
    a = (pb.x, pb.y)
    b = (pb.x + pb.vx * T, pb.y + pb.vy * T)
    obs = [Obstacle("capsule", a, r, b, "pocketbot")]
    goal = (link_status or {}).get("goal")
    if goal and cfg.planner.get("link_goal_blocks", True):
        obs.append(Obstacle("capsule", a, r, tuple(goal), "pocketbot_goal"))
    return obs


def cylinder_obstacle(cfg, pose, which):
    m = cfg.markers[which]
    return Obstacle("circle", (pose.x, pose.y), m.radius, name=which)


# ---------------------------------------------------------------- stand-off
def choose_standoff(grid, start_xy, obj_xy, standoff, extra, n_dirs, approach_clear=None):
    """Try n_dirs approach directions around an object. Returns
    (path, standoff_pose(x,y,th), pre_pose(x,y,th)) for the cheapest reachable one, or None.
    pre_pose is where A* ends; the Align state then walks straight in to standoff_pose."""
    cands = []
    for k in range(n_dirs):
        a = 2 * math.pi * k / n_dirs
        d = (math.cos(a), math.sin(a))
        pre = (obj_xy[0] + d[0] * (standoff + extra), obj_xy[1] + d[1] * (standoff + extra))
        stand = (obj_xy[0] + d[0] * standoff, obj_xy[1] + d[1] * standoff)
        if not grid.free(pre) or (approach_clear is not None and not approach_clear(pre, stand)):
            continue
        heading = math.atan2(-d[1], -d[0])  # face the object
        cands.append((math.dist(start_xy, pre), pre, stand, heading))
    cands.sort(key=lambda c: c[0])
    best = None
    for _, pre, stand, heading in cands[:6]:  # A* on the closest few, keep the shortest
        path = grid.astar(start_xy, pre)
        if path is None:
            continue
        L = path_length(path)
        if best is None or L < best[0]:
            best = (L, path, (stand[0], stand[1], heading), (pre[0], pre[1], heading))
    return None if best is None else best[1:]
