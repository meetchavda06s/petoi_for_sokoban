"""Cylinders found by colour instead of markers (objects.detect: colour).

Every frame, all blobs of the configured colour inside the focus area are found. The user
clicks once which blob is the cylinder to move. It then follows the nearest blob
to where it was (or, while carried, to where the claw is).

The output is the same as for markers: {id: (x, y, theta, size_px)} in arena mm, so the
world model, planner and task logic do not change.

Blob outlines also provide a footprint check after placement.
"""
import json
import math
import os
import time

import cv2
import numpy as np

from .vision import footprint


class Blob:
    def __init__(self, uv, area, pixels):
        self.uv = np.asarray(uv, dtype=np.float64)
        self.area = float(area)
        self.pixels = pixels

    @property
    def size_px(self):
        return 2.0 * math.sqrt(self.area / math.pi)  # equivalent diameter


def find_blobs(frame, cc, mask=None):
    """Blobs of the configured HSV colour range. cc = cfg.objects."""
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    m = cv2.inRange(hsv, np.array(cc.hsv_low, np.uint8), np.array(cc.hsv_high, np.uint8))
    if mask is not None and mask.shape == m.shape:
        m &= mask
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    n, labels, stats, cen = cv2.connectedComponentsWithStats(m)
    out = []
    for i in range(1, n):
        a = stats[i, cv2.CC_STAT_AREA]
        if cc.min_area_px <= a <= cc.max_area_px:
            x, y, w, h = stats[i, :4]
            rows, cols = np.nonzero(labels[y:y + h, x:x + w] == i)
            out.append(Blob(cen[i], a, np.column_stack((cols + x, rows + y))))
    return out


class ColourObjects:
    def __init__(self, cfg, file):
        self.cfg = cfg
        self.cc = cfg.objects
        m = cfg.markers
        self.ids = {"cylinder": m.cylinder.id, "target": m.target.id}
        self.file = file
        self.pos = {}        # name -> last arena position (x, y)
        self.blobs = []      # last frame: list of (Blob, (x, y) at cylinder height)
        self.matched = {}    # name -> Blob matched in the last frame
        self.seen_t = {}     # name -> time.monotonic() of the last match (for "lost, choose again")
        self.gripping = False  # set by the app during GRIP: the cylinder moves with the claw
        self.ignore_fragments = False  # set by the app only while the claw may split the chosen cup (pick / carry)
        self.load()

    # ------------------------------------------------------------ selection
    @property
    def selected(self):
        return "cylinder" in self.pos

    def clear(self):
        self.pos = {}
        self.seen_t = {}

    def lost_for(self, name):
        """Seconds since `name` was last matched to a blob (0 if never chosen)."""
        if name not in self.pos:
            return 0.0
        return time.monotonic() - self.seen_t.setdefault(name, time.monotonic())

    def pick(self, name, uv, calib, world, max_px=40):
        """Select the blob nearest to an image click (u, v) as `name`. Returns True if found."""
        if not self.blobs:
            return False
        d = [np.linalg.norm(b.uv - np.asarray(uv)) for b, _ in self.blobs]
        k = int(np.argmin(d))
        if d[k] > max_px:
            return False
        if name == "target" and self.pos.get("cylinder") is not None and \
                math.dist(self.blobs[k][1], self.pos["cylinder"]) < 1.0:
            return False  # same blob as the cylinder
        self.pos[name] = tuple(map(float, self.blobs[k][1]))
        self.save()
        return True

    def save(self):
        if not self.file:
            return
        if not self.pos:
            try:
                os.remove(self.file)
            except OSError:
                pass
            return
        try:
            os.makedirs(os.path.dirname(self.file) or ".", exist_ok=True)
            with open(self.file, "w") as f:
                json.dump({k: list(v) for k, v in self.pos.items()}, f, indent=2)
        except OSError:
            pass

    def load(self):
        if self.file and os.path.exists(self.file):
            try:
                with open(self.file) as f:
                    d = json.load(f)
                self.pos = {k: tuple(v) for k, v in d.items() if k in self.ids}
            except (OSError, ValueError):
                self.pos = {}

    # ------------------------------------------------------------ tracking
    def update(self, frame, calib, world, mask=None):
        """Returns {id: (x, y, 0, size_px)} for the objects seen in this frame."""
        cc = self.cc
        frac = cc.get("height_frac", 0.85)
        blobs = find_blobs(frame, cc, mask)
        floor_h = self.cfg.markers.cylinder.height * frac
        self.blobs = []
        for b in blobs:
            self.blobs.append((b, calib.to_plane([b.uv], floor_h)[0]))
        self.matched = {}
        obs = {}
        used = set()
        for name in ("cylinder", "target"):
            if name not in self.pos:
                continue
            mid = self.ids[name]
            pred = world.get(mid)
            if pred is not None and pred.attached:
                ref, gate = (pred.x, pred.y), cc.get("carry_gate_mm", cc.gate_mm)   # follows the claw
            elif name == "cylinder" and self.gripping:
                ref, gate = self.pos[name], cc.get("carry_gate_mm", cc.gate_mm)    # being lifted by the claw
            else:
                # a standing cylinder does not move by itself: compare with its last confirmed position
                # (not a velocity prediction) and, next to the robot, accept only small changes, so the
                # track cannot hop to another cylinder when the claw hides this one (run29)
                ref, gate = self.pos[name], cc.gate_mm
                petoi = world.get(self.cfg.markers.petoi.id)
                if petoi is not None and math.dist((petoi.x, petoi.y), ref) < cc.get("near_robot_mm", 300):
                    gate = cc.get("near_gate_mm", 25)
            best, bd = None, gate
            for k, (b, _) in enumerate(self.blobs):
                if k in used:
                    continue
                h = world.height(mid) * frac  # map with this object's own top height
                xy = calib.to_plane([b.uv], h)[0]
                d = math.dist(xy, ref)
                if d < bd:
                    best, bd, bxy = k, d, xy
            if best is None:
                continue
            used.add(best)
            b = self.blobs[best][0]
            self.matched[name] = b
            self.seen_t[name] = time.monotonic()
            self.pos[name] = (float(bxy[0]), float(bxy[1]))
            obs[mid] = (float(bxy[0]), float(bxy[1]), 0.0, b.size_px)
        return obs

    def cylinder_footprint(self, calib):
        blob = self.matched.get("cylinder")
        if blob is None:
            return None
        height = self.cfg.markers.cylinder.height * self.cc.get("height_frac", 0.85)
        return footprint(calib, blob.pixels, height)

    def numbered(self, limit=9):
        """Blobs not yet used as cylinder/target, numbered 1.. in reading order
        (top row of the camera picture first, then left to right)."""
        used = {id(b) for b in self.matched.values()}
        free = [(b, xy) for b, xy in self.blobs if id(b) not in used]
        free.sort(key=lambda bx: (round(bx[0].uv[1] / 40.0), bx[0].uv[0]))
        return free[:limit]

    def choose(self, name, number):
        """Use free blob `number` (1-based, see numbered()) as `name`. Returns True if it exists."""
        free = self.numbered()
        if not 1 <= number <= len(free):
            return False
        self.pos[name] = tuple(map(float, free[number - 1][1]))
        self.seen_t[name] = time.monotonic()   # just chosen = just seen (no "lost" right after choosing)
        self.save()
        return True

    def draw_numbers(self, img, scale=1.0):
        for n, (b, _) in enumerate(self.numbered(), 1):
            uv = b.uv.astype(int)
            from .viz import label
            label(img, str(n), (uv[0] + int(12 * scale), uv[1] + int(10 * scale)), 0.75 * scale, (0, 255, 255))

    def others(self):
        """Arena positions of blobs that are neither the cylinder nor the target. Only while the claw is
        picking or carrying (`ignore_fragments`) are blobs right next to the chosen cylinder treated as parts
        of it (the claw splits it while lifting: run34). Before that, EVERY other blob is an obstacle: cups
        can stand 46 mm apart (run5: a cup in front of the chosen one was hidden by a blanket 60 mm rule)."""
        used = {id(b) for b in self.matched.values()}
        keep = self.cc.get("pickup_ignore_mm", 60) if self.ignore_fragments else 0
        cyl = self.pos.get("cylinder")
        return [tuple(map(float, xy)) for b, xy in self.blobs
                if id(b) not in used and (cyl is None or keep <= 0 or math.dist(xy, cyl) > keep)]

    # ------------------------------------------------------------ drawing
    def draw(self, img, names_col, scale=1.0):
        """Draw all blobs (grey) and the matched objects (in their colour)."""
        for b, _ in self.blobs:
            cv2.circle(img, tuple(b.uv.astype(int)), int(max(9, b.size_px * 0.9)), (230, 230, 230), 2, cv2.LINE_AA)
        for name, b in self.matched.items():
            col = names_col.get(name, (255, 255, 255))
            uv = tuple(b.uv.astype(int))
            cv2.circle(img, uv, int(max(8, b.size_px * 0.8)), col, 2, cv2.LINE_AA)
            x, y = self.pos[name]
            txt = f"{self.ids[name]} {name} ({x:.0f},{y:.0f})"
            from .viz import label
            label(img, txt, (uv[0] + 16, uv[1] - 8), 0.5 * scale, col)
