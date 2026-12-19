"""What the overhead camera sees, updated in its own thread: the Petoi pose and the cups, in the field frame.
Also owns the field calibration (4 clicked paper corners, saved in calibration/field.json)."""
import json
import math
import os
import threading
import time

import cv2
import numpy as np

from . import config
from .camera import Camera
from .cups import find_cups
from .log import log
from .vision import Calibration, MarkerDetector, load_intrinsics

CAL_FILE = "calibration/field.json"


class Scene:
    def __init__(self, cfg, field):
        self.cfg, self.field = cfg, field
        self.cam = Camera(cfg.camera)
        frame, _ = self.cam.read()
        self.size = (frame.shape[1], frame.shape[0])
        self.K, self.dist, src = load_intrinsics(config.path("calibration/intrinsics.json"),
                                                 *self.size, cfg.camera.hfov_deg)
        log(f"[scene] camera {self.size[0]}x{self.size[1]}, intrinsics {src}")
        pm = cfg.petoi.marker
        self.pid = int(pm.id)
        self.detector = MarkerDetector(pm.dictionary, None, None, cfg.camera.detect_zoom,
                                       wanted={self.pid}, track=[self.pid],
                                       full_every=cfg.camera.full_search_every)
        self.calib = None
        self.cup_mask = None
        self.corner_px = None
        self._lock = threading.Lock()
        self.frame, self.stamp = frame, 0.0       # newest picture and its camera time
        self.pose, self.pose_t = None, 0.0        # (x, y, heading rad) and when it was seen
        self.cups = []                            # [(x, y, u, v)]
        self.rec, self.rec_uv = None, None        # --record: video of a crop around the Petoi
        self.others = {}                          # marker id -> (x, y, camera time): other robots (lab: the other team's Petoi)
        self._load()
        self._run = True
        threading.Thread(target=self._loop, daemon=True).start()

    # ---- calibration
    def _load(self):
        f = config.path(CAL_FILE)
        if not os.path.exists(f):
            return
        with open(f) as fh:
            d = json.load(fh)
        w0, h0 = d["image_size"]
        w, h = self.size
        if abs(w0 / h0 - w / h) > 0.01 or d.get("field_mm") != list(self.field_size()) or d.get("points") != "crossings":
            log("[scene] saved calibration does not fit this camera picture or field: click the corners again")
            return
        k = w / w0
        self.set_corners([(u * k, v * k) for u, v in d["corner_px"]], save=False)
        log(f"[scene] loaded {CAL_FILE}: camera at {np.round(self.calib.C).tolist()} mm, rms {self.calib.rms_mm:.1f} mm")

    def _work_mask(self, cal):
        """Image area where cups are looked for: the paper plus cups.work_margin_mm around it."""
        cc = self.cfg.cups
        x0, y0, x1, y1 = self.field.rect(cc.work_margin_mm)
        rect = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
        pts = np.vstack([cal.to_image(rect, 0.0), cal.to_image(rect, cc.height)])
        hull = cv2.convexHull(pts.astype(np.float32)).astype(np.int32)
        mask = np.zeros((self.size[1], self.size[0]), np.uint8)
        cv2.fillConvexPoly(mask, hull, 255)
        return mask

    def field_size(self):
        return (self.field.w, self.field.h)

    def set_corners(self, px, save=True):
        mm = self.field.calib_points()
        cal = Calibration.from_corners({i: tuple(map(float, p)) for i, p in enumerate(px)}, mm, self.K, self.dist,
                                       self.size, overhead_height=self.cfg.field.get("camera_height") or "auto")
        self.calib, self.corner_px = cal, [tuple(map(float, p)) for p in px]
        self.cup_mask = self._work_mask(cal)
        if save:
            os.makedirs(os.path.dirname(config.path(CAL_FILE)), exist_ok=True)
            with open(config.path(CAL_FILE), "w") as f:
                json.dump({"image_size": list(self.size), "corner_px": self.corner_px,
                           "field_mm": list(self.field_size()), "points": "crossings"}, f)
            log(f"[scene] calibration saved, rms {cal.rms_mm:.1f} mm")

    def to_floor(self, uv):
        return self.calib.to_floor([uv])[0]

    # ---- reading
    def _loop(self):
        pc, last = self.cfg.petoi, 0.0
        while self._run:
            frame, stamp = self.cam.read()
            if frame is None or stamp == last:
                time.sleep(0.004)
                continue
            last = stamp
            pose, cups = None, None
            dets = self.detector.detect(frame)
            cal = self.calib
            if cal is not None:
                seen = {}
                for d in dets:
                    if d.id == self.pid:
                        pose = cal.marker_pose(d, pc.marker.height, pc.heading_offset_deg)
                        self.rec_uv = d.centre
                    elif d.size_px >= pc.other_min_px:   # another robot's marker (as big as ours): an obstacle.
                        x, y, _ = cal.marker_pose(d, pc.marker.height, 0.0)   # small ones are the other team's
                        seen[d.id] = (x, y, stamp)                            # paper markers on the floor
                ref = pose[:2] if pose else (self.pose[:2] if self.pose else None)
                cups = find_cups(frame, cal, self.cfg.cups, ref, pc.body_radius_mm + 20, self.cup_mask)
            if self.rec is not None and self.rec_uv is not None:
                self._record(frame)
            with self._lock:
                self.frame, self.stamp = frame, stamp
                if pose:
                    self.pose, self.pose_t = pose, stamp
                if cups is not None:
                    self.cups = cups
                if cal is not None:
                    self.others.update(seen)

    def snapshot(self):
        """(pose or None, pose age in s, cups, camera stamp, frame). pose is the last good one."""
        with self._lock:
            age = time.monotonic() - self.pose_t if self.pose else math.inf
            return self.pose, age, list(self.cups), self.stamp, self.frame

    def record(self, path, size=(1000, 700)):
        """Save a full-resolution crop around the Petoi (with the log time) for checking the arm afterwards."""
        self.rec_size = size
        self.rec = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*"MJPG"), 15, size)
        log(f"[scene] recording {path}")

    def _record(self, frame):
        from .log import _t0
        w, h = self.rec_size
        u = int(min(max(self.rec_uv[0] - w / 2, 0), frame.shape[1] - w))
        v = int(min(max(self.rec_uv[1] - h / 2, 0), frame.shape[0] - h))
        crop = frame[v:v + h, u:u + w].copy()
        cv2.putText(crop, f"{time.monotonic() - _t0:7.1f}", (10, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.2, (0, 255, 255), 3)
        self.rec.write(crop)

    def other_robots(self, max_age=5.0):
        """[(x, y)] of other robots' markers seen in the last max_age seconds."""
        with self._lock:
            now = time.monotonic()
            return [(x, y) for x, y, t in self.others.values() if now - t <= max_age]

    def wait_frame_after(self, t, timeout=2.0):
        """Wait for a picture taken after monotonic time t (the robot has stopped moving by then)."""
        t_end = time.monotonic() + timeout
        while time.monotonic() < t_end:
            if self.stamp > t:
                return True
            time.sleep(0.01)
        return False

    def close(self):
        self._run = False
        time.sleep(0.1)
        if self.rec is not None:
            self.rec.release()
        self.cam.close()
