"""Marker detection and image -> arena (mm) mapping.

Calibration (Baltes' Doraemon idea: correct for camera geometry instead of assuming a
perfectly overhead camera):
  * A homography H maps undistorted image points to the floor plane z = 0.
    It needs only the four corner markers, no camera intrinsics.
  * solvePnP on the same four markers gives the camera centre C in the arena frame.
  * A marker at height h is on the camera ray through its floor hit P0, so
        P = C + (P0 - C) * (Cz - h) / Cz
    This removes the parallax error of a plain homography (about 3 cm for a 10 cm tall
    cylinder seen 30 degrees off centre).
"""
import json
import math
import os
from dataclasses import dataclass

import cv2
import numpy as np


# ------------------------------------------------------------------ detection
@dataclass
class Detection:
    id: int
    corners: np.ndarray  # 4x2 image px, order TL, TR, BR, BL of the printed marker

    @property
    def centre(self):
        return self.corners.mean(axis=0)

    @property
    def size_px(self):
        c = self.corners
        return float(np.mean([np.linalg.norm(c[i] - c[(i + 1) % 4]) for i in range(4)]))


class MarkerDetector:
    def __init__(self, dictionary="DICT_4X4_50", roi=None, extra=None, zoom=1.0, wanted=None, track=None,
                 full_every=15):
        """dictionary: used for every marker id.
        roi = [x0, y0, x1, y1] in image pixels: only this part of the image is searched
              (hides reflections or clutter that a fixed camera cannot avoid).
        extra = {dictionary_name: [ids]}: markers of another family (for example a marker the
              lab already put on a robot). Only these ids are taken from that family, and the
              main dictionary is not used for them."""
        self.roi = [int(v) for v in roi] if roi else None
        # zoom > 1: the searched area is enlarged before detection, so small markers (a high
        # camera, ~25 px) are read far more reliably (lab video: 63 % -> 83 % of frames)
        self.zoom = float(zoom or 1.0)
        self.focus = None  # optional uint8 mask (255 = search here), set after calibration
        p = cv2.aruco.DetectorParameters()
        p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        p.adaptiveThreshWinSizeMax = 53
        # Small markers (~25 px from the lab ceiling camera) next to the dark robot body: sample each cell
        # at a higher resolution and skip more of the blurred cell edges. On the run 7 recording this took the
        # Petoi marker from 81 % to 100 % of frames, with no extra time (the OpenCV defaults are 4 and 0.13).
        p.perspectiveRemovePixelPerCell = 8
        p.perspectiveRemoveIgnoredMarginPerCell = 0.18
        self.params = p
        self.dict = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dictionary))
        self.families = [(self._make(self.dict), None)]
        self.extra_ids = set()
        for name, ids in (extra or {}).items():
            if name == dictionary:
                continue
            ids = {int(i) for i in ids}
            self.extra_ids |= ids
            self.families.append((self._make(cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, name)),
                                              name), ids))
        # wanted = ids the program uses: a family that can give none of them is not searched (lab: only the
        # Petoi marker is printed; the 4x4 search found nothing in every run but cost 40 % of the frame time)
        if wanted is not None:
            wanted = {int(i) for i in wanted}
            self.families = [f for f in self.families if self._family_ids(f, wanted)]
        # track = ids searched in a small window around their last position (run 20: 111 -> ~20 ms a frame);
        # a full search runs when one is missing and every full_every frames
        self.track_ids = {int(i) for i in (track or [])}
        self.full_every = max(1, int(full_every))
        self.last = {}          # id -> (centre px, size px, frame number)
        self.n = 0
        self._crop = None       # cached (shape, roi, focus id) -> (x0, y0, x1, y1, mask crop or None)

    def _family_ids(self, fam, ids):
        only = fam[1]
        return {i for i in ids if (i in only if only is not None else i not in self.extra_ids)}

    def _make(self, d, name=None):
        if hasattr(cv2.aruco, "ArucoDetector"):
            return ("new", cv2.aruco.ArucoDetector(d, self.params))
        return ("old", d)

    def set_focus(self, mask):
        self.focus = mask
        self._crop = None

    def mask(self, shape):
        """Search mask (uint8, 255 = searched) for an image of this shape, or None for all."""
        if not self.roi and self.focus is None:
            return None
        m = np.full(shape[:2], 255, np.uint8) if self.focus is None else self.focus.copy()
        if self.roi:
            x0, y0, x1, y1 = self.roi
            r = np.zeros_like(m)
            r[y0:y1, x0:x1] = 255
            m &= r
        return m

    def _search_area(self, shape):
        """(x0, y0, x1, y1, mask crop or None) of the searched part of an image of this shape; cached, because
        np.nonzero over a full-frame mask every frame cost ~13 ms."""
        key = (shape[:2], tuple(self.roi) if self.roi else None, id(self.focus))
        if self._crop is not None and self._crop[0] == key:
            return self._crop[1]
        m = self.mask(shape)
        if m is None or m.shape != tuple(shape[:2]):
            area = (0, 0, shape[1], shape[0], None)
        else:
            ys, xs = np.nonzero(m)
            if len(xs) == 0:
                area = None
            else:
                x0, y0, x1, y1 = int(xs.min()), int(ys.min()), int(xs.max()) + 1, int(ys.max()) + 1
                crop = m[y0:y1, x0:x1]
                area = (x0, y0, x1, y1, None if crop.all() else crop.copy())
        self._crop = (key, area)
        return area

    def _find(self, gray, area, families):
        x0, y0, x1, y1, m = area
        g = gray[y0:y1, x0:x1]
        if m is not None:
            g = cv2.bitwise_and(g, m)
        z = self.zoom
        if z > 1.0:
            g = cv2.resize(g, None, fx=z, fy=z, interpolation=cv2.INTER_CUBIC)
        out = []
        for ((kind, det), only) in families:
            if kind == "new":
                corners, ids, _ = det.detectMarkers(g)
            else:  # OpenCV < 4.7
                corners, ids, _ = cv2.aruco.detectMarkers(g, det, parameters=self.params)
            if ids is None:
                continue
            for c, i in zip(corners, ids.flatten()):
                i = int(i)
                if only is None and i in self.extra_ids:
                    continue
                if only is not None and i not in only:
                    continue
                out.append(Detection(i, c.reshape(4, 2).astype(np.float64) / z + (x0, y0)))
        return out

    def _window(self, area):
        """Search area shrunk to boxes around the last seen tracked markers (None if one is not recent)."""
        boxes = []
        for i in self.track_ids:
            last = self.last.get(i)
            if last is None or self.n - last[2] > 2:
                return None
            (cx, cy), size = last[0], last[1]
            half = max(100.0, 3.0 * size)
            boxes.append((cx - half, cy - half, cx + half, cy + half))
        x0, y0, x1, y1, m = area
        bx0 = max(x0, int(min(b[0] for b in boxes)))
        by0 = max(y0, int(min(b[1] for b in boxes)))
        bx1 = min(x1, int(max(b[2] for b in boxes)))
        by1 = min(y1, int(max(b[3] for b in boxes)))
        if bx1 - bx0 < 16 or by1 - by0 < 16:
            return None
        sub = None if m is None else m[by0 - y0:by1 - y0, bx0 - x0:bx1 - x0]
        return (bx0, by0, bx1, by1, sub)

    def detect(self, frame):
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY) if frame.ndim == 3 else frame
        area = self._search_area(gray.shape)
        if area is None:
            return []
        self.n += 1
        out = None
        if self.track_ids and self.n % self.full_every:
            win = self._window(area)
            if win is not None:
                fams = [f for f in self.families if self._family_ids(f, self.track_ids)]
                out = self._find(gray, win, fams)
                if not all(any(d.id == i for d in out) for i in self.track_ids):
                    out = None        # lost in the window: search everything this frame
        if out is None:
            out = self._find(gray, area, self.families)
        for d in out:
            if d.id in self.track_ids:
                self.last[d.id] = (tuple(d.centre), d.size_px, self.n)
        return out


# ------------------------------------------------------------------ intrinsics
def default_intrinsics(width, height, hfov_deg):
    f = (width / 2.0) / math.tan(math.radians(hfov_deg) / 2.0)
    K = np.array([[f, 0, width / 2.0], [0, f, height / 2.0], [0, 0, 1]], dtype=np.float64)
    return K, np.zeros(5)


def load_intrinsics(file, width, height, hfov_deg):
    """Returns K, dist, source. Scales K if the file was made at another resolution."""
    if file and os.path.exists(file):
        with open(file) as f:
            d = json.load(f)
        K = np.array(d["K"], dtype=np.float64)
        dist = np.array(d["dist"], dtype=np.float64).flatten()
        w0, h0 = d.get("width", width), d.get("height", height)
        if (w0, h0) != (width, height):
            K[0] *= width / w0
            K[1] *= height / h0
        return K, dist, "file"
    K, dist = default_intrinsics(width, height, hfov_deg)
    return K, dist, f"estimated from hfov={hfov_deg}"


# ------------------------------------------------------------------ calibration
class Calibration:
    def __init__(self, H, cam_pos, K, dist, image_size, corner_px=None, rms_mm=None):
        self.H = np.asarray(H, dtype=np.float64)
        self.Hinv = np.linalg.inv(self.H)
        self.C = np.asarray(cam_pos, dtype=np.float64)
        self.K = np.asarray(K, dtype=np.float64)
        self.dist = np.asarray(dist, dtype=np.float64)
        self.image_size = tuple(image_size)
        self.corner_px = corner_px or {}
        self.rms_mm = rms_mm
        self.has_dist = bool(np.any(np.abs(self.dist) > 1e-12))
        # If the corner layout is mirrored (corner 3 on the "wrong" side), z = x cross y points
        # down and the camera ends up at negative z. Heights then need the opposite sign, and
        # a left turn of the robot is a clockwise turn in arena coordinates.
        self.zsign = 1.0 if self.C[2] >= 0 else -1.0
        self.mirrored = self.C[2] < 0

    # ---------- construction
    @staticmethod
    def from_corners(corner_px, corner_mm, K, dist, image_size, overhead_height=None):
        """corner_px: {id: (u, v)} image centres, corner_mm: {id: (x, y)}.

        overhead_height: for a camera looking (nearly) straight down whose 4 points cover only a
        small part of the image, the camera position from solvePnP is poorly defined. Then the
        camera is placed above the floor point seen at the image centre, at this height in mm
        ("auto" = keep the height solvePnP found)."""
        ids = sorted(set(corner_px) & set(corner_mm))
        if len(ids) < 4:
            raise ValueError(f"need 4 corner markers, see {ids}")
        img = np.array([corner_px[i] for i in ids], dtype=np.float64)
        obj = np.array([corner_mm[i] for i in ids], dtype=np.float64)
        und = cv2.undistortPoints(img.reshape(-1, 1, 2), K, dist, P=K).reshape(-1, 2)
        H, _ = cv2.findHomography(und, obj, 0)
        obj3 = np.hstack([obj, np.zeros((len(ids), 1))])
        ok, rvec, tvec = cv2.solvePnP(obj3, img, K, dist, flags=cv2.SOLVEPNP_IPPE)
        if not ok:
            ok, rvec, tvec = cv2.solvePnP(obj3, img, K, dist)
        R, _ = cv2.Rodrigues(rvec)
        C = (-R.T @ tvec).flatten()
        if overhead_height is not None:
            pc = np.array([[K[0, 2], K[1, 2], 1.0]]) @ H.T
            cx, cy = pc[0, :2] / pc[0, 2]
            hz = abs(C[2]) if overhead_height == "auto" else float(overhead_height)
            C = np.array([cx, cy, math.copysign(hz, C[2])])
        cal = Calibration(H, C, K, dist, image_size, {int(k): list(map(float, v)) for k, v in corner_px.items()})
        back = cal.to_plane(img, 0.0)
        cal.rms_mm = float(np.sqrt(np.mean(np.sum((back - obj) ** 2, axis=1))))
        return cal

    def save(self, file):
        os.makedirs(os.path.dirname(file) or ".", exist_ok=True)
        with open(file, "w") as f:
            json.dump({"H": self.H.tolist(), "camera_position_mm": self.C.tolist(), "K": self.K.tolist(),
                       "dist": self.dist.tolist(), "image_size": list(self.image_size),
                       "corner_px": {str(k): v for k, v in self.corner_px.items()},
                       "rms_mm": self.rms_mm}, f, indent=2)

    @staticmethod
    def load(file):
        with open(file) as f:
            d = json.load(f)
        return Calibration(d["H"], d["camera_position_mm"], d["K"], d["dist"], d["image_size"],
                           {int(k): v for k, v in d.get("corner_px", {}).items()}, d.get("rms_mm"))

    # ---------- mapping
    def _undistort(self, pts):
        pts = np.asarray(pts, dtype=np.float64).reshape(-1, 2)
        if not self.has_dist:
            return pts
        return cv2.undistortPoints(pts.reshape(-1, 1, 2), self.K, self.dist, P=self.K).reshape(-1, 2)

    def to_floor(self, pts):
        u = self._undistort(pts)
        p = np.hstack([u, np.ones((len(u), 1))]) @ self.H.T
        return p[:, :2] / p[:, 2:3]

    def to_plane(self, pts, h):
        """Image px -> arena mm for points that sit at height h (mm) above the floor."""
        p0 = self.to_floor(pts)
        hs = h * self.zsign
        s = (self.C[2] - hs) / self.C[2]
        return self.C[:2] + (p0 - self.C[:2]) * s

    def to_image(self, xy, h=0.0):
        """Arena mm (points at height h) -> image px (distorted, i.e. as in the raw frame)."""
        xy = np.asarray(xy, dtype=np.float64).reshape(-1, 2)
        hs = h * self.zsign
        p0 = self.C[:2] + (xy - self.C[:2]) * self.C[2] / (self.C[2] - hs)
        p = np.hstack([p0, np.ones((len(p0), 1))]) @ self.Hinv.T
        uv = p[:, :2] / p[:, 2:3]
        if self.has_dist:  # re-apply lens distortion so overlays line up with the raw image
            K = self.K
            n = np.hstack([(uv - K[:2, 2]) / [K[0, 0], K[1, 1]], np.ones((len(uv), 1))])
            uv, _ = cv2.projectPoints(n, np.zeros(3), np.zeros(3), K, self.dist)
            uv = uv.reshape(-1, 2)
        return uv

    def camera_distance(self, xy, h):
        return float(np.linalg.norm(self.C - np.array([xy[0], xy[1], h * self.zsign])))

    def marker_pose(self, det, h, heading_offset_deg=0.0):
        """Detection -> (x, y, theta) in mm / rad. Heading = marker 'up' (the arrow on the print)."""
        c = self.to_plane(det.corners, h)
        centre = c.mean(axis=0)
        top = (c[0] + c[1]) / 2.0
        th = math.atan2(top[1] - centre[1], top[0] - centre[0]) + math.radians(heading_offset_deg)
        return float(centre[0]), float(centre[1]), wrap(th)


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi
