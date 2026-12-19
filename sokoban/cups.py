"""Cups found by colour: blobs in the picture -> positions in the field frame (mm)."""
import math

import cv2
import numpy as np


def find_cups(frame, calib, cc, petoi_xy=None, exclude_mm=0.0, mask=None):
    """List of (x, y, u, v): cup centre in mm (taken at the height of the cup) and its picture position.
    Blobs within exclude_mm of the Petoi marker are the robot's own blue LEDs and are skipped."""
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    m = cv2.inRange(hsv, np.array(cc.hsv_low, np.uint8), np.array(cc.hsv_high, np.uint8))
    if mask is not None:
        m = cv2.bitwise_and(m, mask)          # only the work area: no reflections, chairs, other fields
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    n, _, stats, cen = cv2.connectedComponentsWithStats(m)
    keep = [i for i in range(1, n) if cc.min_area_px <= stats[i, cv2.CC_STAT_AREA] <= cc.max_area_px]
    if not keep:
        return []
    uv = cen[keep]
    xy = calib.to_plane(uv, cc.height * cc.height_frac)
    out = []
    for (x, y), (u, v) in zip(xy, uv):
        if petoi_xy is not None and math.dist((x, y), petoi_xy) < exclude_mm:
            continue
        out.append((float(x), float(y), float(u), float(v)))
    return out
