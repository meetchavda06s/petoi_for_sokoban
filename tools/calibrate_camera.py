#!/usr/bin/env python3
"""OPTIONAL: measure the webcam's lens (intrinsics) with a printed chessboard.

The system works without this (it estimates the lens from camera.hfov_deg), but a real
lens calibration removes barrel distortion and improves accuracy near the image edges.

  1. Print a chessboard with 9x6 inner corners (e.g. https://markhedleyjones.com/projects/calibration-checkerboard-collection),
     measure one square in mm, tape it flat on cardboard.
  2. python tools/calibrate_camera.py --square 25
  3. Hold the board in front of the camera at different angles and distances.
     SPACE = take a picture (need 15+), C = compute and save, Q = quit.
Writes calibration/intrinsics.json (used automatically by run.py).
"""
import argparse
import json
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HERE)
from sokoban import config  # noqa: E402
from sokoban.camera import Camera  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cols", type=int, default=9, help="inner corners per row")
    ap.add_argument("--rows", type=int, default=6, help="inner corners per column")
    ap.add_argument("--square", type=float, required=True, help="square size in mm")
    a = ap.parse_args()
    cfg = config.load()
    cam = Camera(cfg.camera)
    objp = np.zeros((a.rows * a.cols, 3), np.float32)
    objp[:, :2] = np.mgrid[0:a.cols, 0:a.rows].T.reshape(-1, 2) * a.square
    objs, imgs, size = [], [], None
    try:
        while True:
            frame, _ = cam.read()
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            size = gray.shape[::-1]
            ok, corners = cv2.findChessboardCorners(gray, (a.cols, a.rows), cv2.CALIB_CB_FAST_CHECK)
            show = frame.copy()
            if ok:
                cv2.drawChessboardCorners(show, (a.cols, a.rows), corners, ok)
            cv2.putText(show, f"pictures: {len(objs)}  SPACE take  C compute  Q quit", (20, 40),
                        cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 255), 2)
            cv2.imshow("intrinsics", cv2.resize(show, None, fx=0.6, fy=0.6))
            k = cv2.waitKey(1) & 0xFF
            if k == ord(" ") and ok:
                c2 = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1),
                                      (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001))
                objs.append(objp)
                imgs.append(c2)
            elif k == ord("c") and len(objs) >= 8:
                rms, K, dist, _, _ = cv2.calibrateCamera(objs, imgs, size, None, None)
                out = config.path(cfg.camera.intrinsics_file)
                os.makedirs(os.path.dirname(out), exist_ok=True)
                with open(out, "w") as f:
                    json.dump({"K": K.tolist(), "dist": dist.flatten().tolist(), "width": size[0],
                               "height": size[1], "rms_px": rms}, f, indent=2)
                print(f"saved {out}, reprojection error {rms:.3f} px (good: < 0.5)")
                print("Now run: python run.py calibrate")
                break
            elif k in (ord("q"), 27):
                break
    finally:
        cam.close()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
