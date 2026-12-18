#!/usr/bin/env python3
"""Ostfalia Sokoban - one entry point.

  python run.py --sim              full task in simulation (no hardware needed)
  python run.py check              check Python packages, cameras, serial ports, config
  python run.py calibrate          calibrate the overhead camera with the 4 corner markers
  python run.py view               live vision + map only (no robot)
  python run.py teleop             drive the Petoi by keyboard, measure stand-off distances
  python run.py                    full task with the real Petoi (press SPACE to start)
  python run.py --replay logs/<run>    replay a recorded run through vision + map

Add --sim to calibrate/view/teleop/run to try them without hardware.
"""
import argparse
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)


def check(cfg, args):
    import platform
    ok = True
    print(f"Python {platform.python_version()} on {platform.system()}")
    try:
        import cv2
        print(f"OpenCV {cv2.__version__}, aruco: {'yes' if hasattr(cv2, 'aruco') else 'NO -> pip install opencv-contrib-python'}")
        gui = True
        try:
            cv2.namedWindow("test")
            cv2.destroyAllWindows()
        except cv2.error:
            gui = False
        print(f"OpenCV windows: {'yes' if gui else 'NO (headless OpenCV installed) -> pip uninstall opencv-python-headless opencv-contrib-python-headless; pip install opencv-contrib-python'}")
    except ImportError:
        print("OpenCV missing -> pip install -r requirements.txt")
        return 1
    from sokoban.config import object_ids, path
    ids = list(object_ids(cfg).values()) + list(cfg.markers.corners)
    if len(set(ids)) != len(ids):
        print(f"CONFIG ERROR: marker IDs are not unique: {ids}")
        ok = False
    else:
        print(f"Marker IDs: corners {sorted(cfg.markers.corners)}, " +
              ", ".join(f"{k} {v}" for k, v in object_ids(cfg).items()))
    from sokoban.camera import is_stream, list_cameras
    cams = list_cameras()
    print("USB cameras found (index, width, height):", cams or "none")
    if is_stream(cfg.camera.index):
        import cv2 as _cv2
        cap = _cv2.VideoCapture(str(cfg.camera.index).strip())
        ok, frame = cap.read() if cap.isOpened() else (False, None)
        cap.release()
        print(f"Camera stream {cfg.camera.index}: " + (f"OK, {frame.shape[1]}x{frame.shape[0]}" if ok else
              "NOT reachable (phone app closed, other program using it, or the phone's address changed)"))
    elif cams and cfg.camera.index not in [c[0] for c in cams]:
        print(f"  WARNING: camera.index {cfg.camera.index} not in that list")
    from sokoban.petoi import guess_port, list_ports
    ports = list_ports()
    print("Serial ports:", ports or "none")
    print(f"  config serial.port = {cfg.serial.port}" + (f" (auto would pick {guess_port()})" if cfg.serial.port == "auto" else ""))
    cal = path("calibration/calibration.json")
    print(f"Calibration: {'found ' + cal if os.path.exists(cal) else 'not yet (python run.py calibrate)'}")
    intr = path(cfg.camera.intrinsics_file)
    print(f"Camera intrinsics: {'found' if os.path.exists(intr) else 'not found, using hfov estimate (fine for a start)'}")
    if args.send:
        from sokoban.petoi import PetoiSerial
        import time
        p = PetoiSerial(cfg)
        for tok in args.send:
            print(f"sending {tok}")
            p.raw(tok)
            time.sleep(args.send_wait)
        p.close()
    return 0 if ok else 1


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("mode", nargs="?", default="run", choices=["run", "view", "calibrate", "teleop", "check"])
    ap.add_argument("--sim", action="store_true", help="simulated camera and Petoi")
    ap.add_argument("--replay", metavar="RUN_DIR_OR_MP4", help="replay a recorded raw.mp4 (vision + map only)")
    ap.add_argument("--config", default=None, help="other config file (default config.yaml)")
    ap.add_argument("--headless", action="store_true", help="no window (tests / servers)")
    ap.add_argument("--fast", action="store_true", help="with --sim --headless: run faster than real time")
    ap.add_argument("--auto", action="store_true", help="start the task without pressing SPACE")
    ap.add_argument("--step", action="store_true",
                    help="step by step: choose the cylinder and target by number, confirm every step with a key")
    ap.add_argument("--no-robot", action="store_true", help="run the full task logic live but do not open the serial port")
    ap.add_argument("--no-log", action="store_true", help="do not write logs/")
    ap.add_argument("--max-time", type=float, default=0, help="stop after this many seconds")
    ap.add_argument("--seed", type=int, default=0, help="random seed for --sim")
    ap.add_argument("--set", nargs="*", default=[], metavar="KEY=VALUE",
                    help="override config, e.g. --set sim.pocketbot_mode=parked sim.petoi_start=[200,800,0]")
    ap.add_argument("--send", nargs="*", help="with 'check': send these tokens to the Petoi, e.g. --send kbalance ksit")
    ap.add_argument("--send-wait", type=float, default=2.0)
    args = ap.parse_args()

    from sokoban import config
    cfg = config.load(args.config)
    for kv in args.set:
        import yaml
        k, v = kv.split("=", 1)
        node = cfg
        parts = k.split(".")
        for p in parts[:-1]:
            node = node[p]
        node[parts[-1]] = config._wrap(yaml.safe_load(v))
    if args.mode == "check":
        return check(cfg, args)
    if args.replay:
        args.mode = "view"
    from sokoban.app import App
    return App(cfg, args).run()


if __name__ == "__main__":
    sys.exit(main())
