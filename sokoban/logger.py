"""Run logs: logs/<date>_runN/ with events.log, poses.csv, plans.jsonl, commands.csv,
summary.json, raw.mp4 (for --replay) and overlay.mp4 (for the report)."""
import csv
import datetime
import json
import os
import shutil

import cv2


class RunLogger:
    def __init__(self, cfg, mode, enabled=True):
        self.enabled = enabled
        self.cfg = cfg
        self.dir = None
        self.raw = self.overlay = None
        self.t_ref = None
        self.events = []
        if not enabled:
            return
        base = cfg.logging.folder
        from .config import path
        base = path(base)
        os.makedirs(base, exist_ok=True)
        day = datetime.date.today().isoformat()
        n = 1
        while os.path.exists(os.path.join(base, f"{day}_{mode}{n}")):
            n += 1
        self.dir = os.path.join(base, f"{day}_{mode}{n}")
        os.makedirs(self.dir)
        shutil.copy(cfg._file, os.path.join(self.dir, "config_used.yaml"))
        self.ev = open(os.path.join(self.dir, "events.log"), "w", encoding="utf-8")
        self.poses_f = open(os.path.join(self.dir, "poses.csv"), "w", newline="")
        self.poses = csv.writer(self.poses_f)
        self.poses.writerow(["t", "frame", "id", "name", "x_mm", "y_mm", "theta_deg", "seen", "size_px", "state"])
        self.cmd_f = open(os.path.join(self.dir, "commands.csv"), "w", newline="")
        self.cmds = csv.writer(self.cmd_f)
        self.cmds.writerow(["t", "token"])
        self.plans = open(os.path.join(self.dir, "plans.jsonl"), "w")
        self.t = 0.0
        print(f"[log] {self.dir}")

    def set_time(self, t):
        if self.t_ref is None:
            self.t_ref = t
        self.t = t - self.t_ref

    def event(self, t, kind, msg):
        line = f"{self.t:8.2f}  {kind:7s} {msg}"
        print(line)
        self.events.append((self.t, kind, msg))
        if self.enabled:
            self.ev.write(line + "\n")
            self.ev.flush()

    def command(self, token):
        if self.enabled:
            self.cmds.writerow([f"{self.t:.2f}", token])

    def plan(self, t, state, reason, path, standoff):
        if self.enabled:
            self.plans.write(json.dumps({"t": round(self.t, 2), "state": state, "reason": reason,
                                         "path": [[round(x), round(y)] for x, y in path],
                                         "standoff": [round(v, 3) for v in standoff]}) + "\n")

    def poses_row(self, frame_no, world, names, state):
        if not self.enabled:
            return
        for mid, tr in world.tracks.items():
            p = world.get(mid)
            if p is None:
                continue
            import math
            self.poses.writerow([f"{self.t:.2f}", frame_no, mid, names.get(mid, "?"), f"{p.x:.1f}", f"{p.y:.1f}",
                                 f"{math.degrees(p.theta):.1f}", int(p.seen), f"{p.size_px:.1f}", state])

    def video(self, raw_frame, overlay_frame):
        if not self.enabled:
            return
        fps = self.cfg.logging.video_fps
        fourcc = cv2.VideoWriter_fourcc(*"mp4v")
        if self.cfg.logging.save_raw_video and raw_frame is not None:
            if self.raw is None:
                h, w = raw_frame.shape[:2]
                self.raw = cv2.VideoWriter(os.path.join(self.dir, "raw.mp4"), fourcc, fps, (w, h))
            self.raw.write(raw_frame)
        if self.cfg.logging.save_overlay_video and overlay_frame is not None:
            if self.overlay is None:
                h, w = overlay_frame.shape[:2]
                self.overlay = cv2.VideoWriter(os.path.join(self.dir, "overlay.mp4"), fourcc, fps, (w, h))
            self.overlay.write(overlay_frame)

    def snapshot(self, img, name):
        if self.enabled and img is not None:
            cv2.imwrite(os.path.join(self.dir, name), img)

    def close(self, summary):
        if not self.enabled:
            return
        with open(os.path.join(self.dir, "summary.json"), "w") as f:
            json.dump(summary, f, indent=2)
        for f in (self.ev, self.poses_f, self.cmd_f, self.plans):
            f.close()
        for v in (self.raw, self.overlay):
            if v is not None:
                v.release()
        print(f"[log] saved to {self.dir}")
