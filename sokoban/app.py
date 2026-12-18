"""Main loop: see -> model -> plan -> act, 10 times per second (Baltes' global vision loop).

Modes
  run        live camera + real Petoi, full task (default)
  view       live camera + vision + map only, no robot (detection tests, E1, Pocketbot evidence)
  calibrate  find the four corner markers, save calibration, then show live positions for a tape check
  teleop     drive the Petoi by keyboard and read distances, to measure stand-off values
  --sim      any of the above with simulated camera + Petoi
  --replay   run vision + map on a recorded raw.mp4
"""
import math
import os

import cv2
import numpy as np

from . import config as C
from .camera import Camera, VideoFileCamera
from .colour import ColourObjects
from .clock import RealClock, SimClock
from .link import Link
from .logger import RunLogger
from .petoi import NullPetoi, PetoiSerial
from .planner import Grid
from .task import Task
from .vision import Calibration, CornerAccumulator, MarkerDetector, footprint, load_intrinsics
from .viz import Viz, label
from .world import World

WIN = "Ostfalia Sokoban (Petoi + vision)"


class App:
    def __init__(self, cfg, args):
        self.cfg, self.args = cfg, args
        self.sim = args.sim
        self.mode = args.mode
        self.headless = args.headless
        if not self.sim:
            C.apply_lab_setup(cfg)
        else:
            cfg.petoi["grip_final_mm"] = 0   # the simulated gait has no start-up delay to size the last crawl
            field = cfg.setdefault("field", C.Cfg())
            field["target_xy"] = field.get("target_xy") or cfg.sim.target
        # click: field corners selected with the mouse; colour: cylinders found by colour
        self.click = not self.sim and C.click_mode(cfg)
        self.colour = not self.sim and C.colour_mode(cfg)
        self.names = C.id_names(cfg)
        self.corner_ids = set(cfg.markers.corners)
        rate = cfg.control.rate_hz
        if self.sim:
            speed = 0 if (self.headless and args.fast) else cfg.sim.speed
            self.clock = SimClock(rate, speed)
        elif args.replay:
            self.clock = SimClock(rate, 0 if self.headless else 1.0)
        else:
            self.clock = RealClock(rate)
        tag = ("sim_" if self.sim else "") + ("replay" if args.replay else self.mode)
        self.log = RunLogger(cfg, tag, enabled=not args.no_log and self.mode != "check")
        roi = None if self.sim else cfg.camera.get("roi")
        extra = {}
        for n in ("petoi", "pocketbot", "cylinder", "target"):
            d = cfg.markers[n].get("dictionary")
            if d:
                extra.setdefault(d, []).append(cfg.markers[n].id)
        self.detector = MarkerDetector(cfg.markers.dictionary, roi, extra,
                                       1.0 if self.sim else cfg.camera.get("detect_zoom", 1.0))
        self.objects = ColourObjects(cfg, C.path("calibration/objects.json")) if self.colour else None
        if self.objects is not None:
            self.objects.pos.pop("target", None)  # saved versions may contain an old stacking target
        self.ui = None          # None | "corners" | "confirm" | "objects": mouse set-up screens
        self.clicks = []        # clicked field corners (image px)
        self.mouse = None       # last mouse position (image px)
        self.pending_click = None
        self.world = World(cfg)
        self.robot = None
        self.calib = None
        self.frames = 0
        self.seen_count = {}
        self.warn = None
        self.last_capture = None

    # ---------------------------------------------------------------- setup
    def _open_devices(self):
        cfg, a = self.cfg, self.args
        if self.sim:
            from .sim import SimCamera, SimPetoi, SimState
            self.sim_state = SimState(cfg, seed=a.seed)
            self.cam = SimCamera(cfg, self.sim_state)
            self.robot = SimPetoi(cfg, self.sim_state, self.log)
            K, dist = self.cam.intrinsics()
            self.K, self.dist, self.k_src = K, dist, "simulated camera"
            self.calib_file = C.path("calibration/sim_calibration.json")
            self.calib = None  # always recalibrate in sim
            return
        if a.replay:
            vid = a.replay if a.replay.endswith(".mp4") else os.path.join(a.replay, "raw.mp4")
            self.cam = VideoFileCamera(vid)
            calib_file = os.path.join(os.path.dirname(vid), "calibration.json")
            self.calib_file = calib_file if os.path.exists(calib_file) else C.path("calibration/calibration.json")
        else:
            self.cam = Camera(cfg.camera)
            self.calib_file = C.path("calibration/calibration.json")
        frame, _ = self.cam.read()
        h, w = frame.shape[:2]
        self.K, self.dist, self.k_src = load_intrinsics(C.path(cfg.camera.intrinsics_file), w, h, cfg.camera.hfov_deg)
        print(f"[vision] intrinsics: {self.k_src}")
        if self.mode != "calibrate" and os.path.exists(self.calib_file):
            cal = Calibration.load(self.calib_file)
            if tuple(cal.image_size) != (w, h):
                print(f"[vision] calibration was made at {cal.image_size}, camera gives {(w, h)}: recalibrating")
            else:
                self.calib = cal
                print(f"[vision] loaded {self.calib_file} (camera at {cal.C.round(0)} mm, rms {cal.rms_mm:.2f} mm)")
        if self.click:
            if self.calib is None:
                self._need_window("select the field corners")
                self.ui = "corners"
            elif self.cfg.field.get("ask_on_start", True) and not self.headless:
                self.ui = "confirm"
        if self.mode in ("run", "teleop") and not a.replay and not a.no_robot:
            self.robot = PetoiSerial(cfg, self.log)
        else:
            self.robot = NullPetoi(cfg, self.log)

    def _need_window(self, what):
        if self.headless:
            raise SystemExit(f"field.calibration is 'click': a window is needed to {what}. "
                             f"Run without --headless once (python run.py calibrate).")

    # ---------------------------------------------------------------- calibration
    def _calibrated(self, image_size):
        """Pass a new or loaded calibration to everything that needs it."""
        cal = self.calib
        self.viz.calib = cal
        if self.task is not None:
            self.task.follower.flip = self._flip0 ^ bool(cal.mirrored)
            self.task.calib = cal
        roi = None if self.sim else self.cfg.camera.get("roi")
        focus = None
        if self.click:
            focus = self._focus_mask(image_size)
            self.detector.set_focus(focus)
        if not self.sim:
            self.grid.set_visible(cal, image_size, roi, self.cfg.markers.petoi.height, mask=focus,
                                  margin_mm=self.cfg.field.get("view_margin_mm", 80) if self.click else 0.0)

    def _focus_area_mm(self):
        cs = self.cfg.markers.corners
        pts = np.array([cs[k] for k in sorted(cs)], float)
        m = float(self.cfg.planner.get("arena_margin", 0) or 0) + 60
        (x0, y0), (x1, y1) = pts.min(axis=0) - m, pts.max(axis=0) + m
        return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]

    def _focus_mask(self, image_size):
        """Image area that shows the field plus the work margin, at floor and robot height."""
        w, h = image_size
        rect = self._focus_area_mm()
        hmax = max(self.cfg.markers.petoi.height, self.cfg.markers.cylinder.height + 60)
        pts = np.vstack([self.calib.to_image(rect, 0.0), self.calib.to_image(rect, hmax)])
        hull = cv2.convexHull(pts.astype(np.float32)).astype(np.int32)
        mask = np.zeros((h, w), np.uint8)
        cv2.fillConvexPoly(mask, hull, 255)
        return mask

    def _corner_order_problem(self):
        """Message if the 4 clicks cannot be 0 -> 1 -> 2 -> 3 around the configured field, else None.
        Side 0->1 is the field.corners x side (400 mm), side 1->2 the other one (280 mm): their ratio in the
        picture must roughly match (perspective changes it by well under 1.6x; a wrong order inverts it)."""
        c = [np.asarray(p, float) for p in self.clicks]
        m = [np.asarray(self.cfg.markers.corners[k], float) for k in range(4)]
        side_px = (np.linalg.norm(c[1] - c[0]), np.linalg.norm(c[2] - c[1]))
        side_mm = (np.linalg.norm(m[1] - m[0]), np.linalg.norm(m[2] - m[1]))
        if min(side_px) < 1 or min(side_mm) < 1:
            return None
        r_px, r_mm = side_px[0] / side_px[1], side_mm[0] / side_mm[1]
        if max(r_px / r_mm, r_mm / r_px) > self.cfg.field.get("click_ratio_tol", 1.6):
            return (f"Wrong corner order: 0 -> 1 must run along the {side_mm[0]:.0f} mm side "
                    f"(the other side is {side_mm[1]:.0f} mm). Click again.")
        return None

    def _calibrate_clicked(self, frame):
        h, w = frame.shape[:2]
        px = {k: tuple(map(float, self.clicks[k])) for k in range(4)}
        mm = {k: self.cfg.markers.corners[k] for k in range(4)}
        cal = Calibration.from_corners(px, mm, self.K, self.dist, (w, h),
                                       overhead_height=self.cfg.field.get("camera_height") or "auto")
        cal.save(self.calib_file)
        if self.log.enabled:
            cal.save(os.path.join(self.log.dir, "calibration.json"))
        self.calib = cal
        self.log.event(self.clock.now(), "CALIB",
                       f"field clicked, saved {os.path.basename(self.calib_file)}: camera at ({cal.C[0]:.0f}, "
                       f"{cal.C[1]:.0f}, {abs(cal.C[2]):.0f}) mm, intrinsics {self.k_src}"
                       + (", arena frame mirrored (handled)" if cal.mirrored else ""))

    def _on_mouse(self, event, x, y, flags, param):
        s = self.cfg.display.window_scale
        u, v = x / s, y / s
        self.mouse = (u, v)
        if event == cv2.EVENT_LBUTTONDOWN:
            self.pending_click = (u, v)

    def _setup_screen(self, frame, dets):
        """Mouse set-up screens. Returns (image, key) and changes self.ui."""
        img = frame.copy()
        s = max(0.6, img.shape[1] / 1600)
        cs = self.cfg.markers.corners
        lines = []
        click, self.pending_click = self.pending_click, None
        if self.ui == "corners":
            if click is not None and len(self.clicks) < 4:
                self.clicks.append(click)
            n = len(self.clicks)
            if n == 4:
                problem = self._corner_order_problem()
                if problem:
                    # a wrong order silently distorted every distance in the runs of 17 Dec: refuse it
                    self.clicks, n, self.warn = [], 0, problem
                    self.log.event(self.clock.now(), "CALIB", f"clicks rejected: {problem}")
            if n < 4:
                x, y = cs[n]
                if self.warn:
                    lines.append(self.warn)
                lines += [f"FIELD SET-UP: click field corner {n} of 4  (this corner is at x={x:.0f}, y={y:.0f} mm)",
                         "Go round the field: 0 -> 1 -> 2 -> 3.  0 = origin, 0->1 = x axis (field.corners in config.yaml)",
                         "U = undo last click   Q = quit"]
            else:
                self.warn = None
                self._calibrate_clicked(frame)
                self.clicks = []
                self._calibrated((img.shape[1], img.shape[0]))
                if self.objects is not None:
                    self.objects.clear()   # positions chosen under an old calibration are meaningless now
                    self.objects.save()
                self.ui = "objects" if self._ask_objects() else None
                if self.ui is None:
                    return None
        elif self.ui == "confirm":
            poly = self.calib.to_image([cs[k] for k in sorted(cs)], 0).astype(np.int32)
            cv2.polylines(img, [poly], True, (0, 255, 255), 2, cv2.LINE_AA)
            for k, p in zip(sorted(cs), poly):
                label(img, str(k), tuple(p + 8), 0.8 * s, (0, 255, 255))
            lines = ["Saved field shown in yellow. ENTER = use it   C = click new corners"
                     + ("   K = choose cylinder/target again" if self.objects is not None else "")]
        elif self.ui == "objects":
            self.objects.update(frame, self.calib, self.world, self.detector.mask(frame.shape))
            name = "cylinder"
            if click is not None:
                if not self.objects.pick(name, click, self.calib, self.world):
                    self.warn = "no blue object there - click on a cylinder"
                else:
                    self.warn = None
            if self.objects.selected:
                self.ui = None
                self.warn = None
                return None
            lines = ["Click the CYLINDER TO MOVE (grey circles = blue objects found)", "R = start choosing again   Q = quit"]
            if self.warn:
                lines.append(self.warn)
            self.objects.draw(img, {"cylinder": (0, 220, 0), "target": (255, 120, 0)}, s)
            for nm, b in ((k, v) for k, v in self.objects.pos.items()):
                uv = self.calib.to_image([b], self.world.height(self.objects.ids[nm]))[0].astype(int)
                cv2.circle(img, tuple(uv), 14, (0, 220, 0) if nm == "cylinder" else (255, 120, 0), 2)
                label(img, nm, (uv[0] + 16, uv[1]), 0.6 * s, (0, 220, 0) if nm == "cylinder" else (255, 120, 0))
        if self.ui == "corners":
            for k, p in enumerate(self.clicks):
                cv2.circle(img, (int(p[0]), int(p[1])), 6, (0, 255, 255), 2, cv2.LINE_AA)
                label(img, str(k), (int(p[0]) + 10, int(p[1]) - 10), 0.8 * s, (0, 255, 255))
            if len(self.clicks) > 1:
                cv2.polylines(img, [np.array(self.clicks, np.int32)], False, (0, 255, 255), 1, cv2.LINE_AA)
            self._magnifier(img, frame)
        y = int(36 * s)
        for i, line in enumerate(lines):
            label(img, line, (16, y), 0.7 * s, (0, 255, 0) if i == 0 else None)
            y += int(40 * s)
        return img

    def _magnifier(self, img, frame, r=40, zoom=5):
        """Zoomed view around the mouse in the top-right corner, with a cross for exact clicks."""
        if self.mouse is None:
            return
        h, w = frame.shape[:2]
        u, v = int(self.mouse[0]), int(self.mouse[1])
        if not (r <= u < w - r and r <= v < h - r):
            return
        crop = cv2.resize(frame[v - r:v + r, u - r:u + r], None, fx=zoom, fy=zoom, interpolation=cv2.INTER_NEAREST)
        c = r * zoom
        cv2.line(crop, (c, 0), (c, 2 * c), (0, 0, 255), 1)
        cv2.line(crop, (0, c), (2 * c, c), (0, 0, 255), 1)
        cv2.rectangle(crop, (0, 0), (2 * c - 1, 2 * c - 1), (0, 255, 255), 2)
        img[10:10 + 2 * c, w - 10 - 2 * c:w - 10] = crop

    def _setup_keys(self, k):
        if k == ord("u") and self.ui == "corners" and self.clicks:
            self.clicks.pop()
        elif self.ui == "confirm":
            if k in (13, 10, ord(" ")):
                self.ui = "objects" if self._ask_objects() else None
            elif k == ord("c"):
                self._recalibrate()
            elif k == ord("k") and self.objects is not None and not self.step:
                self.objects.clear()
                self.ui = "objects"
        elif self.ui == "objects" and k == ord("r"):
            self.objects.clear()

    def _ask_objects(self):
        """The click-the-cylinders screen is only for a normal task run (step mode chooses by number,
        calibrate/view/teleop do not need it)."""
        return (self.objects is not None and not self.objects.selected and not self.step
                and self.mode == "run")

    def _recalibrate(self):
        self.robot.stop()
        self.calib = None
        if self.click:
            self.clicks = []
            self.ui = "corners"
        self.log.event(self.clock.now(), "CALIB", "recalibration requested")

    def _calibrate_step(self, frame, dets):
        if not hasattr(self, "acc"):
            self.acc = CornerAccumulator(self.corner_ids, 10 if self.sim else 30)
        self.acc.add(dets)
        if self.acc.ready():
            h, w = frame.shape[:2]
            cal = Calibration.from_corners(self.acc.centres(), self.cfg.markers.corners, self.K, self.dist, (w, h))
            cal.save(self.calib_file)
            if self.log.enabled:
                cal.save(os.path.join(self.log.dir, "calibration.json"))
            self.calib = cal
            del self.acc
            self.log.event(self.clock.now(), "CALIB",
                           f"saved {os.path.basename(self.calib_file)}: camera at ({cal.C[0]:.0f}, {cal.C[1]:.0f}, "
                           f"{abs(cal.C[2]):.0f}) mm, corner fit {cal.rms_mm:.2f} mm, intrinsics {self.k_src}"
                           + (", arena frame mirrored (handled)" if cal.mirrored else ""))
            return True
        return False

    # ---------------------------------------------------------------- main loop
    def _frame_is_new(self, stamp, now):
        if self.sim or self.args.replay:
            return True
        self.world.camera_stale = now - stamp >= self.cfg.safety.get("camera_stale_s", 0.5)
        if self.world.camera_stale or stamp == self.last_capture:
            return False
        self.last_capture = stamp
        return True

    def run(self):
        cfg, a = self.cfg, self.args
        self._open_devices()
        self.grid = Grid(cfg)
        self.link = Link(cfg, self.log) if (cfg.link.enabled and not a.replay) else None
        self.viz = Viz(cfg, self.names)
        self.task = None
        self.step = bool(getattr(a, "step", False) or cfg.control.get("step_mode", False)) and self.mode == "run"
        if self.mode == "run":
            self.task = Task(cfg, self.world, self.grid, self.robot, self.log)
            self.task.step = self.step
            if self.step:
                self.task.status = "Press the NUMBER of the cylinder to move"
        if self.step and self.objects is not None:
            self.objects.clear()   # choose by number in this run
        self._flip0 = bool(self.task.follower.flip) if self.task is not None else False
        if not self.headless:
            cv2.namedWindow(WIN, cv2.WINDOW_NORMAL)
            cv2.setMouseCallback(WIN, self._on_mouse)
        if self.calib is not None:
            self._calibrated(tuple(self.calib.image_size))
        auto_start = a.auto or (self.sim and self.headless)
        done_t = None
        quit_ = False
        t_start = self.clock.now()
        try:
            while not quit_:
                t = self.clock.now()
                self.log.set_time(t)
                if self.sim:
                    self.robot.step(self.clock.dt)
                frame, stamp = self.cam.read()
                if frame is None:
                    break
                if self.link:
                    self.world.link_status = self.link.poll()
                if not self._frame_is_new(stamp, t):
                    if self.world.camera_stale or (self.world.link_status or {}).get("estop"):
                        if self.task is None:
                            self.robot.stop()
                        else:
                            self.task.tick(t)
                            if self.task.state in ("DONE", "FAIL") and done_t is None:
                                done_t = t
                        if self.link:
                            self.link.send(self.world, self.task or _NoTask(), self.names)
                        if not self.headless:
                            msg = "Camera feed stale" if self.world.camera_stale else "Pocketbot E-STOP"
                            label(frame, msg, (30, 50), 1.0, (0, 0, 255))
                            quit_ = self._show(frame, t)
                    if (a.max_time and t - t_start > a.max_time) or (self.headless and done_t is not None and t - done_t > 2.0):
                        break
                    self.clock.tick()
                    continue
                self.frames += 1
                dets = [d for d in self.detector.detect(frame) if d.id in self.names]
                for d in dets:
                    self.seen_count[d.id] = self.seen_count.get(d.id, 0) + 1
                extra = []
                if self.ui is not None:
                    img = self._setup_screen(frame, dets)
                    if img is not None:
                        quit_ = self._show(img, None)
                        self.clock.tick()
                        continue
                    # set-up finished this frame: fall through with the new calibration
                if self.calib is None and self.click:
                    self.ui = "corners"
                    self.clock.tick()
                    continue
                if self.calib is None:
                    self._calibrate_step(frame, dets)
                    if self.calib is None:
                        p = self.acc.progress()
                        extra = ["CALIBRATING: show all four corner markers",
                                 "corners seen: " + "  ".join(f"{k}:{'ok' if v >= self.acc.n else v}" for k, v in sorted(p.items()))]
                        img = self.viz.overlay(frame, dets, None, None, extra)
                        quit_ = self._show(img, None)
                        self.clock.tick()
                        continue
                    h_, w_ = frame.shape[:2]
                    self._calibrated((w_, h_))
                if self._ask_objects() and not self.headless:
                    self.ui = "objects"
                    self.clock.tick()
                    continue
                obs = {}
                self.world.cylinder_shape = None
                for d in dets:
                    if d.id in self.corner_ids or d.id not in self.names:
                        continue
                    if self.colour and d.id in self.objects.ids.values():
                        continue
                    x, y, th = self.calib.marker_pose(d, self.world.height(d.id), cfg.markers.heading_offset.get(d.id, 0))
                    obs[d.id] = (x, y, th, d.size_px)
                    if d.id == cfg.markers.cylinder.id:
                        self.world.cylinder_shape = footprint(self.calib, d.corners, cfg.markers.cylinder.height)
                if self.objects is not None:
                    tk = self.task
                    self.objects.gripping = tk is not None and tk.state == "GRIP"
                    self.objects.ignore_fragments = tk is not None and (
                        (tk.state == "GRIP" and tk.sub in ("picking", "check_back", "check_settle"))
                        or self.world.attach is not None)
                    found = self.objects.update(frame, self.calib, self.world, self.detector.mask(frame.shape))
                    for mid in found:
                        self.seen_count[mid] = self.seen_count.get(mid, 0) + 1
                    obs.update(found)
                    self.world.cylinder_shape = self.objects.cylinder_footprint(self.calib)
                    r = cfg.markers.cylinder.radius
                    self.world.observe_other_cylinders([(x, y, r) for x, y in self.objects.others()],
                                                       found.get(cfg.markers.cylinder.id), t)
                self.world.update(obs, t)
                if self.frames % 20 == 0:
                    self.warn = "Camera moved? Corner markers shifted - press C to recalibrate" \
                        if self.calib.camera_moved(dets, self.corner_ids, 8.0 if not self.sim else 1e9) else None
                if self.task is not None:
                    if auto_start and self.task.state == "IDLE" and (self.step or self.task.target_known()):
                        self.task.start(t)
                    self.task.tick(t)
                    if self.task.state in ("DONE", "FAIL") and done_t is None:
                        done_t = t
                if self.link:
                    self.link.send(self.world, self.task or _NoTask(), self.names)
                    extra.append(f"Pocketbot link: {'online' if self.link.online else 'offline (vision only)'}")
                if self.task is not None:
                    self._task_click(t)
                    if not self.step and self.task.state == "IDLE" and not self.task.target_known():
                        extra.append("Click an empty floor target, then press SPACE to start")
                if self.step:
                    extra += self._step_info()
                if self.warn:
                    extra.append(self.warn)
                if self.mode == "teleop":
                    extra += self._teleop_info()
                if self.mode in ("view", "calibrate") or a.replay:
                    extra += self._view_info()
                shown = frame
                m = self.detector.mask(frame.shape) if self.click else None
                if m is not None and self.cfg.display.get("dim_outside", True):
                    # show only the calibrated work area clearly; everything else is darkened
                    shown = frame.copy()
                    shown[m == 0] = (shown[m == 0] * 0.3).astype(shown.dtype)
                img = self.viz.overlay(shown, dets, self.world, self.task, extra)
                if self.objects is not None:
                    sc = max(0.6, img.shape[1] / 1600)
                    self.objects.draw(img, {"cylinder": (0, 220, 0), "target": (255, 120, 0)}, sc)
                    if self.step and self._choosing() is not None:
                        self.objects.draw_numbers(img, sc)
                if self.click:
                    fa = self.calib.to_image(self._focus_area_mm(), 0).astype(np.int32)
                    cv2.polylines(img, [fa], True, (0, 160, 160), 1, cv2.LINE_AA)
                panel = self.viz.map_panel(img.shape[0], self.world, self.task, self.grid) if cfg.display.show_map else None
                full = self.viz.compose(img, panel, 1.0)
                self.log.poses_row(self.frames, self.world, self.names, self.task.state if self.task else self.mode)
                self.log.video(frame, full)
                quit_ = self._show(full, t)
                if self.headless and done_t is not None and t - done_t > 2.0:
                    break
                if a.max_time and t - t_start > a.max_time:
                    self.log.event(t, "STOP", f"max time {a.max_time}s reached")
                    break
                self.clock.tick()
        except KeyboardInterrupt:
            print("\n[app] interrupted")
        finally:
            if self.robot:
                self.robot.stop()
            if self.task is not None and self.task.result is None and self.task.state != "IDLE":
                self.task.reason = self.task.reason or "aborted by user"
            last = locals().get("full")
            self.log.snapshot(last, "final_frame.png")
            self.log.close(self._summary())
            if self.robot:
                self.robot.close()
            self.cam.close()
            if self.link:
                self.link.close()
            if not self.headless:
                cv2.destroyAllWindows()
        return 0 if (self.task is None or self.task.result == "SUCCESS") else 1

    # ---------------------------------------------------------------- UI
    def _show(self, img, t):
        if self.headless:
            return False
        scale = self.cfg.display.window_scale
        cv2.imshow(WIN, cv2.resize(img, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA) if scale != 1 else img)
        k = cv2.waitKey(1) & 0xFF
        if k in (ord("q"), 27):
            return True
        if self.ui is not None:
            self._setup_keys(k)
            return False
        if self.step and task_keys_step(self, k, t):
            return False
        idle = self.task is None or self.task.state in ("IDLE", "DONE", "FAIL")
        if k == ord("c") and idle:
            self._recalibrate()
        if k == ord("k") and idle and self.objects is not None and not self.step:
            self.objects.clear()
            self.ui = "objects"
        task = self.task
        if task is not None and t is not None:
            if k == ord(" "):
                if self.step and self.objects is not None and "cylinder" not in self.objects.pos:
                    self.warn = "Choose the cylinder first: press 1-9"   # never start without one (run29)
                else:
                    task.start(t)
            elif k == ord("p"):
                task.toggle_pause()
            elif k == ord("s"):
                task.toggle_estop()
                self.log.event(t, "ESTOP", "on" if task.estop else "off")
            elif k == ord("r"):
                task.reset()
                self.log.event(t, "TASK", "reset")
        if self.mode == "teleop" and t is not None:
            if self.world.camera_stale or (self.world.link_status or {}).get("estop") or k in (ord(" "), ord("s")):
                self.robot.stop()
                return False
            keymap = {ord("w"): "forward", ord("e"): "slow_forward", ord("x"): "backward", ord("a"): "turn_left",
                      ord("d"): "turn_right", ord("r"): "rest"}
            if k in keymap:
                self.robot.command(keymap[k])
            elif k == ord("p"):
                self.robot.skill("pick")
            elif k == ord("o"):
                self.robot.skill("place")
        return False

    # ---------------------------------------------------------------- step mode
    def _choosing(self):
        """Which object a number key chooses now: 'cylinder', 'target' or None."""
        task = self.task
        if task is None:
            return None
        if self.objects is not None:
            if "cylinder" not in self.objects.pos and task.state in ("IDLE", "DONE", "FAIL"):
                return "cylinder"
            if self._cylinder_lost():
                return "cylinder"
        if task.gate == "CARRY" or (not self.step and task.state == "IDLE"):
            return "target"
        return None

    def _cylinder_lost(self):
        """Step mode: the chosen cylinder has not been seen for a while before it was gripped
        (pushed, hidden or moved by hand). The user then chooses it again by number."""
        task = self.task
        if not self.step or self.objects is None or task is None or self.world.attach is not None:
            return False
        if task.state not in ("LOCATE", "APPROACH", "ALIGN") or task.gate is not None:
            return False
        return self.objects.lost_for("cylinder") > self.cfg.objects.get("lost_rechoose_s", 2.0)

    def _task_click(self, t):
        """Choose a blue cylinder in step mode or an empty floor location for placement."""
        click, self.pending_click = self.pending_click, None
        what = self._choosing() if click is not None else None
        if what is None:
            return
        task = self.task
        if self.objects is not None and what == "cylinder":
            free = self.objects.numbered()
            near = [n for n, (b, _) in enumerate(free, 1) if np.linalg.norm(b.uv - np.asarray(click)) < 40]
            if near:
                task_keys_step(self, ord("0") + near[0], t)
                return
        if what == "cylinder":
            self.warn = "no blue cylinder there - click on one, or press its number"
            return
        xy = self.calib.to_plane([click], 0.0)[0]
        mask = self.detector.mask((self.calib.image_size[1], self.calib.image_size[0]))
        u, v = map(int, click)
        if not (0 <= u < self.calib.image_size[0] and 0 <= v < self.calib.image_size[1]) or (mask is not None and not mask[v, u]):
            self.warn = "Choose an empty floor target inside the camera view"
            return
        self.warn = task.floor_target_problem(xy)
        if self.warn is None:
            task.set_target_spot(xy, t)

    def _step_info(self):
        """Step mode: put the current instruction in the task's status line (shown once, on top)."""
        task = self.task
        what = self._choosing()
        if what == "cylinder" and self._cylinder_lost():
            n = len(self.objects.numbered())
            task.status = (f"Cylinder lost (moved?): press 1-{n} (or click) to choose it again"
                           if n else "Cylinder lost and no blue cylinders found: put it back in view")
        elif what == "cylinder":
            n = len(self.objects.numbered()) if self.objects is not None else 0
            task.status = (f"STEP 1: press 1-{n} (or click) to choose the CYLINDER to move"
                           if n else "STEP 1: no blue cylinders found in the field")
        elif what == "target" and not task.target_known():
            task.status = "STEP 4: click an empty floor target"
        elif task.gate is not None:
            num = {"APPROACH": 2, "GRIP": 3, "CARRY": 5, "PLACE": 6}[task.gate]
            task.status = f"STEP {num}: " + task.gate_prompt()
        elif task.state in ("DONE", "FAIL"):
            task.status = "Finished. N = new round   Q = quit"
        return []

    def _teleop_info(self):
        w, m = self.world, self.cfg.markers
        p = w.get(m.petoi.id)
        lines = ["TELEOP  W walk  E crawl  X back  A/D turn  SPACE stop  P pick  O put  R rest  Q quit"]
        if p is None:
            return lines + ["Petoi marker not visible"]
        for name in ("cylinder", "target"):
            o = w.get(m[name].id)
            if o is not None:
                d = math.dist((p.x, p.y), (o.x, o.y))
                err = math.degrees(math.atan2(o.y - p.y, o.x - p.x) - p.theta)
                err = (err + 180) % 360 - 180
                key = "grip_standoff" if name == "cylinder" else "place_standoff"
                lines.append(f"{name}: distance {d:.0f} mm, heading error {err:+.0f} deg  -> petoi.{key}: {d:.0f}")
        pb = w.get(m.pocketbot.id)
        if pb is not None:
            lines.append(f"pocketbot: {math.dist((p.x, p.y), (pb.x, pb.y)):.0f} mm away, speed {pb.speed:.0f} mm/s")
        return lines

    def _view_info(self):
        lines = [f"frames {self.frames}   detection rate: " + "  ".join(
            f"{self.names.get(i, i)}:{100 * self.seen_count.get(i, 0) / max(self.frames, 1):.0f}%"
            for i in sorted(self.names) if i not in self.corner_ids)]
        if self.mode == "calibrate" and self.calib is not None:
            lines.append(f"CALIBRATED  camera height {abs(self.calib.C[2]):.0f} mm. Check positions with a tape "
                         f"measure. C = redo, Q = quit")
        return lines

    def _summary(self):
        s = {"mode": self.mode, "sim": self.sim, "frames": self.frames,
             "detection_rate": {self.names.get(i, str(i)): round(self.seen_count.get(i, 0) / max(self.frames, 1), 3)
                                for i in sorted(self.names)}}
        if self.calib is not None:
            s["camera_position_mm"] = [round(v, 1) for v in self.calib.C]
        t = self.task
        if t is not None:
            reasons = {}
            for _, r in t.replans:
                reasons[r] = reasons.get(r, 0) + 1
            s.update({"result": t.result or ("not started" if t.state == "IDLE" else "aborted"),
                      "reason": t.reason, "final_state": t.state, "time_s": round(t.elapsed, 1),
                      "floor_target_mm": t.target_ref,
                      "replans": len(t.replans), "replan_reasons": reasons,
                      "safety_stops": len(t.safety_events),
                      "safety_reasons": sorted({r.split(' (')[0] for _, r in t.safety_events}),
                      "retries": t.retries, "check": t.check_info})
        if self.sim:
            st = self.sim_state
            s["sim_truth"] = {"cylinder_state": st.cyl_state, "cylinder": [round(v) for v in st.cyl],
                              "target": st.target, "pocketbot_contacts": st.collisions,
                              "cylinder_contacts": st.cylinder_contacts,
                              "pocketbot_mode": st.pb_mode}
        return s


class _NoTask:
    path = None
    state = "VIEW"
    estop = False


def task_keys_step(app, k, t):
    """Step-mode keys: numbers choose objects, ENTER / G / L / D approve the waiting step.
    Returns True if the key was used."""
    task = app.task
    if task is None or t is None or k == 255:
        return False
    if ord("1") <= k <= ord("9"):
        what = app._choosing()
        if what != "cylinder" or app.objects is None:
            return False
        again = app._cylinder_lost()
        n = k - ord("0")
        if not app.objects.choose(what, n):
            app.warn = f"there is no number {n}"
            return True
        app.warn = None
        app.log.event(t, "STEP", f"user {'re-' if again else ''}chose {what} = number {n} at "
                                 f"({app.objects.pos[what][0]:.0f}, {app.objects.pos[what][1]:.0f})")
        if what == "cylinder":
            app.world.tracks.pop(app.cfg.markers.cylinder.id, None)
            if again:
                # carry on from here: the task re-plans to the cylinder's new position
                task.cyl_ref = app.objects.pos["cylinder"]
                if task.state == "APPROACH":
                    task.need_replan = "cylinder chosen again"
            else:
                task.start(t)
        return True
    if k == ord("n") and task.state in ("DONE", "FAIL"):
        task.reset()
        task.status = "Press the NUMBER of the cylinder to move"
        if app.objects is not None:
            app.objects.clear()
            app.world.other_obstacles = []
        return True
    if k in (13, 10):
        return task.approve(t)
    if k in (ord("g"), ord("l"), ord("d")) and task.gate is not None:
        return task.approve(t, chr(k))
    return False
