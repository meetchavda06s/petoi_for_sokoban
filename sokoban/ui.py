"""The window: live picture with the field, nodes, cups, Petoi and route drawn over it.

Mouse: first click on a node with a cup = pick it, second click on a node = put it there (starts the move).
Right click clears the selection.  Keys: SPACE or ESC = stop the robot now, C = click the field corners again, Q = quit.
"""
import math
import threading

import cv2
import numpy as np

CORNER_HELP = ["node (0,0)", "node (0,3)", "node (4,3)", "node (4,0)"]
GREEN, YELLOW, RED, WHITE, CYAN = (0, 220, 0), (0, 230, 255), (0, 0, 255), (255, 255, 255), (255, 200, 0)
BLUE = (255, 60, 0)


def label(img, text, org, scale, colour=WHITE):
    t = max(1, int(round(scale * 2)))
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), t + 2, cv2.LINE_AA)
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, colour, t, cv2.LINE_AA)


class Ui:
    def __init__(self, cfg, field, scene, petoi):
        self.cfg, self.field, self.scene, self.petoi = cfg, field, scene, petoi
        self.scale = cfg.display.window_scale
        self.ts = cfg.display.text_scale
        self.clicks = []            # corner clicks while calibrating
        self.src = None             # picked node
        self.dst = None             # target node of the running move (drawn blue)
        self.msg = ""
        self.click = None
        self.mouse_nodes = None

    # ---- mouse
    def on_mouse(self, event, x, y, flags, param):
        if event == cv2.EVENT_LBUTTONDOWN:
            self.click = (x / self.scale, y / self.scale)
        elif event == cv2.EVENT_RBUTTONDOWN:
            self.src, self.dst, self.msg = None, None, "selection cleared"

    def _handle_click(self, uv):
        sc = self.scene
        if sc.calib is None or self.clicks_active:
            self.clicks.append(uv)
            if len(self.clicks) == 4:
                self._finish_corners()
            return
        nodes = self.field.nodes()
        pts = sc.calib.to_image(list(nodes.values()), 0.0)
        k = int(np.argmin(np.linalg.norm(pts - np.asarray(uv), axis=1)))
        if np.linalg.norm(pts[k] - np.asarray(uv)) > 90:
            self.msg = "click closer to a node"
            return
        rc = list(nodes)[k]
        if self.petoi.busy.locked():
            self.msg = "the Petoi is busy: SPACE stops it"
            return
        if self.src is None:
            if self.petoi._cup_at(nodes[rc], self.cfg.cups.snap_mm) is None:
                self.msg = f"no cup on node {rc}"
            elif not self.field.reachable(rc) and not (self.cfg.petoi.get("cross_field", True) and self.cfg.petoi.get("inner_nodes")):
                self.msg = f"node {rc} is inner: the Petoi stays outside the paper"
            else:
                self.src, self.msg = rc, f"pick {rc}: now click the target node"
        else:
            src, self.src, self.dst = self.src, None, rc
            self.msg = f"move {src} -> {rc}"
            threading.Thread(target=self.petoi.move_cup, args=(src, rc), daemon=True).start()

    clicks_active = False

    def _finish_corners(self):
        c = [np.asarray(p, float) for p in self.clicks]
        a, b = np.linalg.norm(c[1] - c[0]), np.linalg.norm(c[2] - c[1])
        want = (self.field.cols - 1) / (self.field.rows - 1)
        if a < 1 or b < 1 or max((a / b) / want, want / (a / b)) > 1.6:
            self.msg = "wrong corner order (0->1 runs along the 4 columns, 1->2 along the 5 rows). Click again."
            self.clicks = []
            return
        self.scene.set_corners(self.clicks)
        self.clicks, self.clicks_active = [], False
        self.msg = "calibrated and saved"

    # ---- drawing
    def _draw(self, img):
        sc, f, ts = self.scene, self.field, self.ts
        if sc.calib is None or self.clicks_active:
            n = len(self.clicks)
            for p in self.clicks:
                cv2.circle(img, (int(p[0]), int(p[1])), 8, YELLOW, -1)
            if n < 4:
                label(img, f"Click the centre of the black cross of {CORNER_HELP[n]}", (30, 60), ts * 1.4, YELLOW)
            return
        cal, cc = sc.calib, self.cfg.cups
        cors = cal.to_image(list(f.corners().values()), 0.0).astype(np.int32)
        cv2.polylines(img, [cors], True, CYAN, 2, cv2.LINE_AA)
        if sc.cup_mask is not None:
            cnt, _ = cv2.findContours(sc.cup_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            cv2.drawContours(img, cnt, -1, (255, 0, 255), 1, cv2.LINE_AA)     # cups are only looked for inside
        cups = sc.snapshot()[2]
        for rc, xy in f.nodes().items():
            u, v = cal.to_image([xy], 0.0)[0]
            has = any(math.dist((x, y), xy) <= cc.snap_mm for x, y, _, _ in cups)
            col = YELLOW if rc == self.src else (GREEN if has else WHITE)
            cv2.circle(img, (int(u), int(v)), 10, col, -1 if has else 2, cv2.LINE_AA)
            label(img, f"{rc[0]},{rc[1]}", (int(u) + 12, int(v) - 10), ts * 0.7, col)
        R = cc.radius + self.cfg.petoi.clearance_mm              # the obstacle: cup + clearance (2 mm), nothing more
        for x, y, u, v in cups:
            ring = cal.to_image([(x + R * math.cos(a), y + R * math.sin(a)) for a in np.linspace(0, 2 * math.pi, 24)],
                                cc.height).astype(np.int32)
            cv2.polylines(img, [ring], True, GREEN, 2, cv2.LINE_AA)
        if self.dst is not None:                    # target: blue ring and cross exactly on the node
            u, v = map(int, cal.to_image([f.xy(self.dst)], 0.0)[0])
            cv2.circle(img, (u, v), 26, BLUE, 3, cv2.LINE_AA)
            cv2.line(img, (u - 34, v), (u + 34, v), BLUE, 2, cv2.LINE_AA)
            cv2.line(img, (u, v - 34), (u, v + 34), BLUE, 2, cv2.LINE_AA)
            label(img, "target", (u + 30, v + 30), ts * 0.7, BLUE)
        pose = sc.snapshot()[0]
        if pose:
            ph = self.cfg.petoi.marker.height
            p0 = cal.to_image([pose[:2]], ph)[0]
            tip = (pose[0] + 120 * math.cos(pose[2]), pose[1] + 120 * math.sin(pose[2]))
            p1 = cal.to_image([tip], ph)[0]
            cv2.arrowedLine(img, tuple(map(int, p0)), tuple(map(int, p1)), RED, 3, cv2.LINE_AA, tipLength=0.25)
            ch, sh = math.cos(pose[2]), math.sin(pose[2])               # the outline the footprint guard checks
            for x0, x1, y0, y1 in self.petoi._footprint(self.petoi._carrying):
                box = [(pose[0] + bx * ch - by * sh, pose[1] + bx * sh + by * ch)
                       for bx, by in ((x0, y0), (x1, y0), (x1, y1), (x0, y1))]
                cv2.polylines(img, [cal.to_image(box, 0.0).astype(np.int32)], True, (0, 140, 255), 2, cv2.LINE_AA)
        pts = list(self.petoi.path)
        if pose and pts:
            uv = cal.to_image([pose[:2]] + pts, 0.0).astype(np.int32)
            cv2.polylines(img, [uv], False, YELLOW, 2, cv2.LINE_AA)

    def run(self, quit_event):
        win = "BittleAB"
        cv2.namedWindow(win, cv2.WINDOW_NORMAL)
        cv2.setMouseCallback(win, self.on_mouse)
        if self.scene.calib is None:
            self.clicks_active = True
        while not quit_event.is_set():
            frame = self.scene.snapshot()[4]
            img = frame.copy()
            if self.click:
                click, self.click = self.click, None
                self._handle_click(click)
            self._draw(img)
            label(img, f"{self.petoi.status}", (30, 30), self.ts * 1.2, WHITE)
            if self.msg:
                label(img, self.msg, (30, img.shape[0] - 30), self.ts * 1.2, YELLOW)
            label(img, "click cup node, then target node | SPACE stop | C calibrate | Q quit",
                  (30, img.shape[0] - 70), self.ts, WHITE)
            cv2.imshow(win, cv2.resize(img, None, fx=self.scale, fy=self.scale, interpolation=cv2.INTER_AREA))
            k = cv2.waitKey(30) & 0xFF
            if k in (27, 32):
                self.petoi.abort.set()
                self.msg = "STOP"
            elif k in (ord("c"), ord("C")):
                self.clicks, self.clicks_active, self.src = [], True, None
            elif k in (ord("q"), ord("Q")):
                break
            if cv2.getWindowProperty(win, cv2.WND_PROP_VISIBLE) < 1:
                break
        cv2.destroyAllWindows()
