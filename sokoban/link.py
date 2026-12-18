"""Interface contract layer 2 (optional): JSON over UDP with the Taiwanese team.

We send world state on link.send_port (default 5005), 10 times per second:
  {"v":1,"t":...,"from":"vision","objects":[{"id":10,"name":"petoi","x":..,"y":..,"theta":..,
   "vx":..,"vy":..,"seen":true}, ...],"petoi_path":[[x,y],...],"task_state":"APPROACH","estop":false}
The Pocketbot sends its status to link.listen_port (default 5006):
  {"v":1,"t":...,"from":"pocketbot","mode":"moving","goal":[x,y],"radius_mm":70,"estop":false}
Units: mm, radians, seconds, arena frame (origin corner 0). If nothing arrives for
link.timeout_s we fall back to vision only. Wrong version numbers are rejected loudly.
"""
import json
import math
import socket
import time


class Link:
    def __init__(self, cfg, logger=None):
        lc = cfg.link
        self.cfg, self.log = cfg, logger
        self.enabled = lc.enabled
        self.version = lc.version
        self.timeout = lc.timeout_s
        self.period = 1.0 / lc.rate_hz
        self.dest = [(h, lc.send_port) for h in lc.send_to]
        self.last_send = 0.0
        self.status = None
        self.status_time = -1e9
        self.estop = False
        self.estop_time = float('-inf')
        self.rx_count = 0
        self.bad_count = 0
        self.tx = self.rx = None
        if not self.enabled:
            return
        self.tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.tx.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        self.rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.rx.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            self.rx.bind(("", lc.listen_port))
            self.rx.setblocking(False)
        except OSError as e:
            print(f"[link] cannot listen on {lc.listen_port}: {e} (Pocketbot messages disabled)")
            self.rx = None

    def poll(self):
        """Read status updates, retaining a stop even when ordinary telemetry expires."""
        if self.rx is None:
            return None
        while True:
            try:
                data, addr = self.rx.recvfrom(65535)
            except (BlockingIOError, OSError):
                break
            try:
                msg = json.loads(data.decode())
                if msg.get("v") != self.version:
                    self.bad_count += 1
                    print(f"[link] rejected message with version {msg.get('v')} (expected {self.version}) from {addr}")
                    continue
                if msg.get("from") != "pocketbot":
                    continue
                sent_at = msg.get("t")
                stamped = isinstance(sent_at, (int, float)) and math.isfinite(sent_at)
                if msg.get("estop") is True:
                    self.estop = True
                    if stamped:
                        self.estop_time = max(self.estop_time, sent_at)
                elif msg.get("estop") is False and stamped and sent_at > self.estop_time:
                    self.estop = False
                self.status, self.status_time = msg, time.monotonic()
                self.rx_count += 1
            except Exception:
                self.bad_count += 1
        if time.monotonic() - self.status_time > self.timeout:
            return {"estop": True} if self.estop else None
        return dict(self.status, estop=self.estop)

    @property
    def online(self):
        return time.monotonic() - self.status_time <= self.timeout

    def send(self, world, task, names):
        if self.tx is None:
            return
        now = time.monotonic()
        if now - self.last_send < self.period:
            return
        self.last_send = now
        objs = []
        for mid, p in world.snapshot().items():
            if mid in names and not names[mid].startswith("corner"):
                objs.append({"id": mid, "name": names[mid], "x": round(p.x, 1), "y": round(p.y, 1),
                             "theta": round(p.theta, 3), "vx": round(p.vx, 1), "vy": round(p.vy, 1), "seen": p.seen})
        msg = {"v": self.version, "t": time.time(), "from": "vision", "objects": objs,
               "petoi_path": [[round(x), round(y)] for x, y in (task.path or [])],
               "task_state": task.state, "estop": bool(task.estop)}
        data = json.dumps(msg).encode()
        for d in self.dest:
            try:
                self.tx.sendto(data, d)
            except OSError:
                pass

    def close(self):
        for s in (self.tx, self.rx):
            if s:
                s.close()
