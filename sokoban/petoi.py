"""Petoi (OpenCat) serial driver. Only this file talks to the robot.

* Sends ASCII skill tokens such as kwkF, kbalance (see config.commands).
* Gait commands are only sent when they change, never faster than serial.min_interval.
* Skills (pick / place) are always sent.
* On stop or exit the robot gets the stop token (kbalance) so it stands still.
"""
import re
import threading
import time

try:
    import serial
    import serial.tools.list_ports
except ImportError:  # pragma: no cover
    serial = None


def list_ports():
    if serial is None:
        return []
    return [(p.device, p.description) for p in serial.tools.list_ports.comports()]


def guess_port():
    """Pick the most likely Petoi port (USB serial adapters / Bluetooth SPP)."""
    ports = list_ports()
    keys = ("usb", "ch340", "ch910", "cp210", "ftdi", "uart", "bittle", "petoi", "bluetooth", "acm", "usbmodem", "wch")
    for dev, desc in ports:
        if any(k in (dev + " " + desc).lower() for k in keys):
            return dev
    # skip built-in motherboard ports (Linux ttyS*, Windows COM1 without description)
    rest = [d for d, desc in ports if not d.startswith("/dev/ttyS") and not (d == "COM1" and "usb" not in desc.lower())]
    return rest[0] if rest else None


# legs (joints 8-15) of the Petoi "buttUp" posture for Bittle X+Arm: front low, back high
LOW_LEGS = {8: 5, 9: 5, 10: 3, 11: 3, 12: 40, 13: 40, 14: 18, 15: 18}


# legs of the Petoi "rest" posture (lying down), from the Petoi Desktop App posture table
REST_LEGS = {8: 75, 9: 75, 10: 75, 11: 75, 12: -55, 13: -55, 14: -55, 15: -55}


def crouch_legs(stand, fraction):
    """Even crouch with all four legs: `fraction` of the way from standing (pose list) to lying down."""
    return {j: round(stand[j] + (REST_LEGS[j] - stand[j]) * fraction) for j in REST_LEGS}


def front_legs(stand, fraction):
    """Bend only the front: `fraction` of the way from standing to the "buttUp" legs (1 = full)."""
    return {j: round(stand[j] + (LOW_LEGS[j] - stand[j]) * fraction) for j in LOW_LEGS}


class _Abort(Exception):
    pass


class PetoiSerial:
    def __init__(self, cfg, logger=None):
        if serial is None:
            raise RuntimeError("pyserial missing: pip install -r requirements.txt")
        sc = cfg.serial
        port = sc.port if sc.port != "auto" else guess_port()
        if not port:
            raise RuntimeError("No serial port found. Plug in the Petoi (USB or pair Bluetooth) and run "
                               "'python run.py check'.")
        self.cfg = cfg
        self.cmds = cfg.commands
        self.term = sc.terminator.encode().decode("unicode_escape")
        self.min_interval = sc.min_interval
        self.echo = sc.echo
        self.log = logger
        print(f"[petoi] opening {port} @ {sc.baud}")
        self.ser = serial.Serial(port, sc.baud, timeout=0.05, write_timeout=1)
        self.port = port
        time.sleep(sc.startup_wait)  # boards reset when the port opens
        self.ser.reset_input_buffer()
        self.last = None
        self.last_time = 0.0
        self._lock = threading.RLock()
        self._run = True
        self.joints = None            # last joint angles reported by the board ('j' query)
        self.joints_t = 0.0
        self._macro = None            # running joint sequence (slow put-down), see skill()
        self._macro_abort = threading.Event()
        self._release_pending = threading.Event()
        self._release_confirmed = threading.Event()
        self.skill_ok = None
        self._holding_place = False
        self._floor_place_attempted = False
        self._reader = threading.Thread(target=self._read_loop, daemon=True)
        self._reader.start()
        self.stop()

    def _read_loop(self):
        buf = b""
        while self._run:
            try:
                data = self.ser.read(256)
            except Exception:
                time.sleep(0.2)
                continue
            if data:
                buf += data
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    txt = line.decode(errors="replace").strip()
                    nums = re.findall(r"-?\d+", txt)
                    if len(nums) == 16 and txt.count(",") >= 15:   # answer to 'j': 16 joint angles
                        self.joints, self.joints_t = [int(v) for v in nums], time.monotonic()
                        continue
                    if txt and self.echo:
                        print(f"[petoi<] {txt}")

    def _write(self, token, abort=None):
        with self._lock:
            wait = self.min_interval - (time.monotonic() - self.last_time)
            if wait > 0 and abort is not None:
                abort.wait(wait)
            elif wait > 0:
                time.sleep(wait)
            if abort is not None and abort.is_set():
                raise _Abort()
            data = (token + self.term).encode()
            try:
                self._send_bytes(data)
            except Exception as e:  # reconnect once
                print(f"[petoi] write failed ({e}), reconnecting")
                try:
                    self.ser.close()
                    self.ser.open()
                    if abort is not None and abort.is_set():
                        raise _Abort()
                    self._send_bytes(data)
                except _Abort:
                    raise
                except Exception as e2:
                    print(f"[petoi] reconnect failed: {e2}")
                    self.last = None
                    return False
            self.last_time = time.monotonic()
        if self.log:
            self.log.command(token)
        return True

    def _send_bytes(self, data):
        sent = self.ser.write(data)
        if sent is not None and sent != len(data):
            raise OSError("incomplete serial write")

    def raw(self, token):
        with self._lock:
            if token == self.cmds.backward and not self.backward_ready:
                print("[petoi] backward command blocked: verify its direction in an empty arena first")
                return False
            self._holding_place = False
            ok = self._write(token)
            if ok and token != self.cmds.stop:
                self._floor_place_attempted = False
            self.last = token if ok else None
            return ok

    # --- public API (same as SimPetoi)
    def command(self, name):
        """Gait / posture by abstract name, sent only if it changed."""
        token = self.cmds[name]
        with self._lock:
            if name == "backward" and not self.backward_ready:
                print("[petoi] backward command blocked: verify its direction in an empty arena first")
                return False
            if name == "stop" and self._holding_place:
                return True  # stationary with the claw lifted; a posture skill can move it
            if self.busy and name != "stop":
                return False
            return token == self.last or self.raw(token)

    @property
    def backward_ready(self):
        return bool(self.cfg.serial.get("backward_verified", False))

    def skill(self, name, *, verify_release=False):
        token = self.cmds[name]
        if token.startswith("@"):            # our own joint sequence instead of a firmware skill
            return self._start_macro(token[1:], verify_release)
        if self.busy:
            return False
        self.skill_ok = self.raw(token)
        return self.skill_ok

    # --- joint sequences (built from single-joint moves, so they can be slow)
    def query_joints(self, timeout=1.5, abort=None):
        t0 = time.monotonic()
        if not self._write("j", abort):
            return None
        while time.monotonic() - t0 < timeout:
            if self.joints is not None and self.joints_t >= t0:
                return list(self.joints)
            if abort is None:
                time.sleep(0.02)
            elif abort.wait(0.02):
                raise _Abort()
        return None

    def _start_macro(self, name, verify_release):
        fn = {"floorput": lambda: self._floor_put(verify_release),
              "slowput": self._slow_put, "slowpick": self._slow_pick}.get(name)
        if fn is None:
            raise ValueError(f"unknown joint sequence @{name}")
        if self.busy or (name == "floorput" and not self.floor_place_ready):
            return False
        self._macro_abort.clear()
        self.skill_ok = None
        self._holding_place = False
        self._floor_place_attempted = name == "floorput"
        self._macro = threading.Thread(target=self._run_macro, args=(fn,), daemon=True)
        self._macro.start()
        return True

    def _run_macro(self, fn):
        try:
            self.skill_ok = fn() is not False and not self._macro_abort.is_set()
        except _Abort:
            self.skill_ok = False
        finally:
            self._release_pending.clear()
            self._macro = None

    def _move(self, targets, seconds, cur):
        """Move several joints together, in small steps, to targets {joint: angle}."""
        dt = max(self.min_interval, 0.15)
        n = max(1, int(round(seconds / dt)))
        start = {j: cur[j] for j in targets}
        for k in range(1, n + 1):
            if self._macro_abort.is_set():
                raise _Abort()
            pairs = " ".join(f"{j} {round(start[j] + (a - start[j]) * k / n)}" for j, a in targets.items())
            if not self._write("i " + pairs, self._macro_abort):
                raise _Abort()
        for j, a in targets.items():
            cur[j] = a

    def _pause(self, seconds):
        if self._macro_abort.wait(seconds):
            raise _Abort()

    def _low_legs(self, sp, start):
        if sp.get("low_mode", "front") == "crouch":
            return crouch_legs(start, float(sp.get("crouch_fraction", 0.4)))
        if sp.get("low_legs"):
            return {int(j): a for j, a in sp.low_legs.items()}
        return front_legs(start, float(sp.get("front_fraction", 1.0)))

    def _pick_low_legs(self, pk, sp, start):
        """Body lowering for the pick (and the put-down when same_as_pick): front bend or crouch."""
        mode = pk.get("low_mode")
        if mode == "front":
            return front_legs(start, float(pk.get("front_fraction", 1.0)))
        if mode == "crouch" or pk.get("crouch_fraction") is not None:
            return crouch_legs(start, float(pk.get("crouch_fraction", 0.2)))
        return self._low_legs(sp, start)

    def _pose(self, sp):
        return self.query_joints(abort=self._macro_abort) or list(sp.get("default_pose", [0] * 16))

    @property
    def floor_place_ready(self):
        sp = self.cfg.get("floor_place") or {}
        release = sp.get("release_angle")
        return (self.cmds.place == "@floorput" and isinstance(release, (int, float))
                and -90 <= release < sp.get("clear_angle", 50) <= 90)

    @property
    def floor_release_pending(self):
        return self._release_pending.is_set()

    def confirm_floor_release(self):
        if self.floor_release_pending:
            self._release_confirmed.set()

    def _floor_put(self, verify_release):
        """Set down from a level stance, clear the cylinder, and hold the final pose."""
        sp = self.cfg.floor_place
        cur = self.query_joints(abort=self._macro_abort)
        if cur is None:
            raise _Abort()  # a guessed starting pose can jerk the arm or drop the cylinder
        self.last = None
        self._move({1: sp.release_angle}, sp.lower_s, cur)
        self._pause(sp.settle_s)
        release = True
        if verify_release:
            self._release_confirmed.clear()
            self._release_pending.set()
            deadline = time.monotonic() + sp.get("release_timeout_s", 5.0)
            while not self._release_confirmed.is_set() and time.monotonic() < deadline:
                self._pause(0.02)
            release = self._release_confirmed.is_set()
            self._release_pending.clear()
        if release:
            self._move({2: sp.claw_open}, sp.open_s, cur)
            self._pause(sp.settle_s)
        self._move({1: sp.clear_angle}, sp.lift_s, cur)
        self._pause(sp.settle_s)
        with self._lock:
            if self._macro_abort.is_set():
                raise _Abort()
            self._holding_place = True
        return release

    def _slow_put(self):
        """Gentle put-down: lower the body (if set) with the claw closed, open the claw slowly,
        lift the arm, stand up. The arm stays up so it cannot touch the cylinder while the robot
        backs away; the next gait command brings it back."""
        sp = self.cfg.get("slow_place") or {}
        pk = self.cfg.get("slow_pick") or {}
        cur = self._pose(sp)
        start = list(cur)
        lift, claw = 1, 2
        if sp.get("same_as_pick", False):
            # exact reverse of the pick: same body lowering and the same arm angle as when it was gripped
            low = self._pick_low_legs(pk, sp, start)
            down = dict(low)
            down[lift] = pk.get("arm", 0)
        else:
            low = self._low_legs(sp, start)
            down = dict(low)
        self.last = None
        if any(down[j] != cur[j] for j in down):
            self._move(down, sp.get("lower_s", 2.5), cur)                     # body down, cylinder to the floor
            self._pause(sp.get("settle_s", 0.6))
        self._move({claw: sp.get("claw_open", 60)}, sp.get("open_s", 1.5), cur)  # release slowly
        self._pause(sp.get("settle_s", 0.6))
        # still crouched: lift the open claw slowly up and away, so it leaves the cylinder vertically
        self._move({lift: sp.get("arm_up", 50)}, sp.get("lift_s", 2.0), cur)
        if sp.get("stand_before_backoff", False) and any(start[j] != cur[j] for j in low):
            self._move({j: start[j] for j in low}, sp.get("stand_s", 2.0), cur)  # stand up in place
        # otherwise the robot stays crouched; the back-off (kbk) raises the body while walking away

    def _slow_pick(self):
        """Gentle pick: open the claw, lower the body (if set), close the claw slowly around the
        cylinder, stand up slowly. Same body lowering as the slow put-down (slow_place)."""
        sp = self.cfg.get("slow_place") or {}
        pk = self.cfg.get("slow_pick") or {}
        cur = self._pose(sp)
        start = list(cur)
        # the pick has its own body lowering (slow_pick); the put-down uses the same when same_as_pick
        low = self._pick_low_legs(pk, sp, start)
        lift, claw = 1, 2
        self.last = None
        self._move({lift: pk.get("arm", 0), claw: pk.get("claw_open", sp.get("claw_open", 60))},
                   pk.get("open_s", 1.0), cur)                                  # arm down, claw open
        if any(low[j] != cur[j] for j in low):
            self._move(low, sp.get("lower_s", 2.5), cur)
        self._pause(sp.get("settle_s", 0.6))
        self._move({claw: pk.get("claw_closed", 0)}, pk.get("close_s", 1.5), cur)  # close slowly around it
        self._pause(sp.get("settle_s", 0.6))
        if any(start[j] != cur[j] for j in low):
            self._move({j: start[j] for j in low}, sp.get("stand_s", 2.0), cur)  # lift by standing up slowly
        if pk.get("arm_carry", 0) != cur[lift]:
            self._move({lift: pk.get("arm_carry", 0)}, pk.get("lift_s", 1.0), cur)

    def stop(self):
        if self.busy and not self._holding_place:
            self._macro_abort.set()
        return self.command("stop")

    @property
    def busy(self):
        return self._macro is not None

    def close(self):
        self._macro_abort.set()
        try:
            if not self._holding_place:
                self.stop()
                time.sleep(0.5)
                if not self._floor_place_attempted:
                    self.raw(self.cmds.rest)
                    time.sleep(0.3)
        finally:
            self._run = False
            self.ser.close()


class NullPetoi:
    """Used by 'view' and '--replay': accepts commands and does nothing."""

    def __init__(self, cfg, logger=None):
        self.cmds = cfg.commands
        self.last = None
        self.log = logger

    def command(self, name):
        tok = self.cmds[name]
        if tok != self.last and self.log:
            self.log.command(tok)
        self.last = tok

    def skill(self, name, *, verify_release=False):
        self.last = self.cmds[name]
        if self.log:
            self.log.command(self.last)

    def raw(self, token):
        self.last = token

    def stop(self):
        self.command("stop")

    busy = False

    def close(self):
        pass
