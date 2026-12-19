"""Petoi serial driver. The camera loop calls command() and never waits: a sender thread writes the
latest wish, and only when it differs from what was sent last (Petoi's own send() blocks for every
echo, which made the old code lag). do() is for one-shot skills (pick, put)."""
import re
import struct
import threading
import time

try:
    import serial
    from serial.tools import list_ports
except ImportError:                      # the camera part still works without pyserial
    serial = list_ports = None

from .log import log


def ports():
    return [(p.device, p.description) for p in list_ports.comports()] if list_ports else []


class Robot:
    def __init__(self, cfg):
        if serial is None:
            raise RuntimeError("pyserial missing: pip install -r requirements.txt")
        sc = cfg.serial
        self.cmds = cfg.commands
        self.min_interval = float(sc.min_interval)
        self.echo_wait = float(sc.echo_wait)
        log(f"[robot] opening {sc.port} @ {sc.baud}")
        self.ser = serial.Serial(sc.port, sc.baud, timeout=0.05, write_timeout=1)
        time.sleep(sc.startup_wait)               # the board may reset when the port opens
        self.ser.reset_input_buffer()
        self.want = self.sent = None
        self.t_write = 0.0
        self.lock = threading.Lock()              # protects `want`
        self.wlock = threading.Lock()             # one writer at a time; never held while sleeping
        self.echo = threading.Event()
        self.echo_token = None
        self.joint_angles, self.joint_t = None, 0.0   # last answer to 'j' (16 joint angles)
        self._run = True
        threading.Thread(target=self._read, daemon=True).start()
        threading.Thread(target=self._send, daemon=True).start()
        if sc.get("gyro_off"):
            self.write("G")
        self.command("stop")

    # ---- plumbing
    def _read(self):
        buf = b""
        while self._run:
            try:
                buf += self.ser.read(256)
            except Exception:
                time.sleep(0.2)
                continue
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                txt = line.decode("latin-1").strip()
                nums = re.findall(r"-?\d+", txt)
                if len(nums) == 16 and txt.count(",") >= 15:        # answer to 'j'
                    self.joint_angles, self.joint_t = [int(v) for v in nums], time.monotonic()
                    continue
                if txt and self.echo_token and txt == self.echo_token:
                    self.echo.set()

    def _send(self):
        while self._run:
            with self.lock:
                w = self.want
            if w is not None and w != self.sent and time.monotonic() - self.t_write >= self.min_interval:
                try:
                    self.write(w)
                    self.sent = w
                except Exception as e:
                    log(f"[robot] write failed: {e}")
            time.sleep(0.01)

    def write(self, token):
        with self.wlock:
            self.ser.write((token + "\n").encode())
            self.t_write = time.monotonic()
        log(f"[robot] > {token}")

    def token(self, name):
        return self.cmds.get(name, name)

    # ---- API
    def command(self, name):
        """Latest wish wins; sent only if it changed. Never blocks."""
        with self.lock:
            self.want = self.token(name)

    def stop(self):
        self.command("stop")

    def resend(self):
        """Send the current gait again (the board sometimes drops a token sent right after another)."""
        with self.lock:
            self.sent = None

    def do(self, name, wait_s=0.0, echo=True):
        """Send a one-shot skill now, wait for its token echo (best effort), then wait wait_s."""
        tok = self.token(name)
        with self.lock:
            self.want = None
        gap = self.min_interval - (time.monotonic() - self.t_write)
        if gap > 0:
            time.sleep(gap)
        self.echo.clear()
        self.echo_token = tok[0]
        self.write(tok)
        self.sent = tok
        if echo and not self.echo.wait(self.echo_wait):
            log(f"[robot] no echo for {tok} (carrying on)")
        time.sleep(wait_s)

    def joints(self, timeout=0.8):
        """Ask the board for its 16 joint angles ('j'); None if it does not answer in time."""
        with self.lock:
            self.want = None
        t0 = time.monotonic()
        gap = self.min_interval - (t0 - self.t_write)
        if gap > 0:
            time.sleep(gap)
        self.write("j")
        while time.monotonic() - t0 < timeout:
            if self.joint_angles is not None and self.joint_t >= t0:
                return list(self.joint_angles)
            time.sleep(0.02)
        return None

    def joint_move(self, targets, seconds, cur, step_s=0.15, check=None, hold=()):
        """Move arm joints together, in small steps, from cur to targets {joint: angle} ('i j a j a'): the slow
        version of a skill. cur is updated. check() is called before each step and may raise to abort.
        hold: joints that are not moved but re-sent at their current angle in every command. Without it the board
        let the claw open by itself when a command with leg joints arrived (lab video 2026-12-19: cup dropped)."""
        with self.lock:
            self.want = None
        n = max(1, int(round(seconds / step_s)))
        start = {j: cur[j] for j in targets}
        for k in range(1, n + 1):
            if check:
                check()
            pairs = " ".join(f"{j} {round(start[j] + (a - start[j]) * k / n)}" for j, a in targets.items())
            pairs += "".join(f" {j} {round(cur[j])}" for j in hold if j not in targets)
            gap = self.min_interval - (time.monotonic() - self.t_write)
            self.write("i " + pairs)
            time.sleep(max(step_s, gap))
        for j, a in targets.items():
            cur[j] = a
        self.sent = None

    def send_skill(self, data, wait_s):
        """Hand a whole skill to the firmware ('K' + the skill bytes + '~', as Petoi's ardSerial.py and Skill
        Composer send it). The firmware plays it with its own smooth interpolation, like kpickF; joint commands
        sent one small step at a time made the servos jerk (lab video 2026-12-19)."""
        with self.lock:
            self.want = None
        gap = self.min_interval - (time.monotonic() - self.t_write)
        if gap > 0:
            time.sleep(gap)
        with self.wlock:
            self.ser.write(b"K" + struct.pack("b" * len(data), *data) + b"~")
            self.t_write = time.monotonic()
        log(f"[robot] > K skill ({(len(data) - 7) // 20} frames)")
        self.sent = None
        time.sleep(wait_s)

    def close(self):
        self._run = False
        try:
            if getattr(self, "arm_up", False):
                log("[robot] arm held up after the put-down: no krest (it would swing the arm to the floor in front); "
                    "the robot stays standing")
            else:
                self.write(self.token("rest"))
            self.ser.close()
        except Exception:
            pass


# The firmware pick kpickF, frame by frame: 16 joint angles each (Petoi OpenCatEsp32, src/InstinctBittleESP_arm.h,
# skill pickF). Joint 1 = arm (positive = DOWN towards the floor), joint 2 = claw (0 shut, 65 open), 8-15 = legs.
PICK_F = [
    [0, -10,  0,   0,  0,  0,   0,   0, 16, 16, 30, 30,  30,  30, 30, 30],   # 0 standing, arm up, claw shut
    [0, -10, 65,   0,  0,  0,   0,   0, 16, 16, 30, 30,  30,  30, 30, 30],   # 1 claw opens
    [0,  10, 65, -10, 10, 10, -20, -20,  5,  5, 10, 10,  20,  20, 50, 50],   # 2 leans forward, arm going down
    [0,  75, 65, -10, 10, 10, -20, -20, 53, 53, 40, 40, -28, -28, 35, 35],   # 3 deep bow, open claw around the cup
    [0,  75,  0, -10, 10, 10, -20, -20, 53, 53, 40, 40, -28, -28, 35, 35],   # 4 claw shuts on the cup
    [0,   0,  0,   0,  0,  0,   0,   0, 20, 20, 30, 30,  30,  30, 30, 30],   # 5 stands up holding it (carrying pose)
]


def put_skill(sp):
    """kpickF backwards as one firmware skill: frames 4, 3, 2, 1, 0 of PICK_F, each with its own speed
    (firmware speed: smaller = slower) and a pause after it (in the firmware's delay units)."""
    # Ends with the claw OPEN (frame 1). Closing it here (frame 0) caught the cup again and the walk back
    # dragged it (lab 2026-12-19); kbalance closes it once the robot has backed away.
    # Extra frame after the release: still in the deep bow, only the open claw rises (arm sp.lift_arm). Rising and
    # leaning back at once let the open jaws catch the top of the cup and tip it over (lab 2026-12-19).
    lift = list(PICK_F[3])
    lift[1] = sp.lift_arm
    frames = ((PICK_F[4], sp.bow_speed, 2), (PICK_F[3], sp.open_speed, sp.release_pause),
              (lift, sp.lift_speed, 2), (PICK_F[2], sp.rise_speed, 0), (PICK_F[1], sp.stand_speed, 0))
    data = [-len(frames), 0, 0, 1, 0, 0, 0]             # frames, no body tilt, behaviour (as pickF's header)
    for angles, speed, delay in frames:
        data += list(angles) + [speed, delay, 0, 0]
    return data


ARM_UP = {0: 0, 1: -10, 2: 65, 3: 0}     # end pose of the put-down: arm up, claw open


def hold_arm(robot):
    """Make the arm joints manual at the end pose of the put-down. Without this the next kbalance swings the
    arm down to the standing pose (claw on the floor about 18 cm in front) right next to the cup that was just
    set down, and krest at the end puts it on the floor (lab video 2026-12-19). _free_arm undoes it."""
    robot.write("i " + " ".join(f"{j} {a}" for j, a in ARM_UP.items()))


def shut_claw(robot, sp):
    """After the walk back, far from the cup: close the claw slowly and bring the arm to its standing angle, so
    the kbalance after it has nothing left to move (a kbalance with the claw still open snapped it shut)."""
    cur = [0] * 16
    for j, a in ARM_UP.items():
        cur[j] = a
    robot.joint_move({1: 0, 2: 0}, sp.get("shut_s", 1.0), cur, hold=(0, 3))


def put_down(robot, sp, check=None, sleep=time.sleep, say=log):
    """The put-down is kpickF played backwards:
      carrying pose -> frame 4 (deep bow, cup upright on the floor, claw still shut)
                    -> frame 3 (claw opens)
                    -> frame 3 with the arm raised to slow_put.lift_arm (open claw straight up off the cup)
                    -> frame 2 (arm rises, body leans back, the open claw comes off the cup)
                    -> frame 1 (standing, arm up, claw open; the cup is now about 7 cm in front of the claw).
    The claw stays open; it shuts only after the walk back (kbalance).
    slow_put.mode "skill": sent once as a firmware skill, so the firmware moves smoothly (default).
    "steps": our own small joint commands, all 16 joints each (jerky; fallback if the board refuses the skill).
    No camera needed; the robot must stand where it would stand to pick a cup at the target."""
    if sp.get("mode", "skill") == "skill" and hasattr(robot, "send_skill"):
        say("[petoi] put down: kpickF backwards, as one firmware skill")
        robot.send_skill(put_skill(sp), sp.skill_wait_s)
        return
    cur = None
    for _ in range(3):                                  # the board can answer late over Bluetooth
        cur = robot.joints(timeout=1.0)
        if cur is not None:
            break
    if cur is None:
        say("[petoi] no answer to 'j': assuming the end pose of kpickF (carrying)")
        cur = list(PICK_F[5])
    step = dict(step_s=sp.step_s, check=check)
    for frame, secs, what in ((4, sp.bow_s, "bowing, cup down to the floor"), (3, sp.open_s, "opening the claw"),
                              (2, sp.rise_s, "lifting the open claw off the cup"), (1, sp.stand_s, "standing up")):
        say(f"[petoi] put down: {what}")
        robot.joint_move(dict(enumerate(PICK_F[frame])), secs, cur, **step)
        sleep(sp.settle_s)


class NullRobot:
    """--no-robot: only prints what would be sent."""

    def command(self, name):
        pass

    def stop(self):
        pass

    def resend(self):
        pass

    def do(self, name, wait_s=0.0, echo=True):
        log(f"[robot] (not connected) {name}")

    def write(self, token):
        pass

    def joints(self, timeout=0.8):
        return None

    def send_skill(self, data, wait_s):
        log(f"[robot] (not connected) K skill {data}")

    def joint_move(self, targets, seconds, cur, step_s=0.15, check=None, hold=()):
        log(f"[robot] (not connected) joints {targets} over {seconds} s")
        for j, a in targets.items():
            cur[j] = a

    def close(self):
        pass
