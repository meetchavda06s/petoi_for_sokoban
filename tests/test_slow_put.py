"""The slow put-down sequence (commands.place: "@slowput") sent over a fake serial port."""
import time

import sokoban.petoi as petoi
from sokoban import config as C

STAND = [0, 0, 0, 0, 0, 0, 0, 0, 15, 15, 20, 20, 56, 56, 50, 50]


class FakeSerial:
    def __init__(self, *a, **k):
        self.sent, self.out = [], b""

    def write(self, data):
        tok = data.decode().strip()
        self.sent.append(tok)
        if tok == "j":
            self.out += b"=\r\n0\t1\t2\r\n" + (",\t".join(map(str, STAND)) + ",\t\r\n").encode()
        return len(data)

    def read(self, n):
        time.sleep(0.005)
        d, self.out = self.out[:n], self.out[n:]
        return d

    def reset_input_buffer(self):
        self.out = b""

    def close(self):
        pass


def _robot(monkeypatch, **slow):
    monkeypatch.setattr(petoi.serial, "Serial", FakeSerial)
    cfg = C.load()
    cfg.commands["place"] = "@slowput"
    cfg.serial["startup_wait"] = 0
    cfg.serial["min_interval"] = 0.0
    for k in ("lower_s", "open_s", "lift_s", "stand_s", "settle_s"):
        cfg.slow_place[k] = 0.05
    for k in ("open_s", "close_s", "lift_s"):
        cfg.slow_pick[k] = 0.05
    cfg.slow_place["same_as_pick"] = False
    cfg.slow_place.update(slow)
    return cfg, petoi.PetoiSerial(cfg)


def _wait(r):
    t0 = time.time()
    while r.busy and time.time() - t0 < 5:
        time.sleep(0.01)
    assert not r.busy
    return [s for s in r.ser.sent if s.startswith("i ")]


def test_slow_put_with_crouch_lowers_opens_and_lifts_the_claw(monkeypatch):
    cfg, r = _robot(monkeypatch, low_mode="crouch", crouch_fraction=0.4)
    r.skill("place")
    moves = _wait(r)
    assert moves[0].split()[1] == "8"                                # legs first, claw still closed
    assert any(m == f"i 2 {cfg.slow_place.claw_open}" for m in moves)  # claw opened fully
    i_open = max(k for k, m in enumerate(moves) if m.startswith("i 2 "))
    i_lift = max(k for k, m in enumerate(moves) if m.startswith("i 1 "))
    assert i_open < i_lift                                           # open before lifting
    assert moves[-1].startswith("i 1 ")                              # ends with the open claw lifted, still crouched
    r._run = False


def test_slow_put_without_crouch_keeps_the_legs(monkeypatch):
    cfg, r = _robot(monkeypatch, low_mode="crouch", crouch_fraction=0.0)
    r.skill("place")
    moves = _wait(r)
    assert all(m.split()[1] in ("1", "2") for m in moves)           # only arm and claw move
    r._run = False


def test_slow_pick_opens_then_closes(monkeypatch):
    cfg, r = _robot(monkeypatch, low_mode="crouch", crouch_fraction=0.0)
    cfg.commands["pick"] = "@slowpick"
    r.skill("pick")
    moves = _wait(r)
    claw = [int(m.split()[-1]) for m in moves if m.split()[-2] == "2"]
    assert max(claw) == cfg.slow_pick.claw_open and claw[-1] == cfg.slow_pick.claw_closed
    r._run = False


def test_stop_aborts_slow_put(monkeypatch):
    monkeypatch.setattr(petoi.serial, "Serial", FakeSerial)
    cfg = C.load()
    cfg.commands["place"] = "@slowput"
    cfg.serial["startup_wait"] = 0
    cfg.serial["min_interval"] = 0.02
    cfg.slow_place["lower_s"] = 3.0
    r = petoi.PetoiSerial(cfg)
    r.skill("place")
    time.sleep(0.3)
    r.stop()                                                      # e-stop during the sequence
    time.sleep(0.2)
    assert not r.busy and r.ser.sent[-1] == cfg.commands.stop
    r._run = False


def test_slow_put_same_as_pick_uses_the_pick_crouch_and_arm(monkeypatch):
    cfg, r = _robot(monkeypatch, same_as_pick=True)
    cfg.slow_pick["crouch_fraction"] = 0.3
    cfg.slow_pick["arm"] = 10
    r.skill("place")
    moves = _wait(r)
    first_down = moves[0].split()
    assert "8" in first_down[1::2] and "1" in first_down[1::2]           # legs and arm move together
    lowest = moves[[k for k, m in enumerate(moves) if m.startswith("i 2 ")][0] - 1]
    assert "1 10" in lowest                                              # arm at the pick angle before opening
    r._run = False


def test_floor_put_holds_level_stance_and_leaves_the_open_claw_raised(monkeypatch):
    cfg, robot = _robot(monkeypatch)
    cfg.commands["place"] = "@floorput"
    cfg.floor_place["release_angle"] = None   # unmeasured, independent of the live config
    assert not robot.skill("place")  # live release must be measured first
    cfg.floor_place.update(release_angle=-30, lower_s=0.05, open_s=0.05, lift_s=0.05, settle_s=0.01)
    assert robot.skill("place", verify_release=True)
    deadline = time.monotonic() + 2
    while not robot.floor_release_pending and time.monotonic() < deadline:
        time.sleep(0.01)
    assert robot.floor_release_pending and robot.ser.sent[-1] == "i 1 -30"
    robot.confirm_floor_release()
    assert _wait(robot) == ["i 1 -30", "i 2 60", "i 1 50"]
    assert robot.skill_ok
    robot.stop()
    robot.close()
    assert robot.ser.sent[-1] == "i 1 50"  # no reverse, balance or rest after clearance


def test_unconfirmed_floor_put_raises_the_claw_without_opening_it(monkeypatch):
    cfg, robot = _robot(monkeypatch)
    cfg.commands["place"] = "@floorput"
    cfg.floor_place.update(release_angle=-30, lower_s=0.05, open_s=0.05, lift_s=0.05,
                           settle_s=0.01, release_timeout_s=0.05)
    assert robot.skill("place", verify_release=True)
    assert _wait(robot) == ["i 1 -30", "i 1 50"]
    assert robot.skill_ok is False
    robot.close()


def test_failed_stop_is_retried_after_serial_recovers(monkeypatch):
    cfg, robot = _robot(monkeypatch)
    robot.command("forward")
    write = robot.ser.write

    def disconnected(data):
        raise OSError("serial disconnected")

    monkeypatch.setattr(robot.ser, "write", disconnected)
    assert not robot.stop()
    assert robot.last is None
    monkeypatch.setattr(robot.ser, "write", write)
    assert robot.stop()
    assert robot.ser.sent[-1] == cfg.commands.stop
    robot.close()


def test_unverified_backward_is_blocked_at_serial_boundary(monkeypatch):
    cfg, robot = _robot(monkeypatch)
    cfg.serial["backward_verified"] = False   # unverified, independent of the live config
    before = list(robot.ser.sent)
    assert not robot.command("backward")
    assert not robot.raw(cfg.commands.backward)
    assert robot.ser.sent == before
    robot.close()
