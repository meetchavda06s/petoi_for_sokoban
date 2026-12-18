#!/usr/bin/env python3
"""Move single Petoi joints by hand to find arm angles (for a slow pick / put-down).

  python tools/arm_test.py              uses serial.port from config.yaml
  python tools/arm_test.py --port COM9

Then type, for example:
  1 -30      joint 1 (arm up/down) to -30 deg, slowly
  2 25       joint 2 (claw) to 25 deg
  0 10       joint 0 (arm left/right) to 10 deg
  j          show all joint angles
  b          stand (kbalance)
  low 0.5    bend the front down slowly, 0.5 = half way to the "buttUp" posture (low = low 1 = full)
  crouch 0.4 crouch evenly with all four legs, 0.4 = 40 % of the way from standing to lying down
  kbuttUp    any posture / skill token starting with k is sent as it is (ksit, kbuttUp, kpickF ...)
  q          quit

On the BittleAB (Bittle X+Arm, 2026-12-17): joint 0 = arm left/right, joint 1 = arm up/down
(negative = down), joint 2 = claw (positive = open). Joint names from the Petoi Desktop App:
0 Claw Pan, 1 Claw Lift, 2 Claw Open, 8-11 shoulders, 12-15 knees.
"""
import argparse
import os
import re
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import serial  # noqa: E402

from sokoban import config as C  # noqa: E402
from sokoban.petoi import crouch_legs, front_legs  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default=None)
    ap.add_argument("--speed", type=float, default=20.0, help="degrees per second")
    a = ap.parse_args()
    port = a.port or C.load().serial.port
    print(f"opening {port} ...")
    s = serial.Serial(port, 115200, timeout=0.3, write_timeout=2)
    time.sleep(2.0)
    s.reset_input_buffer()

    def send(tok, wait=0.12):
        s.write((tok + "\n").encode())
        time.sleep(wait)

    def joints():
        s.reset_input_buffer()
        send("j", 0.6)
        txt = s.read(4000).decode(errors="replace")
        m = re.findall(r"((?:-?\d+,\s*){16})", txt)
        return [int(v) for v in re.findall(r"-?\d+", m[-1])] if m else None

    send("kbalance", 2.5)
    cur = joints() or [0] * 16
    stand_pose = list(cur)
    print("standing. joints:", cur)
    print("type: <joint> <angle>  |  j = angles  |  b = stand  |  q = quit")
    step_wait = 2.0 / a.speed  # 2 deg steps
    while True:
        try:
            raw = input("> ").strip()
            line = raw.lower()
        except (EOFError, KeyboardInterrupt):
            break
        if line in ("q", "quit", "exit"):
            break
        if line == "j":
            cur = joints() or cur
            print("joints:", cur)
            continue
        if line.startswith("k") and len(line) > 1:
            send(raw.split()[0], 3.0)   # tokens are case sensitive (kpickF, kbuttUp)
            cur = joints() or cur
            print("joints:", cur)
            continue
        if line == "low" or line.startswith("low "):
            parts = line.split()
            try:
                f = float(parts[1]) if len(parts) > 1 else 1.0
            except ValueError:
                print("example: low 0.5")
                continue
            if not 0.0 <= f <= 1.0:
                print("use a value from 0 (standing) to 1 (full)")
                continue
            target = front_legs(stand_pose or cur, f)
            start = {j: cur[j] for j in target}
            for k in range(1, 21):   # all leg joints together in 20 small steps (about 2 s)
                pairs = " ".join(f"{j} {round(start[j] + (target[j] - start[j]) * k / 20)}" for j in target)
                send("i " + pairs, 0.1)
            cur = joints() or cur
            print(f"front bent {f:.2f}. legs:", cur[8:16])
            continue
        if line.startswith("crouch"):
            parts = line.split()
            try:
                f = float(parts[1]) if len(parts) > 1 else 0.4
            except ValueError:
                print("example: crouch 0.4")
                continue
            if not 0.0 <= f <= 0.9:
                print("use a value from 0 (standing) to 0.9")
                continue
            stand = stand_pose or cur
            target = crouch_legs(stand, f)
            start = {j: cur[j] for j in target}
            for k in range(1, 21):
                pairs = " ".join(f"{j} {round(start[j] + (target[j] - start[j]) * k / 20)}" for j in target)
                send("i " + pairs, 0.1)
            cur = joints() or cur
            print(f"crouched {f:.2f}. legs:", cur[8:16])
            continue
        if line == "b":
            send("kbalance", 2.5)
            cur = joints() or cur
            print("standing. joints:", cur)
            continue
        parts = line.replace(",", " ").split()
        if len(parts) != 2:
            print("example: 1 -30")
            continue
        try:
            jnt, target = int(parts[0]), int(parts[1])
        except ValueError:
            print("example: 1 -30")
            continue
        if not 0 <= jnt <= 15 or not -125 <= target <= 125:
            print("joint 0..15, angle -125..125")
            continue
        start = cur[jnt]
        d = 2 if target > start else -2
        for ang in list(range(start, target, d)) + [target]:
            send(f"m{jnt} {ang}", step_wait)
        cur = joints() or cur
        print(f"joint {jnt} now {cur[jnt]} deg   (all: {cur})")
    send("kbalance", 2.0)
    s.close()
    print("bye")


if __name__ == "__main__":
    main()
