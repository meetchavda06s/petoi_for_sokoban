#!/usr/bin/env python3
"""Pocketbot interface stub (contract layer 2). Owner of the real thing: Taiwanese team.

This stands in for the Pocketbot software so the link can be tested without their robot,
and it is a reference for the Taiwanese team: it shows exactly which messages we expect
and prints what we broadcast.

  python tools/fake_pocketbot.py                        # send status to 127.0.0.1, print our world state
  python tools/fake_pocketbot.py --host 192.168.1.20    # IP of the laptop running run.py
  python tools/fake_pocketbot.py --goal 1200 300 --estop-after 20

Status message we expect on UDP port 5006 (10 Hz), units mm / rad / s, arena frame:
  {"v": 1, "t": <unix time>, "from": "pocketbot", "mode": "moving"|"parked"|"stopped",
   "goal": [x, y] or null, "radius_mm": 70, "estop": false}
World state we send on UDP port 5005 (10 Hz):
  {"v": 1, "t": ..., "from": "vision", "objects": [{"id", "name", "x", "y", "theta", "vx", "vy", "seen"}],
   "petoi_path": [[x, y], ...], "task_state": "APPROACH", "estop": false}
"""
import argparse
import json
import socket
import time


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="127.0.0.1", help="IP of the Ostfalia laptop")
    ap.add_argument("--send-port", type=int, default=5006)
    ap.add_argument("--listen-port", type=int, default=5005)
    ap.add_argument("--goal", nargs=2, type=float, default=None)
    ap.add_argument("--radius", type=float, default=70)
    ap.add_argument("--mode", default="moving")
    ap.add_argument("--estop-after", type=float, default=0, help="send estop=true after N seconds (test)")
    ap.add_argument("--version", type=int, default=1)
    a = ap.parse_args()
    tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    rx.bind(("", a.listen_port))
    rx.settimeout(0.1)
    t0 = time.time()
    last_print = 0
    print(f"sending status to {a.host}:{a.send_port}, listening for world state on {a.listen_port}. Ctrl+C to stop.")
    try:
        while True:
            estop = bool(a.estop_after and time.time() - t0 > a.estop_after)
            msg = {"v": a.version, "t": time.time(), "from": "pocketbot", "mode": a.mode,
                   "goal": a.goal, "radius_mm": a.radius, "estop": estop}
            tx.sendto(json.dumps(msg).encode(), (a.host, a.send_port))
            try:
                data, addr = rx.recvfrom(65535)
                w = json.loads(data.decode())
                if time.time() - last_print > 1.0:
                    last_print = time.time()
                    objs = ", ".join(f"{o['name']}({o['x']:.0f},{o['y']:.0f}){'' if o['seen'] else '?'}" for o in w["objects"])
                    print(f"[from {addr[0]}] v{w['v']} state={w['task_state']} estop={w['estop']} "
                          f"path={len(w['petoi_path'])} pts  {objs}")
            except socket.timeout:
                pass
            time.sleep(0.1)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
