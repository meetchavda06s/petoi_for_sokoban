"""Command interface for the planner: JSON lines in, JSON lines out.

  {"step": 7, "actor": "petoi", "action": "move_cup", "from": [3, 1], "to": [0, 2]}
  {"step": 7, "status": "done"}
  {"step": 8, "status": "failed", "reason": "cup not at node (2, 3)"}

  {"step": 9, "actor": "petoi", "action": "pick", "from": [3, 1]}    (cup stays in the claw)
  {"step": 10, "actor": "petoi", "action": "place", "to": [0, 2]}    (puts the held cup down)

A direct Python call works too: Petoi.move_cup((3, 1), (0, 2)).
"""
import json
import socketserver
import sys


def handle(petoi, line):
    try:
        msg = json.loads(line)
        step = msg.get("step")
        act = msg.get("action")
        if msg.get("actor", "petoi") != "petoi" or act not in ("move_cup", "pick", "place"):
            return {"step": step, "status": "failed", "reason": "unknown command"}
        if act == "move_cup":
            return {"step": step, **petoi.move_cup(msg["from"], msg["to"])}
        if act == "pick":
            return {"step": step, **petoi.pick_cup(msg["from"])}
        return {"step": step, **petoi.place_cup(msg["to"])}
    except (ValueError, KeyError, TypeError) as e:
        return {"step": None, "status": "failed", "reason": f"bad command: {e}"}


def serve_stdin(petoi):
    for line in sys.stdin:
        if line.strip():
            print(json.dumps(handle(petoi, line)), flush=True)


def serve_tcp(petoi, port):
    class H(socketserver.StreamRequestHandler):
        def handle(self):
            for raw in self.rfile:
                if raw.strip():
                    self.wfile.write((json.dumps(handle(petoi, raw.decode())) + "\n").encode())
    srv = socketserver.ThreadingTCPServer(("127.0.0.1", port), H)
    srv.daemon_threads = True
    srv.serve_forever()
