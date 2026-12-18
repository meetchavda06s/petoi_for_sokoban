# Interface contract: Ostfalia (Petoi + vision) and Taiwan (Pocketbot)

Version 1, 2026-12-10. Any change to IDs, ports or fields means a new version number.

## Who owns what

| Part | Ostfalia | Taiwan |
|---|---|---|
| Camera, calibration, corner markers | Owns | Gets `calibration/calibration.json` on request |
| Vision and world model (detects all robots) | Owns | Uses the broadcast |
| Petoi planning, control, grip and place | Owns | |
| Pocketbot hardware, software, behaviour | | Owns |
| Marker 20 on the Pocketbot, its radius and height | Checks it is detected | Owns |
| This contract, emergency stop, joint test log | Co-owns | Co-owns |

## Layer 1: markers (required, enough for the task)

ArUco `DICT_4X4_50`, matte paper, white border. Print with `python tools/make_markers.py`.

| ID | Object | Black square | Placement |
|---|---|---|---|
| 0 to 3 | Arena corners | 80 mm | Flat on the floor, layout in README |
| 10 | Petoi | 50 mm | Flat on its back, arrow to the head |
| 20 | Pocketbot | 50 mm | Flat on top, centred, arrow to its front |
| 30 | Cylinder to move | 40 mm | Centred on the top face |
| 31 | Optional obstacle cylinder | 40 mm | Centred on the top face |

Taiwan tells us: Pocketbot footprint radius (mm) and the height of marker 20 above the floor (mm).

## Layer 2: UDP JSON messages (optional)

Units mm, radians, seconds. Frame: origin at the centre of corner marker 0, x towards
corner 1, y towards corner 3, theta counter-clockwise from x. 10 messages per second.

**Ostfalia -> Taiwan, UDP port 5005** (world state)

```json
{"v": 1, "t": 1733846400.12, "from": "vision",
 "objects": [
   {"id": 10, "name": "petoi", "x": 412, "y": 230, "theta": 1.57, "vx": 35, "vy": 0, "seen": true},
   {"id": 20, "name": "pocketbot", "x": 900, "y": 610, "theta": 3.14, "vx": -60, "vy": 0, "seen": true}
 ],
 "petoi_path": [[412, 230], [600, 400], [820, 420]],
 "task_state": "APPROACH", "estop": false}
```

**Taiwan -> Ostfalia, UDP port 5006** (Pocketbot status)

```json
{"v": 1, "t": 1733846400.10, "from": "pocketbot",
 "mode": "moving", "goal": [1200, 300], "radius_mm": 70, "estop": false}
```

## Rules

1. Either side can set `estop: true`; both robots stop within 0.5 s and stay stopped until it is cleared.
2. If no message arrives for 1 s, Ostfalia falls back to vision for motion tracking. An active remote stop stays in effect until a newer status explicitly sends `estop: false`.
3. The Pocketbot may use `petoi_path` to stay out of the Petoi's way, but does not have to.
4. If `goal` is sent, the Petoi also keeps clear of the line from the Pocketbot to that goal.
5. A message with another `v` is rejected and reported, never silently used.
6. Both teams keep a short test log (date, what was tested, result) for the report.

`tools/fake_pocketbot.py` is a working reference sender/receiver for both sides.

## Joint test log

| Date | Test | Result |
|---|---|---|
| | Marker 20 detected in `python run.py view` | |
| | Status messages arrive ("Pocketbot link: online") | |
| | Pocketbot `estop: true` stops the Petoi | |
| | Petoi replans around the parked Pocketbot | |
| | Petoi replans / stops for the moving Pocketbot | |
