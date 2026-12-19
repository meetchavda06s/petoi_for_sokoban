# BittleAB: Petoi cup relocation (Sokoban hackathon, work package 3)

The Petoi Bittle X+Arm stands **outside** the printed A3 field, lifts a cup from one node and sets it
down upright on another. One overhead camera is the only sensor. Everything is in millimetres.

```
python run.py --move 0,1:4,1        # lift the cup at node (row 0, col 1), put it on node (4, 1)
```

Last rewrite: 2026-12-19. The old version is in `..\ostfalia_sokoban_backup_2026-12-19` (full copy, nothing lost).

---

## 0. Quick start (lab, 2026-12-19)

First real run on the robot: calibration on the 4 outer crosses puts the cups 4.5 mm (mean) from their nodes;
**the Petoi walked the route, lined up, crept to the cup and picked it (the camera confirmed it)**. The walk to the
second node timed out (fixed since: longer waypoint timeout). The put-down has **not** been seen working yet.

```powershell
cd "C:\Users\kruna\OneDrive\Desktop\robotics cobotics\ostfalia_sokoban"
.\.venv\Scripts\python.exe run.py --move 4,2:4,0
```

Picks the cup at node (4,2) and puts it on the empty node (4,0). Split into two steps (the cup stays in the claw
in between, as Henry's plan needs):

```powershell
.\.venv\Scripts\python.exe run.py --pick 4,2
.\.venv\Scripts\python.exe run.py --place 4,0
```

`SPACE` in the window stops the robot (not in `--headless`). If the cups or the paper move, press `C` and click the 4 crosses again.
Every final-approach step is in the log (`logs\run_*.log`): distance to go, heading error, gait used.

## 1. Run it: what you need and which commands

**Hardware:** Petoi Bittle X+Arm (paired by Bluetooth or USB), overhead camera (Anker C200 at index 1),
the A3 field map, blue cups, the ArUco marker (id 200, `DICT_ARUCO_ORIGINAL`) on the Petoi's back.

**One-time setup (Windows)**

```powershell
cd "C:\Users\kruna\OneDrive\Desktop\robotics cobotics\ostfalia_sokoban"
.\install.bat
```

(If `.venv` already exists it only re-installs `requirements.txt`.)

**Every day, in this order**

| # | Command | What it does | Robot moves? |
|---|---|---|---|
| 1 | `.venv\Scripts\python.exe run.py --check` | lists camera indexes and COM ports. Put the right ones into `camera.index` and `serial.port` in `config.yaml` | no |
| 2 | `.venv\Scripts\python.exe run.py --no-robot` | window with the camera picture. First time it asks you to **click the centre of the black cross of 4 outer nodes**: (0,0), (0,3), (4,3), (4,0), in this order (sharper than the paper corners). Saved in `calibration/field.json`. Check that the nodes drawn on screen sit on the printed crossings | no |
| 3 | `.venv\Scripts\python.exe run.py --measure` | the Petoi walks forward, back, left, right for 1.5 s each; prints mm/s, deg/s and says whether `control.swap_turn` is right. **Hold the robot in your hand the first time if you are unsure the arm gaits exist in your firmware.** | **yes** |
| 4 | `.venv\Scripts\python.exe run.py` | window: click a node with a cup (it turns yellow), then click the target node. The move runs | **yes** |
| 5 | `.venv\Scripts\python.exe run.py --move 0,1:4,1 --move 2,0:3,3` | runs the moves one after another, then exits | **yes** |

**For the planner (part 4):** the same program answers JSON lines

```powershell
.venv\Scripts\python.exe run.py --serve         # JSON lines on stdin, answers on stdout (logs go to stderr)
.venv\Scripts\python.exe run.py --port 5007     # same on local TCP port 5007
```

```json
{"step": 7, "actor": "petoi", "action": "move_cup", "from": [3, 1], "to": [0, 2]}
{"step": 7, "status": "done"}
{"step": 8, "status": "failed", "reason": "cup not at node (2, 3)"}
```

From Python: `Petoi.move_cup((3, 1), (0, 2))` returns the same dict.

Other options: `--headless` (no window, needs a saved calibration), `--no-robot` (camera and planning only).
Quick offline tests (no camera, no robot, 30 s): `.venv\Scripts\python.exe -m pytest -q`.

**Keys in the window:** `SPACE` or `ESC` = stop the robot now, `C` = click the corners again, `Q` = quit.
Right mouse button clears the selected cup.

**Only one program may use the camera or the COM port at a time.** Do not run the tests while the robot is running.

---

## 2. How the robot works now

1. **Camera thread** (`scene.py`): finds the Petoi marker (tracked in a small window, about 12 ms per frame) and the blue
   cups (colour blobs), and converts both to field millimetres with the 4-corner calibration, including height
   correction for the marker and cup tops.
2. **Field** (`field.py`): the A3 map as numbers: 5 rows x 4 columns of nodes, pitch 92.8 mm, node (0,0) at (9.3, 24.4) mm.
   Only the **14 border nodes** are reachable (the Petoi stays off the paper). For every border node there is a
   *standing spot*: the marker centre 178 mm straight out from the node, plus a *pre-spot* 80 mm further out.
   Corner nodes have two possible spots; the shorter route wins.
3. **Planner** (`plan.py`): shortest route with a visibility graph. The paper is one rectangle grown by
   `cup radius + robot radius + clearance`; stray cups outside the paper are circles grown the same way.
   The clearance is exactly `petoi.clearance_mm` (2 mm) and nothing else is added.
4. **Mover** (`mover.py`), for `move_cup(src, dst)`:
   1. checks: field calibrated, both nodes exist and are border nodes, a cup stands on `src`, `dst` is free, marker visible;
   2. route to the pre-spot of `src`, walking with the arm gait and steering at 15 Hz (turn when the heading error is over 12 deg, back to straight under 5 deg);
   3. **final approach in bursts**: turn or walk 0.2 to 1.5 s, stand still 0.4 s, look at the camera, repeat until the marker is 178 mm +- 8 mm from the cup and faces it within 6 deg. The burst length comes from the remaining distance and from the speed the robot really showed in the last burst (it learns the speed);
   4. `kpickF`, walk back, check with the camera that the node is empty and a cup moved with the robot (2 tries);
   5. route to the pre-spot of `dst` (the held cup makes the robot radius bigger), final approach, `kputF`, walk back, check that the cup stands on the node within 25 mm;
   6. answer `done` or `failed` with the reason.
5. **Safety:** marker not seen for 0.6 s means the robot stops and waits (fails after 8 s). `SPACE` aborts at once.
   Whole move times out after 300 s. Nothing is retried silently: every failure is returned with a reason.
6. **Driver** (`robot.py`): the camera loop never waits for the serial port. A sender thread writes the newest command,
   and only when it changed. One-shot skills (`kpickF`, `kputF`) wait for the token echo and then for a fixed time.

Log of every run: `logs\run_<date>_<time>.log` (commands sent, states, failures).

---

## 3. What changed and why

| Change | Why |
|---|---|
| **Full rewrite**: about 5,100 lines (`task.py` state machine, grid A*, sim, link, tests, tools) replaced by about 1,500 lines (of which about 560 are the kept camera and calibration code) + 180 lines of tests | The hackathon task is different (many cups on a printed grid, Petoi outside the field). The old code was built around one cup and one clicked floor spot and had many stacked safety rules ("Close to a cup", "No free path", "Boxed in") that blocked the robot more than they helped |
| **Task = `move_cup(from, to)` on nodes** instead of "click a cup, click a floor spot" | That is the deliverable in the hackathon notes; the planner (part 4) calls it |
| **Petoi stays outside the paper**, works from standing spots in front of the 14 border nodes | Rule from Prof. Baltes; the 10 cm arm only reaches the border nodes |
| **Visibility-graph planner with exact clearance** (2 mm) instead of a 10 mm grid with 20+30+25 mm extra margins | The extra margins closed free space and caused the "No free path" and replan loops (run 8, 29, 32...) |
| **Arm gaits** `kwkArmF / kwkArmL / kwkArmR / kbkArmF` instead of `kwkF`, `kvtL`, `kbk` | The firmware has gaits written for the robot with the arm (Petoi docs). Leg-only gaits were uneven and let the arm swing into cups. **Not yet verified on your robot: run `--measure` first** |
| **Stop distance from the claw, final approach in short bursts with a camera look after each** | The old code stopped by marker position with a long run-on; the robot kept walking during the camera delay and hit the cup |
| **Non-blocking serial sender, command only when it changes, no sleep inside the lock** | The old driver slept up to 0.15 s while holding the lock and re-sent gaits, which made the walk lag behind the camera |
| **Learned speed and turn rate** from every burst | The gait speed was never measured; the program no longer depends on a guessed number |
| **Mirrored camera frame handled** (your calibration is mirrored: camera z < 0) and `control.swap_turn` as a manual override | Left/right must match the camera frame or the robot turns away from the target. `--measure` reports it |
| **Marker detection kept** (tracking window, only the Petoi id, zoom 2): about 12 ms per frame | It was measured as a 10x speed-up with the same detection rate |
| **No video recording, no overlay writing** | Two 1080p video writes cost 40 to 60 ms per frame and slowed the loop to 2 to 5 fps |
| **One config, short** (`config.yaml`, 102 lines instead of 330) with MEASURE marks | The old file held run diaries and settings of deleted features |
| **Removed**: Pocketbot UDP link, Pocketbot marker, colour-click cup selection by number, step mode, crouch and crawl macros (`@slowpick`, `@slowput`, `@floorput`), simulator, old tools and tests, markers.pdf, shell scripts | They belonged to the old task. The Pocketbots have no link to the vision system (Prof. Baltes), so the Petoi only reacts to what the camera shows |
| **Put-down: the firmware pick `kpickF` played backwards, slowly (frames from Petoi's OpenCatEsp32 `InstinctBittleESP_arm.h`, in `sokoban/robot.py` `PICK_F`; timing in `slow_put`); `kputF` only if `slow_put.enabled: false`** instead of the camera-checked joint macro | Simpler. The camera check after the put-down stays: the move fails if the cup is not on the node |

### Problems from the lab that this removes or reduces
- "Close to a cup / No free path / Boxed in by cylinders" stops (run 8, 11, 29, 32): gone with the new planner. Remaining obstacle logic is the paper rectangle plus stray cups.
- Hits on the cup when stopping about 2 cm away: bursts with a look after each one, learned speed.
- "Grip unverified": the check now compares the node and the held cup, and retries the pick once.
- Marker lost stops: the robot stops and waits instead of guessing; detection is faster.

### Found in the first lab test (2026-12-19)
- `--measure`: `kwkArmF` walks about 150 mm/s; `kwkArmL/R` walk an **arc** (about 160 mm forward while turning 19 to 26 deg in 1.5 s), so they are only used on the route. Near the cup the robot turns on the spot with `kvtL/kvtR` (`spin_left`, `spin_right`) and closes the last 50 mm with the crawl `kcrF` (`creep`).
- Cup detection finds the cups, but it also found cups in the glass reflection, the other paper and a chair. Cups are now only searched inside `cups.work_margin_mm` (220 mm) around the paper (magenta line in the window). Real cups lying outside the paper stay obstacles.
- The floor ends at a glass edge about 14 cm beyond the paper on one side. `petoi.floor_mm` forbids standing spots outside the floor, so nodes on that side (`(1,3)`, `(2,3)`, `(3,3)`) are refused. Move the paper or change `floor_mm`.

### What is NOT solved or NOT verified (be honest in the demo)
- **Nothing in the new code has run on the real robot yet.** The mover was tested against a small simulated robot and camera (11 tests pass, including a mirrored camera frame). Routes, geometry and the JSON interface are covered; gait, grip and camera behaviour are not.
- The arm gaits (`kwkArmF...`) and `kputF` are taken from the docs. If the robot does nothing on one, change the token in `config.yaml` (`commands:`), e.g. back to `kwkF`, `kbk`.
- Tucked arm pose (`commands.carry_pose`): empty = not sent. The docs advise tucking the arm while walking; the angles are not measured.
- Gyro: `serial.gyro_off: false`. `G` toggles; set it true only if you know the board starts with the gyro on.
- `petoi.heading_offset_deg`: 0. The marker's "up" is about 6 deg from the claw direction (sign unknown).
- `place_reach_mm` 178 is the old pick value; measure it with a real `kputF`.
- The 6 inner nodes are refused (the Petoi stays outside). Ask Prof. Baltes whether it may step on the paper.
- Pocketbots are not detected; the safety rule "no Pocketbot on the target node" from the notes is not implemented. If the Pocketbots also have blue parts, cover them or change `cups.hsv_*`.
- Cup reflections in glass at the edge of the camera picture are detected as cups (old problem, not fixed).
- IR sync with the Pocketbots (deliverable 8) is an open question to the professor.

---

## 4. Lab checklist (one time, about 30 minutes, robot in front of you)

1. `--check`, set `camera.index` and `serial.port`.
2. Put the A3 map flat in view of the camera, run `--no-robot`, click the 4 outer crosses. If the drawn nodes miss the printed crossings, click again more carefully or check `field.size_mm`.
3. Measure the cup (`cups.height`, `cups.radius`) and the marker height (`petoi.marker.height`); check that the cups are detected (green circles) and the Petoi arrow points along the claw.
4. `--measure`. Copy `walk_mm_s` and `turn_deg_s` into `config.yaml`; set `control.swap_turn` if the program says so. The sideways drift per 1.5 s tells you how big `petoi.clearance_mm` must be (2 mm only holds if the drift is smaller).
5. Measure `petoi.robot_radius_mm` (marker centre to the farthest point with the arm tucked) and, if you can, find a tucked arm pose and put it into `commands.carry_pose` (for example `i 0 0 1 0 2 0` is only the docs' placeholder).
6. One manual move on a border node, `python run.py --move 0,1:4,1`. Watch with your hand near the robot. Tune `pick_reach_mm` and `place_reach_mm` from where the claw really closes and opens.
7. Do 5 picks and 5 placements at border nodes (deliverables 4 and 5), then write the success rate into the report.

## 5. Files

```
run.py              the only entry point
config.yaml         the only config
sokoban/field.py    nodes, border nodes, standing spots
sokoban/plan.py     visibility-graph route
sokoban/mover.py    move_cup: walk, final approach, pick, place, checks
sokoban/robot.py    serial driver (non-blocking)
sokoban/scene.py    camera thread: Petoi pose, cups, calibration
sokoban/cups.py     colour detection of cups
sokoban/vision.py   marker detector and image -> mm calibration (kept from the old code)
sokoban/camera.py   camera reader (kept)
sokoban/ui.py       window and mouse
sokoban/api.py      JSON-line interface for the planner
tests/              quick offline tests (field, planner, simulated move)
```
