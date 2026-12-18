# Assignment 3 handover: status, open work, lab plan

Vision-Based Sokoban with Petoi and Pocketbot. Status as of 2026-12-12.

> Historical handover. The December 17 recordings show real Petoi trials. The current task and lab procedure are in `README.md`. The destination is now an empty floor spot where the cylinder must remain upright.

This file is for everyone working on the assignment: the Ostfalia team (Petoi + shared
vision) and the Taiwanese team (Pocketbot). It covers:

1. what is done
2. what is missing
3. who does what
4. how to install and run the project
5. how to connect the hardware
6. the lab plan
7. the evaluation plan
8. the report plan

More detail is in `README.md` (all commands, tuning table) and `INTERFACE.md` (the
contract between the two teams).

---

## 1. Short version

- **The software is finished and works in simulation.** All 11 tests pass. A full
  simulated run goes from detection to "cylinder stacked on target" and ends with
  SUCCESS, while the Petoi avoids a moving Pocketbot.
- **Nothing has run on real hardware yet.** Every robot-specific number in
  `config.yaml` (marked `# MEASURE`) is still a guess. The OpenCat command names have
  not been checked on our firmware either.
- **Still missing:**
  - lab sessions on the real robots;
  - the evaluation experiments;
  - a joint test with the Taiwanese team;
  - the demo videos;
  - the written report.

---

## 2. What is done

| Assignment requirement | Status | Where |
|---|---|---|
| Overhead camera, ArUco markers on Petoi, Pocketbot and both cylinders | Done | `sokoban/vision.py`, `sokoban/camera.py` |
| Position and heading of every object in one arena map (mm), corrected for marker height | Done | `sokoban/vision.py`, `sokoban/world.py` |
| Pocketbot detected and shown in the shared map | Done (marker ID 20) | `sokoban/world.py`, `sokoban/viz.py` |
| Collision-free path to a gripping position next to the cylinder | Done (A* on an occupancy grid; robot radius and Pocketbot zone included) | `sokoban/planner.py` |
| Grip, carry, place on top of the target, with robot size and turning limits | Done (state machine: LOCATE, APPROACH, ALIGN, GRIP, CARRY, ALIGN_TARGET, PLACE, CHECK) | `sokoban/task.py` |
| Monitor progress with the camera and replan | Done (replans on drift > 60 mm, cylinder or target moved > 30 mm, Pocketbot in the path) | `sokoban/task.py` |
| Pocketbot considered in path planning | Done (Pocketbot zone, stretched by its predicted motion; safety stop if it comes closer than 250 mm) | `sokoban/planner.py`, `sokoban/task.py` |
| Final task status | Done (SUCCESS when the cylinder stays within 20 mm of the target for 1 s and the target marker is covered) | `sokoban/task.py` |
| Live view: robots, cylinders, IDs, positions, planned route | Done | `sokoban/viz.py` |
| Autonomous Petoi control over serial | Done in code, **not tested on the robot** | `sokoban/petoi.py`, `sokoban/controller.py` |
| Interface with the Taiwanese team | Written (version 1) but **never tested with their robot** | `INTERFACE.md`, `sokoban/link.py` |
| Logging for the evaluation (videos, poses, plans, events, summary) | Done | `sokoban/logger.py`, `tools/evaluate.py` |
| Simulation for testing without hardware | Done | `sokoban/sim.py`, `tools/sim_batch.py` |
| Printable markers | Done | `markers.pdf` |

**Checked on 2026-12-11:**
- `pytest`: 11 of 11 tests pass.
- One full simulated run with a crossing Pocketbot:
  - result SUCCESS after 128 s;
  - 73 replans;
  - 6 safety stops;
  - 0 contacts with the Pocketbot;
  - the cylinder ended 9.2 mm from the target.

---

## 3. What is missing

| # | Missing item | Owner | How to finish it |
|---|---|---|---|
| M1 | Lab measurements in `config.yaml` (all lines marked `# MEASURE`) | Ostfalia | Lab session 2, section 6 |
| M2 | OpenCat token directions checked on our Petoi firmware (`kwkF`, `kcrF`, `kbk`, `kvtL`, `kvtR`, `kpickF`, `kputF`, `kbalance`). `kbk` moved toward and pushed a cylinder on 2026-12-17. | Ostfalia | Test in an empty arena before setting `serial.backward_verified: true` |
| M3 | Stand-off distances for gripping and placing (`petoi.grip_standoff`, `petoi.place_standoff`) | Ostfalia | Lab session 2, teleop |
| M4 | Full task on the real Petoi, without the Pocketbot | Ostfalia | Lab session 3 |
| M5 | Pocketbot footprint radius and the height of marker 20 above the floor | **Taiwan** | Send the two numbers; we put them in `markers.pocketbot` |
| M6 | Marker 20 mounted on the Pocketbot and detected by our camera | **Taiwan** (mounting), Ostfalia (check) | Joint session, section 6 |
| M7 | Pocketbot status messages over UDP (optional but recommended), including the emergency stop | **Taiwan** | Section 3.1 below |
| M8 | Joint test log in `INTERFACE.md` (currently empty) | Both | Fill it during the joint session |
| M9 | Evaluation experiments E1 to E6 with logs and videos | Ostfalia, with Taiwan for E5 and E6 | Section 7 |
| M10 | Demo video of the complete sequence on real hardware | Ostfalia | Lab session 4 |
| M11 | Written report | Ostfalia, with input from Taiwan | Section 8 |
| M12 | Remove the useless run `logs/2026-12-11_sim_run1` (it never started) | Ostfalia | Delete it before handing in |

### 3.1 What the Taiwanese team has to do

Our system only **needs** the marker. Everything else makes the joint system better and
gives stronger evidence for both reports.

**Required:**

1. **Mount marker 20.** It is in `markers.pdf`: ArUco `DICT_4X4_50`, a 50 mm black
   square. Print it at 100 % scale on matte paper and keep the white border.
   - Fix it flat on top of the Pocketbot, centred.
   - Point the marker's arrow to the robot's front.
   - Keep it flat and unbent; nothing may cover it while the robot drives.
2. **Send us two numbers:**
   - the footprint radius in mm: the smallest circle around the marker centre that
     contains the whole robot;
   - the height of the marker above the floor in mm.
3. **Join one lab session** where both robots are in the arena together (section 6,
   session 4).

**Recommended (interface layer 2):**

4. **Send a status message** over UDP to our laptop, port **5006**, 10 times per second:
   ```json
   {"v": 1, "t": 1733846400.10, "from": "pocketbot",
    "mode": "moving", "goal": [1200, 300], "radius_mm": 70, "estop": false}
   ```
   - `mode` is `moving`, `parked` or `stopped`.
   - `goal` is `[x, y]` in mm in the arena frame, or `null`.
   - Set `estop: true` to stop the Petoi.
5. **Listen for our world state** on UDP port **5005**. It contains the positions of
   all robots and cylinders and the Petoi's planned path (format in `INTERFACE.md`). You
   can use it to stay out of the Petoi's way, but you don't have to.
6. **Handle our emergency stop.** When our message has `estop: true`, the Pocketbot must
   stop within 0.5 s and stay stopped until it is cleared.
7. **Start from our example.** `tools/fake_pocketbot.py` is a complete sender and
   receiver in about 60 lines of Python. You can copy its message code into your
   software.
8. **Keep a short test log** (date, test, result) and send it to us for the joint
   section of the report.
9. **Send one paragraph and a photo** describing your Pocketbot implementation, so both
   reports can draw the line between the teams clearly.

Coordinate frame (shared by both teams): origin at the centre of corner marker 0, x
towards corner 1, y towards corner 3, angles counter-clockwise from x. Units are mm,
radians and seconds.

---

## 4. Install and run

### 4.1 Requirements

- A laptop with Windows, macOS or Linux.
- Python 3.9 to 3.13.
- The `.venv` folder is **not** in the zip; each person creates their own (below).

### 4.2 Install (once)

| Windows | macOS / Linux |
|---|---|
| double-click `install.bat` | `./install.sh` |

This creates `.venv`, installs the packages and writes `markers.pdf`.

To install by hand instead:

```
python -m venv .venv
.venv\Scripts\activate            (Windows)
source .venv/bin/activate         (macOS / Linux)
pip install -r requirements.txt
```

If `python run.py check` reports "OpenCV windows: NO", run:

```
pip uninstall opencv-python opencv-python-headless opencv-contrib-python-headless
pip install opencv-contrib-python
```

### 4.3 Try it without hardware

On Windows use `run.bat` in place of `python run.py`; on macOS and Linux use `./run.sh`.

```
python run.py --sim                       full task in simulation, press SPACE to start
python run.py --sim --set sim.pocketbot_mode=parked
python run.py teleop --sim                practise keyboard driving
python tools/sim_batch.py                 15 simulated runs, prints a results table
python -m pytest -q                       11 tests
```

### 4.4 Commands for the lab

| Command | Purpose |
|---|---|
| `python run.py check` | Lists cameras, serial ports and packages; checks the config |
| `python run.py check --send kbalance ksit kbalance` | Sends commands to the Petoi to test the link |
| `python run.py calibrate` | Finds the 4 corner markers and saves the camera calibration |
| `python run.py view` | Live detection and map, no robot. Use it for detection tests and Pocketbot evidence |
| `python run.py teleop` | Drive the Petoi by keyboard and read distances to the cylinder and target |
| `python run.py --no-robot` | Full task logic on the live camera, without opening the serial port |
| `python run.py` | Full task with the real Petoi. Press SPACE to start |
| `python run.py --replay logs/<run>` | Re-run vision on a recorded video |
| `python tools/fake_pocketbot.py --host <IP>` | Stands in for the Pocketbot on the network |
| `python tools/evaluate.py > results.md` | Turns all logs into tables for the report |

Any config value can be changed for one run, for example
`python run.py --set serial.port=COM5 camera.index=1`.

**Keys in the window:**

| Key | Action |
|---|---|
| SPACE | start |
| P | pause |
| **S** | **emergency stop** (press again to release) |
| R | reset |
| C | recalibrate (only when idle) |
| Q | quit |

**Teleop keys:**

| Key | Action |
|---|---|
| W | walk |
| E | crawl |
| X | walk backwards |
| A / D | turn left / right |
| SPACE | stop |
| P | pick |
| O | put |
| R | rest |

---

## 5. Hardware connection

### 5.1 Equipment list

| Item | Notes |
|---|---|
| Laptop with the software installed | Battery charged; bring a power supply |
| USB webcam (1080p) | Fixed focus is best |
| Camera mount 1.5 to 2.5 m above the floor, pointing straight down | Tripod with a horizontal arm, or a clamp on a shelf or ceiling rail |
| USB extension cable (active, 5 m) | For the camera |
| Petoi Bittle X with robot arm, charged battery | Bring a spare battery if there is one |
| Petoi USB adapter, or Bluetooth pairing | For the serial link |
| Two cylinders with markers 30 and 31 on their top faces | 30 is moved; 31 is the target |
| Printed `markers.pdf` (checked at 100 % scale), glue or tape | Corners 0 to 3: 80 mm; Petoi 10 and Pocketbot 20: 50 mm; cylinders 30 and 31: 40 mm |
| Tape measure, masking tape, stopwatch | For the measurements |
| Phone or second camera | For the demo videos taken from the side |
| Wi-Fi router or phone hotspot | Only for the UDP link with the Pocketbot |

### 5.2 Camera

1. Mount the camera 1.5 to 2.5 m above the floor, looking straight down. The whole
   arena plus about 10 cm on every side must be in view.
2. Plug it into the laptop and run `python run.py check`. It lists camera indices.
   Set `camera.index` in `config.yaml` (an external webcam is often index 1, because
   the built-in camera is 0).
3. On Windows, if the image is black or slow, try `camera.backend: dshow` or `msmf`.
4. Lay the 4 corner markers flat at 1500 x 1000 mm (layout below). If the real distances
   differ, enter them in `markers.corners`.
   ```
   3 --------------------------- 2
   |                             |
   0 --------------------------- 1     origin = centre of marker 0, x -> 1, y -> 3
   ```
5. Run `python run.py calibrate` and wait for "CALIBRATED". The corner fit should be
   under 2 mm.
6. If markers blur while the Petoi walks, set `camera.auto_exposure: false` and lower
   `camera.exposure` (on Windows usually -5 to -8). Use bright, even light and avoid
   reflections on the markers.
7. Optional, if positions near the edges are off by 2 to 3 cm: run
   `python tools/calibrate_camera.py --square 25` once with a printed chessboard.

### 5.3 Petoi (serial)

**USB:**

1. Connect the Petoi USB adapter to the robot's board and the laptop.
2. Close the Petoi Desktop App and any Arduino serial monitor; they block the port.
3. Run `python run.py check`. It lists the ports, for example `COM5` on Windows or
   `/dev/ttyUSB0` or `/dev/tty.usbmodem...` on macOS and Linux. If `auto` picks the
   wrong one, set `serial.port`.
4. On Windows, if no COM port appears, install the CH340 (or CP210x) USB driver.

**Bluetooth:**

1. Pair the Petoi in the operating system settings (usually PIN 0000 or 1234).
2. Windows then shows two COM ports. One of them works; try both in `serial.port`.

**Then, with the robot on a stand or held in the air:**

1. Run `python run.py check --send kbalance ksit kbalance`. The robot must move.
2. Test each token's physical direction with the robot in an empty arena and the overhead camera tracking its marker. A stand test alone does not establish travel direction.
3. If a token moves in the wrong direction or does nothing, replace it and repeat the empty-arena direction test. Keep `serial.backward_verified: false` until the configured backward command demonstrably retreats.

Settings that normally stay as they are: 115200 baud, newline terminator, 3 s wait after
opening the port (the board resets when the port opens).

### 5.4 Network link to the Pocketbot (optional layer)

1. Both laptops join the **same network**. University Wi-Fi such as eduroam usually
   blocks traffic between laptops, so bring a router or use a phone hotspot.
2. Each side looks up its IP: `ipconfig` on Windows, `ip a` or `ifconfig` on macOS and
   Linux.
3. In our `config.yaml`, set `link.send_to: ["<Taiwan laptop IP>"]`. A broadcast to
   `255.255.255.255` also works on most private networks.
4. Allow incoming UDP in the firewall:
   - Ostfalia laptop: port **5006**.
   - Taiwan laptop: port **5005**.

   On Windows, allow Python when the firewall asks, or run as administrator:
   ```
   netsh advfirewall firewall add rule name="Sokoban UDP" dir=in action=allow protocol=UDP localport=5006
   ```
5. **Test before the robots move:**
   - The Taiwan laptop runs `python tools/fake_pocketbot.py --host <Ostfalia IP>`.
     It prints our world state.
   - Our window shows "Pocketbot link: online".
6. **Test the emergency stop:** run
   `python tools/fake_pocketbot.py --host <IP> --estop-after 10`. The Petoi must
   stop after 10 s.

If the network does not work in the lab, nothing breaks. Our system falls back to
vision only, and the marker on the Pocketbot is enough for the task.

---

## 6. Lab plan

Plan four sessions of about 2 hours. Copy the `logs/` folder after every session.

### Session 1: camera and detection (Ostfalia)

1. Set up the arena, mount the camera, run `check` and `calibrate` (section 5.2).
2. Stick the markers on:
   - marker 10 on the Petoi's back, arrow to the head, behind the arm if possible;
   - markers 30 and 31 centred on the cylinder tops.
3. **Experiment E1:** place the cylinder at 5 spots measured with the tape. Write down
   the real and the shown positions. The error should be under 20 mm.
4. **Experiment E2, part 1:** run `python run.py view` for 60 s with everything static.
   Then measure:
   - the height of the Petoi marker above the floor (`markers.petoi.height`);
   - the height and radius of both cylinders (`markers.cylinder`, `markers.target`);
   - the circle that contains the whole Petoi including the arm (`petoi.radius`).
5. Fix the exposure if markers blur.

### Session 2: Petoi link, motion and stand-offs (Ostfalia)

1. Connect the Petoi (section 5.3) and test every token on a stand.
2. Run `python run.py teleop` and press **A**. The heading shown next to marker 10 must
   go up. If it goes down, set `control.invert_turn: true`.
3. Time `kpickF` and `kputF` with the stopwatch. Enter the times in
   `commands.pick_duration` and `commands.place_duration`.
4. **Grip stand-off:** in teleop, put the Petoi in front of the cylinder and press **P**
   until it grips reliably. Read "cylinder: distance ... mm" on screen. Do this 3 times
   and enter the average in `petoi.grip_standoff`.
5. **Place stand-off:** do the same with the cylinder in the claw in front of the target
   and **O**. Enter the average in `petoi.place_standoff`. If the stock put skill does
   not reach the top of the target, record a custom skill in the Petoi Skill Composer
   and enter its token in `commands.place`.
6. **Experiment E2, part 2:** walk the Petoi across the arena in teleop and note how
   often marker 10 is lost (the detection rate is in `summary.json`).

### Session 3: full task, Petoi alone (Ostfalia)

1. Run `python run.py --no-robot` first to check the plan on the live camera.
2. Run `python run.py` and press SPACE. Keep a finger on **S**.
3. **Experiment E3:** run the task from at least 5 different starting positions, 2 to 3
   runs each. Use the tuning table in README section 6 if the robot zig-zags or misses
   the grip.
4. Record each run from the side with a phone as well; the software already saves
   `overlay.mp4`.

### Session 4: joint session with the Taiwanese team

1. The Taiwanese team mounts marker 20 and gives us the radius and height (M5, M6).
2. **Detection check:** run `python run.py view` with the Pocketbot driving around.
   Record the screen; this is the evidence that the Pocketbot is detected.
3. **Link check:** status messages arrive, and an `estop: true` from their side stops
   the Petoi (section 5.4).
4. **Experiment E4:** the Pocketbot is parked on the direct route. The Petoi must plan
   around it.
5. **Experiment E5:** the Pocketbot drives across the Petoi's route. The Petoi must
   replan or wait.
6. **Experiment E6:** emergency stop in both directions.
7. Fill in the joint test log in `INTERFACE.md` together.
8. **Record the main demo video:** the full sequence from detection to the stacked
   cylinder with SUCCESS shown, with the Pocketbot in the arena.

---

## 7. Evaluation plan

| Exp. | What | How many runs | Metric | Source |
|---|---|---|---|---|
| E1 | Position accuracy of the vision system | 5 spots × 3 readings | Error in mm (mean and maximum) | Hand notes plus `view` |
| E2 | Detection reliability, static and while walking | 60 s static plus 3 walking runs | Detection rate per marker, number of losses | `summary.json`, `poses.csv` |
| E3 | Full task without Pocketbot, different starts | 5 starts × 2 to 3 runs | Success rate, time, replans, retries | `summary.json`, `events.log` |
| E4 | Pocketbot parked in the way | 3 runs or more | Success, path goes around it (screenshot of the plan) | `plans.jsonl`, `overlay.mp4` |
| E5 | Pocketbot crossing | 3 runs or more | Success, replans, safety stops, no contact | `events.log`, video |
| E6 | Emergency stop and link fallback | 3 runs each | Stop time under 0.5 s, recovery | `events.log`, video |

After the lab, run `python tools/evaluate.py > results.md` to get the tables.

Write down **every failure** with its reason; the report needs them. Typical failures
to look for:
- the marker is lost while walking;
- the grip misses;
- an alignment timeout;
- the Pocketbot blocks the target and there is no free path.

The simulation batch (`tools/sim_batch.py`: 15 of 15 runs successful) can go in the
report as extra evidence, but not in place of the real runs.

---

## 8. Report plan

Suggested chapters:

1. **Introduction and task.**
2. **System overview:** the pipeline diagram from README section 1.
3. **Detection and mapping:**
   - ArUco markers;
   - homography from the corner markers;
   - correction for marker height;
   - filtering and prediction when a marker is hidden.
4. **Path planning:**
   - occupancy grid and A*;
   - choice of stand-off position;
   - Pocketbot zone with predicted motion.
5. **Robot control:**
   - state machine;
   - path follower using camera feedback;
   - safety layer;
   - success check.
6. **Code structure:** the table in README section 7.
7. **Interface with the Taiwanese team:** `INTERFACE.md`, the joint test log, and who
   owns what.
8. **Evaluation:** E1 to E6 with tables, failure cases, and when replanning happened.
9. **Issues encountered and limitations:** see README section 8, plus whatever we find
   in the lab.
10. **Conclusion.**

**Appendix:** links to videos, screenshots, and the config used.

The report must clearly separate our work (the Petoi and the shared vision system) from
the Pocketbot implementation done by the Taiwanese team.

---

## 9. Before you zip and send

- Do not include `.venv/` or `__pycache__/`. Each person runs `install.bat` or
  `install.sh` themselves.
- Delete `logs/2026-12-11_sim_run1` (an empty run that never started).
- `calibration/calibration.json` is specific to one camera setup and is made fresh in
  the lab.
