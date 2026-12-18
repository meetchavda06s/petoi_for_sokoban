# Ostfalia Sokoban: shared vision system + Petoi control

Assignment 3, "Vision-Based Sokoban with Petoi and Pocketbot". This folder is the
**Ostfalia part**: the overhead-camera vision system shared by both robots, and the
Petoi's planning and control. The **Pocketbot is the Taiwanese team's work**. This code
only detects it by its marker (ID 20), treats it as a moving obstacle and talks to it
through the agreed interface (`INTERFACE.md`).

The Petoi picks up an upright cylinder, navigates around the Pocketbot and other
cylinders, and sets the cylinder upright at a selected spot on the floor.

One laptop, one USB webcam looking down, and printed ArUco markers. The loop runs
10 times per second: see, model, plan, act.

```
camera -> vision (ArUco + height-corrected mapping) -> world model (filter, 1 s prediction)
       -> task state machine + A* planner -> visual-servo controller -> safety layer -> Petoi (serial)
                                     ^ Pocketbot status over UDP (optional)
```

## 1. Install (once)

Python 3.9 to 3.13 is needed.

| Windows | macOS / Linux |
|---|---|
| double-click `install.bat` | `./install.sh` |
| then use `run.bat ...` | then use `./run.sh ...` |

Or by hand: `pip install -r requirements.txt` and `python run.py ...`.
Only `opencv-contrib-python` must be installed; if `python run.py check` says
"OpenCV windows: NO", uninstall `opencv-python-headless` and install it again.

## 2. Try it without hardware

```
run.bat --sim            (Windows)       ./run.sh --sim     (macOS/Linux)
```

A window shows a simulated camera image and a top-down map. The simulated Petoi walks
to the green cylinder, grips it, carries it around the moving Pocketbot, and puts it
on the floor target. Press **SPACE** to start. The simulated camera draws ArUco markers
and runs the same vision pipeline used in the lab.

Useful variants:

```
python run.py --sim --set sim.pocketbot_mode=parked
python run.py --sim --set "sim.petoi_start=[1300,850,180]" "sim.cylinder=[400,300]" "sim.target=[300,750]"
python run.py teleop --sim          # practise the keyboard driving used in the lab
python tools/sim_batch.py           # 15 layouts x Pocketbot modes, prints a results table
python -m pytest -q                 # vision, planning, placement, stops and full simulated task
```

## 3. All commands

| Command | What it does |
|---|---|
| `python run.py check` | Lists cameras and serial ports, checks packages and config |
| `python run.py check --send kbalance ksit kbalance` | Sends tokens to the Petoi to test the link |
| `python run.py calibrate` | Finds the 4 corner markers, saves `calibration/calibration.json`, then shows live positions for a tape check |
| `python run.py view` | Live vision and map, no robot. For detection tests and Pocketbot evidence |
| `python run.py teleop` | Drive the Petoi by keyboard and measure the pickup distance |
| `python run.py` | Full task with the real Petoi. Select the cylinder, click an empty floor target, then press SPACE |
| `python run.py --step` | Choose the cylinder, approve each movement stage, and click the floor target after pickup |
| `python run.py --no-robot` | Full task logic on the live camera, serial port not opened |
| `python run.py --replay logs/<run>` | Re-runs vision and map on a recorded `raw.mp4` |
| `python tools/make_markers.py` | Writes `markers.pdf` with every marker at its exact size |
| `python tools/calibrate_camera.py --square 25` | Optional lens calibration with a chessboard |
| `python tools/fake_pocketbot.py` | Pocketbot interface stub, to test the UDP link |
| `python tools/evaluate.py` | Turns `logs/` into Markdown tables for the report |

Keys in the window: **SPACE** start, **P** pause, **S** emergency stop (press again to
release), **R** reset, **C** recalibrate (when idle), **Q** quit.
Teleop: **W** walk, **E** crawl, **X** back, **A/D** turn, **SPACE** stop, **P** pick, **O** put, **R** rest.
An unattended run can use `field.target_xy` in millimetres. In step mode, use **G**, **L**, **G** and **D** to approve approach, pickup, carry and placement.

Every run writes `logs/<date>_<mode>N/`: `events.log` (state changes, every replan with its
reason, safety stops), `poses.csv`, `plans.jsonl`, `commands.csv`, `summary.json`,
`raw.mp4`, `overlay.mp4` and `final_frame.png`.

## 4. Everything is in `config.yaml`

Marker IDs and sizes, marker heights, camera index, serial port, OpenCat tokens, robot
radius, stand-off distances, thresholds and timeouts live in `config.yaml`. Lines marked
`# MEASURE` must be measured in the lab. Any value can also be overridden for one run:
`python run.py --set serial.port=COM5 camera.index=1`.

Marker-mode settings and lab defaults are listed below.

| Item | Default |
|---|---|
| Markers | ArUco `DICT_4X4_50`; corners 0 to 3, Petoi 10, Pocketbot 20, carried cylinder 30, optional obstacle cylinder 31 |
| Arena | 1500 x 1000 mm between corner marker centres |
| Petoi | Bittle X with robot arm, `kpickF` / `@floorput`, gaits `kwkF`, `kcrF`, `kbk`, `kvtL`, `kvtR`, stop `kbalance` |
| Serial | `COM9` in the lab config, 115200 baud, newline terminated |
| Link | UDP, we send on 5005, we listen on 5006 |

### Arena layout (seen from the camera)

```
   y
   ^
   3 --------------------------- 2
   |                             |
   |          arena              |
   |                             |
   0 --------------------------- 1  --> x      origin = centre of marker 0
```

Lay the corner markers flat with their centres at the positions in `config.yaml`. If you
put 1 and 3 the other way round the frame is mirrored; the code detects and handles
that, but keep the layout above so both teams use the same coordinates.

## 5. Lab test checklist

Bring: laptop with the software installed, printed `markers.pdf` (checked at 100 %),
tape measure, masking tape, a stopwatch, USB cable or Bluetooth for the Petoi.

**A. Camera and markers (about 30 min)**

- [ ] Mount the webcam 1.5 to 2.5 m above the floor, looking straight down. The whole arena plus 10 cm must be in view.
- [ ] Tape the 4 corner markers flat (layout above). Measure the real distances and put them in `markers.corners` if they differ.
- [ ] Stick marker 10 flat on the Petoi's back, arrow to the head, behind the arm if possible. Markers 30 and 31 centred on the cylinder tops.
- [ ] `python run.py check`: set `camera.index` (and `serial.port` if auto picks the wrong one).
- [ ] `python run.py calibrate`: wait for "CALIBRATED". Corner fit should be under 2 mm.
- [ ] Put the cylinder at 3 spots you measured with the tape. The shown position should be within 20 mm. Note the numbers (experiment E1).
- [ ] If markers blur when the Petoi walks: set `camera.auto_exposure: false` and lower `camera.exposure`.

**B. Measure and enter in config.yaml (about 20 min)**

- [ ] Height of the Petoi marker above the floor -> `markers.petoi.height`.
- [ ] Cylinder height and radius -> `markers.cylinder` and `markers.target` (`height`, `radius`).
- [ ] Circle around the marker that holds the whole Petoi incl. arm -> `petoi.radius`.
- [ ] Pocketbot radius and marker height from the Taiwanese team -> `markers.pocketbot`.

**C. Petoi link and movement (about 30 min)**

- [ ] Robot on a stand or held up: `python run.py check --send kbalance ksit kbalance`. The robot must react.
- [ ] With no cylinder or other obstacle nearby, test each gait direction from the overhead camera. On 2026-12-17, `kbk` moved this Petoi toward an upright cylinder and pushed it. `serial.backward_verified: false` blocks backward commands and autonomous runs on hardware. Set it to `true` only after confirming that the configured backward token moves the marker opposite the robot's forward heading in an empty arena. Recheck after firmware or gait changes.
- [ ] Test the remaining firmware tokens in `commands` (`kwkF`, `kcrF`, `kvtL`, `kvtR`, `kpickF`) with the corresponding clear space.
- [ ] `python run.py teleop`: press **A**. The robot must turn left and the heading shown next to marker 10 must go up. If it goes down, set `control.invert_turn: true`.
- [ ] Time the pick and put skills with a stopwatch -> `commands.pick_duration`, `commands.place_duration`.

**D. Pick and floor-place calibration**

- [ ] In `teleop`, drive (or place by hand) the Petoi facing the cylinder until **P** (pick) grips it reliably.
- [ ] Read "cylinder: distance ... mm" on screen -> `petoi.grip_standoff`. Try 3 times and use the average.
- [ ] With the Petoi standing level and holding the cylinder upright, use `python tools/arm_test.py` to lower joint 1 in small increments until the base is just supported by the floor. Record that angle in `floor_place.release_angle` and measure from the Petoi marker centre to the cylinder centre for `petoi.place_standoff`.
- [ ] With the feet stationary, test opening the claw and raising it using **O** in `teleop`. Check that the cylinder remains vertical and stationary during both motions. Repeat at several clear floor spots before starting an autonomous run.
- [ ] Measure the claw's maximum reach during turns and enter `safety.cylinder_sweep_mm`. Check that the approach and carry routes give the other cylinders clearance.

**E. Full task**

- [ ] Run `python run.py`, select the cylinder, click an empty floor target, and press **SPACE**. Keep a finger on **S** (emergency stop).
- [ ] First without the Pocketbot, then with it parked on the direct route, then with it driving across (E4 to E6 in the plan).
- [ ] With the Taiwanese team: they run their status sender (or `tools/fake_pocketbot.py --host <our IP>`). The window shows "Pocketbot link: online". Test that their `estop: true` stops the Petoi.
- [ ] After the session: copy `logs/` and run `python tools/evaluate.py > results.md`.

## 6. Tuning and troubleshooting

| Symptom | Fix in `config.yaml` |
|---|---|
| Robot overshoots turns or zig-zags | Raise `control.turn_threshold_deg`, shorten `control.pulse_time` |
| Align takes very long | Raise `petoi.grip_pos_tol` / `grip_angle_tol` a little, or `control.pulse_time` |
| Grip misses, always a bit short or long | Re-measure `petoi.grip_standoff` in teleop |
| "Petoi marker lost" often | Better light, matte print, fixed exposure, bigger marker (`markers.petoi.size`) |
| "Camera moved?" warning | Press **C** when idle, or run `calibrate` again |
| Positions off by 2 to 3 cm near the edges | Run `tools/calibrate_camera.py` once for a real lens model |
| Too many replans with a moving Pocketbot | Raise `planner.plan_extra_clearance` or lower `planner.pocketbot_predict_s` |
| Grip check loses the cylinder under the arm | Adjust camera coverage and the cylinder marker or lighting so the grip can be verified |
| Floor placement is unverified | Inspect the recording for a tilted cylinder, claw occlusion or drift. Review the measured release angle and stand-off. |
| Serial port busy | Close the Petoi desktop app and Arduino serial monitor |
| Bluetooth on Windows shows 2 COM ports | Try the other one in `serial.port` |

## 7. How the code is organised

| File | Job | Idea from Prof. Baltes' work |
|---|---|---|
| `sokoban/camera.py` | Threaded webcam reader, always the newest frame | |
| `sokoban/vision.py` | ArUco detection, floor homography, camera pose, height correction | Doraemon: quick calibration, correct camera geometry |
| `sokoban/world.py` | Alpha-beta filter per marker, 1 s prediction when hidden, cylinder attached to the claw | Ergo: prediction through occlusion |
| `sokoban/planner.py` | Occupancy grid, A*, smoothing, stand-off choice, Pocketbot capsule | Adaptive planning in dynamic environments |
| `sokoban/controller.py` | Visual-servo path follower | Path tracking by visual servoing |
| `sokoban/task.py` | 10-state task machine, replan rules, safety layer, success check | Subsumption: safety overrides the task |
| `sokoban/petoi.py` | OpenCat serial driver (only file talking to the robot) | |
| `sokoban/link.py` | UDP interface to the Pocketbot team | Doraemon: one shared server broadcasts all poses |
| `sokoban/viz.py`, `logger.py` | Live overlay, map, videos and logs | Mixed reality: plan drawn over live video |
| `sokoban/sim.py` | Fake camera, fake Petoi, fake Pocketbot for `--sim` | |

States: LOCATE, APPROACH, ALIGN, GRIP, CARRY, ALIGN_TARGET, PLACE, CHECK, then DONE or
FAIL. Replans happen when the Pocketbot zone touches the path, the Petoi drifts
more than 60 mm, or the cylinder moves more than 30 mm. The final grip approach checks
distance and heading after the robot settles.

During placement, the Petoi keeps its feet stationary and lowers the claw to the measured
release angle. It checks the cylinder's position and footprint before opening the claw,
then raises the claw and holds that pose through verification.
The camera must see a stable cylinder with an upright footprint within 20 mm of the
floor target for one second. A failed placement ends the run for inspection.

## 8. Known limits (be honest in the report)

- The December 17 lab recordings show actual pickups and placement misses with the former front-bend and reverse sequence. The level release still needs the calibration and physical checks in section 5.
- Simulation validates positioning and task logic. It does not model jaw contact, tipping or floor friction.
- The Petoi gait is not a precise motion model; the controller compensates by checking the camera every cycle, which makes the final alignment slow (10 to 20 s).
- A Pocketbot parked right next to the target can make the target unreachable; the run then waits and fails with "no free path", which is the correct, logged outcome.
