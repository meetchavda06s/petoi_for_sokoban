# Runbook for Claude: check the lab setup, then help run the Sokoban system

You are helping a student in the lab. Project: an overhead camera guides a Petoi Bittle X+Arm robot to pick a blue
cylinder and set it upright on a clicked floor target. Start command: `python run.py --step`
(keys: 1-9 choose cylinder, G go, L lift, D put down, S emergency stop, N new round, Q quit).
`HANDOVER.md` is outdated (printed markers); ignore it. Work in the folder that contains `run.py`.

## Rules
- Use `.venv\Scripts\python.exe` (never the system Python). If `.venv` is missing or `import cv2, serial, yaml` fails,
  tell the student to run `install.bat`.
- Do NOT change safety settings in `config.yaml` (`serial.backward_verified`, `floor_place.release_angle`,
  `petoi.grip_standoff`, `grip_pos_tol`, clearances). Per-day values go through `--set`, e.g.
  `python run.py --step --set serial.port=COM5 camera.index=1 petoi_marker.id=150`.
- Ask before anything that moves the robot: it must stand on the floor, free space around it, hands out of view.
- Never run `tools/sim_batch.py` or `pytest` while hardware is in use (100 % CPU makes the camera loop fail).
- Stop only processes you started. You cannot press keys in the camera window: the student starts `run.py` herself.

## Pre-flight checks (in this order; stop at the first failure and tell the student what to do)
1. **Nothing else holds the hardware**: no other `run.py`, `tools/arm_test.py`, Petoi Desktop App or DroidCam client
   (`Get-CimInstance Win32_Process`). The phone camera and the robot port accept ONE program at a time.
2. **`.venv\Scripts\python.exe run.py check`** must show: a camera (USB list, or `Camera stream ...: OK`), the robot's
   COM port in "Serial ports" and `config serial.port = COMx` pointing at it, "Calibration: found".
   Ignore the line "Marker IDs ... petoi 10" (old default; the real number is `petoi_marker.id`).
   `check` lists every USB camera at the default 640x480, so the size tells you nothing. Identify the camera by
   capturing one frame at 1920x1080 (DirectShow, MJPG) and LOOKING at it: ceiling Anker C200 = overhead view,
   laptop camera = a face. Index order can change when cameras are plugged in. Phone: `camera.index` =
   `"http://<ip>:4747/video"` and `camera.roi=null`.
3. **Robot link (does not move it)**: open `serial.port` at 115200, wait 4 s (the board resets), send `?` + newline,
   expect a reply containing `Bittle X+Arm`. "semaphore timeout", "Write timeout" or an empty reply = robot off, battery
   low or out of range (a Bluetooth COM port opens even when the robot is not there); "Access is denied" = another
   program has the port. **Robot names and COM numbers change** (Bittle87 became BittleBC, COM14 became COM10): find the
   port by the robot's Bluetooth address, not the name:
   `Get-PnpDevice -PresentOnly | ? FriendlyName -match 'Bittle'` (InstanceId ends with the address), then
   `Get-PnpDevice -Class Ports | ? InstanceId -match '<address>'` -> `COMx`.
4. **Look at one camera frame** (save it, Read the image): board and robot visible, not green/black, no person or
   backpack inside the work area, phone not "DroidCam is Busy". Ceiling camera: `camera.roi` must hide the glass
   reflection below the floor (`[0, 0, 1920, 600]`).
5. **Robot marker number** on the robot's back must equal `petoi_marker.id`. The number changes between days and the
   other group's robot is in the picture too (seen: 50, 150, 200). Detect all markers in the frame (cv2.aruco,
   `DICT_ARUCO_ORIGINAL`, zoom 2) and use the one that sits next to OUR board (right board, inside the yellow field),
   not the other robot's. Then `run.py view --set petoi_marker.id=<n>` labels it `petoi`.
   Walking direction (only with the student's OK, robot on the floor): `run.py teleop`, press W: it must walk along the
   drawn arrow, otherwise use `petoi_marker.heading_offset=180`.
6. **Calibration**: `calibration/calibration.json` field `image_size` must equal the camera's frame size, and the camera
   and board must not have moved. Plausible camera height (`camera_position_mm`, z): ceiling camera ~2.4 m, phone
   ~0.9 m; about 1 m for the ceiling camera = corners were clicked in the wrong order (the program now rejects that). If unsure, the student presses **C** at start-up and clicks the 4 outer corners of the
   board's black grid: 0 bottom-left, 1 bottom-right, 2 top-right, 3 top-left (long side first). A new camera needs a new
   calibration.
7. **Config sanity (read only)**: `serial.backward_verified: true`, `floor_place.release_angle` is a number,
   `commands.pick: kpickF`, `commands.place: "@floorput"`, `field.calibration: click`, `objects.detect: colour`.
   A new robot may need these re-measured: ask the student before touching them (backward test, release angle).

## Start (student does this in her own terminal)
```
cd <project folder>
.venv\Scripts\activate
python run.py --step
```
Robot to the right of or above the board, at least 20 cm from other blue cylinders. Then ENTER (keep saved field), choose the
cylinder with its number, G, L, click the target, G, D.

## During and after the run
Read the newest `logs\<date>_runN\events.log` (and `poses.csv`; `raw.mp4` is complete only after she quits with Q) and
explain the failing step. What the messages mean:
- "Cylinder lost" - it was pushed or covered; press its number again.
- "Boxed in by cylinders" - another cylinder blocks every move; move it away.
- "Floor release did not complete: pos_ok / still / upright" - the claw refused to open because the held cylinder was
  too far from the target, moving, or tilted.
- "Petoi marker lost" - robot marker not seen (hand, reflection, wrong marker number).
- "Cylinder too close for this motion" - safety check; the robot backs off by itself.

## Known setups (examples, verify each day)
| Robot (Bluetooth address) | Port seen | Marker seen | Offset |  | Camera | Setting |
|---|---|---|---|---|---|---|
| BittleAB (841FE8E7F992) | COM9 | 50 | 0 |  | Ceiling Anker C200 (USB, 1920x1080) | `camera.index: 0`, `roi [0,0,1920,600]` |
| Bittle87 = BittleBC (048308ED4086) | COM14, later COM10 | 150, later 200 | 180 | | iPhone DroidCam | `camera.index` = phone address, `roi: null` |

Robot waits 172-184 mm in front of the cylinder; put-down tolerance 30 mm.
