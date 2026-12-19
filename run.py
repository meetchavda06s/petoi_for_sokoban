"""BittleAB: Petoi cup relocation. The only entry point.  python run.py --help"""
import argparse
import sys
import threading
import time

from sokoban import config
from sokoban.log import log


def node(text):
    r, c = text.split(",")
    return (int(r), int(c))


def main():
    ap = argparse.ArgumentParser(description="Petoi Bittle X+Arm: lift a cup at one node, put it on another.")
    ap.add_argument("--move", action="append", default=[], metavar="R,C:R,C",
                    help="move the cup at node R,C to node R,C (repeat for several moves, run in order)")
    ap.add_argument("--pick", metavar="R,C", help="pick the cup at node R,C and keep it in the claw")
    ap.add_argument("--place", metavar="R,C", help="put the cup held in the claw on node R,C")
    ap.add_argument("--put", action="store_true",
                    help="NO CAMERA: put the cup in the claw down where the robot stands, then back away (blind)")
    ap.add_argument("--stand", action="store_true", help="NO CAMERA: make the Petoi stand up (kbalance) and leave it standing")
    ap.add_argument("--grab", action="store_true",
                    help="NO CAMERA: pick the cup standing in front of the robot (kpickF), back away a little, stay standing")
    ap.add_argument("--serve", action="store_true", help="read JSON-line commands from stdin, answer on stdout")
    ap.add_argument("--port", type=int, help="listen for JSON-line commands on this local TCP port")
    ap.add_argument("--measure", action="store_true", help="walk and turn 1.5 s each and print speeds (robot moves!)")
    ap.add_argument("--check", action="store_true", help="list cameras and serial ports, then exit")
    ap.add_argument("--no-robot", action="store_true", help="camera, calibration and planning only; nothing is sent")
    ap.add_argument("--headless", action="store_true", help="no window (needs a saved calibration)")
    ap.add_argument("--record", metavar="FILE.avi", help="save a video of the area around the Petoi")
    args = ap.parse_args()
    cfg = config.load()

    if args.check:
        from sokoban.camera import list_cameras
        from sokoban.robot import ports
        print("cameras (index, width, height):", list_cameras())
        print("serial ports:", ports())
        return

    if args.stand:
        import time as _t
        from sokoban.robot import Robot
        robot = Robot(cfg)                  # opening the port already sends kbalance
        _t.sleep(1.0)
        robot.write(cfg.commands.stop)
        _t.sleep(1.5)
        robot._run = False
        robot.ser.close()                   # no krest: it stays standing
        log("[stand] standing")
        return

    if args.grab:
        import time as _t
        from sokoban.robot import Robot
        robot = Robot(cfg)
        try:
            robot.do("free_arm", 0.5, echo=False)          # bare "i": the arm back to the firmware
            robot.do("stop", cfg.slow_put.arm_release_s, echo=False)   # kbalance folds it to the standing pose
            log("[grab] picking")
            robot.do("pick", cfg.commands.pick_wait_s)
            log("[grab] backing away")
            robot.command("back")
            _t.sleep(cfg.control.backoff_s)
            robot.stop()
            _t.sleep(1.0)
            log("[grab] done: the cup is in the claw")
        finally:
            robot._run = False
            robot.ser.close()                   # no krest: it stays standing with the cup
        return

    if args.put:
        import time as _t
        from sokoban.robot import Robot, put_down, shut_claw, hold_arm
        robot = Robot(cfg)
        try:
            put_down(robot, cfg.slow_put)
            log("[put] backing away (blind)")
            robot.command("back_free")
            _t.sleep(cfg.slow_put.blind_retreat_s)
            hold_arm(robot)                       # stops the gait, keeps the arm up
            _t.sleep(0.3)
            shut_claw(robot, cfg.slow_put)        # claw shut slowly, then kbalance for the legs
            robot.stop()
            _t.sleep(1.0)
            robot.arm_up = True                   # no krest at the end: the arm stays up
            log("[put] done")
        finally:
            robot.close()
        return

    from sokoban.field import Field
    from sokoban.mover import Petoi
    from sokoban.robot import NullRobot, Robot
    from sokoban.scene import Scene

    field = Field(cfg.field)
    scene = Scene(cfg, field)
    if args.record:
        scene.record(args.record)
    robot = NullRobot() if args.no_robot else Robot(cfg)
    petoi = Petoi(cfg, field, scene, robot)
    quit_event = threading.Event()

    def jobs():
        try:
            while scene.calib is None:                 # the window collects the corner clicks
                time.sleep(0.2)
            if args.measure:
                petoi.measure()
            if args.pick:
                log(f"[run] pick {args.pick}: {petoi.pick_cup(node(args.pick))}")
            if args.place:
                log(f"[run] place {args.place}: {petoi.place_cup(node(args.place))}")
            for m in args.move:
                a, b = m.split(":")
                log(f"[run] move {a} -> {b}: {petoi.move_cup(node(a), node(b))}")
            if args.move or args.measure or args.pick or args.place:
                quit_event.set()
        except Exception as e:
            log(f"[run] error: {e}")
            quit_event.set()

    if args.move or args.measure or args.pick or args.place:
        threading.Thread(target=jobs, daemon=True).start()
    if args.serve:
        from sokoban import api
        threading.Thread(target=api.serve_stdin, args=(petoi,), daemon=True).start()
    if args.port:
        from sokoban import api
        threading.Thread(target=api.serve_tcp, args=(petoi, args.port), daemon=True).start()
        log(f"[run] listening for JSON lines on 127.0.0.1:{args.port}")

    try:
        if args.headless:
            if scene.calib is None:
                sys.exit("No saved calibration: run once without --headless and click the paper corners.")
            while not quit_event.is_set():
                time.sleep(0.5)
        else:
            from sokoban.ui import Ui
            Ui(cfg, field, scene, petoi).run(quit_event)
    except KeyboardInterrupt:
        pass
    finally:
        petoi.abort.set()
        robot.stop()
        time.sleep(0.3)
        robot.close()
        scene.close()


if __name__ == "__main__":
    main()
