#!/usr/bin/env python3
"""Run many simulated start layouts and print a results table (simulation evidence for
the evaluation chapter; the real E1-E6 experiments still need the lab).

  python tools/sim_batch.py                  # 5 layouts x 3 Pocketbot modes
  python tools/sim_batch.py --jobs 4 --modes crossing
"""
import argparse
import glob
import json
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

LAYOUTS = [  # petoi x,y,deg | cylinder | target
    ("L1", [250, 250, 0], [900, 650], [1250, 300]),
    ("L2", [1300, 850, 180], [400, 300], [300, 750]),
    ("L3", [250, 800, -90], [1200, 700], [800, 300]),
    ("L4", [750, 200, 90], [350, 650], [1200, 650]),
    ("L5", [1250, 250, 135], [700, 500], [300, 300]),
]


def run_one(job):
    name, petoi, cyl, tgt, mode, seed = job
    tag = f"{name}_{mode}_s{seed}"
    cmd = [sys.executable, os.path.join(HERE, "run.py"), "--sim", "--headless", "--fast", "--seed", str(seed),
           "--set", f"sim.petoi_start={petoi}", f"sim.cylinder={cyl}", f"sim.target={tgt}",
           f"sim.pocketbot_mode={mode}", f"sim.pocketbot_parked={[round((p + c) / 2) for p, c in zip(petoi[:2], cyl)]}",
           f"logging.folder=logs/batch_{tag}", "logging.save_raw_video=false"]
    # remove the spaces Python puts in lists ("[1, 2]") but never touch the paths (they may contain spaces)
    cmd = cmd[:2] + [c.replace(" ", "") for c in cmd[2:]]
    subprocess.run(cmd, cwd=HERE, stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)
    files = glob.glob(os.path.join(HERE, f"logs/batch_{tag}", "*", "summary.json"))
    if not files:
        return tag, None
    with open(sorted(files)[-1]) as f:
        return tag, json.load(f)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--modes", nargs="*", default=["none", "parked", "crossing"])
    ap.add_argument("--seeds", nargs="*", type=int, default=[1])
    ap.add_argument("--jobs", type=int, default=os.cpu_count() or 2)
    a = ap.parse_args()
    jobs = [(n, p, c, t, m, s) for (n, p, c, t) in LAYOUTS for m in a.modes for s in a.seeds]
    from concurrent.futures import ThreadPoolExecutor
    with ThreadPoolExecutor(a.jobs) as ex:
        results = list(ex.map(run_one, jobs))
    print("| run | result | time s | replans | safety stops | retries | final dist mm | sim truth |")
    print("|---|---|---|---|---|---|---|---|")
    ok = 0
    for tag, s in results:
        if s is None:
            print(f"| {tag} | crashed | | | | | | |")
            continue
        ok += s["result"] == "SUCCESS"
        print(f"| {tag} | {s['result']} | {s['time_s']} | {s['replans']} | {s['safety_stops']} | "
              f"{sum(s['retries'].values())} | {s['check'].get('dist_mm', '')} | {s['sim_truth']['cylinder_state']}, "
              f"contacts {s['sim_truth']['pocketbot_contacts']} |")
    print(f"\n{ok} of {len(results)} runs SUCCESS")


if __name__ == "__main__":
    main()
