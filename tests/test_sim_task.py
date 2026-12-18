"""Full task in simulation, headless and faster than real time (~1 min)."""
import glob
import json
import os
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def test_full_task_in_sim(tmp_path):
    r = subprocess.run([sys.executable, os.path.join(ROOT, "run.py"), "--sim", "--headless", "--fast",
                        "--set", "sim.pocketbot_mode=parked", f"logging.folder={tmp_path}",
                        "logging.save_raw_video=false", "logging.save_overlay_video=false"],
                       cwd=ROOT, capture_output=True, text=True, timeout=600)
    s = json.load(open(glob.glob(os.path.join(tmp_path, "*", "summary.json"))[0]))
    assert s["result"] == "SUCCESS", r.stdout[-3000:]
    assert s["sim_truth"]["cylinder_state"] == "placed"
    assert s["check"]["upright"]
    assert s["sim_truth"]["pocketbot_contacts"] == 0
    assert s["sim_truth"]["cylinder_contacts"] == 0
    assert r.returncode == 0
