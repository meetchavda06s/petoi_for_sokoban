#!/usr/bin/env python3
"""Turn run logs into evaluation tables (Markdown) for the report.

  python tools/evaluate.py                 # all runs in logs/
  python tools/evaluate.py logs/2026-12-15_run*  > results.md
  python tools/evaluate.py --tape tape.csv  # E1: compare positions with tape-measured ground truth

tape.csv format: id,x_mm,y_mm  (one line per marker you measured; use a 'view' run while
the markers do not move).
"""
import argparse
import csv
import glob
import json
import math
import os
import statistics as st
import sys

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def load_runs(dirs):
    runs = []
    for d in dirs:
        f = os.path.join(d, "summary.json")
        if os.path.exists(f):
            with open(f) as fh:
                s = json.load(fh)
            s["_dir"] = os.path.basename(os.path.normpath(d))
            runs.append(s)
    return runs


def poses(d):
    f = os.path.join(d, "poses.csv")
    out = {}
    if not os.path.exists(f):
        return out
    with open(f) as fh:
        for r in csv.DictReader(fh):
            if r["seen"] == "1":
                out.setdefault(int(r["id"]), []).append((float(r["x_mm"]), float(r["y_mm"])))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dirs", nargs="*")
    ap.add_argument("--tape", help="csv id,x_mm,y_mm ground truth for E1")
    a = ap.parse_args()
    dirs = a.dirs or sorted(d for d in glob.glob(os.path.join(HERE, "logs", "*")) if os.path.isdir(d))
    dirs = [d for d in dirs if os.path.isdir(d)]
    runs = load_runs(dirs)
    task_runs = [r for r in runs if "result" in r]
    if task_runs:
        print("## Task runs\n")
        print("| run | result | time s | replans | replan reasons | safety stops | retries | final check |")
        print("|---|---|---|---|---|---|---|---|")
        for r in task_runs:
            reasons = "; ".join(f"{k} x{v}" for k, v in r.get("replan_reasons", {}).items())
            print(f"| {r['_dir']} | {r['result']} | {r.get('time_s')} | {r.get('replans')} | {reasons} | "
                  f"{r.get('safety_stops')} | {sum(r.get('retries', {}).values())} | {r.get('check', {})} |")
        ok = sum(r["result"] == "SUCCESS" for r in task_runs)
        times = [r["time_s"] for r in task_runs if r["result"] == "SUCCESS"]
        print(f"\n**{ok} of {len(task_runs)} runs SUCCESS**" + (f", median time {st.median(times):.1f} s" if times else ""))
        fails = {}
        for r in task_runs:
            if r["result"] != "SUCCESS":
                key = (r.get("reason") or r["result"]).split(" {")[0].split(" (")[0]
                fails[key] = fails.get(key, 0) + 1
        if fails:
            print("\n| failure cause | count |\n|---|---|")
            for k, v in sorted(fails.items(), key=lambda kv: -kv[1]):
                print(f"| {k} | {v} |")
    print("\n## Marker detection rate per run\n")
    names = sorted({n for r in runs for n in r.get("detection_rate", {})})
    print("| run | frames | " + " | ".join(names) + " |")
    print("|---|---|" + "---|" * len(names))
    for r in runs:
        dr = r.get("detection_rate", {})
        print(f"| {r['_dir']} | {r.get('frames')} | " + " | ".join(f"{100 * dr.get(n, 0):.0f}%" for n in names) + " |")
    print("\n## Position jitter (std dev while seen, only meaningful for markers that stand still)\n")
    print("| run | id | samples | mean x | mean y | std x mm | std y mm |")
    print("|---|---|---|---|---|---|---|")
    tape = {}
    if a.tape:
        with open(a.tape) as fh:
            for r in csv.DictReader(fh):
                tape[int(r["id"])] = (float(r["x_mm"]), float(r["y_mm"]))
    errs = []
    for d in dirs:
        for mid, pts in sorted(poses(d).items()):
            if len(pts) < 5:
                continue
            xs, ys = [p[0] for p in pts], [p[1] for p in pts]
            mx, my = st.mean(xs), st.mean(ys)
            print(f"| {os.path.basename(d)} | {mid} | {len(pts)} | {mx:.1f} | {my:.1f} | {st.pstdev(xs):.1f} | {st.pstdev(ys):.1f} |")
            if mid in tape:
                errs.append((os.path.basename(d), mid, math.dist((mx, my), tape[mid])))
    if errs:
        print("\n## Position error vs tape measure (E1)\n\n| run | id | error mm |\n|---|---|---|")
        for d, mid, e in errs:
            print(f"| {d} | {mid} | {e:.1f} |")


if __name__ == "__main__":
    main()
