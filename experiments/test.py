#!/usr/bin/env python3
"""Short test of the installation: REG[1,2] on one easy task from each of 20 domains. Compares the plan costs with results/results.csv.

  python3 experiments/test.py

Each run has 2 minutes and 4 GB. The domains markettrader, sailing and settlers are left out, because REG[1,2] solves none or no easy
task there.
"""
import argparse
import csv
import sys
import tempfile
import time
from pathlib import Path

import run

TASKS = ["counters/pfile6", "delivery/pfile1", "depots/pfile1", "drone/pfile3", "expedition/pfile7", "farmland/pfile1", "forestfire/prob05",
         "hydropower/pfile4", "line-exchange/3_10_50_10", "minecraft-pogo/prob_15x15_1", "minecraft-sword/prob_15x15_5", "mprime/pfile4",
         "onlycraft/P01_opt", "petri-net/prob07-2", "plant-watering/prob_10_2_1", "production/pfile1", "rover/pfile1", "satellite/pfile1",
         "sugar/pfile6", "zenotravel/pfile4"]
HEURISTIC = "reg-1-2"


def main():
    if len(sys.argv) > 1:
        sys.exit(__doc__)
    with open(run.ROOT / "results" / "results.csv", newline="") as f:
        costs = {f"{r['domain']}/{r['task']}": float(r["cost"]) for r in csv.DictReader(f)
                 if r["heuristic"] == HEURISTIC and r["status"] == "solved"}
    binaries = run.ROOT / "builds" / "release64" / "bin"
    args = argparse.Namespace(time=120, memory=4)
    num_ok = 0
    start = time.time()
    with tempfile.TemporaryDirectory() as folder:
        planner = run.Planner(binaries / "translate" / "translate.py", binaries, Path(folder))
        for number, name in enumerate(TASKS, 1):
            domain, task = name.split("/")
            row = run.run(planner, HEURISTIC, run.REGULAR_ALIASES[HEURISTIC][1], domain,
                          run.ROOT / "benchmarks" / domain / f"{task}.pddl", args)
            if row["status"] != "solved":
                result = f"FAILED: not solved ({row['status']})"
            elif abs(float(row["cost"]) - costs[name]) > 0.01:
                result = f"FAILED: cost {row['cost']} instead of {costs[name]:g}"
            else:
                result = f"ok, cost {costs[name]:g}, {row['seconds']} s"
                num_ok += 1
            print(f"{number:2}/{len(TASKS)} {name:32} {result}", flush=True)
    print(f"\n{num_ok} of {len(TASKS)} tasks ok, {time.time() - start:.0f} s")
    sys.exit(num_ok != len(TASKS))


if __name__ == "__main__":
    main()
