#!/usr/bin/env python3
"""Tables of the solved tasks and the time scores per domain, from one or more csv files of experiments/run.py.

  python3 experiments/tables.py                              the published results
  python3 experiments/tables.py results/my_results.csv       own results

Every domain counts with all of its tasks in benchmarks/. Tasks without a run count as not solved.
"""
import csv
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
ORDER = ["blind", "rmax", "da", "pdb", "lm-cut", "cegar-offline", "cegar-spt", "oc-spt", "oc-np", "oc-lmcut",
         "max-1-2", "reg-1-2", "reg-1-3", "reg-1-4"]


def get_time_score(row):
    """1 if solved within 1 s, falling with the logarithm of the time to 0 at the time limit."""
    seconds = float(row["seconds"])
    return 1 if seconds <= 1 else max(0, 1 - math.log(seconds) / math.log(float(row["time_limit"])))


def print_table(title, rows, heuristics, sizes, value, digits):
    def show(name, size, values, digits):
        print(f"{name:20}{size:>6}" + "".join(f"{v:>14.{digits}f}" for v in values))
    print(f"\n{title}\n{'domain':20}{'tasks':>6}" + "".join(f"{h:>14}" for h in heuristics))
    table = {d: [sum(value(r) for r in rows if r["heuristic"] == h and r["domain"] == d and r["status"] == "solved")
                 for h in heuristics] for d in sizes}
    for domain, values in table.items():
        show(domain, sizes[domain], values, digits)
    columns = range(len(heuristics))
    show("sum", sum(sizes.values()), [sum(v[i] for v in table.values()) for i in columns], digits)
    show("mean in %", "", [100 * sum(table[d][i] / sizes[d] for d in sizes) / len(sizes) for i in columns], 1)


def main():
    if any(arg.startswith("-") for arg in sys.argv[1:]):
        sys.exit(__doc__)
    rows = []
    for name in sys.argv[1:] or [ROOT / "results" / "results.csv"]:
        with open(name, newline="") as f:
            rows += list(csv.DictReader(f))
    limits = {(r["time_limit"], r["memory_gb"]) for r in rows}
    if len(limits) > 1:
        sys.exit(f"Runs with different limits cannot be compared: {sorted(limits)}")
    heuristics = sorted({r["heuristic"] for r in rows}, key=lambda h: (ORDER.index(h) if h in ORDER else len(ORDER), h))
    sizes = {d: len(list((ROOT / "benchmarks" / d).glob("*.pddl"))) - 1 for d in sorted({r["domain"] for r in rows})}
    print_table("Solved tasks", rows, heuristics, sizes, lambda r: 1, 0)
    print_table("Time scores", rows, heuristics, sizes, get_time_score, 1)

    costs = {}
    for r in rows:
        if r["status"] == "solved":
            costs.setdefault((r["domain"], r["task"]), set()).add(round(float(r["cost"]), 2))
    different = [f"{d}/{t} {sorted(c)}" for (d, t), c in sorted(costs.items()) if len(c) > 1]
    print("\nTasks with different plan costs: " + (", ".join(different) or "none"))


if __name__ == "__main__":
    main()
