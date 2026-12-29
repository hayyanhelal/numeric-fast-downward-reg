#!/usr/bin/env python3
"""Runs heuristics on the benchmarks, each run with a time and a memory limit, and writes one line per run to a csv file.
Runs that the csv file already contains are skipped, so the script can be stopped and started again.

Examples:
  python3 experiments/run.py --heuristics reg-1-2 --domains counters delivery --time 60 --memory 4 --output results/test.csv
  python3 experiments/run.py --heuristics reg-1-2 max-1-2 --jobs 4 --output results/my_results.csv
  python3 experiments/run.py --heuristics lm-cut pdb da --count-downward ../count-downward --output results/my_results.csv

On a cluster: part number I of N with --part I/N, and one output file for each part.
"""
import argparse
import csv
import os
import re
import resource
import subprocess
import sys
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from driver.aliases import REGULAR_ALIASES  # noqa: E402

FIELDS = ["heuristic", "domain", "task", "time_limit", "memory_gb", "status", "cost", "seconds", "expanded", "initial_value"]
MORE_DOMAINS = ["ext-plant-watering", "pathwaysmetric"]    # only in the IPC 2023 table


def get_count_downward_searches(time_limit):
    """The settings that solved the most tasks in the papers, with orbit space search."""
    heuristics = {
        # Fritzsche, Gnad, Gruntov, Shleyfman, SoCS 2026
        "da": "canonical_heuristic([domain_abstractions(multiple_domain_abstractions_cegar(blacklist_trigger_percentage=0.6, "
              f"total_max_time={time_limit * 700 / 1800:g}, flaw_treatment=max_refined_single_atom, "
              "numeric_split_strategy=STANDARD, use_progress_weighted_flaw_selection=false, "
              "use_threshold_aware_numeric_splits=false, exec_entire_plan=execute_entire_plan, init_split_candidates=goals, "
              "init_split_method=identity, max_abstraction_size=1000000, max_collection_size=10000000), combine_labels=true)])",
        # Fritzsche et al., AAAI 2026
        "pdb": f"numeric_ipdb(cache_estimates=false, max_time={time_limit / 2:g}, keep_parent_pointers=false, "
               "extend_abstract_state_space=false, collection_max_size=1000000, max_pdb_size=100000, "
               "max_number_pdb_states=10000, exploration_heuristic=LMCUT, frontier_heuristic=LMCUT, failed_lookup_heuristic=LMCUT)",
        # Kuroiwa et al., JAIR 2022
        "lm-cut": "lmcutnumeric()"}
    return {name: f"orbit_astar({heuristic}, symmetry=symmetry_state_pruning)" for name, heuristic in heuristics.items()}


def natural_key(path):
    return [int(part) if part.isdigit() else part for part in re.split(r"(\d+)", path.name)]


def call(command, folder, time_limit, memory_gb, stdin=None):
    """Returns the output, the exit code (None: time limit) and the seconds."""
    def set_limit():
        limit = int(memory_gb * 1024 ** 3)
        resource.setrlimit(resource.RLIMIT_AS, (limit, limit))
    start = time.time()
    process = subprocess.Popen(
        [str(part) for part in command], cwd=folder, stdin=stdin, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
        errors="replace", preexec_fn=set_limit, env=dict(os.environ, PLANNER_TIME_LIMIT=f"{time_limit:g}"))
    try:
        output, _ = process.communicate(timeout=time_limit)
        code = process.returncode
    except subprocess.TimeoutExpired:
        process.kill()
        output, _ = process.communicate()
        code = None
    return output, code, time.time() - start


class Planner:
    def __init__(self, translate, binaries, work):
        self.translate, self.binaries, self.work = translate, binaries, work
        self.locks = {}
        self.lock = threading.Lock()
        if not (binaries / "downward").exists():
            sys.exit(f"{binaries / 'downward'} not found. Please build the planner first, see README.md.")

    def get_input(self, domain, task):
        """Translates a task once. Returns None if this fails with 30 minutes and 8 GB."""
        folder = self.work / domain / task.stem
        with self.lock:
            lock = self.locks.setdefault(folder, threading.Lock())
        with lock:
            if (folder / "output").exists():
                return folder / "output"
            if (folder / "failed").exists():
                return None
            folder.mkdir(parents=True, exist_ok=True)
            _, code, _ = call([sys.executable, self.translate, task.parent / "domain.pddl", task], folder, 1800, 8)
            if code == 0:
                with open(folder / "output.sas") as stdin:
                    _, code, _ = call([self.binaries / "preprocess"], folder, 1800, 8, stdin)
            (folder / "output.sas").unlink(missing_ok=True)
            if code == 0:
                return folder / "output"
            (folder / "output").unlink(missing_ok=True)
            (folder / "failed").touch()
            return None


def run(planner, heuristic, search, domain, task, args):
    row = {"heuristic": heuristic, "domain": domain, "task": task.stem, "time_limit": f"{args.time:g}", "memory_gb": f"{args.memory:g}"}
    task_input = planner.get_input(domain, task)
    if task_input is None:
        return dict(row, status="not translated")
    folder = task_input.parent / heuristic
    folder.mkdir(exist_ok=True)
    with open(task_input) as stdin:
        output, code, seconds = call([planner.binaries / "downward", "--search", search], folder, args.time, args.memory, stdin)
    (folder / "log.txt").write_text(output)

    def find(pattern):
        found = re.findall(pattern, output, re.M)
        return found[-1] if found else ""
    cost = find(r"^Plan cost: (\S+)")
    status = "solved" if cost else "time" if code is None else "memory" if code in (6, -6, -9) else f"exit code {code}"
    return dict(row, status=status, cost=cost, seconds=f"{seconds:.2f}", expanded=find(r"Expanded (\d+) state"),
                initial_value=find(r"Initial heuristic value for [^\n]*: (-?[\d.]+|infinity)"))


def main():
    count_downward_searches = get_count_downward_searches(1800)
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--heuristics", nargs="+", default=["reg-1-2"], choices=[*REGULAR_ALIASES, *count_downward_searches])
    parser.add_argument("--domains", nargs="+", help="names of folders in benchmarks/ (default: the 23 domains of the main tables)")
    parser.add_argument("--time", type=float, default=1800, help="seconds per run (default: 1800)")
    parser.add_argument("--memory", type=float, default=8, help="GB per run (default: 8)")
    parser.add_argument("--jobs", type=int, default=1, help="runs at the same time; each needs its own core and memory (default: 1)")
    parser.add_argument("--output", type=Path, default=ROOT / "results" / "my_results.csv")
    parser.add_argument("--part", default="1/1", help="I/N: only every N-th run, starting with number I")
    parser.add_argument("--count-downward", type=Path, help="folder of the patched planner Count Downward, for da, pdb and lm-cut")
    args = parser.parse_args()

    benchmarks = ROOT / "benchmarks"
    domains = args.domains or sorted(d.name for d in benchmarks.iterdir() if d.is_dir() and d.name not in MORE_DOMAINS)
    tasks = []
    for domain in domains:
        files = sorted((f for f in (benchmarks / domain).glob("*.pddl") if f.name != "domain.pddl"), key=natural_key)
        if not files:
            sys.exit(f"No tasks found in {benchmarks / domain}")
        tasks += [(domain, f) for f in files]

    ours = theirs = None
    if any(h in REGULAR_ALIASES for h in args.heuristics):
        binaries = ROOT / "builds" / "release64" / "bin"
        ours = Planner(binaries / "translate" / "translate.py", binaries, ROOT / "work" / "regular")
    if any(h in count_downward_searches for h in args.heuristics):
        if not args.count_downward:
            sys.exit("da, pdb and lm-cut need --count-downward, see README.md.")
        folder = args.count_downward.resolve()
        theirs = Planner(folder / "src" / "translate" / "translate.py", folder / "builds" / "bin", ROOT / "work" / "count-downward")

    done = set()
    if args.output.exists():
        with open(args.output, newline="") as f:
            done = {(r["heuristic"], r["domain"], r["task"], float(r["time_limit"]), float(r["memory_gb"])) for r in csv.DictReader(f)}
    runs = [(h, d, t) for d, t in tasks for h in args.heuristics]
    part, num_parts = map(int, args.part.split("/"))
    runs = [r for r in runs[part - 1::num_parts] if (r[0], r[1], r[2].stem, args.time, args.memory) not in done]
    print(f"{len(runs)} runs, {args.time:g} s and {args.memory:g} GB each, {args.jobs} at the same time", flush=True)

    lock = threading.Lock()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    is_new = not args.output.exists()
    num_done = 0
    with open(args.output, "a", newline="") as f:
        writer = csv.DictWriter(f, FIELDS)
        if is_new:
            writer.writeheader()

        def execute(entry):
            nonlocal num_done
            heuristic, domain, task = entry
            if heuristic in REGULAR_ALIASES:
                planner, search = ours, REGULAR_ALIASES[heuristic][1]
            else:
                planner, search = theirs, get_count_downward_searches(args.time)[heuristic]
            row = run(planner, heuristic, search, domain, task, args)
            with lock:
                writer.writerow(row)
                f.flush()
                num_done += 1
                print(f"{num_done}/{len(runs)} {heuristic} {domain}/{task.stem}: {row['status']}"
                      + (f", cost {row['cost']}, {row['seconds']} s" if row["status"] == "solved" else ""), flush=True)

        with ThreadPoolExecutor(args.jobs) as executor:
            for _ in executor.map(execute, runs):
                pass


if __name__ == "__main__":
    main()
