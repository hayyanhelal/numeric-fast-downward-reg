# Regular heuristics for optimal numeric planning

An abstraction knows the *order* of actions, operator counting knows *how often* they are needed. The regular heuristic
**REG[1,2]** combines both in one linear program (LP). It solves this LP for few states only and reuses each solution as a cheap
function for all others. How much time it spends on LPs and on finer abstractions follows the *space-time tradeoff*: time is
sold for memory, so that both run out together.

- How the heuristics work, and all results: [doc/regular_heuristics.pdf](doc/regular_heuristics.pdf)
- The code: [src/search/regular](src/search/regular)

The planner is an extension of [Numeric Fast Downward](https://github.com/Kurorororo/numeric-fast-downward) by Ryo Kuroiwa and
others. Its description is in [README_numeric_fast_downward.md](README_numeric_fast_downward.md).

## Build

Linux, with g++, CMake, Python 3 and the free LP solver CLP. On Debian or Ubuntu:

```bash
sudo apt install g++ cmake make python3 zlib1g-dev coinor-libclp-dev coinor-libosi-dev coinor-libcoinutils-dev
./build.py -j4
```

## Run

```bash
./fast-downward.py --alias reg-1-2 --search-time-limit 30m --search-memory-limit 8g \
    benchmarks/counters/domain.pddl benchmarks/counters/pfile1.pddl
```

The plan is written to `sas_plan`, its cost is printed as `Plan cost`. **Always set both limits:** the space-time tradeoff needs
them. Without a time limit, 30 minutes are assumed; without a memory limit, LPs and refinements only get 10 % of the time.

| Alias | Name in the document | What it is |
|---|---|---|
| `reg-1-2` | **REG[1,2]** | regular LP with dual functions, **the main heuristic** |
| `max-1-2` | MAX[1,2] | maximum of its two parts |
| `cegar-spt` | (1) | abstraction that is refined during the search |
| `oc-spt` | (2) | dual functions of operator counting |
| `oc-np` | (3) | operator counting, one LP per state |
| `oc-lmcut` | (4) | the same with the landmarks of LM-cut |
| `reg-1-3`, `reg-1-4` | REG[1,3], REG[1,4] | regular LP, one per state |
| `cegar-offline` | CEGAR (offline) | abstraction built before the search, for at most 15 minutes |
| `rmax`, `blind` | rmax, blind | |

All of them use A\* with symmetry pruning. The full search options are in [driver/aliases.py](driver/aliases.py), and all options of
the heuristic in [regular_heuristic.cc](src/search/regular/regular_heuristic.cc). For example, REG[1,2] without symmetry pruning:

```bash
./fast-downward.py --search-time-limit 30m --search-memory-limit 8g domain.pddl problem.pddl \
    --search "astar(regular(variant=REG_1_2), lazy=true)"
```

**Supported tasks:** simple numeric planning, i.e. linear conditions and effects that add or assign constants. Conditional effects and
disjunctive goals are not supported.

## Test the installation

```bash
python3 experiments/test.py
```

It runs REG[1,2] on one easy task from each of 20 domains and compares the plan costs with our results. This takes a few minutes.

## Repeat the experiments

`benchmarks/` contains the 23 domains with 20 tasks each, and two more domains that only the IPC 2023 table uses
(`ext-plant-watering`, `pathwaysmetric`). Most of them come from the International Planning Competitions 2023 and 2026 and from earlier papers
on numeric planning; `production` is our own. They are included because the results depend on the exact choice of the tasks, and `rover` and
`zenotravel` have another cost function than in the IPC 2023.

The full experiment has 30 minutes and 8 GB per run, which is the default. `--jobs 4` does four runs at the same time; each needs its own
core and its own 8 GB. One heuristic needs up to 230 hours on one core. A stopped experiment continues with the same command.

```bash
python3 experiments/run.py --heuristics reg-1-2 max-1-2 cegar-spt oc-spt --jobs 4
python3 experiments/tables.py results/my_results.csv
```

On a cluster, split the runs into N parts and use one output file for each part, e.g. `--part 7/100 --output results/part7.csv`. The tables
accept several files: `python3 experiments/tables.py results/part*.csv`. Let one part translate the tasks first, or give each part its own
copy of this folder, because the parts share the folder `work/`.

**Domain abstractions, pattern databases and LM-cut** (`da`, `pdb`, `lm-cut`) run in the planner Count Downward, with a small patch:

```bash
git clone https://github.com/dgnad/numeric-fast-downward.git ../count-downward
cd ../count-downward
git checkout fac7ce064ef2e451cf62b7428c6e903eb61cecdd
git apply ../numeric-fast-downward-reg/experiments/count_downward.patch
make -C src/search/bliss-0.73
mkdir -p builds && cd builds
cmake -DCMAKE_BUILD_TYPE=Release -DALLOW_64_BIT=True ../src
make -j4 downward preprocess
cd ../../numeric-fast-downward-reg
python3 experiments/run.py --heuristics lm-cut pdb da --count-downward ../count-downward
```

The patch corrects symmetry pruning (rounding of large numbers, cost of the plan, dead ends of pattern databases), avoids a list of all pairs
of actions that does not fit into the memory in large tasks, and makes the planner compile without CPLEX.

**Times differ between computers.** The space-time tradeoff depends on the time, so the number of expanded states can differ
from run to run, and tasks close to a limit can be solved or not. The costs of the plans must always be the same;
`tables.py` checks this.

## Results

- `results/results.csv`: all 14 heuristics, 30 minutes and 8 GB per run, on the cluster CLAIX of RWTH Aachen University. Show the tables with
  `python3 experiments/tables.py`.
- `results/results_without_symmetry_pruning.csv`: REG[1,2] without symmetry pruning, with an earlier version that built LPs for fewer of
  the very large tasks.

Tasks that cannot be translated within the limits (5 of farmland) and one task of markettrader that is identical to another one have no
line there. They count as not solved.

## Changes to Numeric Fast Downward

- `src/search/regular`: the regular heuristic, its parts and their maximum
- `src/search/cegar`, `src/search/numeric_pdbs`: numeric Cartesian abstractions, based on the code of Schindler, Speck and Helmert (ICAPS 2026),
  extended by refinement for a given state during the search
- A\*: evaluating states again when they are taken from the open list (`lazy`), and symmetry pruning that keeps the state reached first
- Operator counting: state equation for numeric goals behind derived facts, no constraints for variables with non-additive effects
- Corrections: action costs with decimals and of 0, order of numeric axioms, rounding in the symmetry detection, plans found with symmetries

## License

GNU General Public License, version 3 or later, like Fast Downward and Numeric Fast Downward; see [LICENSE](LICENSE) and
[README_numeric_fast_downward.md](README_numeric_fast_downward.md).
