# Numeric Planning for Railway Traffic Management

Code, domain, problem instances and experimental results for the paper

> **A Domain-Specific Heuristic for Numeric Planning in Railway Traffic Management under Disruptions**
> Pollob Chandra Ray, Sabah Binte Noor, Fazlul Hasan Siddiqui
> Department of CSE, Dhaka University of Engineering & Technology (DUET), Gazipur
> *NSysS 2026*

Railway traffic management on mixed-gauge networks (meter, broad and dual gauge) is modeled in **PDDL+** and solved with the **ENHSP** planner. The model covers train speeds, required stops with boarding times, and two kinds of disruption: blocked tracks and immobilized trains. The main contribution is **h_rail**, a railway-specific heuristic that is admissible and consistent:

```
h_rail(s) = max over trains t of theta(t)  +  sum over trains t of a(t)
```

- **theta(t)** is a lower bound on the time train t still needs: its current activity, any repair, boarding at pending stops, and the shortest gauge-compatible route, either detouring around blocked tracks or waiting for their repair.
- **a(t)** is the number of actions t must still start.

Trains run in parallel, so time is combined with **max**. Every action must still be issued, so actions are combined with **sum**.

## Repository layout

| Path | Contents |
|---|---|
| `domain/domain.pddl` | the PDDL+ domain (instantaneous `begin-*` actions, countdown processes, completion events) |
| `instances/nominal/` | `prob1`–`prob30`, the 30 nominal instances |
| `instances/disrupted/` | `probd1`–`probd30`: the same network and trains as `probN`, plus disruptions |
| `examples/E1-running-example.pddl` | the paper's running example (Fig. 1) |
| `heuristic/` | `RailwayHeuristicCore.java` (planner-independent logic), `RailwayMakespanHeuristic.java` (ENHSP binding), `ENHSP_INTEGRATION.md` |
| `results/results.csv` | one row per run: 60 instances x 4 configurations |
| `results/plans/<config>/` | the plan found for every solved run |
| `tools/generate_bench.py` | regenerates the instances |
| `tools/validate_heuristic.py` | exhaustive admissibility and consistency checker |

## Benchmark

Each disrupted instance `probdN` is `probN` with blockages added (same seed), so the delay a disruption causes is measured directly. In the paper, the instances form five scale classes of six:

| Class | Instances | Stations | Trains |
|---|---|---|---|
| VS (very small) | 1–6 | 2–3 | 1 |
| S (small) | 7–12 | 3–4 | 2 |
| M (medium) | 13–18 | 4–5 | 2–3 |
| L (large) | 19–24 | 6–7 | 3–4 |
| VL (very large) | 25–30 | 7–9 | 5–6 |

The instances in this repository are reproduced exactly with:

```
python3 tools/generate_bench.py --out instances-generated
```

## Results

ENHSP-20, greedy best-first search, 120 s and 8 GB per run, one run per instance (ENHSP is deterministic).

| Configuration | Flags | Nominal solved | Disrupted solved | Total |
|---|---|---|---|---|
| `default` | none (ENHSP as shipped: `hadd`, AIBR on) | 13/30 | 8/30 | 21/60 |
| `hadd` | `-s gbfs -h hadd -ties smaller_g` | 13/30 | 8/30 | 21/60 |
| `hmax` | `-s gbfs -h hmax -ties smaller_g` | 13/30 | 8/30 | 21/60 |
| **`hrail`** | `-s gbfs -h hrail -ties smaller_g` | **28/30** | **23/30** | **51/60** |

The exact flags for every run are in the `flags` column of `results/results.csv`.

### `results/results.csv` columns

| Column | Meaning |
|---|---|
| `instance`, `kind`, `scale` | instance name, `nominal` / `disrupted`, paper scale class |
| `stations`, `points`, `trains`, `hops`, `blocked_tracks`, `blocked_trains` | instance size |
| `config`, `search`, `heuristic`, `tie_break`, `flags`, `config_note` | planner configuration |
| `outcome`, `solved` | `solved`, `timeout` or `error`; `1` if a plan was found |
| `grounded_actions`, `h_init` | number of grounded actions; heuristic value of the initial state |
| `expanded_nodes`, `states_evaluated`, `duplicates` | search effort |
| `search_time_ms`, `planning_time_ms`, `wall_time_s` | time |
| `makespan` | duration of the plan in minutes |
| `metric_search` | ENHSP's search metric, which equals makespan + number of actions |
| `plan_length` | number of actions in the plan |

Node and state counts are deterministic. Times depend on the machine.

## Checking admissibility and consistency

`tools/validate_heuristic.py` re-implements the domain semantics in Python and enumerates the full reachable state space of a (small) instance. It computes the true optimal cost-to-go h* with a backward Dijkstra, then checks `h(s) <= h*(s)` for every state and `h(s) <= c + h(s')` for every transition:

```
python3 tools/validate_heuristic.py examples/E1-running-example.pddl
python3 tools/validate_heuristic.py instances/disrupted/probd5.pddl
```

## Running the planner

See `heuristic/ENHSP_INTEGRATION.md` to build ENHSP-20 with h_rail, then run:

```
java -Xmx8g -jar enhsp.jar -o domain/domain.pddl -f instances/nominal/prob7.pddl \
     -s gbfs -h hrail -ties smaller_g -delta 1.0
```

## Citation

If you use this code or benchmark, please cite the NSysS 2026 paper above.
