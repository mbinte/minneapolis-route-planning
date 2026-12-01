# Turn-Aware Route Planning with A* on the Minneapolis Street Network

**2026 Artificial Intelligence I (CSci 5511)**  
University of Minnesota · Fall 2026 · Instructor Maria Gini  
Final project by Maeesha Binte Hashem

This project is an experiment comparing uniform-cost search (UCS) and A* on an instructor-supplied Minneapolis street graph. The interactive map compares the shortest-distance route with a route that minimizes simulated travel time.

## Setup

Use Python 3.10 or newer. For the demo and map experiments, place your course copy of `map.csv` beside this README. The tests use small graphs and can run without the CSV.

```text
minneapolis-route-planning/
├── map.csv                  # Supply your own course copy
├── requirements.txt
└── route_planning/
    ├── route_planning.py    # Search, traffic model, and experiments
    ├── reference_search.py  # Independent NetworkX line-graph Dijkstra
    ├── demo.py              # Local HTTP server
    ├── demo.html            # Interactive map
    └── test_route_planning.py
```

The CSV has no header. Each row is `direction,x_start,y_start,x_end,y_end`. Direction 1 permits travel from start to end, and direction 2 permits both directions. Exact endpoint matches determine connectivity. The assignment's map PDF is an optional visual reference. Both course files are excluded from the GitHub bundle because redistribution permission has not been established.

## Run the demo

```bash
python3 route_planning/demo.py
```

Open [localhost:8000](http://127.0.0.1:8000). Click two intersections on either map or use the dropdowns. The maps share endpoints, display distance, estimated time, and left turns, and mark simulated congestion. Both routes are scored under the same traffic conditions. **Load example** restores query 10 at traffic seed 5512 with a 15-second maneuver delay. The server binds to loopback and needs no external package.

## Test and reproduce

```bash
python3 -m pip install -r requirements.txt
python3 -m unittest discover -s route_planning -v
python3 route_planning/route_planning.py --robustness --landmark-queries 300 --no-plot
```

Tests run without the course map. NetworkX is required for the tests and experiment runner. Matplotlib is required for charts. Omit `--no-plot` to render charts. The default experiment uses 30 reachable ordered pairs (seed 5511) and 20 congestion patterns (seeds 5512–5531). The landmark option adds 300 different pairs using seed 5513 and the fixed scenario D traffic pattern. It uses the local engine. Use `--help` for options, including `--output` and `--traffic-patterns`.

| Output in `route_planning/results/` | Contents |
|---|---|
| `runs.csv`, `summary.csv`, `paired_routes.csv` | UCS and geometric A* across four scenarios, algorithm metrics, and comparisons against the shortest-distance route |
| `sensitivity.csv`, `experiment.png` | Turn-delay sweep and optional figure |
| `congestion_patterns_*.csv` | Per-trip runs, per-seed summaries, and affected street segments |
| `robustness_runs.csv`, `robustness_summary.csv` | Congestion severity and assumed map scale sensitivity, with `--robustness` |
| `robustness.png` | Severity and scale plots, with `--robustness` and plotting enabled |
| `landmark_runs.csv`, `landmark_preprocessing.csv` | Disjoint benchmark results and landmark preprocessing metrics, with `--landmark-queries 300` |
| `oracle_checks.csv`, `landmark_oracle_checks.csv` | Independent NetworkX optima for the main and disjoint benchmarks |
| `weighted_runs.csv`, `weighted.png` | Weighted A* costs, expansions, and the tradeoff figure for the disjoint benchmark |

## Model and findings

Search states retain the current and incoming intersections. Increasing CSV y points upward in the course map. A left turn has a signed heading change from 15° inclusive to 165° exclusive. A reversal has an absolute heading change of at least 165°. Both pay the same maneuver delay. The distance-based A* heuristic divides straight-line distance by the 40 km/h base speed. Congestion multipliers are at least one, and turn costs are nonnegative. Distances and times are illustrative because the map scale and speeds are assumed.

In the revised study, geometric A* matched UCS on optimal cost and reduced mean expansions by 58–77%. At 1.25×, 1.5×, and 2× travel-time multipliers, congestion information improved 150, 222, and 318 of 600 trip-pattern combinations relative to a planner that already accounted for maneuver delays. Under no congestion, the scale check varies the ratio of maneuver delay to segment time. Half scale at 15 seconds is equivalent to nominal scale at 30 seconds, with costs halved.

The ALT benchmark combines straight-line distance with triangle-inequality bounds from four directed landmarks. Both informed searches matched UCS across the 300 disjoint trips. ALT averaged 291 expanded states per trip, compared with 378 for geometric A* and 954 for UCS. NetworkX independently verified the exact solvers on 420 trip and scenario cases. Weighted A* at weights 1.5, 2, and 3 traded fewer mean expansions for mean excess cost of 1.15%, 5.15%, and 9.40%, respectively. All 900 weighted runs met their respective weight-based cost bounds. The experiment CSVs record reversals under the revised policy. The historical free-reversal audit accompanies the separate final report.

## Software and data credits

The recorded results use this repository's Python implementation and the CSCI 5511 Minneapolis street-segment dataset. NetworkX supplies the independent Dijkstra implementation. The reported experiments used NetworkX 3.6.1. Matplotlib renders the optional plots. The optional `--engine aima` adapter uses [AIMA Python](https://github.com/aimacode/aima-python) through the course's `aima.search` module. It requires the course checkout and its dependencies on the Python import path. It was not used for the reported results.

Algorithm references include [Dijkstra (1959)](https://doi.org/10.1007/BF01386390), [Hart, Nilsson, and Raphael (1968)](https://doi.org/10.1109/TSSC.1968.300136), and [Geisberger and Vetter (2011)](https://doi.org/10.1007/978-3-642-20662-7_9).

## Publish this repository

Follow the [terminal publishing guide](PUBLISHING.md) to create a GitHub repository and obtain the URL for the final report.
