# Lunar Rover SafeRoute

## Project Overview

Lunar Rover SafeRoute is a Python simulation project for risk-aware path planning on two-dimensional grid maps. It implements Breadth-First Search (BFS), Dijkstra's algorithm, and A*, then evaluates their path quality and search efficiency under a risk-weighted movement cost.

The repository combines the path-planning implementations with a reproducible multi-map benchmark, fixed-map risk-weight sensitivity experiments, descriptive and paired statistical analysis, and figures. All maps and risk values are synthetic. The project is a simulation study and does not represent navigation validated on actual lunar terrain.

## Research Objectives

The study addresses four questions:

1. How do BFS, Dijkstra, and A* compare in path length, cumulative risk, and total cost under a common risk-weighted objective?
2. How do expanded-node counts and measured planning runtime differ between Dijkstra and A*?
3. Are the path-quality results consistent across map sizes, obstacle probabilities, and risk weights?
4. How do the algorithms respond when the risk weight changes?

## Algorithms and Risk-Aware Cost Model

- **BFS** finds a minimum-step path in a four-connected grid. BFS does not use terrain risk during search and does not guarantee selection of the lowest-risk route among equal-length paths. Returned paths are evaluated afterward with the risk-weighted cost model.
- **Dijkstra's algorithm** uses a priority queue to expand nodes in increasing accumulated cost. Stale queue entries are skipped before expansion, and the goal is returned when its valid entry is removed.
- **A*** uses the priority function $f(n) = g(n) + h(n)$, where $g(n)$ is the accumulated path cost and $h(n)$ is Manhattan distance to the goal. It uses the same risk-weighted edge cost as Dijkstra and stores queue entries as `(f, g, position)`.

For a path $P$, the objective is:

$$
C(P) = L(P) + \lambda R(P),
$$

where $L(P)$ is path length in movement steps, $R(P)$ is the cumulative synthetic risk of entered cells, and $\lambda$ is the risk weight. The starting cell's risk is excluded. Moving into a traversable neighbor $v$ costs:

$$
c(u,v) = 1 + \lambda r(v).
$$

Because four-connected movement has a base cost of 1 and synthetic risk is non-negative, every edge cost is at least 1. Manhattan distance is therefore admissible and consistent for all tested non-negative risk weights. The heuristic does not include terrain risk, so its relative guidance can weaken as risk weight increases without losing admissibility or consistency.

## Experimental Design

### Multi-Map Benchmark

| Parameter | Setting |
|---|---|
| Grid sizes | 20×20 and 40×40 |
| Obstacle probabilities | 0.15 and 0.30 |
| Maps per size-probability condition | 10 |
| Obstacle seeds | 100–109 for each condition |
| Risk seeds | Obstacle seed + 1000 |
| Start and goal | `(0, 0)` and `(rows - 1, cols - 1)` |
| Risk weights | 0, 1, 5, 10 |
| Algorithms | BFS, Dijkstra, A* |
| Map configurations | 40 |
| Experiment records | 480 |

The obstacle and risk grids are generated deterministically from the recorded seeds. Traversable cells receive synthetic risk values in $[0, 1)$. The benchmark evaluates each map with four risk weights and three algorithms, producing 12 records per map. These 480 records are repeated measurements on 40 map configurations, not 480 independent maps.

The statistical analysis treats the 40 map configurations as map-level experimental units. Statistical independence across experimental conditions is not assumed because the conditions reuse the same seed sets.

For each map, algorithm, and risk-weight combination, the planner runs once as an untimed warm-up and then 10 timed calls. The reported `runtime_ms` is the median of those 10 calls, in milliseconds. Each timing interval includes only the planner invocation. Unreachable records remain in reachability statistics, while path length, cumulative risk, and total cost are stored as missing values. Their expanded-node counts and runtimes remain available in the raw CSV.

### Risk-Weight Sensitivity

A separate fixed-map experiment uses a 20×20 synthetic map with obstacle seed 42 and risk seed 43. It evaluates risk weights `0, 0.5, 1, 2, 3, 5, 10, 20, 50` for all three algorithms, producing 27 records. The fixed-map results are stored separately from the multi-map benchmark.

## Key Experimental Results

### Map Reachability

Reachability depends only on obstacle connectivity for a fixed map. It is consistent across algorithms and risk weights.

| Map Configuration | Reachable Maps | Success Rate |
|---|---:|---:|
| 20×20, p = 0.15 | 10/10 | 100% |
| 40×40, p = 0.15 | 10/10 | 100% |
| 20×20, p = 0.30 | 5/10 | 50% |
| 40×40, p = 0.30 | 7/10 | 70% |
| Overall | 32/40 | 80% |

The benchmark contains 32 reachable and 8 unreachable maps, corresponding to 384 reachable records and 96 unreachable records. Because each condition contains only 10 maps, these counts are descriptive results for the sampled configurations and are not generalized effect estimates.

### Path Quality at Risk Weight 5

At risk weight 5, 32 reachable maps support map-level paired comparisons. The table reports the mean of per-map relative changes, not the ratio of pooled means. Improvement is defined as:

$$
\text{Improvement} = \frac{\text{Baseline} - \text{Challenger}}{\text{Baseline}} \times 100\%.
$$

Positive values mean the challenger has the lower metric. Negative values mean the metric increased.

| Metric | Comparison | Win/Tie/Loss | Mean Paired Improvement |
|---|---|---:|---:|
| Cumulative Risk | Dijkstra vs BFS | 32/0/0 | +25.76% |
| Cumulative Risk | A* vs BFS | 32/0/0 | +25.76% |
| Total Cost | Dijkstra vs BFS | 32/0/0 | +18.22% |
| Total Cost | A* vs BFS | 32/0/0 | +18.22% |
| Path Length | Dijkstra vs BFS | 0/27/5 | -0.64% |
| Path Length | A* vs BFS | 0/27/5 | -0.64% |

At this weight, Dijkstra and A* reduce cumulative risk by 25.76% and total cost by 18.22% on average relative to BFS. Path length increases by 0.64% on average, which reflects the safety-efficiency trade-off of the risk-weighted objective.

Dijkstra and A* produce identical path length, cumulative risk, and total cost on all 32 reachable maps at risk weight 5. Across all four risk weights, their total cost agrees in all 128 reachable map-weight pairs with zero absolute difference. This matches the optimality expected from A* with an admissible and consistent heuristic.

### Search Efficiency at Risk Weight 5

| Metric | Comparison | Win/Tie/Loss | Mean Paired Improvement |
|---|---|---:|---:|
| Expanded Nodes | A* vs Dijkstra | 24/8/0 | +1.61% |
| Runtime | A* vs Dijkstra | 5/0/27 | -8.59% |

A* expands fewer nodes than Dijkstra in 24 of 32 reachable maps, ties in 8, and expands more in none. Its mean paired reduction in expanded nodes is 1.61%.

Measured runtime shows the opposite trend. A* is faster in only 5 maps and slower in 27. The mean paired improvement of -8.59% corresponds to an average relative increase of 8.59% under the paired-ratio definition. Both algorithms use priority queues, while A* performs additional heuristic evaluations and stores three-field heap entries. The small expansion saving, Python overhead, heap comparison work, map scale, and measurement noise are plausible contributors to the runtime difference. The experiment does not isolate their individual causal effects.

### Fixed-Map Risk-Weight Sensitivity

On the fixed 20×20 map, all three algorithms produce 38-step paths across the nine tested risk weights. At weight 0, Dijkstra and A* have cumulative risk approximately equal to the BFS value of 19.4741. From weight 0.5 upward, Dijkstra and A* select a lower-risk route with cumulative risk approximately 14.3463. At every tested weight, Dijkstra and A* achieve the same optimal total cost, which is no greater than the BFS path evaluated under that same weight.

The single-map risk-weight results are available in `results/risk_weight_sensitivity.csv` and the corresponding sensitivity figures.

## Visualizations

### Path Comparison

![BFS, Dijkstra, and A* path comparison](results/bfs_dijkstra_astar_comparison.png)

The risk-aware algorithms select lower-risk routes than BFS on the fixed-map case study.

### Cross-Map Paired Comparison

![Cross-map paired comparison at risk weight 5](results/multi_map_analysis/multi_map_paired_comparison.png)

The figure shows per-map relative improvements and stratified Win/Tie/Loss counts at risk weight 5.

### Fixed-Map Risk-Weight Sensitivity

![Risk-weight sensitivity curves](results/risk_weight_sensitivity.png)

The curves show path length, cumulative risk, total cost, expanded nodes, and median runtime across nine risk weights.

### Additional Result Files

- Multi-map figures:
  - [success rate](results/multi_map_analysis/multi_map_success_rate.png)
  - [path quality](results/multi_map_analysis/multi_map_path_quality.png)
  - [total cost](results/multi_map_analysis/multi_map_total_cost.png)
  - [search efficiency](results/multi_map_analysis/multi_map_search_efficiency.png)
  - [paired comparison](results/multi_map_analysis/multi_map_paired_comparison.png)
- Single-map and sensitivity figures:
  - [BFS and Dijkstra path comparison](results/bfs_dijkstra_comparison.png)
  - [BFS and Dijkstra metrics](results/bfs_dijkstra_metrics.png)
  - [BFS, Dijkstra, and A* metrics](results/bfs_dijkstra_astar_metrics.png)
  - [BFS, Dijkstra, and A* search regions](results/bfs_dijkstra_astar_search.png)
  - [small-map risk-weight sensitivity](results/small_map_weight_sensitivity.png)
  - [20×20 risk map](results/risk_map_20x20.png)
  - [example risk map](results/risk_map_01.png)
  - [example safe route](results/safe_route_1.png)
- Data tables:
  - [multi-map benchmark raw CSV](results/multi_map_benchmark_raw.csv)
  - [success-rate summary](results/multi_map_analysis/multi_map_success_summary.csv)
  - [descriptive metric summary](results/multi_map_analysis/multi_map_metric_summary.csv)
  - [paired details](results/multi_map_analysis/multi_map_paired_details.csv)
  - [paired summary](results/multi_map_analysis/multi_map_paired_summary.csv)
  - [fixed-map risk-weight sensitivity CSV](results/risk_weight_sensitivity.csv)

## Repository Structure

```text
.
├── README.md
├── requirements.txt
├── .gitignore
├── docs/
│   └── P1.08_final_scientific_analysis.md
├── results/
│   ├── multi_map_benchmark_raw.csv
│   ├── risk_weight_sensitivity.csv
│   ├── *.png
│   └── multi_map_analysis/
│       ├── multi_map_success_summary.csv
│       ├── multi_map_metric_summary.csv
│       ├── multi_map_paired_details.csv
│       ├── multi_map_paired_summary.csv
│       └── *.png
├── saferoute_01.py
├── saferoute_02.py
├── saferoute_03.py
├── saferoute_04.py
├── saferoute_04c.py
├── saferoute_04d.py
├── saferoute_05a.py
├── saferoute_05b.py
├── saferoute_05c.py
├── saferoute_05c2.py
├── saferoute_05c3.py
├── saferoute_05c4.py
├── saferoute_05d.py
├── saferoute_06a.py
├── saferoute_06b.py
├── saferoute_06c.py
├── saferoute_06d.py
├── saferoute_07a.py
├── saferoute_07b.py
├── saferoute_08a.py
├── saferoute_08b.py
└── visualize_benchmark.py
```

The numbered Python files preserve the incremental development of grid modeling, BFS, risk-aware cost evaluation, Dijkstra, path reconstruction, heuristic validation, A*, and benchmarking. The final analysis layer separates path planning (`saferoute_08a.py`), statistical analysis (`saferoute_08b.py`), and visualization (`visualize_benchmark.py`).

## Installation and Usage

The repository was validated with Python 3.13.17, NumPy 2.5.5, Matplotlib 3.11.2, and Pandas 3.1.2.

### Installation

Windows PowerShell:

```powershell
python -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install -r requirements.txt
```

macOS or Linux:

```bash
python -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
```

### Validate the Saved Benchmark Data

Run from the repository root:

```bash
python saferoute_08b.py
```

This command loads `results/multi_map_benchmark_raw.csv`, computes success-rate, descriptive, and paired summaries, and prints consistency checks. It does not modify the saved experiment data.

### Regenerate Summary Tables and Cross-Map Figures

```bash
python visualize_benchmark.py
```

This command reads the saved raw CSV and writes four summary CSV files and five figures to `results/multi_map_analysis/`. It replaces the existing files in that directory. To preserve the archived results, copy the repository to a separate directory and run the script there.

### Rerun the Full Multi-Map Benchmark

```bash
python saferoute_08a.py
```

This command executes the full 40-map, four-weight, three-algorithm benchmark with one warm-up and 10 timed calls per combination. It replaces `results/multi_map_benchmark_raw.csv`. Run it in a copied repository if the submitted raw data must remain unchanged.

### Rerun the Fixed-Map Risk-Weight Sensitivity Experiment

```bash
python saferoute_07b.py
```

This command reruns the fixed-map sweep and replaces `results/risk_weight_sensitivity.csv`, `results/risk_weight_sensitivity.png`, and `results/small_map_weight_sensitivity.png`. Run it in a copied repository if the archived outputs must be preserved.

Several scripts before the final analysis layer execute top-level experiments or display Matplotlib windows when launched. Run them as standalone programs; do not import them as side-effect-free libraries.

## Reproducibility

The formal multi-map experiment is specified by `results/multi_map_benchmark_raw.csv` and the scripts in this repository:

- Map generation uses obstacle seeds 100–109 per size-probability condition and risk seeds equal to the obstacle seed plus 1000.
- Risk weights are 0, 1, 5, and 10; algorithms are BFS, Dijkstra, and A*.
- Each planning runtime is the median of 10 timed calls after one warm-up.
- Relative improvements are computed per map before aggregation.
- Win/Tie/Loss classification uses lower-is-better for every metric and treats values within `numpy.isclose(rtol=1e-9, atol=1e-12)` as ties.
- Path metrics for unreachable records are stored as missing values and excluded from successful-path summaries.
- The submitted CSV and figures are fixed archival outputs. Rerunning the timing benchmark on different hardware may change `runtime_ms`.

The formal statistical outputs can be recreated from the raw CSV without rerunning the planner benchmark by running `visualize_benchmark.py` in a copied repository.

## Limitations and Future Work

- The risk values are synthetic and are not calibrated hazard probabilities or measured lunar terrain data.
- The model uses a static, two-dimensional, four-connected grid. It does not include rover dynamics, turning constraints, wheel slip, energy consumption, three-dimensional terrain, dynamic obstacles, or localization uncertainty.
- The benchmark contains 40 map configurations, two map sizes, two obstacle probabilities, and four multi-map risk weights. The analysis is descriptive; no inferential significance tests were performed.
- Runtime measurements depend on the Python implementation, hardware, operating system, and scheduling noise. The reported runtime ordering is not a general performance claim.
- Total cost values under different risk weights represent different objective functions and should not be pooled into one common quality scale.

Future work includes risk-aware admissible heuristics, multi-objective planning, validated terrain-data integration, dynamic replanning, and learning-assisted risk estimation combined with verifiable search methods.

## Full Scientific Report

The complete methodology, results, theoretical analysis, limitations, and future directions are documented in:

[P1.08_final_scientific_analysis.md](docs/P1.08_final_scientific_analysis.md)

## Related Project

The introductory rover project is available separately at [MoonLab Rover 101](https://github.com/zhenzhanghe/moonlab-rover-101).
