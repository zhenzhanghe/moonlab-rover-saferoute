# Lunar Rover SafeRoute

*Risk-Aware Path Planning · Graph Search · Computational Experiments*

![Python 3.13.17](https://img.shields.io/badge/Python-3.13.17-3776AB?logo=python&logoColor=white)
![NumPy 2.5.5](https://img.shields.io/badge/NumPy-2.5.5-013243?logo=numpy&logoColor=white)
![Pandas 3.1.2](https://img.shields.io/badge/Pandas-3.1.2-150458?logo=pandas&logoColor=white)
![Matplotlib 3.11.2](https://img.shields.io/badge/Matplotlib-3.11.2-11557C?logo=matplotlib&logoColor=white)

[Overview](#overview) · [Highlights](#research-highlights) · [Methodology](#methodology) · [Results](#experimental-results) · [Reproduction](#installation-and-reproduction) · [Full Research Report](#full-research-report)

## Overview

Lunar Rover SafeRoute is a Python simulation study of risk-aware path planning on two-dimensional grid maps. It implements Breadth-First Search (BFS), Dijkstra's algorithm, and A*, then evaluates their path quality and search efficiency under a risk-weighted movement cost.

The repository combines the algorithm implementations with a reproducible multi-map benchmark, fixed-map risk-weight sensitivity experiments, descriptive and paired statistical analysis, and final figures. It includes 15 research figures and 6 CSV data files. All terrain and risk maps are synthetic. The project is a simulation study and does not represent navigation validated on actual lunar terrain.

![BFS, Dijkstra, and A* paths on a synthetic risk map](results/bfs_dijkstra_astar_comparison.png)

*Figure 1. Path planning comparison on the fixed 20×20 synthetic map at risk weight 5. All three algorithms return 38-step paths. Dijkstra and A* route around higher-risk cells, reducing cumulative risk from 19.4741 to 14.3463 and total cost from 135.3703 to 109.7317 relative to BFS. The color scale represents synthetic terrain risk, not physical hazard probability.*

## Research Highlights

| Study scale | Value |
|---|---:|
| Distinct map configurations (map-level experimental units) | **40** |
| Benchmark records (repeated map-algorithm-weight measurements) | **480** |
| Search algorithms | **3** |
| Multi-map risk weights | **4** |
| Research figures | **15** |
| CSV data files | **6** |

The benchmark contains 40 distinct map configurations as map-level experimental units. The 480 records arise from evaluating each map with four risk weights and three algorithms; they are repeated measurements, not 480 independent maps.

### Core Findings at Risk Weight 5

The following results use the 32 reachable maps and report the mean of per-map relative changes, not ratios of pooled group means:

| Finding | Value |
|---|---:|
| Cumulative risk reduction: Dijkstra and A* vs BFS | **25.76%** |
| Total cost reduction: Dijkstra and A* vs BFS | **18.22%** |
| Path length increase: Dijkstra and A* vs BFS | **0.64%** |
| Expanded-node reduction: A* vs Dijkstra | **1.61%** |
| Measured runtime increase: A* vs Dijkstra | **8.59%** |

Across all four risk weights, Dijkstra and A* produce identical total cost in all **128** reachable map-weight pairs. Overall map reachability is **32/40 (80%)**. The reported runtime increase for A* is retained alongside its node-expansion benefit. These results are descriptive summaries of the simulated benchmark, not tests of statistical significance.

## Research Objectives

1. Compare BFS, Dijkstra, and A* in path length, cumulative risk, and total cost under one risk-weighted objective.
2. Quantify differences in expanded nodes and measured planning runtime between Dijkstra and A*.
3. Examine whether path-quality results vary across map sizes, obstacle probabilities, and risk weights.
4. Analyze how the risk weight changes route selection and the distance-risk trade-off.

## Methodology

```mermaid
flowchart LR
    A["Synthetic terrain and risk modeling"] --> B["BFS, Dijkstra, and A* path planning"]
    B --> C["Risk-weight sensitivity and multi-map benchmarking"]
    C --> D["Descriptive, stratified, and paired statistical analysis"]
    D --> E["Scientific findings and limitations"]
```

### Algorithms

- **BFS** explores a four-connected grid in increasing number of moves. It finds a minimum-step path but does not use terrain risk during search and does not guarantee selection of the lowest-risk route among equal-length paths.
- **Dijkstra's algorithm** expands nodes in increasing accumulated cost. Stale queue entries are skipped before expansion, and the goal is returned when its valid entry is removed.
- **A*** uses the priority function $f(n) = g(n) + h(n)$, where $g(n)$ is the accumulated path cost and $h(n)$ is Manhattan distance to the goal. It uses the same risk-weighted edge cost as Dijkstra and stores queue entries as `(f, g, position)`.

### Risk-Weighted Cost Model

For a path $P$, the objective is

$$
C(P) = L(P) + \lambda R(P),
$$

where $L(P)$ is path length in movement steps, $R(P)$ is cumulative synthetic risk of entered cells, and $\lambda$ is the risk weight. The starting cell's risk is excluded. Moving into a traversable neighbor $v$ costs

$$
c(u,v) = 1 + \lambda r(v).
$$

Every four-connected move has base cost 1, and synthetic risk is non-negative, so every edge cost is at least 1. Manhattan distance is therefore admissible and consistent for all tested non-negative risk weights. The heuristic does not include terrain risk, so its relative guidance can weaken as risk weight increases without losing admissibility or consistency.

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
| Multi-map risk weights | 0, 1, 5, 10 |
| Algorithms | BFS, Dijkstra, A* |
| Map configurations | 40 |
| Benchmark records | 480 |

The obstacle and risk grids are generated deterministically from the recorded seeds. Traversable cells receive synthetic risk values in $[0, 1)$. Each map is evaluated with four risk weights and three algorithms, producing 12 records per map. Statistical independence across experimental conditions is not assumed because the same seed sets are reused across conditions.

For each map, algorithm, and risk-weight combination, the planner runs once as an untimed warm-up and then 10 timed calls. The reported `runtime_ms` is the median of those 10 calls, in milliseconds. Each timing interval includes only the planner invocation. Unreachable records remain in reachability statistics, while path length, cumulative risk, and total cost are stored as missing values; their expanded-node counts and runtimes remain in the raw CSV.

All five successful-planning performance metrics are summarized using reachable maps only, while reachability statistics retain all map cases.

### Fixed-Map Risk-Weight Sensitivity

A separate fixed-map experiment uses a 20×20 synthetic map with obstacle seed 42 and risk seed 43. It evaluates risk weights `0, 0.5, 1, 2, 3, 5, 10, 20, 50` for all three algorithms, producing 27 records. These results are stored separately from the multi-map benchmark.

## Experimental Results

The figures below present archived results from fixed-map experiments and multi-map benchmarking. Experimental conditions and sample limits are stated with each figure.

### Search Region Comparison

![BFS, Dijkstra, and A* search regions and expanded nodes](results/bfs_dijkstra_astar_search.png)

*Figure 2. Search-region comparison on the fixed 20×20 map at risk weight 5. BFS expands 327 nodes, Dijkstra 326, and A* 325. Light blue cells are expanded, dark gray cells are obstacles, off-white cells are unexpanded, and the blue line is the rover path; black marks the start and red marks the goal.*

### Map Reachability

![Map reachability across four map-size and obstacle-probability conditions](results/multi_map_analysis/multi_map_success_rate.png)

*Figure 3. Reachability across 40 map configurations, with 10 maps in each size-probability condition. Reachable counts are 10/10 for 20×20 at p=0.15, 5/10 for 20×20 at p=0.30, 10/10 for 40×40 at p=0.15, and 7/10 for 40×40 at p=0.30. Reachability is independent of algorithm and risk weight for a fixed map.*

### Cross-Map Path Quality

![Cross-map path-length and cumulative-risk distributions at risk weight 5](results/multi_map_analysis/multi_map_path_quality.png)

*Figure 4. Cross-map path quality at risk weight 5 for the 32 reachable maps. The top row shows path length and the bottom row cumulative risk across four map conditions. Each environment combines box plots with the original map-level observations; sample sizes are n=10, 5, 10, and 7. Dijkstra and A* reduce cumulative risk relative to BFS, with a small path-length penalty in some maps.*

### Risk-Weight Sensitivity

![Five risk-weight sensitivity metrics on the fixed 20×20 map](results/risk_weight_sensitivity.png)

*Figure 5. Fixed-map risk-weight sensitivity over nine weights from 0 to 50 on the 20×20 map with obstacle seed 42 and risk seed 43. Panels show path length, cumulative risk, total cost, expanded nodes, and median runtime. All three algorithms return 38-step paths across the sweep; from weight 0.5 upward, Dijkstra and A* select a lower-risk route while achieving equal optimal total cost.*

### Cross-Map Search Efficiency

![Cross-map expanded-node and runtime curves with median and IQR bands](results/multi_map_analysis/multi_map_search_efficiency.png)

*Figure 6. Search efficiency across map conditions and risk weights 0, 1, 5, and 10 for the 32 reachable maps. Lines show cross-map medians and shaded bands show the interquartile range (IQR), not confidence intervals. The top row reports expanded nodes and the bottom row reports median planner runtime in milliseconds.*

### Cross-Map Paired Comparison

![Cross-map paired improvements and Win/Tie/Loss counts at risk weight 5](results/multi_map_analysis/multi_map_paired_comparison.png)

*Figure 7. Map-level paired comparison at risk weight 5 for 32 reachable maps. The top row shows per-map relative improvements, black median lines, and gray zero references; positive values mean the challenger has the lower metric. The bottom row shows stratified Win/Tie/Loss counts. The panels compare cumulative risk for Dijkstra vs BFS, expanded nodes for A* vs Dijkstra, and runtime for A* vs Dijkstra.*

## Results and Data Gallery

### Additional Research Figures

- [BFS and Dijkstra path comparison](results/bfs_dijkstra_comparison.png)
- [BFS and Dijkstra algorithm metrics](results/bfs_dijkstra_metrics.png)
- [BFS, Dijkstra, and A* algorithm metrics](results/bfs_dijkstra_astar_metrics.png)
- [Cross-map total cost](results/multi_map_analysis/multi_map_total_cost.png)
- [Small-map risk-weight sensitivity](results/small_map_weight_sensitivity.png)
- [20×20 synthetic risk map](results/risk_map_20x20.png)
- [Small synthetic risk map](results/risk_map_01.png)
- [Example safe route](results/safe_route_1.png)

### Data Tables

- [Multi-map benchmark raw CSV](results/multi_map_benchmark_raw.csv): 480 records from 40 map configurations.
- [Fixed-map risk-weight sensitivity CSV](results/risk_weight_sensitivity.csv): 27 records across nine risk weights.
- [Success-rate summary](results/multi_map_analysis/multi_map_success_summary.csv): reachability by environment, weight, and algorithm.
- [Descriptive metric summary](results/multi_map_analysis/multi_map_metric_summary.csv): means, medians, standard deviations, quartiles, and IQRs.
- [Paired-comparison details](results/multi_map_analysis/multi_map_paired_details.csv): 1,920 map-level comparison rows.
- [Paired-comparison summary](results/multi_map_analysis/multi_map_paired_summary.csv): stratified Win/Tie/Loss counts and paired improvements.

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
├── saferoute_07b.py
├── saferoute_08a.py
├── saferoute_08b.py
├── visualize_benchmark.py
└── saferoute_01.py ... saferoute_07a.py
```

### Key Components

- `saferoute_07b.py`: fixed-map risk-weight sweep, CSV export, and sensitivity plotting.
- `saferoute_08a.py`: full 40-map benchmark execution and raw-record export.
- `saferoute_08b.py`: Pandas loading, descriptive statistics, stratification, and paired comparisons.
- `visualize_benchmark.py`: summary CSV export and cross-map figures from the saved raw CSV.
- `saferoute_01.py` through `saferoute_07a.py`: the retained sequence of incremental Python scripts covering grid modeling, BFS, risk evaluation, Dijkstra, path reconstruction, heuristics, A*, and benchmark checks.
- `results/`: formal CSV data, historical figures, and cross-map analysis outputs.
- `docs/`: final scientific analysis and supporting project documentation.
- `requirements.txt`: pinned NumPy, Matplotlib, and Pandas versions validated with the project.

## Installation and Reproduction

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

```bash
python saferoute_08b.py
```

This command loads `results/multi_map_benchmark_raw.csv`, computes success-rate, descriptive, and paired summaries, and prints consistency checks. It does not modify the saved experiment data.

### Regenerate Summary Tables and Cross-Map Figures

```bash
python visualize_benchmark.py
```

This command reads the saved raw CSV and writes four summary CSV files and five figures to `results/multi_map_analysis/`. It replaces the existing files in that directory. To preserve the archived outputs, copy the repository to a separate directory and run the script there.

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

## Limitations and Future Work

- The risk values are synthetic and are not calibrated hazard probabilities or measured lunar terrain data.
- The benchmark contains 40 map configurations, two sizes, two obstacle probabilities, and four multi-map risk weights. The analysis is descriptive; no inferential significance tests were performed.
- The model uses a static, two-dimensional, four-connected grid. It does not include rover dynamics, turning constraints, wheel slip, energy consumption, three-dimensional terrain, dynamic obstacles, or localization uncertainty.
- Runtime measurements depend on the Python implementation, hardware, operating system, and scheduling noise. The observed runtime ordering is not a general performance claim.
- Total cost values under different risk weights represent different objective functions and should not be pooled into one common quality scale.

Future work includes risk-aware admissible heuristics, multi-objective planning, validated terrain-data integration, dynamic replanning, and learning-assisted risk estimation combined with verifiable search methods.

## Full Research Report

The complete methodology, results, theoretical analysis, limitations, and future directions are documented in:

[P1.08_final_scientific_analysis.md](docs/P1.08_final_scientific_analysis.md)

## Related Project

The introductory rover project is available separately at [MoonLab Rover 101](https://github.com/zhenzhanghe/moonlab-rover-101).
