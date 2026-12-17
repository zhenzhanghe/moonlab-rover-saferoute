# P1.08-B — Cross-Map Visualization & CSV Export
# 复用已验收的统计函数；本文件不生成地图、不运行规划算法、不修改原始记录。
from pathlib import Path
import numpy as np
import pandas as pd
import matplotlib

matplotlib.use("Agg")  # 直接保存图片，不弹出窗口
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D

from saferoute_08b import (
    load_benchmark_data, calculate_success_rate, summarize_all_metrics,
    build_all_paired_comparisons, summarize_paired_results,
)

RESULTS = Path(__file__).resolve().parent / "results"
RAW_CSV = RESULTS / "multi_map_benchmark_raw.csv"
OUT = RESULTS / "multi_map_analysis"

SCENARIOS = [(20, 20, 0.15), (20, 20, 0.30),
             (40, 40, 0.15), (40, 40, 0.30)]
ENV = ["rows", "cols", "obstacle_probability"]
GROUP = ENV + ["risk_weight", "algorithm"]
ALGORITHMS = ["BFS", "Dijkstra", "A*"]
WEIGHTS = [0, 1, 5, 10]
FOCUS_WEIGHT = 5
COLORS = ["steelblue", "seagreen", "darkorange"]
MARKERS = ["o", "s", "x"]
LINES = ["-", "--", ":"]
METRICS = ["path_length", "cumulative_risk", "total_cost",
           "expanded_count", "runtime_ms"]


def require(condition, message):
    if not condition:
        raise ValueError(message)


def select_scenario(df, scenario):
    # 筛选相同的地图大小与障碍概率，不混合不同实验条件。
    r, c, p = scenario
    return df[(df["rows"] == r) & (df["cols"] == c)
              & np.isclose(df["obstacle_probability"], p)]


def scenario_label(scenario):
    r, c, p = scenario
    return f"{r}x{c}\np={p:.2f}"


def validate_raw(df):
    # 实验记录的粒度是 case_id × risk_weight × algorithm。
    needed = ["case_id", "reachable"] + GROUP + METRICS
    require(set(needed).issubset(df.columns), "Missing columns")
    require(df.shape == (480, 16), "Unexpected raw CSV shape")
    require(not df[["case_id"] + GROUP].isna().any().any(), "Missing keys")
    require(not df.duplicated(["case_id", "risk_weight", "algorithm"]).any(),
            "Duplicate experiment keys")
    require(pd.api.types.is_bool_dtype(df["reachable"])
            and df["reachable"].notna().all(), "Invalid reachable column")
    require(set(df["algorithm"]) == set(ALGORITHMS), "Unexpected algorithms")
    require(set(df["risk_weight"]) == set(WEIGHTS), "Unexpected weights")
    require(set(map(tuple, df[ENV].drop_duplicates().to_numpy())) == set(SCENARIOS),
            "Unexpected map scenarios")
    cases = df.groupby("case_id")
    require(len(cases) == 40 and cases.size().eq(12).all(), "Incomplete cases")
    require(cases[ENV + ["reachable"]].nunique().eq(1).all().all(),
            "Inconsistent configuration or reachability")
    maps = df.drop_duplicates("case_id")
    require(maps.groupby(ENV).size().eq(10).all(), "Unbalanced map scenarios")
    require(int(maps["reachable"].sum()) == 32, "Unexpected reachable map count")
    good = df[df["reachable"]]
    require(np.isfinite(good[METRICS].to_numpy(dtype=float)).all(),
            "Invalid successful metrics")
    require((good[METRICS] >= 0).all().all(), "Negative metric")
    require(df.loc[~df["reachable"], METRICS[:3]].isna().all().all(),
            "Failed paths must have missing quality metrics")
    require(np.isfinite(df[METRICS[3:]].to_numpy(dtype=float)).all()
            and (df[METRICS[3:]] >= 0).all().all(), "Invalid search metrics")


def save_figure(fig, filename, bbox_inches="tight"):
    fig.savefig(OUT / filename, dpi=300, bbox_inches=bbox_inches)
    plt.close(fig)
    print("Figure saved:", filename)


def finish_axis(ax, ylabel):
    ax.set_ylabel(ylabel)
    ax.grid(axis="y", alpha=0.25)
    ax.set_axisbelow(True)


def algorithm_legend(fig):
    handles = [Line2D([0], [0], color=c, marker=m, linestyle=l, label=a)
               for a, c, m, l in zip(ALGORITHMS, COLORS, MARKERS, LINES)]
    fig.legend(handles=handles, loc="outside lower center", ncol=3)


# Figure 1 — Reachability: 分母是地图数，而不是重复运行记录数。
def plot_reachability(df):
    maps = df.drop_duplicates("case_id")
    summary = calculate_success_rate(maps, ENV)
    counts = [int(select_scenario(summary, s)["reachable_maps"].iloc[0])
              for s in SCENARIOS]
    totals = [int(select_scenario(summary, s)["total_maps"].iloc[0])
              for s in SCENARIOS]
    rates = np.array(counts) / totals * 100
    fig, ax = plt.subplots(figsize=(8, 4.8), layout="constrained")
    bars = ax.bar(range(4), rates, color="steelblue", width=0.6)
    ax.bar_label(bars, labels=[f"{a}/{b} ({v:.0f}%)"
                              for a, b, v in zip(counts, totals, rates)], padding=4)
    ax.set_xticks(range(4), [scenario_label(s) for s in SCENARIOS])
    ax.set_ylim(0, 112)
    finish_axis(ax, "Reachable maps (%)")
    ax.set_title("MoonLab — Map Reachability (40 map cases)")
    save_figure(fig, "multi_map_success_rate.png")


# Figure 2 — Path quality: 固定权重5，箱线图 + 每张地图的原始点。
def plot_path_quality(df):
    good = df[df["reachable"] & df["risk_weight"].eq(FOCUS_WEIGHT)]
    fig, axes = plt.subplots(2, 4, figsize=(15, 7), sharey="row",
                             layout="constrained")
    for j, scenario in enumerate(SCENARIOS):
        subset = select_scenario(good, scenario)
        n = subset["case_id"].nunique()
        for i, (metric, ylabel) in enumerate([
            ("path_length", "Path length (steps)"),
            ("cumulative_risk", "Cumulative risk"),
        ]):
            ax = axes[i, j]
            for k, (algorithm, color) in enumerate(zip(ALGORITHMS, COLORS), 1):
                values = subset[subset["algorithm"] == algorithm].sort_values(
                    "case_id")[metric].to_numpy()
                ax.boxplot(values, positions=[k], widths=0.5, patch_artist=True,
                           showfliers=False,
                           boxprops={"facecolor": color, "alpha": 0.23},
                           medianprops={"color": "black", "linewidth": 1.6})
                # 所有地图都显示为点；确定性微小横向错位防止遮挡。
                jitter = np.linspace(-0.12, 0.12, len(values))
                ax.scatter(k + jitter, values, color=color, s=19, alpha=0.8)
            ax.set_xticks([1, 2, 3], ALGORITHMS)
            finish_axis(ax, ylabel if j == 0 else "")
            if i == 0:
                ax.set_title(f"{scenario_label(scenario)} | n={n}")
    fig.suptitle(f"MoonLab — Path Quality | weight={FOCUS_WEIGHT} | reachable maps only")
    save_figure(fig, "multi_map_path_quality.png")


# Figure 3/4 — Median & IQR: 按场景分层，展示不同权重下的中位数及Q1—Q3。
def draw_curve(ax, summary, metric, scenario):
    subset = select_scenario(summary, scenario)
    subset = subset[subset["metric"] == metric]
    for algorithm, color, marker, line in zip(ALGORITHMS, COLORS, MARKERS, LINES):
        data = subset[subset["algorithm"] == algorithm].sort_values("risk_weight")
        x = data["risk_weight"].to_numpy(dtype=float)
        ax.plot(x, data["median"], color=color, marker=marker,
                linestyle=line, linewidth=1.8)
        ax.fill_between(x, data["q1"].to_numpy(dtype=float),
                        data["q3"].to_numpy(dtype=float), color=color, alpha=0.12)
    ax.set_xticks(WEIGHTS)
    ax.set_xlabel("Risk weight")


def plot_total_cost(summary):
    fig, axes = plt.subplots(2, 2, figsize=(10, 7), layout="constrained")
    for ax, scenario in zip(axes.flat, SCENARIOS):
        draw_curve(ax, summary, "total_cost", scenario)
        finish_axis(ax, "Total cost")
        ax.set_title(scenario_label(scenario).replace("\n", " | "))
    fig.suptitle("MoonLab — Total Cost | compare algorithms at the same weight\n"
                 "Reachable maps only; median and IQR")
    algorithm_legend(fig)
    save_figure(fig, "multi_map_total_cost.png")


def plot_search_efficiency(summary):
    fig, axes = plt.subplots(2, 4, figsize=(15, 7), sharey="row",
                             layout="constrained")
    for j, scenario in enumerate(SCENARIOS):
        for i, (metric, ylabel) in enumerate([
            ("expanded_count", "Expanded nodes"),
            ("runtime_ms", "Planner runtime (ms)"),
        ]):
            ax = axes[i, j]
            draw_curve(ax, summary, metric, scenario)
            finish_axis(ax, ylabel if j == 0 else "")
            if i == 0:
                ax.set_title(scenario_label(scenario))
    fig.suptitle("MoonLab — Search Efficiency | reachable maps only\n"
                 "Cross-map median and IQR")
    algorithm_legend(fig)
    save_figure(fig, "multi_map_search_efficiency.png")


# Figure 5 — Paired comparisons: 同一张地图、同一权重，两种算法逐一配对。
def plot_paired_comparison(paired):
    focus = paired[paired["risk_weight"].eq(FOCUS_WEIGHT)]
    specs = [
        ("cumulative_risk", "BFS", "Dijkstra", "Dijkstra vs BFS: risk"),
        ("expanded_count", "Dijkstra", "A*", "A* vs Dijkstra: expansions"),
        ("runtime_ms", "Dijkstra", "A*", "A* vs Dijkstra: runtime"),
    ]
    # Fixed canvas and reserved margins keep the full 2x3 figure stable in
    # GitHub's narrow renderer without tight-bbox expansion.
    fig, axes = plt.subplots(
        2, 3, figsize=(12.4, 8.8),
        gridspec_kw={"height_ratios": [1.15, 1.0]},
    )
    outcomes = ["Win", "Tie", "Loss"]
    outcome_colors = ["seagreen", "lightgray", "indianred"]
    for j, (metric, baseline, challenger, title) in enumerate(specs):
        subset = focus[focus["metric"].eq(metric) & focus["baseline"].eq(baseline)
                       & focus["challenger"].eq(challenger)]
        ax, counts_ax = axes[:, j]
        counts = []
        for k, scenario in enumerate(SCENARIOS):
            data = select_scenario(subset, scenario).sort_values("case_id")
            values = data["improvement_pct"].dropna().to_numpy()
            x = k + np.linspace(-0.13, 0.13, len(values))
            ax.scatter(x, values, color="steelblue", s=24, alpha=0.8)
            if len(values):
                ax.hlines(np.median(values), k - 0.28, k + 0.28,
                          color="black", linewidth=2.3)
            counts.append([int(data["outcome"].eq(o).sum()) for o in outcomes])
        ax.axhline(0, color="gray", linestyle="--", linewidth=1)
        ax.set_title(title)
        finish_axis(ax, "Relative improvement (%)")
        count_array = np.asarray(counts)
        bottom = np.zeros(4)
        for idx, (outcome, color) in enumerate(zip(outcomes, outcome_colors)):
            values = count_array[:, idx]
            counts_ax.bar(range(4), values, bottom=bottom, color=color, label=outcome)
            for k, value in enumerate(values):
                if value:
                    counts_ax.text(k, bottom[k] + value/2, str(value),
                                   ha="center", va="center", fontsize=9)
            bottom += values
        counts_ax.set_ylim(0, 11)
        finish_axis(counts_ax, "Number of map pairs")
        for panel in (ax, counts_ax):
            panel.set_xticks(range(4), [scenario_label(s) for s in SCENARIOS])
    handles, labels = axes[1, 0].get_legend_handles_labels()
    fig.legend(
        handles, labels, loc="lower center",
        bbox_to_anchor=(0.5, 0.018), ncol=3, frameon=True,
    )
    fig.suptitle(f"MoonLab — Paired Comparison | weight={FOCUS_WEIGHT}\n"
                 "Positive improvement = lower metric; black line = median",
                 y=0.975, fontsize=14)
    fig.subplots_adjust(
        left=0.075, right=0.985, top=0.855, bottom=0.155,
        wspace=0.24, hspace=0.32,
    )
    save_figure(fig, "multi_map_paired_comparison.png", bbox_inches=None)


# 导出全部权重统计；重点图的权重选择不影响CSV中的数据覆盖范围。
def main():
    df = load_benchmark_data(RAW_CSV)
    validate_raw(df)
    before = df.copy(deep=True)
    success = calculate_success_rate(df, GROUP)
    metrics = summarize_all_metrics(df, GROUP)
    paired = build_all_paired_comparisons(df)
    paired_summary = summarize_paired_results(paired)

    for table, shape in [(success, (48, 9)), (metrics, (240, 13)),
                         (paired, (1920, 13)), (paired_summary, (240, 17))]:
        require(table.shape == shape, f"Unexpected table shape: {table.shape}")
    require((paired_summary["win_count"] + paired_summary["tie_count"]
             + paired_summary["loss_count"]).eq(paired_summary["pair_count"]).all(),
            "Invalid pair counts")
    check = paired[paired["metric"].eq("total_cost")
                   & paired["baseline"].eq("Dijkstra") & paired["challenger"].eq("A*")]
    require(len(check) == 128 and check["outcome"].eq("Tie").all(),
            "Dijkstra and A* optimal costs disagree")
    pd.testing.assert_frame_equal(df, before)

    OUT.mkdir(parents=True, exist_ok=True)
    for name, table in [
        ("multi_map_success_summary.csv", success),
        ("multi_map_metric_summary.csv", metrics),
        ("multi_map_paired_details.csv", paired),
        ("multi_map_paired_summary.csv", paired_summary),
    ]:
        table.to_csv(OUT / name, index=False)
        print(f"CSV saved: {name} | shape={table.shape}")

    plot_reachability(df)
    plot_path_quality(df)
    plot_total_cost(metrics)
    plot_search_efficiency(metrics)
    plot_paired_comparison(paired)
    pd.testing.assert_frame_equal(df, before)

    # 打印便于撰写科研分析的总体配对结果（32张可达地图）。
    print("\n--- Paired results at weight=5 ---")
    focus = paired[paired["risk_weight"].eq(FOCUS_WEIGHT)]
    for (metric, baseline, challenger), group in focus.groupby(
            ["metric", "baseline", "challenger"]):
        counts = group["outcome"].value_counts()
        print(f"{metric:16} | {challenger:8} vs {baseline:8} | "
              f"W/T/L={counts.get('Win', 0)}/{counts.get('Tie', 0)}/{counts.get('Loss', 0)} | "
              f"mean improvement={group['improvement_pct'].mean():.2f}%")
    print("\nRaw records:", len(df))
    print("Reachable map cases:", df.loc[df["reachable"], "case_id"].nunique())
    print("All checks passed. Output:", OUT)


if __name__ == "__main__":
    main()
