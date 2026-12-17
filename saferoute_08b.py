# Statistical Analysis & Cross-Map Visualization

# 把已经得到的480条实验记录变成有统计意义的实验结论
# 当地图大小、障碍物密度、地图随机种子发生变化时，算法的表现是否仍然稳定？

# 不可达记录不能参与路径长度、累计风险等指标的平均值计算
# 必须参与可达率统计
# 还有一个原则：不同风险权重下的 Total Cost 不能直接当成同一标准比较，因为目标函数本身改变了



# B1 数据摸底与统计设计
# 确认数据到底长什么样，再决定统计函数怎么设计
# Pandas 中最常见的数据结构叫 DataFrame

# 将大量实验数据转换成有研究价值的统计结果

# 整个二维表是 DataFrame；单独取出 risk_weight 一列，得到的是 Series

import pandas as pd
from pathlib import Path
import numpy as np

RESULTS_DIR = Path(__file__).parent / "results"
RAW_CSV = RESULTS_DIR / "multi_map_benchmark_raw.csv"

def load_benchmark_data(csv_path):
    df = pd.read_csv(csv_path)
    return df


## Task B — Success Rate Analysis

# 四种风险权重和三种算法
# df.groupby("algorithm")["total_cost"].mean() # 根据算法名称进行分组 选择我们关心的指标 计算平均值
# df.groupby(["risk_weight", "algorithm"])


# agg() 是聚合计算函数，可以让我们一次完成多个统计操作 
# summary = df.groupby(
#     ["risk_weight", "algorithm"],
#     as_index=False # **分组依据不要变成索引，保留成普通列**
# ).agg(
#     total_maps=("reachable", "size"),
#     reachable_maps=("reachable", "sum")
# ) # 新列名 = ("原始列名", "统计方法")；  size：统计该组所有记录的数量；  sum：这里对布尔值求和，True 相当于1，False 相当于0


def calculate_success_rate(df, group_cols=None): # 同一个函数就可以实现两种不同层级的统计

    if group_cols is None:
        group_cols = ["risk_weight", "algorithm"]

    summary = df.groupby(
        group_cols,
        as_index=False
    ).agg(
        total_maps=("reachable", "size"),
        reachable_maps=("reachable", "sum")
    )

    # 新增 failed_maps 列
    # 总地图数 - 可达地图数
    summary["failed_maps"] = summary["total_maps"] - summary["reachable_maps"]

    # 新增 success_rate 列
    # 可达地图数 / 总地图数
    summary["success_rate"] = summary["reachable_maps"] / summary["total_maps"]

    return summary


# 样本数量	Sample Count	count()	有效样本数
# 平均值	Mean	mean()	总体平均表现
# 中位数	Median	median()	排序后的中间水平
# 标准差	Standard Deviation	std()	数据离散程度
# 第一四分位数	Q1	quantile(0.25)	25%分位点
# 第三四分位数	Q3	quantile(0.75)	75%分位点
# 四分位距	IQR	Q3 − Q1	中间50%数据的离散程度

# 极端值增加时，Mean 不断增加，而 Median 和 IQR 可以保持不变

# 我们先统一研究"成功规划路径"的性能
# 前三项是 Path Quality（路径质量），后两项是 Search Efficiency（搜索效率）
# 不可达记录的展开数和运行时间依然有效，只是本次不混入成功规划性能统计中



# lambda表达式
# lambda s: s.quantile(0.25)
# 等价于
# def calculate_q1(s):
#     return s.quantile(0.25)

# s 代表 Pandas 传入的当前分组中的指标 Series

def summarize_metric(df, metric, group_cols=None):
    if group_cols is None:
        group_cols = ["risk_weight", "algorithm"]

    reachable_df = df[df["reachable"]]

    summary = reachable_df.groupby(
        group_cols,
        as_index=False
    ).agg(
        sample_count=(metric, "count"),
        mean=(metric, "mean"),
        median=(metric, "median"),
        std=(metric, "std"),
        q1=(metric, lambda s: s.quantile(0.25)),
        q3=(metric, lambda s: s.quantile(0.75))
    )

    summary["iqr"] = summary["q3"] - summary["q1"]

    summary["metric"] = metric

    return summary

def summarize_all_metrics(df, group_cols=None):
    METRICS = [
        "path_length",
        "cumulative_risk",
        "total_cost",
        "expanded_count",
        "runtime_ms" # 这里计算跨地图平均时间，实际上是计算各地图运行时间中位数的平均值，而不是直接计算全部原始计时样本的平均值
    ]

    summaries = []    
    for metric in METRICS:

        # 调用 summarize_metric(df, metric)
        summary = summarize_metric(df, metric, group_cols)
        # 将得到的 DataFrame 添加到 summaries
        summaries.append(summary)

    # 使用 pd.concat() 合并 summaries
    # 并返回最终 DataFrame    
    combined_df = pd.concat( 
        summaries, # 默认沿行方向拼接, eg. [df_a, df_b, df_c] 
        ignore_index=True
    )    

    return combined_df


# Task B — Paired Comparison
# 假设我们想要研究 A* 是否比 Dijkstra 更快
# 我们不只是分别计算两种算法的平均运行时间，还可以逐张地图计算两者之间的差异

def build_paired_comparison(
    df, metric, baseline, challenger
):

    # 统一研究成功规划的性能
    reachable_df = df[df["reachable"]]

    # 保留地图配置和风险权重作为配对依据
    pair_keys = [
        "case_id", # 识别同一张地图
        "rows",
        "cols",
        "obstacle_probability",
        "risk_weight"
    ]

    # Long Format -> Wide Format
    wide_df = reachable_df.pivot(
        index=pair_keys,
        columns="algorithm",
        values=metric
    )

    # 只保留本次需要比较的两种算法
    paired = wide_df[
        [baseline, challenger]
    ].reset_index() # 将之前用作索引的地图配置字段恢复为普通列，方便后续处理

    paired = paired.rename(columns={
        baseline: "baseline_value",
        challenger: "challenger_value"
    })

    paired.columns.name = None

    # 正式数据中不应该出现缺失的配对值
    if paired[
        ["baseline_value", "challenger_value"]
    ].isna().any().any():
        raise ValueError("Incomplete algorithm pairs.")

    # 记录比较对象及指标
    paired["metric"] = metric
    paired["baseline"] = baseline
    paired["challenger"] = challenger

    # 绝对差值
    paired["difference"] = (
        paired["challenger_value"]
        - paired["baseline_value"]
    )

    # 防止除以0
    denominator = paired["baseline_value"].where(
        paired["baseline_value"] != 0
    )

    # 相对改善百分比
    paired["improvement_pct"] = (
        -paired["difference"] / denominator * 100
    )

    # 浮点数容差判断
    is_tie = np.isclose(
        paired["challenger_value"],
        paired["baseline_value"],
        rtol=1e-9,
        atol=1e-12
    )

    # 判断 Win / Tie / Loss
    paired["outcome"] = np.where(
        is_tie,
        "Tie",
        np.where(
            paired["difference"] < 0,
            "Win",
            "Loss"
        )
    )

    return paired

def build_all_paired_comparisons(df):

    METRICS = [
        "path_length",
        "cumulative_risk",
        "total_cost",
        "expanded_count",
        "runtime_ms"
    ]

    comparisons = [
        ("BFS", "Dijkstra"),
        ("BFS", "A*"),
        ("Dijkstra", "A*")
    ]

    paired_tables = []

    for metric in METRICS:
        for baseline, challenger in comparisons:

            paired = build_paired_comparison(
                df,
                metric,
                baseline,
                challenger
            )

            paired_tables.append(paired)

    return pd.concat(
        paired_tables,
        ignore_index=True
    )

def summarize_paired_results(paired_df):

    summary = paired_df.groupby(
        [
            "rows",
            "cols",
            "obstacle_probability",
            "risk_weight",
            "metric",
            "baseline",
            "challenger"
        ],
        as_index=False
    ).agg(

        pair_count=("difference", "size"),

        mean_difference=("difference", "mean"),
        median_difference=("difference", "median"),

        improvement_count=("improvement_pct", "count"),
        mean_improvement_pct=("improvement_pct", "mean"),
        median_improvement_pct=("improvement_pct", "median"),

        win_count=("outcome", lambda s: (s == "Win").sum()),
        tie_count=("outcome", lambda s: (s == "Tie").sum()),
        loss_count=("outcome", lambda s: (s == "Loss").sum())
    )

    summary["win_rate"] = (
        summary["win_count"] / summary["pair_count"]
    )

    return summary












def test_small_sample():

    test_df = pd.DataFrame({
        "case_id": ["map_a", "map_b", "map_c"],
        "risk_weight": [5, 5, 5],
        "algorithm": ["BFS", "BFS", "BFS"],
        "reachable": [True, True, False],

        "path_length": [2, 4, None],
        "cumulative_risk": [0.4, 0.8, None],
        "total_cost": [4.0, 8.0, None],

        "expanded_count": [3, 5, 1],
        "runtime_ms": [0.2, 0.4, 0.002]
    })

    print("\n--- Small Sample Test ---")

    print("\nSuccess rate:")
    print(
        calculate_success_rate(test_df)
        .round(4)
        .to_string(index=False)
    )

    print("\nPath length statistics:")
    print(
        summarize_metric(test_df, "path_length")
        .round(4)
        .to_string(index=False)
    )

    print("\nRuntime statistics:")
    print(
        summarize_metric(test_df, "runtime_ms")
        .round(4)
        .to_string(index=False)
    )

    all_summary = summarize_all_metrics(test_df)

    print("\nAll metrics shape:", all_summary.shape)



def test_formal_data():

    df = load_benchmark_data(RAW_CSV)

    print("\n--- Formal Data Test ---")

    print("Original shape:", df.shape)

    success_summary = calculate_success_rate(df)

    print("\nSuccess rate summary:")
    print(success_summary.to_string(index=False))

    print("\nSuccess summary shape:",
          success_summary.shape)

    metrics_summary = summarize_all_metrics(df)

    print("\nMetrics summary shape:",
          metrics_summary.shape)

    print("Unique metrics:",
          metrics_summary["metric"].nunique())

    print("Sample counts:",
          metrics_summary["sample_count"].unique())

    print("\nTotal cost statistics:")

    cost_summary = metrics_summary[
        metrics_summary["metric"] == "total_cost"
    ]

    print(cost_summary.round(4).to_string(index=False))

    print("\nAll metrics at risk weight = 5:")

    weight_5_summary = metrics_summary[
        metrics_summary["risk_weight"] == 5
    ]

    print(
        weight_5_summary.round(4).to_string(index=False)
    )

    print("\nMissing summary values:",
          metrics_summary.isna().sum().sum())

    print("Original data shape:", df.shape)


# 当地图大小、障碍物密度发生变化时，算法性能是否仍然具有相似的规律？
# 在同一张地图上，A* 和 Dijkstra 究竟有多少次表现更好、相同或者更差？

# Stratified Analysis（分层分析）的核心，就是在相同或相近的实验条件下进行比较
# 修改已有函数，使其更加通用


def test_step3_small_sample():

    columns = [
        "case_id",
        "rows",
        "cols",
        "obstacle_probability",
        "risk_weight",
        "algorithm",
        "reachable",
        "path_length",
        "cumulative_risk",
        "total_cost",
        "expanded_count",
        "runtime_ms"
    ]

    data = [
        # Map A: 风险感知规划降低综合代价
        ("map_a", 20, 20, 0.15, 5, "BFS",
         True, 2, 1.0, 7.0, 3, 0.2),

        ("map_a", 20, 20, 0.15, 5, "Dijkstra",
         True, 4, 0.4, 6.0, 5, 0.4),

        ("map_a", 20, 20, 0.15, 5, "A*",
         True, 4, 0.4, 6.0, 4, 0.2),

        # Map B: 路径质量相同，运行时间不同
        ("map_b", 20, 20, 0.15, 5, "BFS",
         True, 2, 0.2, 3.0, 3, 0.2),

        ("map_b", 20, 20, 0.15, 5, "Dijkstra",
         True, 2, 0.2, 3.0, 3, 0.3),

        ("map_b", 20, 20, 0.15, 5, "A*",
         True, 2, 0.2, 3.0, 2, 0.4),

        # Map C: 人工构造零基准边界测试
        ("map_c", 40, 40, 0.30, 5, "BFS",
         True, 0, 0.0, 0.0, 0, 0.1),

        ("map_c", 40, 40, 0.30, 5, "Dijkstra",
         True, 0, 0.0, 0.0, 0, 0.1),

        ("map_c", 40, 40, 0.30, 5, "A*",
         True, 0, 0.0, 0.0, 0, 0.1),

        # Map D: 不可达
        ("map_d", 40, 40, 0.30, 5, "BFS",
         False, None, None, None, 1, 0.002),

        ("map_d", 40, 40, 0.30, 5, "Dijkstra",
         False, None, None, None, 1, 0.003),

        ("map_d", 40, 40, 0.30, 5, "A*",
         False, None, None, None, 1, 0.004)
    ]

    test_df = pd.DataFrame(data, columns=columns)

    print("\n--- Step 3 Small Sample Test ---")

    group_cols = [
        "rows",
        "cols",
        "obstacle_probability",
        "risk_weight",
        "algorithm"
    ]

    success = calculate_success_rate(
        test_df, group_cols
    )

    print("\nStratified success rates:")
    print(success.to_string(index=False))

    cost_pairs = build_paired_comparison(
        test_df,
        "total_cost",
        "BFS",
        "Dijkstra"
    )

    display_cols = [
        "case_id",
        "baseline_value",
        "challenger_value",
        "difference",
        "improvement_pct",
        "outcome"
    ]

    print("\nDijkstra vs BFS - Total cost:")
    print(
        cost_pairs[display_cols]
        .round(4)
        .to_string(index=False)
    )

    runtime_pairs = build_paired_comparison(
        test_df,
        "runtime_ms",
        "Dijkstra",
        "A*"
    )

    print("\nA* vs Dijkstra - Runtime:")
    print(
        runtime_pairs[display_cols]
        .round(4)
        .to_string(index=False)
    )

    all_pairs = build_all_paired_comparisons(test_df)

    summary = summarize_paired_results(all_pairs)

    print("\nAll paired records:", len(all_pairs))
    print("Paired summary rows:", len(summary))

    runtime_summary = summarize_paired_results(
        runtime_pairs
    )

    print("\nRuntime paired summary:")
    print(
        runtime_summary.round(4)
        .to_string(index=False)
    )

def test_step3_formal_data():

    df = load_benchmark_data(RAW_CSV)

    original_df = df.copy(deep=True)

    print("\n--- Step 3 Formal Data Test ---")

    group_cols = [
        "rows",
        "cols",
        "obstacle_probability",
        "risk_weight",
        "algorithm"
    ]

    # 1. 分层统计
    stratified_success = calculate_success_rate(
        df, group_cols
    )

    stratified_metrics = summarize_all_metrics(
        df, group_cols
    )

    print("\nStratified success shape:",
          stratified_success.shape)

    print("Stratified metrics shape:",
          stratified_metrics.shape)

    print("\nSuccess rates at weight = 5:")

    print(
        stratified_success[
            stratified_success["risk_weight"] == 5
        ].to_string(index=False)
    )

    # 查看不同地图条件下的有效样本数
    print("\nStratified sample counts:")

    print(
        stratified_metrics["sample_count"].unique()
    )

    # 检查分层后样本数是否仍与原始统计一致
    sample_check = stratified_metrics.groupby(
        ["risk_weight", "algorithm", "metric"]
    )["sample_count"].sum()

    print(
        "Combined sample counts:",
        sample_check.unique()
    )

    # 2. 全部逐地图配对
    paired_df = build_all_paired_comparisons(df)

    print("\nPaired records:", len(paired_df))

    # 3. 配对结果汇总
    paired_summary = summarize_paired_results(
        paired_df
    )

    print("Paired summary shape:",
          paired_summary.shape)

    print("Unique pair counts:",
          paired_summary["pair_count"].unique())

    # 检查 Win + Tie + Loss 是否等于总样本数
    outcome_consistent = (
        paired_summary["win_count"]
        + paired_summary["tie_count"]
        + paired_summary["loss_count"]
        == paired_summary["pair_count"]
    ).all()

    print("Outcome counts consistent:",
          outcome_consistent)

    # 4. A* 与 Dijkstra 的最优综合代价
    optimal_cost_pairs = paired_df[
        (paired_df["metric"] == "total_cost")
        & (paired_df["baseline"] == "Dijkstra")
        & (paired_df["challenger"] == "A*")
    ]

    print("\nOptimal cost pairs:",
          len(optimal_cost_pairs))

    print(
        "A* and Dijkstra optimal costs consistent:",
        (optimal_cost_pairs["outcome"] == "Tie").all()
    )

    # 5. 查看风险权重为5的重点结果
    display_cols = [
        "metric",
        "baseline",
        "challenger",
        "pair_count",
        "mean_difference",
        "mean_improvement_pct",
        "win_count",
        "tie_count",
        "loss_count"
    ]

    weight_5_summary = paired_summary[
        paired_summary["risk_weight"] == 5
    ]

    print("\nPaired summary at weight = 5:")

    print(
        weight_5_summary[display_cols]
        .round(4)
        .to_string(index=False)
    )

    # 6. 检查输入数据是否被修改
    print(
        "\nOriginal data unchanged:",
        df.equals(original_df)
    )




if __name__ == "__main__":
    test_small_sample()
    test_formal_data()
    # Step 3 tests
    test_step3_small_sample()
    test_step3_formal_data()


# Descriptive Statistical Analysis
# 回答：算法总体表现如何？
# - Mean
# - Median
# - Standard Deviation
# - Q1 / Q3 / IQR
# - Success Rate

#        ⬇

# Stratified Analysis & Paired Comparison
# 回答：在不同实验条件下，算法之间究竟有什么差异？
# - Stratification # 而是按条件拆成小组比。比如按 “风险权重 0.1/0.3/0.5” 分层、按 “大地图 / 小地图” 分层-->分为多个子组，在相同条件下分析算法表现

# PS：尽可能在“相同实验条件”下比较不同算法(Stratified Analysis)
# 让不同“算法”在相同实验对象上进行比较(Paired Comparison)

# - Paired Comparison # **一对一单挑**
# - Absolute Difference
# - Relative Improvement
# - Win / Tie / Loss # **胜负平统计**
#        ⬇
# Cross-Map Visualization


# 多目标优化中的 Trade-off




# 1. 总体平均值不能代表所有实验条件下的表现。 要根据地图尺寸、障碍物密度等因素进行分层分析。

# 2. 比较算法时，尽可能使用相同实验条件。 同一张地图上的配对比较，比单纯比较两个总体均值更有解释力。

# 3. 算法性能不是单一指标。 路径长度、累计风险、搜索节点数量、运行时间需要分别分析。

# 4. 不同优化目标下的 Total Cost 不能直接比较。 风险权重发生变化，目标函数本身就发生了变化。

# 5. 描述性统计不等于统计显著性。 观察到算法在多数地图上更好，只能形成实验发现，还需要进一步的统计推断来支持更强的结论。