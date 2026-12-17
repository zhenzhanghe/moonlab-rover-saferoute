# BFS、Dijkstra 和 A* 在多种环境下的表现是否稳定
# Multi-Map Benchmarking（多地图基准测试） --> 与未来机器学习中使用不同测试样本评价模型性能的思想非常接近

# 实验变量	取值
# 地图尺寸	20×20、40×40
# 障碍物生成概率	0.15、0.30
# 障碍物随机种子	100–109
# 风险随机种子	障碍物种子 + 1000
# 风险权重	0、1、5、10
# 算法	BFS、Dijkstra、A*
# 每组预热次数	1
# 每组正式计时次数	10

# 关注的是跨地图的表现，而不是追求单张地图计时精度的极限

# 第一，同一地图必须由三种算法共享
# 第二，不允许删除无法到达终点的地图 ： 地图不可达，本身也是实验结果。后续我们会单独统计成功率


import random
from collections import deque
import heapq
import numpy as np
import matplotlib.pyplot as plt
from pathlib import Path
from matplotlib.colors import ListedColormap
import math

#假设地图非空、规则矩形，而且坐标是两个整数
def is_valid_position(grid, position):
    rows = len(grid)
    cols = len(grid[0]) 
    position_row, position_col = position      
    if not(0 <= position_row < rows and 0 <= position_col < cols):
        return False
    elif grid[position_row][position_col] == 1:
        return False
    else:
        return True


# 实现路径回溯函数
def reconstruct_path(parent, goal): #输入 已经建立好的父节点字典+目标坐标
    if goal in parent:
        path_reconstruct = []
        path_reconstruct.append(goal)
        current = goal
        while parent[current] is not None:
            path_reconstruct.append(parent[current])
            current = parent[current]
        path_reconstruct.reverse()
        return path_reconstruct    

    else:
        return None  # 起点到目标的完整路径列表;如果目标不在字典中，返回 None 


def get_neighbors(grid, row, col):
    neighbors = []
    rows = len(grid)
    cols = len(grid[0])

    up = (-1, 0)
    right = (0, 1)
    down = (1, 0)
    left = (0, -1)

    directions = [
        up,
        right,
        down,
        left
    ]

    for dr, dc in directions:
        next_row = row + dr
        next_col = col + dc
        if not(0 <= next_row < rows and 0 <= next_col < cols):
            pass #什么都不做，本身并不具有跳转到下一轮循环的功能
            # continue 立即结束当前循环，进入下一轮循环 -- 最佳
        elif grid[next_row][next_col] == 1:
            pass
            # continue
        else:
            neighbors.append((next_row, next_col))

    return neighbors #返回一个由合法坐标元组组成的列表,比如[(0, 1), (2, 1), (1, 0)]

def evaluate_path(path, risk_grid, risk_weight):
    if path is None:
        return None
    else:
        path_length = len(path) - 1
        cumulative_risk = 0
        for r, c in path[1:]: #采用的模型是：机器人进入一个格子，才承担该格子的风险 --> 不计算起点的风险
            cumulative_risk = cumulative_risk + risk_grid[r][c]
        total_cost = path_length +  risk_weight * cumulative_risk   

        return (path_length, cumulative_risk, total_cost)            



def generate_grid(rows, cols, obstacle_probability, seed, show_statistics = False):
    grid = [[0 for _ in range(cols)] for _ in range(rows)]
    rng = random.Random(seed)
    obstacle_number = 0
    for row_number in range(rows):
        for col_number in range(cols):
            value = rng.random()
            if value < obstacle_probability:
                grid[row_number][col_number] = 1
                obstacle_number = obstacle_number + 1
            else:
                grid[row_number][col_number] = 0

    # 起点与终点强制设为0
    if grid[0][0] == 1:
        obstacle_number = obstacle_number - 1
        grid[0][0] = 0
    if grid[rows - 1][cols - 1] == 1:
        obstacle_number = obstacle_number - 1
        grid[rows - 1][cols - 1] = 0

    if show_statistics:
        print(f"障碍物数量: {obstacle_number}")
        print(f"障碍物ratio: {obstacle_number/(rows * cols):.2%}") # :.1f 和 :.2%

    return grid     


def generate_risk_grid(grid, seed): # seed -- 随机种子
    # 函数返回一张与 grid 尺寸相同的二维风险地图
    # 如果当前位置是障碍物，风险占位值设为 1.0
    rng = random.Random(seed)
    rows = len(grid)
    cols = len(grid[0])
    risk_grid = [[0 for _ in range(cols)] for _ in range(rows)] # 全0初始化，且形状大小一模一样
    for row_number in range(rows):
        for col_number in range(cols):
            if grid[row_number][col_number] == 0:
                risk_grid[row_number][col_number] = rng.random()
            else: 
                risk_grid[row_number][col_number] = 1.0    
    return risk_grid   


def bfs_path(grid, start, goal): # start/goal是起点/目标坐标元组; 

    #提示1、返回值
    #找到路线：返回完整路径列表
    #无可达路线：返回 None
    #起点或终点非法：返回 None
    #起点与终点相同且合法：返回仅包含起点的列表

    #提示2、搜素终止条件
    #不一定需要搜索完整地图


    # 1. 检查起点和终点是否合法
    if not(is_valid_position(grid, start) and is_valid_position(grid, goal)):
        return (None, None, [])
    elif start == goal:
        return ([start], 0, [])
    else: # 找到路线：返回完整路径列表 or 无可达路线：返回 None -->包含在 reconstruct_path 函数里了
        
        #2. 初始化 queue、visited、parent三个数据容器
        queue = deque()
        queue.append(start)
        visited = set()
        visited.add(start)
        parent = {start: None}

        # 新增
        expanded_order = []

        # 3. 执行 BFS 搜索
        while queue:
            head = queue.popleft()
            if head == goal:
                break #结束当前整个循环，而不是结束单次迭代

            # 新增        
            expanded_order.append(head)        

            head_row, head_col = head
            head_neighbors = get_neighbors(grid, head_row, head_col)

            for specific_neighbor in head_neighbors:
                if specific_neighbor in visited:
                    continue
                else:
                    parent[specific_neighbor] = head
                    queue.append(specific_neighbor)
                    visited.add(specific_neighbor) #在节点入队时立即更新 visited，避免重复入队！！比如最后到终点的时候

        final_path = reconstruct_path(parent, goal) 
        if final_path is not None:
            return (final_path, len(final_path) - 1, expanded_order) 

        else:
            return (None, None, expanded_order)

def relax(current, neighbor, move_cost, distances, parent, priority_queue):
    infinity = float("inf")
    current_cost = distances.get(current, infinity)
    new_cost = current_cost + move_cost
    old_cost = distances.get(neighbor, infinity)

    if new_cost < old_cost: #必须是严格小于
        distances[neighbor] = new_cost
        parent[neighbor] = current
        heapq.heappush(priority_queue, (new_cost, neighbor))
        return True
    else:
        return False    
    
def dijkstra_path(grid, risk_grid, start, goal, risk_weight):
    if not(is_valid_position(grid, start) and is_valid_position(grid, goal)):
        return (None, None, [])

    elif (start == goal) and (is_valid_position(grid, start)):
        return ([start], 0, [])

    else:
        distances = {}
        parent = {}
        priority_queue = []

        # 新增
        expanded_order = []

        distances[start] = 0
        parent[start] = None
        heapq.heappush(priority_queue, (0, start))    

        while priority_queue: 
            current_cost, current = heapq.heappop(priority_queue)
            if current_cost > distances[current]: # 避免对已经失效的搜索记录进行不必要的邻居遍历和松弛计算
                continue

            if current == goal:
                path = reconstruct_path(parent, goal)
                total_cost = distances[goal]
                return (path, total_cost, expanded_order)

            expanded_order.append(current)

            current_row, current_col = current
            for neighbor in get_neighbors(grid, current_row, current_col):
                neighbor_row, neighbor_col = neighbor
                move_cost = 1 + risk_weight * risk_grid[neighbor_row][neighbor_col]
                relax(current, neighbor, move_cost, distances, parent, priority_queue)

        return (None, None, expanded_order)   # 目标不可达

def heuristic(current, goal):
    c_r, c_c = current
    g_r, g_c = goal
    return abs(c_r - g_r) + abs(c_c - g_c)

def calculate_f_score(current, goal, g_cost):
    f_cost = g_cost + heuristic(current, goal)
    return f_cost


# 输入与之前的 Dijkstra 完全一致, 基于Dijkstra函数修改即可
def astar_path(grid, risk_grid, start, goal, risk_weight):
    if not(is_valid_position(grid, start) and is_valid_position(grid, goal)):
        return (None, None, [])

    elif (start == goal) and (is_valid_position(grid, start)):
        return ([start], 0, [])

    else:
        g_cost = {} # distances = {} --> g_cost
        parent = {}
        priority_queue = []

        g_cost[start] = 0
        parent[start] = None

        # 新增
        expanded_order = []        

        heapq.heappush(priority_queue, (calculate_f_score(start, goal, g_cost[start]), g_cost[start], start))    

        while priority_queue: 
            current_f_cost, current_g_cost, current = heapq.heappop(priority_queue)
            if current_g_cost > g_cost[current]: # 避免对已经失效的搜索记录进行不必要的邻居遍历和松弛计算
                continue

            if current == goal:
                path = reconstruct_path(parent, goal)
                total_cost = g_cost[goal]
                return (path, total_cost, expanded_order)

            expanded_order.append(current)

            current_row, current_col = current
            for neighbor in get_neighbors(grid, current_row, current_col):
                neighbor_row, neighbor_col = neighbor

                # 松弛操作
                infinity = float("inf")
                current_cost = g_cost.get(current, infinity)
                move_cost = 1 + risk_weight * risk_grid[neighbor_row][neighbor_col]
                new_cost = current_cost + move_cost
                old_cost = g_cost.get(neighbor, infinity)

                if new_cost < old_cost: #必须是严格小于
                    g_cost[neighbor] = new_cost
                    parent[neighbor] = current
                    heapq.heappush(priority_queue, (calculate_f_score(neighbor, goal, g_cost[neighbor]), new_cost, neighbor))
        
        return (None, None, expanded_order)   # 目标不可达

import time
from statistics import median

def benchmark_algorithm(planner, args, repeats = 30): #能够同时支持输入参数数量不同的 BFS 和 A*
    # 1. 预热运行一次，不计时
    path, search_cost, expanded_order = planner(*args)

    # 2. 创建 runtimes 列表
    runtimes = []

    # 3. 循环执行 repeats 次
    while repeats:
        repeats = repeats - 1

        # 开始计时
        start_time = time.perf_counter()

        # 调用 planner(*args)
        # 得到 path, search_cost, expanded_order
        path, search_cost, expanded_order = planner(*args)

        # 结束计时
        end_time = time.perf_counter()

        # 将毫秒运行时间加入 runtimes
        elapsed_time = end_time - start_time
        runtime_ms = elapsed_time * 1000
        runtimes.append(runtime_ms)

    # 4. 计算运行时间中位数
    median_runtime = median(runtimes)
    # 5. 返回结果    
    return path, search_cost, expanded_order, median_runtime

def run_weight_sweep(
    grid,
    risk_grid,
    start,
    goal,
    risk_weights,
    repeats = 30
):
    records = []

    for risk_weight in risk_weights:

        planners = [
        (
            "BFS",   # 名称
            bfs_path, # 路径规划函数
            (grid, start, goal) # 所需参数
        ),
        (
            "Dijkstra",
            dijkstra_path,
            (grid, risk_grid, start, goal, risk_weight)
        ),
        (
            "A*",
            astar_path,
            (grid, risk_grid, start, goal, risk_weight)
        )
        ]

        for name, planner, args in planners:
            path, search_cost, expanded_order, median_runtime_ms = benchmark_algorithm(planner, args, repeats = repeats)
            if path is not None:
                path_length, cumulative_risk, total_cost = evaluate_path(path, risk_grid, risk_weight)

                reachable = True
                expanded_count = len(expanded_order)

            else: # 仍然需要保留一条实验记录,不仅需要统计成功规划的情况,还需要知道多少次实验失败
                reachable = False
                path_length = None
                cumulative_risk = None
                total_cost = None
                expanded_count = len(expanded_order)

            record = {
                "risk_weight": risk_weight,
                "algorithm": name,
                "reachable": reachable,
                "path": path,
                "path_length": path_length,
                "cumulative_risk": cumulative_risk,
                "total_cost": total_cost,
                "expanded_count": expanded_count,
                "runtime_ms": median_runtime_ms                
            }      
            records.append(record)
    return records



# 使用字典记录每一张地图的参数 -->这样你就可以查询了


# 实验配置生成函数
def build_map_configs(
    sizes, # 两个大小
    obstacle_probabilities, # 两种可能
    obstacle_seeds # 10个种子
):
    configs = []

    for size in sizes:
        for probability in obstacle_probabilities:
            for seed in obstacle_seeds:

                config = {
                    "case_id": (
                        f"{size}x{size}"
                        f"_p{probability}_s{seed}"
                    ),
                    "rows": size,
                    "cols": size,
                    "obstacle_probability": probability,
                    "obstacle_seed": seed,
                    "risk_seed": seed + 1000
                }

                configs.append(config)

    return configs


map_configs = build_map_configs(
    sizes=[20, 40],
    obstacle_probabilities=[0.15, 0.30],
    obstacle_seeds=range(100, 110)
)

print("Total map configs:", len(map_configs))

print("First config:", map_configs[0])
print("Last config:", map_configs[-1])

case_ids = {
    config["case_id"]
    for config in map_configs
} # 说明结果是集合（set）

print("Unique case IDs:", len(case_ids))


# Task A2 — Multi-Map Benchmark
# 非常实用的字典合并语法
# map_info = {
#     "rows": 20,
#     "cols": 20
# }

# algorithm_info = {
#     "algorithm": "A*",
#     "total_cost": 100
# }

# record = {
#     **map_info,
#     **algorithm_info
# }# 如果存在相同的键，后面的值会覆盖前面的值。本次的地图字段和算法字段互不冲突，可以安全合并

# print(record) 



# 新增核心
def run_multi_map_benchmark(
    map_configs,
    risk_weights,
    repeats=10
):
    all_records = []

    for index, config in enumerate(
        map_configs,
        start=1
    ): # 一边遍历列表map_configs，一边拿到序号 + 里面的元素 ； 序号从 1 开始数（默认是从 0 开始）

        rows = config["rows"]
        cols = config["cols"]

        # Step 1 — Generate obstacle map
        grid = generate_grid(
            rows,
            cols,
            config["obstacle_probability"],
            config["obstacle_seed"]
        )

        # Step 2 — Generate risk map
        risk_grid = generate_risk_grid(
            grid,
            config["risk_seed"]
        )

        start = (0, 0)
        goal = (rows - 1, cols - 1)

        # Step 3 — Count actual obstacles
        obstacle_count = sum(
            sum(row)
            for row in grid
        ) # sum(row)：把一行里面所有数字加起来，得到这一行障碍物数量；外层:把每一行的障碍物数量全部累加

  
        # 调用 run_weight_sweep()
        # 得到当前地图的所有实验记录
        map_records =run_weight_sweep(
            grid,
            risk_grid,
            start,
            goal,
            risk_weights,
            repeats = repeats
            ) # 40张图，一张图一张图的来对于不同的risk_weight来用三种算法
        
        # Step 4 — Add environment information
        for record in map_records:
            # 合并 config、record，
            # 加入 obstacle_count 和 repeats
            full_record = {**config, **record, "obstacle_count": obstacle_count, "repeats": repeats}  
            all_records.append(full_record)

        print(
            f"[{index}/{len(map_configs)}] "
            f"{config['case_id']} | "
            f"Obstacles: {obstacle_count} | "
            f"Records: {len(map_records)}"
        )

    return all_records



# test_configs = [
#     {
#         "case_id": "reference_map",
#         "rows": 20,
#         "cols": 20,
#         "obstacle_probability": 0.2,
#         "obstacle_seed": 42,
#         "risk_seed": 43
#     },
#     {
#         "case_id": "blocked_map",
#         "rows": 20,
#         "cols": 20,
#         "obstacle_probability": 0.30,
#         "obstacle_seed": 100,
#         "risk_seed": 1100
#     }
# ]

# test_records = run_multi_map_benchmark(
#     test_configs,
#     risk_weights=[0, 5],
#     repeats=3
# )

# print("\n--- Multi-map test ---")
# print("Total records:", len(test_records))

# for record in test_records:
#     print(
#         record["case_id"],
#         record["risk_weight"],
#         record["algorithm"],
#         record["reachable"],
#         record["total_cost"]
#     )


print("\n")
# 测试没问题，继续试验
map_configs = build_map_configs(
    sizes=[20, 40],
    obstacle_probabilities=[0.15, 0.30],
    obstacle_seeds=range(100, 110)
)

risk_weights = [0, 1, 5, 10]

records = run_multi_map_benchmark(
    map_configs,
    risk_weights,
    repeats=10
)

print("\n--- Multi-map benchmark finished ---")

print("Total maps:", len(map_configs))
print("Total records:", len(records))

success_count = sum(
    record["reachable"]
    for record in records
)

failure_count = len(records) - success_count

print("Successful records:", success_count) # 384条成功记录并不是384张地图，而是32张可达地图分别对应4个权重、3种算法
print("Failed records:", failure_count)
print("\n")




# Task A4 — Multi-Map CSV Export
import csv
from pathlib import Path


def save_multimap_records_to_csv(
    records,
    output_path
):
    output_path = Path(output_path)

    output_path.parent.mkdir(
        parents=True,
        exist_ok=True
    )

    fieldnames = [
        "case_id",
        "rows",
        "cols",
        "obstacle_probability",
        "obstacle_seed",
        "risk_seed",
        "obstacle_count",
        "repeats",
        "risk_weight",
        "algorithm",
        "reachable",
        "path_length",
        "cumulative_risk",
        "total_cost",
        "expanded_count",
        "runtime_ms"
    ]

    with open(
        output_path,
        "w",
        newline="",
        encoding="utf-8"
    ) as file:

        writer = csv.DictWriter(
            file,
            fieldnames=fieldnames
        )

        writer.writeheader()

        for record in records:
            writer.writerow({
                field: record[field]
                for field in fieldnames
            })

    print(f"CSV saved: {output_path}")

results_dir = (
    Path(__file__).resolve().parent / "results"
)

save_multimap_records_to_csv(
    records,
    results_dir / "multi_map_benchmark_raw.csv"
)

# 为什么叫 raw
# Raw Data 指的是尚未进行 跨地图 统计汇总的原始实验数据
# 本次 CSV 将包含 480条 原始实验汇总记录，每条记录的运行时间是当前算法、地图、权重组合下10次测量的中位数
# 下一节 P1.08-B 会读取这个 CSV，直接进行分组统计和绘图，不需要重新运行4800次计时实验

# 验证导出
csv_path = (
    results_dir / "multi_map_benchmark_raw.csv"
)

with open(csv_path, encoding="utf-8") as file:
    reader = csv.DictReader(file)
    loaded_records = list(reader) # 把这个迭代器里所有内容全部拿出来，放进一个 Python 列表

print("CSV rows:", len(loaded_records))
print("CSV columns:", len(reader.fieldnames))







# Task A5 — 自动一致性检查
import math
def validate_multimap_records(records):

    groups = {}

    # 按照地图 ID 和风险权重组织记录
    for record in records:

        key = (
            record["case_id"],
            record["risk_weight"]
        )

        groups.setdefault(key, []).append(record)

    passed = 0
    failed = 0

    for key, group in groups.items():

        by_algorithm = {
            record["algorithm"]: record
            for record in group
        }

        # 检查每组是否恰好包含三种算法
        if (
            len(group) != 3
            or set(by_algorithm) != {
                "BFS", "Dijkstra", "A*"
            }
        ):
            print("FAIL: algorithm group", key)
            failed += 1
            continue

        bfs = by_algorithm["BFS"]
        dijkstra = by_algorithm["Dijkstra"]
        astar = by_algorithm["A*"]

        reachable_status = {
            record["reachable"]
            for record in group
        }

        # 相同地图中，三种算法可达性必须一致
        if len(reachable_status) != 1:
            print("FAIL: reachability", key)
            failed += 1
            continue

        # 不可达情况
        if not bfs["reachable"]:

            valid_missing_values = all(
                record["path"] is None
                and record["path_length"] is None
                and record["cumulative_risk"] is None
                and record["total_cost"] is None
                for record in group
            )

            if valid_missing_values:
                passed += 1
            else:
                print("FAIL: unreachable metrics", key)
                failed += 1

            continue

        # 可达情况
        bfs_cost = bfs["total_cost"]
        dijkstra_cost = dijkstra["total_cost"]
        astar_cost = astar["total_cost"]

        optimal_cost_equal = math.isclose(
            astar_cost,
            dijkstra_cost
        )

        dijkstra_not_worse = (
            dijkstra_cost <= bfs_cost
            or math.isclose(
                dijkstra_cost,
                bfs_cost
            )
        )

        astar_not_worse = (
            astar_cost <= bfs_cost
            or math.isclose(
                astar_cost,
                bfs_cost
            )
        )

        if (
            optimal_cost_equal
            and dijkstra_not_worse
            and astar_not_worse
        ):
            passed += 1

        else:
            print("FAIL: optimal cost", key)
            failed += 1

    print("\n--- Consistency validation ---")
    print("Total groups:", len(groups))
    print("Passed:", passed)
    print("Failed:", failed)

validate_multimap_records(records)


# 防止以后读取或导入实验函数时，自动启动整套实验

# if __name__ == "__main__":
#     map_configs = build_map_configs(
#         [20, 40],
#         [0.15, 0.30],
#         range(100, 110)
#     )

#     risk_weights = [0, 1, 5, 10]

#     records = run_multi_map_benchmark(
#         map_configs,
#         risk_weights,
#         repeats=10
#     )

#     validate_multimap_records(records)

#     results_dir = (
#         Path(__file__).resolve().parent
#         / "results"
#     )

#     save_multimap_records_to_csv(
#         records,
#         results_dir / "multi_map_benchmark_raw.csv"
#     )

# 直接运行当前 Python 文件时，执行实验
# 被其他 Python 文件导入时，不自动执行整套实验












