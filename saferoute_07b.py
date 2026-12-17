# 转化为真正具有科研分析价值的数据和图表
# Sensitivity Curves, CSV Export & Experimental Analysis
# Experimental Research Skills

# 1.07 — Risk Weight Sensitivity Analysis

# 风险权重原理与参数扫描
# 敏感性分析 是通过改变某个输入参数，观察输出结果如何发生变化的研究方法

# Independent Variable（自变量）	风险权重 λ
# Dependent Variables（因变量）	路径步数、累计风险、综合代价、展开数量、运行时间
# Controlled Variables（控制变量）	地图、风险地图、起终点、算法规则、计时方法

# 风险权重连续变化，但最优路径可能在某些权重处突然发生改变
# 因此，路径步数和累计风险不一定像普通的连续函数那样平滑变化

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


# grid = [
#     [0, 0, 0],
#     [0, 0, 0]
# ]

# risk_grid = [
#     [0.8, 0.9, 0.1],
#     [0.1, 0.1, 0.1]
# ]

# print(
#     bfs_path(grid, (0, 0), (0, 2))
# )

# print(
#     astar_path(grid, risk_grid, (0, 0), (0, 2), 5)
# )





# Task A2 — Parameter Sweep
# risk_weights = [0, 0.5, 1, 2, 3, 5, 10, 20, 50]

# 这个结构非常适合科研实验，因为每个字典都可以理解为实验数据表中的一行
# records = []

# for weight in [0, 5, 10]:

#     # 列表中的每个元素都是一个字典
#     record = {
#         "risk_weight": weight,
#         "algorithm": "A*"
#     }

#     records.append(record)

# print(records)
# 以后可以很方便地将这些记录保存为 CSV 文件



# Task A3 — 实现风险权重扫描函数
# 函数返回一个列表，每个元素都是一个完整的实验结果字典
# 实例
# {
#     "risk_weight": 5,
#     "algorithm": "A*",
#     "reachable": True,
#     "path": [...],
#     "path_length": 4,
#     "cumulative_risk": 0.4,
#     "total_cost": 6.0,
#     "expanded_count": 4,
#     "runtime_ms": ...
# }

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

# 参考
# reachable	True	False
# path	路径列表	None
# path_length	步数	None
# cumulative_risk	风险评分	None
# total_cost	实际代价	None
# expanded_count	展开数量	实际展开数量
# runtime_ms	实测时间	实测时间


# Testing 1 — Small-map weight sweep
small_grid = [
    [0, 0, 0],
    [0, 0, 0]
]
small_risk = [
    [0.8, 0.9, 0.1],
    [0.1, 0.1, 0.1]
]
small_records = run_weight_sweep(
    small_grid,
    small_risk,
    (0, 0),
    (0, 2),
    [0, 3, 5, 10],
    repeats=3
)
print("\nSmall-map experiment")
print("Total records:", len(small_records))
for record in small_records:

    print(
        f"Weight={record['risk_weight']} | "
        f"{record['algorithm']} | "
        f"Length={record['path_length']} | "
        f"Risk={record['cumulative_risk']:.2f} | "
        f"Cost={record['total_cost']:.2f} | "
        f"Expanded={record['expanded_count']}"
    )




blocked_grid = [
    [0, 1, 0],
    [0, 1, 0]
]
blocked_risk = [
    [0.1, 1.0, 0.1],
    [0.2, 1.0, 0.2]
]
blocked_records = run_weight_sweep(
    blocked_grid,
    blocked_risk,
    (0, 0),
    (0, 2),
    [0, 5],
    repeats=3
)
print("\nUnreachable-map experiment")
print("Total records:", len(blocked_records))
for record in blocked_records:
    print(
        record["risk_weight"],
        record["algorithm"],
        record["reachable"],
        record["total_cost"],
        record["expanded_count"]
    )



same_records = run_weight_sweep(
    [[0]],
    [[0.8]],
    (0, 0),
    (0, 0),
    [5],
    repeats=3
)
print("\n")
for record in same_records:
    print(
        record["algorithm"],
        record["reachable"],
        record["path_length"],
        record["cumulative_risk"],
        record["total_cost"],
        record["expanded_count"]
    )


# Task A4 — "正式"20×20敏感性分析
grid = generate_grid(20, 20, 0.2, 42)

risk_grid = generate_risk_grid(grid, 43)

start = (0, 0)
goal = (19, 19)

risk_weights = [
    0, 0.5, 1, 2, 3,
    5, 10, 20, 50
]

records = run_weight_sweep(
    grid,
    risk_grid,
    start,
    goal,
    risk_weights,
    repeats=30
)

print("\n")
print("Total records:", len(records))
for record in records:

    print(
        f"Weight={record['risk_weight']} | "
        f"{record['algorithm']} | "
        f"Length={record['path_length']} | "
        f"Risk={record['cumulative_risk']:.2f} | "
        f"Cost={record['total_cost']:.2f} | "
        f"Expanded={record['expanded_count']}"
    )

# 不同地图对风险权重具有不同的敏感性


# Task A5 — 初步结果一致性检查
# weight_5_records = [
#     record
#     for record in records
#     if record["risk_weight"] == 5
# ]

# by_algorithm = {
#     record["algorithm"]: record
#     for record in weight_5_records
# }
# by_algorithm["A*"]["total_cost"]


# 编写一个循环，在所有九个风险权重下分别检查：
# 1. A* 与 Dijkstra 的综合代价是否一致。
# 2. Dijkstra 与 A* 的综合代价是否不高于 BFS 的综合评价代价

# Weight=0   | Optimal cost consistent: True
# Weight=0.5 | Optimal cost consistent: True
# Weight=1   | Optimal cost consistent: True
# ...
# Weight=50  | Optimal cost consistent: True
print("\n")
for risk_weight in risk_weights:

    weight_records = [
        record
        for record in records
        if record["risk_weight"] == risk_weight
    ]    

    by_algorithm = {
        record["algorithm"]: record
        for record in weight_records
    }
    flag = True
    flag1 = math.isclose(by_algorithm["A*"]["total_cost"], by_algorithm["Dijkstra"]["total_cost"])
    flag2 = by_algorithm["A*"]["total_cost"] <= by_algorithm["BFS"]["total_cost"] and by_algorithm["Dijkstra"]["total_cost"] <= by_algorithm["BFS"]["total_cost"]
    if not(flag1 and flag2):
        flag = False
    print(f"Weight = {risk_weight}  |  Optimal cost consistent:{flag}")


# print("\n")    
# from unittest.mock import patch
# with patch(__name__ + ".astar_path", wraps=astar_path) as tracked_astar:

#     test_records = run_weight_sweep(
#         [[0, 0]],
#         [[0.8, 0.1]],
#         (0, 0),
#         (0, 1),
#         [5],
#         repeats=3
#     )

#     print("A* actual calls:", tracked_astar.call_count)
#     print("Expected calls:", 4)
#     print("Passed:", tracked_astar.call_count == 4)

# math.isclose()，防止微小的浮点误差导致错误判断
# 研究算法对于参数变化的响应 -- Decision Threshold
# 找到参数变化如何引起机器人行为的改变








# 新

import csv

# Task B1 — CSV Data Export
# 实验结果持久化 -- Data Persistence（数据持久化）

# CSV 全称是 Comma-Separated Values（逗号分隔值）

# example_records = [
#     {"algorithm": "BFS", "cost": 7.0},
#     {"algorithm": "A*", "cost": 6.0}
# ]

# with open(
#     "example.csv", #目标文件名字（相对路径，在当前运行文件夹生成）
#     "w", # 模式 `write`。文件不存在 → 创建；文件已存在 → 清空原有内容，从头重写
#     newline="",
#     encoding="utf-8" # 有中文时防止乱码
# ) as file: # 安全打开文件
#     # 这里面写操作文件的代码
#     writer = csv.DictWriter(
#         file,
#         fieldnames=["algorithm", "cost"] # `fieldnames`：列表，定义 CSV 的表头，第一列 `algorithm`，第二列 `cost`
#     )

#     writer.writeheader() # 单独写表头一行
#     writer.writerows(example_records) # 循环把列表里每一个字典变成一行 CSV

# csv.DictWriter()	将字典数据写入 CSV

# fieldnames = [
#     "risk_weight",
#     "algorithm",
#     "reachable",
#     "path_length",
#     "cumulative_risk",
#     "total_cost",
#     "expanded_count",
#     "runtime_ms"
# ]

# {
#     "risk_weight": 5,
#     "algorithm": "A*",
#     "reachable": True,
#     "path": [...],
#     "path_length": 4,
#     "cumulative_risk": 0.4,
#     "total_cost": 6.0,
#     "expanded_count": 4,
#     "runtime_ms": ...
# }

def save_records_to_csv(records, output_path):
    output_path = Path(output_path)

    output_path.parent.mkdir(
    parents=True, # 确保目标文件夹存在,自动逐级创建多级父目录
    exist_ok=True
    )

    with open(
    output_path, #目标文件名字（相对路径，在当前运行文件夹生成）
    "w", # 模式 `write`。文件不存在 → 创建；文件已存在 → 清空原有内容，从头重写
    newline="",
    encoding="utf-8" # 有中文时防止乱码
    ) as file: # 安全打开文件
        field_names = [
            "risk_weight",
            "algorithm",
            "reachable",
            "path_length",
            "cumulative_risk",
            "total_cost",
            "expanded_count",
            "runtime_ms"
        ]

        writer = csv.DictWriter(
            file,
            fieldnames = field_names # `fieldnames`：列表，定义 CSV 的表头，第一列 `algorithm`，第二列 `cost`
        )

        writer.writeheader() # 单独写表头一行
        for record in records:
            to_be_written = {
                field_name: record[field_name]
                for field_name in field_names
            } # 字典推导式，生成一个字典
            writer.writerow(to_be_written) # 写入一个字典的内容
            # 不要为了让数字看起来美观而提前对实验数据进行四舍五入
            # CSV 保存实际的浮点数精度，展示时再格式化
    print("csv saved:", output_path, "\n")        




# from tempfile import TemporaryDirectory
# test_records = [
#     {
#         "risk_weight": 5,
#         "algorithm": "A*",
#         "reachable": True,
#         "path": [(0, 0), (0, 1)],
#         "path_length": 1,
#         "cumulative_risk": 0.2,
#         "total_cost": 2.0,
#         "expanded_count": 1,
#         "runtime_ms": 0.125
#     },
#     {
#         "risk_weight": 5,
#         "algorithm": "Dijkstra",
#         "reachable": False,
#         "path": None,
#         "path_length": None,
#         "cumulative_risk": None,
#         "total_cost": None,
#         "expanded_count": 2,
#         "runtime_ms": 0.25
#     }
# ]
# with TemporaryDirectory() as temp_dir:

#     test_path = Path(temp_dir) / "test.csv"

#     save_records_to_csv(
#         test_records,
#         test_path
#     )

#     print("File exists:", test_path.exists())

#     with open(test_path, encoding="utf-8") as file:
#         reader = csv.DictReader(file)
#         loaded_records = list(reader)

#     print("Record count:", len(loaded_records))
#     print("Fields:", reader.fieldnames)

#     for record in loaded_records:
#         print(record)
# # 缺失数据不等于零

# - **列表推导式 `[ ... for ... ]` → 生成列表**
# - **字典推导式 `{key: value ... for ...}` → 生成字典**





# Task B2 — Metric Series Extraction
# 返回return weights, values
def extract_metric_series(
    records,
    algorithm,
    metric
):
    selected_records = [
        record
        for record in records
        if record["algorithm"] == algorithm
    ]
    selected_records.sort(
        key=lambda record: record["risk_weight"] # 在比较大小之前，对列表里每一个元素先跑一遍这个函数，拿函数返回的结果用来比
    ) # 默认从小到大,我们是要先后顺序的

    weights = []
    values = []
    for selected_record in selected_records:
        weights.append(selected_record["risk_weight"])
        value = selected_record[metric]
        if value is None: # 不可达路径
            value = math.nan # Not a Number # Matplotlib 遇到 NaN 时会在对应位置中断曲线，而不是将其绘制为零
        values.append(value)

    return weights, values    


weights, values = extract_metric_series(
    records,
    "A*",
    "expanded_count"
)
print("Weights:", weights)
print("Expanded:", values)

weights, values = extract_metric_series(
    small_records,
    "Dijkstra",
    "cumulative_risk"
)
print("Weights:", weights)
print("Risk:", values)


sample_records = [
    {
        "risk_weight": 10,
        "algorithm": "A*",
        "total_cost": 8
    },
    {
        "risk_weight": 0,
        "algorithm": "A*",
        "total_cost": 2
    },
    {
        "risk_weight": 5,
        "algorithm": "A*",
        "total_cost": None
    },
    {
        "risk_weight": 3,
        "algorithm": "BFS",
        "total_cost": 5
    }
]
weights, values = extract_metric_series(
    sample_records,
    "A*",
    "total_cost"
)
print(weights)
print(values)
print("Missing value:", math.isnan(values[1]))


# Task B3 — Sensitivity Curve Visualization    横坐标均为 Risk Weight

def plot_weight_sensitivity(
    records,
    output_path,
    title
):
    output_path = Path(output_path)
    output_path.parent.mkdir(
        parents=True,
        exist_ok=True
    )

    fig, axes = plt.subplots(
        2,
        3,
        figsize=(15, 9)
    )

    axes = axes.flatten()

    metrics = [
        ("path_length", "Path Length", "Steps"),
        ("cumulative_risk", "Cumulative Risk", "Risk score"),
        ("total_cost", "Total Cost", "Cost"),
        ("expanded_count", "Expanded Nodes", "Nodes"),
        ("runtime_ms", "Median Runtime", "Milliseconds")
    ]

    algorithms = ["BFS", "Dijkstra", "A*"]

    colors = {
        "BFS": "steelblue",
        "Dijkstra": "seagreen",
        "A*": "darkorange"
    }

    markers = {
        "BFS": "o",
        "Dijkstra": "s",
        "A*": "x"
    }

    line_styles = {
        "BFS": "-",
        "Dijkstra": "--",
        "A*": ":"
    }    

    for index, (metric, plot_title, ylabel) in enumerate(metrics): # 循环的时候**同时拿到【序号 index】和【里面的元素】**
        ax = axes[index]
        for algorithm in algorithms:
            weights, values = extract_metric_series(
                records,
                algorithm,
                metric
            )
            ax.plot( # 使用折线图
                weights,
                values,
                color=colors[algorithm],
                marker=markers[algorithm],
                linestyle=line_styles[algorithm],
                label=algorithm
            )        
        # 设置每张子图    
        ax.set_title(plot_title)
        ax.set_xlabel("Risk Weight(symlog)") # 类对数坐标
        ax.set_ylabel(ylabel)
        ax.legend()
        ax.grid(alpha=0.3)    

        # 处理横坐标
        ax.set_xscale(
            "symlog",
            linthresh=1
        )
    axes[5].axis("off")

    fig.suptitle(title, fontsize=16)
    fig.tight_layout(
        rect=[0, 0, 1, 0.95]
    )        
    fig.savefig(
        output_path,
        dpi=300,
        bbox_inches="tight"
    )
    print(f"Figure saved: {output_path}")
    plt.show()
    plt.close(fig)    



results_dir = Path(__file__).resolve().parent / "results"
plot_weight_sensitivity(
    small_records,
    results_dir / "small_map_weight_sensitivity.png",
    "MoonLab — Small Map Risk Weight Sensitivity"
)    


plot_weight_sensitivity(
    records,
    results_dir / "risk_weight_sensitivity.png",
    "MoonLab — Risk Weight Sensitivity Analysis"
)

save_records_to_csv(
    records,
    results_dir / "risk_weight_sensitivity.csv"
)

# 不同评价权重下的综合代价不能直接衡量路径优劣

# 维度	             研究目标
# Path Length	     移动效率
# Cumulative Risk	 路径风险评分
# Search Efficiency	 搜索计算量
# Runtime	         实际计算开销