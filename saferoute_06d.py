# Integration, Search Efficiency & Visualization
# 当多个算法都能够找到可行路线时，如何定量评价它们的 路径质量 和 搜索效率？

# Path Quality -- Path Length + Cumulative Risk + Total Cost 
# Search Efficiency -- Expanded Nodes + Runtime
# 一条路线的质量很好，不代表寻找这条路线的算法计算效率很高

# Expanded	已展开 -- 算法实际检查该节点的邻居
# 只有真正执行邻居遍历的节点，才计入 Expanded Nodes

# 过期记录出队时，不计入统计 
# 目标节点出队后立即终止，不计入统计 
# 起终点相同且合法时，展开节点数量为 0 
# 障碍物不计入统计

# 首先需要考虑算法的优化目标和解的质量，然后才是搜索效率！！！


# Task A — 修改三种算法，记录搜索过程
# # 特殊: 起点和终点必须要合法-->直接赋值为0
import random
from collections import deque
import heapq
import numpy as np
import matplotlib.pyplot as plt
from pathlib import Path
from matplotlib.colors import ListedColormap

# 希望在三个子图下方添加一个共享图例
from matplotlib.patches import Patch #创建色块图例
from matplotlib.lines import Line2D #Line2D 用于创建折线图例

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



# expanded_order 列表
# 保留坐标和顺序之后，我们不仅能够统计展开节点数量，还能够：
# - 绘制算法的搜索区域。
# - 分析搜索方向。
# - 比较不同算法的探索行为。
# - 在未来制作搜索动画

# 三个函数返回值改为：(path, search_cost, expanded_order)
# Algorithm	search_cost 的含义：
# BFS	最少移动步数
# Dijkstra	最低综合代价
# A*	最低综合代价
# 比较三种算法的综合代价时，仍然需要统一使用 evaluate_path()

# 成功找到路径	(path, search_cost, expanded_order)
# 起终点相同且合法	([start], 0, [])
# 非法起点或终点	(None, None, [])
# 搜索后目标不可达	(None, None, expanded_order)


# testing for task A
grid = [
    [0, 0, 0],
    [0, 0, 0]
]

risk_grid = [
    [0.8, 0.9, 0.1],
    [0.1, 0.1, 0.1]
]

start = (0, 0)
goal = (0, 2)
risk_weight = 5

path1, search_cost1, expanded_order1 = bfs_path(grid, start, goal)
_, _, cost1 = evaluate_path(path1, risk_grid, risk_weight)

path2, search_cost2, expanded_order2 = dijkstra_path(
    grid, risk_grid, start, goal, risk_weight
)
_, _, cost2 = evaluate_path(path2, risk_grid, risk_weight)

path3, search_cost, expanded_order3 = astar_path(
    grid, risk_grid, start, goal, risk_weight
)
_, _, cost3 = evaluate_path(path3, risk_grid, risk_weight)

print(f"BFS Expanded Nodes:{len(expanded_order1)} | Path length:{len(path1) - 1} | Total cost:{cost1}")
print(f"Dijkstra Expanded Nodes:{len(expanded_order2)} | Path length:{len(path2) - 1} | Total cost:{cost2}")
print(f"Astar Expanded Nodes:{len(expanded_order3)} | Path length:{len(path3) - 1} | Total cost:{cost3}")


# Task B — 统一算法评估接口

# import time

# start_time = time.perf_counter() # 返回的时间单位是秒
# result = sum(range(100000))
# end_time = time.perf_counter()

# elapsed_time = end_time - start_time
# runtime_ms = elapsed_time * 1000  # 可以转换为毫秒
# print(runtime_ms)

# 仅测量"路径规划函数"的执行时间!!!

# 为什么需要重复测量?
# 完全相同的代码，两次运行的时间也可能不同
# from statistics import median # Median（中位数）相比平均值，对少量异常偏大的时间测量更加不敏感
# times = [0.82, 0.85, 0.83, 1.91, 0.81]
# print(median(times))

# 本项目采用：
# - 每种算法预热运行一次，不计入统计。
# - 正式重复运行 30 次。
# - 计算 30 次运行时间的中位数。
# - 单位为毫秒。


# 学习使用函数作为另一个函数的参数 -- Function as an Argument
# def square(x):
#     return x * x

# def calculate(func, value):
#     result = func(value)
#     return result

# print(calculate(square, 5))
# 传入的是函数 square 本身

# *args
# def add(a, b):
#     return a + b

# parameters = (3, 5)

# print(add(*parameters))
# # *parameters 将元组中的两个元素解包，并作为两个位置参数传入函数





# planner：路径规划函数。
# args：传入路径规划函数的参数元组。
# repeats：重复测量次数。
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

# return path, search_cost, expanded_order, median_runtime
# 路径和展开顺序可以取最后一次运行的结果

# bfs_result = benchmark_algorithm(
#     bfs_path,
#     (grid, start, goal)
# )

# dijkstra_result = benchmark_algorithm(
#     dijkstra_path,
#     (grid, risk_grid, start, goal, risk_weight)
# )

# astar_result = benchmark_algorithm(
#     astar_path,
#     (grid, risk_grid, start, goal, risk_weight)
# )

# print(f"BFS runtime:{bfs_result[-1]}")
# print(f"Dijkstra runtime:{dijkstra_result[-1]}")
# print(f"Astar runtime:{astar_result[-1]}")
















# Task C — 在原有20×20地图上完成公平对照实验

rows = 20
cols = 20

obstacle_probability = 0.2

obstacle_seed = 42
risk_seed = 43

start = (0, 0)
goal = (19, 19)

risk_weight = 5
 

grid = generate_grid(rows, cols, obstacle_probability, obstacle_seed)
risk_grid = generate_risk_grid(grid, risk_seed )

results = {} # results 字典也一定存在

# return (path_length, cumulative_risk, total_cost)  
bfs_result = benchmark_algorithm(
    bfs_path,
    (grid, start, goal)
)
if bfs_result[0] is not None:
    path_length_bfs, cumulative_risk_bfs, cost_bfs = evaluate_path(bfs_result[0], risk_grid, risk_weight)
    results["BFS"] = { # # 嵌套字典来存储三种算法的实验结果
        "path": bfs_result[0],
        "expanded_order": bfs_result[2],
        "path_length": path_length_bfs,
        "cumulative_risk": cumulative_risk_bfs,
        "total_cost": cost_bfs,
        "expanded_count": len(bfs_result[2]),
        "runtime_ms": bfs_result[-1]
    }


dijkstra_result = benchmark_algorithm(
    dijkstra_path,
    (grid, risk_grid, start, goal, risk_weight)
)
if dijkstra_result[0] is not None:
    path_length_dijkstra, cumulative_risk_dijkstra, cost_dijkstra = evaluate_path(dijkstra_result[0], risk_grid, risk_weight)
    results["Dijkstra"] = {
        "path": dijkstra_result[0],
        "expanded_order": dijkstra_result[2],
        "path_length": path_length_dijkstra,
        "cumulative_risk": cumulative_risk_dijkstra,
        "total_cost": cost_dijkstra,
        "expanded_count": len(dijkstra_result[2]),
        "runtime_ms": dijkstra_result[-1]
    }


astar_result = benchmark_algorithm(
    astar_path,
    (grid, risk_grid, start, goal, risk_weight)
)
if astar_result[0] is not None:
    path_length_astar, cumulative_risk_astar, cost_astar = evaluate_path(astar_result[0], risk_grid, risk_weight)
    results["A*"] = {
        "path": astar_result[0],
        "expanded_order": astar_result[2],
        "path_length": path_length_astar,
        "cumulative_risk": cumulative_risk_astar,
        "total_cost": cost_astar,
        "expanded_count": len(astar_result[2]),
        "runtime_ms": astar_result[-1]
    }


# 曼哈顿距离忽略了不少实际剩余代价。虽然它仍然满足可采纳性和一致性，但有可能提供相对较弱的搜索引导
# A* 的效率优势与启发式函数的信息量、地形条件、风险权重和排序规则都有关


# 断言：assert 2 + 3 == 5
# 如果条件正确，程序继续运行；如果条件错误，就会抛出 AssertionError

import math
from copy import deepcopy

# Integrated Testing — Task A, B & C
def run_abc_tests():

    # 测试辅助函数：在相同条件下运行三个算法
    def run_three(g, rg, s, t, w):
        return {
            "BFS": bfs_path(g, s, t),
            "Dijkstra": dijkstra_path(g, rg, s, t, w),
            "A*": astar_path(g, rg, s, t, w)
        }

    # 测试辅助函数：验证实际路径、代价和展开节点
    def check_path(
        name, result, g, rg, s, t, w,
        expected_steps, expected_cost, expected_expanded
    ):
        path, search_cost, expanded = result[:3] # `result[0:3]`，最终拿到的是索引为 `0、1、2` 的三个元素 -- **左闭右开**

        # 1. 路径存在，起终点正确
        assert path is not None, name # assert 条件, 错误提示信息
        assert path[0] == s, name
        assert path[-1] == t, name

        # 2. 所有路径及展开节点均合法
        for position in path + expanded: # 两个列表用 `+` 会直接**拼接合并**成一个新列表
            assert is_valid_position(g, position), name

        # 3. 路径必须连续，每次只移动一格
        for a, b in zip(path, path[1:]):
            distance = (
                abs(a[0] - b[0])
                + abs(a[1] - b[1])
            )
            assert distance == 1, name

        # 4. 独立评价路径
        steps, risk, total = evaluate_path(path, rg, w)

        assert steps == expected_steps, name
        assert math.isclose(total, expected_cost), name

        # 5. 检查算法自身返回的 search_cost
        if name == "BFS":
            assert search_cost == steps, name
        else:
            assert math.isclose(search_cost, total), name

        # 6. 检查展开节点
        assert len(expanded) == expected_expanded, name
        assert t not in expanded, name
        assert len(expanded) == len(set(expanded)), name # 自动去重：如果列表里有重复的坐标，转成集合后只会保留一份


    # ----------------------------------------------
    # T01: 2×3 小型地图
    # ----------------------------------------------

    small_grid = [
        [0, 0, 0],
        [0, 0, 0]
    ]

    small_risk = [
        [0.8, 0.9, 0.1],
        [0.1, 0.1, 0.1]
    ]

    small_results = run_three(
        small_grid, small_risk, (0, 0), (0, 2), 5
    )

    # 预期：步数、综合代价、展开数量
    small_expected = {
        "BFS": (2, 7.0, 3),
        "Dijkstra": (4, 6.0, 5),
        "A*": (4, 6.0, 4)
    }

    for name, expected in small_expected.items():
        check_path(
            name, small_results[name],
            small_grid, small_risk,
            (0, 0), (0, 2), 5,
            *expected
        )

    print("T01 PASS: Small-map search results")


    # ----------------------------------------------
    # T02: 起终点相同
    # ----------------------------------------------

    same_results = run_three(
        small_grid, small_risk, (0, 0), (0, 0), 5
    )

    for name, result in same_results.items():
        assert result == ([(0, 0)], 0, []), name

    print("T02 PASS: Start equals goal")


    # ----------------------------------------------
    # T03: 非法起终点
    # ----------------------------------------------

    blocked_grid = [
        [0, 1, 0],
        [0, 1, 0]
    ]

    blocked_risk = [
        [0.1, 1.0, 0.1],
        [0.2, 1.0, 0.2]
    ]

    invalid_cases = [
        ((-1, 0), (0, 2)),  # 起点越界
        ((0, 0), (2, 2)),   # 终点越界
        ((0, 1), (0, 2)),   # 起点为障碍物
        ((0, 0), (0, 1)),   # 终点为障碍物
        ((0, 1), (0, 1))    # 同一个障碍物
    ]

    for s, t in invalid_cases:
        invalid_results = run_three(
            blocked_grid, blocked_risk, s, t, 5
        )

        for name, result in invalid_results.items():
            assert result == (None, None, []), name

    print("T03 PASS: Invalid positions")


    # ----------------------------------------------
    # T04: 目标不可达，但保留展开记录
    # ----------------------------------------------

    blocked_results = run_three(
        blocked_grid, blocked_risk, (0, 0), (0, 2), 5
    )

    for name, result in blocked_results.items():
        assert result == (
            None, None, [(0, 0), (1, 0)]
        ), name

    print("T04 PASS: Unreachable goal")


    # ----------------------------------------------
    # T05: A* 过期记录不重复计入展开节点
    # ----------------------------------------------

    stale_grid = [
        [0, 0, 0, 0],
        [0, 0, 0, 0],
        [0, 0, 0, 0]
    ]

    stale_risk = [
        [0.75, 0.75, 0.25, 0.25],
        [0.25, 0.00, 0.25, 0.25],
        [0.00, 0.50, 0.00, 0.75]
    ]

    path, cost, expanded = astar_path(
        stale_grid, stale_risk, (0, 0), (2, 3), 4
    )

    assert math.isclose(cost, 10.0)
    assert expanded.count((0, 2)) == 1
    assert (2, 3) not in expanded

    print("T05 PASS: Stale-entry expansion counting")


    # ----------------------------------------------
    # T06: Benchmark 调用次数及返回结构
    # ----------------------------------------------

    calls = []

    def dummy_planner(position):
        calls.append(position)
        return ([position], 0, [])

    path, cost, expanded, runtime = benchmark_algorithm(
        dummy_planner,
        ((0, 0),),
        repeats=30
    )

    # 1 次预热 + 30 次正式运行
    assert len(calls) == 31

    assert path == [(0, 0)]
    assert cost == 0
    assert expanded == []
    assert math.isfinite(runtime)
    assert runtime >= 0

    print("T06 PASS: Benchmark warm-up and repetitions")


    # ----------------------------------------------
    # T07: 测试原有20×20地图
    # ----------------------------------------------

    assert len(grid) == 20
    assert all(len(row) == 20 for row in grid)
    assert sum(sum(row) for row in grid) == 72

    assert grid == generate_grid(20, 20, 0.2, 42)
    assert risk_grid == generate_risk_grid(grid, 43)

    print("T07 PASS: Reproducible terrain")


    # ----------------------------------------------
    # T08: 三算法正式实验结果验证
    # ----------------------------------------------

    benchmark_results = {
        "BFS": bfs_result,
        "Dijkstra": dijkstra_result,
        "A*": astar_result
    }

    expected_results = {
        "BFS": (38, 135.37028917589123, 327),
        "Dijkstra": (38, 109.73166821782459, 326),
        "A*": (38, 109.73166821782459, 325)
    }

    for name, expected in expected_results.items():
        check_path(
            name, benchmark_results[name],
            grid, risk_grid, start, goal, 5,
            *expected
        )

    assert math.isclose(
        dijkstra_result[1],
        astar_result[1]
    )

    print("T08 PASS: 20x20 benchmark results")


    # ----------------------------------------------
    # T09: results 字典数据完整性
    # ----------------------------------------------

    assert set(results.keys()) == {
        "BFS", "Dijkstra", "A*"
    }

    for name, result in benchmark_results.items():

        path, search_cost, expanded, runtime_ms = result

        steps, risk, cost = evaluate_path(
            path, risk_grid, 5
        )

        data = results[name]

        assert data["path"] == path
        assert data["expanded_order"] == expanded
        assert data["path_length"] == steps
        assert math.isclose(data["cumulative_risk"], risk)
        assert math.isclose(data["total_cost"], cost)
        assert data["expanded_count"] == len(expanded)
        assert data["runtime_ms"] == runtime_ms
        assert math.isfinite(runtime_ms)
        assert runtime_ms >= 0

    print("T09 PASS: Results dictionary")


    # ----------------------------------------------
    # T10: 风险权重为0的补充对照
    # ----------------------------------------------

    grid_before = deepcopy(grid)
    risk_before = deepcopy(risk_grid)

    zero_results = run_three(
        grid, risk_grid, start, goal, 0
    )

    zero_expected = {
        "BFS": (38, 38.0, 327),
        "Dijkstra": (38, 38.0, 327),
        "A*": (38, 38.0, 228)
    }

    print("\nRisk Weight = 0")

    for name, expected in zero_expected.items():

        result = zero_results[name]

        check_path(
            name, result,
            grid, risk_grid, start, goal, 0,
            *expected
        )

        path, cost, expanded = result

        print(
            f"{name}: "
            f"Length={len(path) - 1} | "
            f"Cost={cost:.2f} | "
            f"Expanded={len(expanded)}"
        )

    print("T10 PASS: Zero risk-weight comparison")


    # ----------------------------------------------
    # T11: 原始地图未被修改
    # ----------------------------------------------

    assert grid == grid_before
    assert risk_grid == risk_before

    print("T11 PASS: Input maps unchanged")


    # ----------------------------------------------
    # 正式实验结果输出
    # ----------------------------------------------

    print("\n" + "=" * 70)
    print("MoonLab - Algorithm Performance Comparison")
    print("Map: 20x20 | Obstacle Seed: 42 | Risk Seed: 43")
    print("Risk Weight: 5")
    print("=" * 70)

    for name, data in results.items():

        print(f"\n{name}")
        print(f"Path length:     {data['path_length']}")
        print(f"Cumulative risk: {data['cumulative_risk']:.4f}")
        print(f"Total cost:      {data['total_cost']:.4f}")
        print(f"Expanded nodes:  {data['expanded_count']}")
        print(f"Runtime (ms):    {data['runtime_ms']:.6f}")

    print("\n" + "=" * 70)
    print("SUMMARY: 11/11 tests passed")
    print("=" * 70)


# 执行全部综合测试
print("\n--- Task A, B & C Integrated Testing ---")

run_abc_tests()





# Task D — 三算法可视化



# 绘制风险地图 + 绘制路径
# 返回 imshow() 产生的图像对象,供外部函数创建共享颜色条
def draw_path_on_map(ax, grid, risk_grid, path, title):
    grid_array = np.array(grid)
    risk_array = np.array(risk_grid)
    obstacle_mask = (grid_array == 1)
    masked_risk = np.ma.masked_where( # 打上掩码标记
        obstacle_mask,
        risk_array
    )    
    cmap = plt.get_cmap("RdYlGn_r").copy() # 连续渐变 colormap（红→黄→绿反向）
    cmap.set_bad(color="dimgray")
    image = ax.imshow(
        masked_risk,
        cmap = cmap, #colormap
        vmin = 0, # 风险值0对应配色的最左端(value min)
        vmax = 1,
        origin="upper" #否则就象坐标系一样
    )    

    # 折线绘制机器人路线
    path_rows = []
    path_cols = []

    for r, c in path: # 如果path is None，这里就会报错
        path_rows.append(r)
        path_cols.append(c)
        
    ax.plot(
    path_cols, # x,不要弄错，这里很容易错
    path_rows, # y
    color = "royalblue",
    marker = "o", # 每一个路径点画一个圆圈标记(每个轨迹点的形状)
    linewidth = 2,
    label = f"{title} Rover Path" # 这条线的名字
    )    

    # 标记起点和终点
    ax.scatter(
    path_cols[0],
    path_rows[0],
    color = "black", 
    s = 100, #点的大小
    label = "Start",
    zorder = 3 # 控制图层顺序: imshow 0 ; plot 1; 这里设置为3
    )

    ax.scatter(
    path_cols[-1],
    path_rows[-1],
    color = "#ff3333", # 亮红
    s = 100, #点的大小
    label = "End",
    zorder = 3 # 控制图层顺序: imshow 0 ; plot 1; 这里设置为3
    )

    # 添加标题、坐标轴和图例
    ax.set_title(title)

    ax.set_xlabel("Column")
    ax.set_ylabel("Row") 

    ax.set_xticks(range(len(masked_risk[0]))) #range(n)生成从 0 开始、到 n-1 的整数序列：0,1,2,...,n-1
    ax.set_yticks(range(len(masked_risk)))

    ax.legend()
    # plt.tight_layout() # 自动调整边距，防止标题、标签被截断 -- 全局版

    return image # 因为要共享颜色条

# 绘制完整路径对照图
def visualize_path_comparison(
    grid, risk_grid, bfs_result, dijkstra_result, astar_result 
):
    if bfs_result is None or dijkstra_result is None or astar_result is None:
        print("No valid path available for comparison.")
        return 

    else:    
        fig, axes = plt.subplots(1, 3, figsize=(18, 7), constrained_layout=True) # constrained_layout=True 可以帮助自动调整子图和颜色条的位置

        image_1 = draw_path_on_map(axes[0], grid, risk_grid, bfs_result, "BFS")
        image_2 = draw_path_on_map(axes[1], grid, risk_grid, dijkstra_result, "Dijkstra")
        image_3 = draw_path_on_map(axes[2], grid, risk_grid, astar_result , "A*")

        # 添加共享的风险颜色条
        fig.colorbar(image_1, ax = axes, label = "Risk Score") # **颜色条是配套这一组子图的，让 matplotlib 自动安排位置，不要只属于单独某一个 ax**

        # 添加整张图片的总标题
        fig.suptitle("MoonLab — Lunar Rover SafeRoute\nBFS vs. Risk-Aware Dijkstra vs. A*")

        # 保存图片
        output = Path(__file__).parent / "results" / "bfs_dijkstra_astar_comparison.png" #__file__：Python 内置变量，代表当前这个 `.py` 文件的路径
        output.parent.mkdir(exist_ok=True)
        fig.savefig(output, dpi=300) #要在plt.show()之前保存，否则有时候会存空白;每次savefig都会覆盖同名旧文件
        print("Figure saved:", output) #output这里，是一个 pathlib.Path 路径对象

        plt.show()    

visualize_path_comparison(grid, risk_grid, bfs_result[0], dijkstra_result[0], astar_result[0])

# 新知识：离散颜色映射 ListedColormap
# 之前风险热力图使用连续颜色映射，因为风险是连续数值

# 但搜索区域不是连续数值，而是不同的类别
# 0	未展开的可通行格子	Whitesmoke
# 1	已展开格子	Lightblue
# 2	障碍物	Dimgray


def generate_search_grid(grid, expanded_order):
    r = len(grid)
    c = len(grid[0])

    new_grid = [[0 for _ in range(c)] for _ in range(r)]
    for r_num in range(r):
        for c_num in range(c):
            if grid[r_num][c_num] == 1:
                new_grid[r_num][c_num] = 2
            elif (r_num, c_num) in expanded_order:
                new_grid[r_num][c_num] = 1
    return new_grid            

search_grid_bfs = generate_search_grid(grid, bfs_result[2])
search_grid_dijkstra = generate_search_grid(grid, dijkstra_result[2])
search_grid_astar = generate_search_grid(grid, astar_result[2])



def draw_path_on_searchmap(ax, search_grid, path, title):
    search_cmap = ListedColormap([
        "whitesmoke",
        "lightblue",
        "dimgray"
    ])    

    ax.imshow(
        search_grid,
        cmap = search_cmap, #colormap
        vmin = 0, # 风险值0对应配色的最左端(value min)
        vmax = 2,
        origin="upper" #否则就象坐标系一样
    )    

    # 折线绘制机器人路线
    path_rows = []
    path_cols = []

    for r, c in path: # 如果path is None，这里就会报错
        path_rows.append(r)
        path_cols.append(c)
        
    ax.plot(
    path_cols, # x,不要弄错，这里很容易错
    path_rows, # y
    color = "royalblue",
    marker = "o", # 每一个路径点画一个圆圈标记(每个轨迹点的形状)
    linewidth = 2,
    label = f"{title} Rover Path" # 这条线的名字
    )    

    # 标记起点和终点
    ax.scatter(
    path_cols[0],
    path_rows[0],
    color = "black", 
    s = 100, #点的大小
    label = "Start",
    zorder = 3 # 控制图层顺序: imshow 0 ; plot 1; 这里设置为3
    )

    ax.scatter(
    path_cols[-1],
    path_rows[-1],
    color = "#ff3333", # 亮红
    s = 100, #点的大小
    label = "End",
    zorder = 3 # 控制图层顺序: imshow 0 ; plot 1; 这里设置为3
    )

    # 添加标题、坐标轴和图例
    count = results[title]["expanded_count"]
    ax.set_title(f"{title} Expanded Nodes:{count}")

    ax.set_xlabel("Column")
    ax.set_ylabel("Row") 

    ax.set_xticks(range(len(search_grid[0]))) #range(n)生成从 0 开始、到 n-1 的整数序列：0,1,2,...,n-1
    ax.set_yticks(range(len(search_grid)))

    


def visualize_searchpath_comparison(
    search_grid, bfs_result, dijkstra_result, astar_result
):
    # 检查三条路径是否均有效
    if any(path is None for path in (
        bfs_result, dijkstra_result, astar_result
    )):
        print("No valid path available for comparison.")
        return

    fig, axes = plt.subplots(
        1, 3,
        figsize=(18, 7)
    )

    # 手动调整布局，为底部共享图例留出空间
    fig.subplots_adjust(
        left=0.045,
        right=0.985,
        top=0.86,
        bottom=0.16,
        wspace=0.22
    )

    draw_path_on_searchmap(
        axes[0], search_grid[0], bfs_result, "BFS"
    )

    draw_path_on_searchmap(
        axes[1], search_grid[1], dijkstra_result, "Dijkstra"
    )

    draw_path_on_searchmap(
        axes[2], search_grid[2], astar_result, "A*"
    )

    fig.suptitle(
        "MoonLab — Search Space Comparison\n"
        "Black: Start | Red: Goal"
    )

    # 创建四种共享图例
    legend_handles = [
        Patch(
            facecolor="lightblue",
            edgecolor="gray",
            label="Expanded"
        ),

        Patch(
            facecolor="dimgray",
            edgecolor="gray",
            label="Obstacle"
        ),

        Patch(
            facecolor="whitesmoke",
            edgecolor="gray",
            label="Unexpanded"
        ),

        Line2D(
            [0], [0],
            color="royalblue",
            marker="o",
            linewidth=2,
            label="Rover Path"
        )
    ]

    # 整张图片的共享图例
    fig.legend(
        handles=legend_handles,
        loc="lower center",
        bbox_to_anchor=(0.5, 0.035),
        ncol=4,
        frameon=False
    )

    # 保存图片
    output = (
        Path(__file__).parent
        / "results"
        / "bfs_dijkstra_astar_search.png"
    )

    output.parent.mkdir(exist_ok=True)

    fig.savefig(output, dpi=300)

    print("Figure saved:", output)

    plt.show()
  

search_grid_all = [search_grid_bfs, search_grid_dijkstra, search_grid_astar]   
visualize_searchpath_comparison(search_grid_all, bfs_result[0], dijkstra_result[0], astar_result[0])





# Task D3 — Algorithm Metrics Comparison
# 五项指标对照图

def visualize_metrics_comparison(results):

    algorithms = ["BFS", "Dijkstra", "A*"]

    # 安全检查：确保三个算法均有有效结果
    if any(
        name not in results
        or results[name].get("path") is None
        for name in algorithms
    ):
        print("No valid metrics available for comparison.")
        return

    # 三种算法使用固定颜色
    colors = [
        "steelblue",
        "seagreen",
        "darkorange"
    ]

    # 指标配置：
    # 字典键名、子图标题、纵轴名称、数值格式
    metrics = [
        (
            "path_length",
            "Path Length",
            "Steps",
            ".0f"
        ),
        (
            "cumulative_risk",
            "Cumulative Risk",
            "Risk score sum",
            ".2f"
        ),
        (
            "total_cost",
            "Total Cost",
            "Cost",
            ".2f"
        ),
        (
            "expanded_count",
            "Expanded Nodes",
            "Nodes",
            ".0f"
        ),
        (
            "runtime_ms",
            "Median Runtime",
            "Milliseconds (ms)",
            ".4f"
        )
    ]

    # 创建2×3布局
    fig, axes = plt.subplots(
        2, 3,
        figsize=(15, 9),
        constrained_layout=True
    )

    # 将二维子图数组转换为一维
    axes = axes.flatten()

    # 依次绘制五项指标
    for ax, (key, title, ylabel, fmt) in zip(
        axes, metrics
    ):

        # 从results字典提取真实实验数据
        values = [
            results[name][key]
            for name in algorithms
        ]

        # 绘制柱状图
        bars = ax.bar(
            algorithms,
            values,
            color=colors
        )

        ax.set_title(title)
        ax.set_ylabel(ylabel)

        # 纵轴从0开始，并为柱顶标签预留空间
        ax.set_ylim(
            0,
            max(values) * 1.18
            if max(values) > 0 else 1
        )

        # 在柱子顶部显示实际数值
        ax.bar_label(
            bars,
            labels=[
                format(value, fmt)
                for value in values
            ],
            padding=3
        )

        # 添加浅色水平网格线
        ax.grid(axis="y", alpha=0.2)
        ax.set_axisbelow(True)

    # 第六张子图不使用
    axes[5].axis("off")

    fig.suptitle(
        "MoonLab — Algorithm Performance Comparison",
        fontsize=16
    )

    # 保存图片
    output = (
        Path(__file__).parent
        / "results"
        / "bfs_dijkstra_astar_metrics.png"
    )

    output.parent.mkdir(exist_ok=True)

    fig.savefig(output, dpi=300)

    print("Figure saved:", output)

    plt.show()


# 执行五项指标可视化
visualize_metrics_comparison(results)


# 函数调用、数值计算、三元组构造以及可能出现的额外队列记录，都存在一定计算开销
# 运行时间 != 展开节点数量
# 当前曼哈顿启发式函数对风险信息利用不足

# 




