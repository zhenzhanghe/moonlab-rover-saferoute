# Integration & Visualization 系统集成

# 任务1
# Integration — 算法与环境集成
# 生成统一的 20×20 地图，运行 BFS 和 Dijkstra，计算实验指标

# 任务2
# Path Visualization — 路径可视化
# 学习 Matplotlib 子图，在相同风险地图上并排展示两种算法的路径

# 任务3
# Metrics Visualization — 指标可视化
# 绘制路径长度、累计风险和综合代价对照柱状图

# bfs_dijkstra_comparison.png
# bfs_dijkstra_metrics.png

# BFS 不使用风险来规划路径，并不意味着评价 BFS 路径时应该把风险权重设置为 0
# ** 唯一需要比较的核心变量是：路径规划算法

import random
from collections import deque
import numpy as np
import matplotlib.pyplot as plt
from pathlib import Path
import math


# # 特殊: 起点和终点必须要合法-->直接赋值为0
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

import heapq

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

# 编写一个函数，让机器人能够评价一条已经存在(合法)的路径
# 返回三个值组成的元组: (path_length, cumulative_risk, total_cost)
# 如果 path is None，直接返回 None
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
        return (None, None)

    elif (start == goal) and (is_valid_position(grid, start)):
        return ([start], 0)

    else:
        distances = {}
        parent = {}
        priority_queue = []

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
                return (path, total_cost)

            current_row, current_col = current
            for neighbor in get_neighbors(grid, current_row, current_col):
                neighbor_row, neighbor_col = neighbor
                move_cost = 1 + risk_weight * risk_grid[neighbor_row][neighbor_col]
                relax(current, neighbor, move_cost, distances, parent, priority_queue)

        return (None, None)   # 目标不可达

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
        return None
    elif start == goal:
        final_path = [start]
        return final_path
    else: # 找到路线：返回完整路径列表 or 无可达路线：返回 None -->包含在 reconstruct_path 函数里了
        
        #2. 初始化 queue、visited、parent三个数据容器
        queue = deque()
        queue.append(start)
        visited = set()
        visited.add(start)
        parent = {start: None}

        # 3. 执行 BFS 搜索
        while queue:
            head = queue.popleft()
            if head == goal:
                break #结束当前整个循环，而不是结束单次迭代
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
        return final_path      



# D1 — Integration（系统集成）

grid = generate_grid(20, 20, 0.2, 42)
risk_grid = generate_risk_grid(grid, 43)

start = (0, 0)
goal = (19, 19)
risk_weight = 5


bfs_result = bfs_path(grid, start, goal)

dijkstra_result, dijkstra_cost = dijkstra_path(
    grid, risk_grid, start, goal, risk_weight
)


bfs_metrics = evaluate_path(bfs_result, risk_grid, risk_weight)
dijkstra_metrics = evaluate_path(dijkstra_result, risk_grid, risk_weight)

if dijkstra_metrics is not None:
    print(
        "Dijkstra cost consistent:",
        math.isclose(dijkstra_cost, dijkstra_metrics[2])
    ) # 验证搜索过程中计算的累计代价与最终路径评价得到的代价一致

# 两种算法的路径长度竟然完全相同，都是 38 步
print(bfs_metrics)
print(dijkstra_metrics)


# D2 — Path Visualization（路径对照图）

# 两个算法放在同一张图片中进行对照
# fig, axes = plt.subplots(1, 2, figsize=(12, 6))
# # 1	一行子图
# # 2	两列子图
# # figsize	整张图片(画布)的尺寸
# # fig	整张画布
# # axes	子图对象组成的数组

# # example
# import matplotlib.pyplot as plt

# fig, axes = plt.subplots(1, 2, figsize=(10, 4))

# axes[0].plot([1, 2, 3], [1, 2, 3]) # `axes[0]`（左边第一张） ;  .plot(x数组, y数组)
# axes[0].set_title("Left Plot") # 给这个子图设置小标

# axes[1].plot([1, 2, 3], [3, 2, 1])
# axes[1].set_title("Right Plot")

# fig.suptitle("Subplots Demo") # 画布总标题（大标题）

# plt.show()

# 绘图函数改写：也即 plt --> axes[你正在操作的]
# plt.imshow()	ax.imshow()
# plt.plot()	ax.plot()
# plt.scatter()	ax.scatter()

# plt.title()	ax.set_title()
# plt.xlabel()	ax.set_xlabel()
# plt.ylabel()	ax.set_ylabel()
# plt.xticks()	ax.set_xticks()
# plt.yticks()	ax.set_yticks()

# plt.legend()	ax.legend()
# plt.savefig()	fig.savefig()

# task 1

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
    cmap = plt.get_cmap("RdYlGn_r").copy()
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

# ax（子图容器）
# ├─ image 对象（imshow 底图）
# ├─ plot 折线对象（路径）
# ├─ scatter 散点对象（起点/终点）
# └─ 标题、坐标轴、图例等标注属性

# 显示子图？ -- 最后一起plt.show即可

# 绘制完整路径对照图
def visualize_path_comparison(
    grid, risk_grid, bfs_result, dijkstra_result
):
    if bfs_result is None or dijkstra_result is None:
        print("No valid path available for comparison.")
        return 

    else:    
        fig, axes = plt.subplots(1, 2, figsize=(14, 7), constrained_layout=True) # constrained_layout=True 可以帮助自动调整子图和颜色条的位置

        image_1 = draw_path_on_map(axes[0], grid, risk_grid, bfs_result, "BFS")
        image_2 = draw_path_on_map(axes[1], grid, risk_grid, dijkstra_result, "Dijkstra")

        # 添加共享的风险颜色条
        fig.colorbar(image_1, ax = axes, label = "Risk Score") # **颜色条是配套这一组子图的，让 matplotlib 自动安排位置，不要只属于单独某一个 ax**

        # 添加整张图片的总标题
        fig.suptitle("MoonLab — Lunar Rover SafeRoute\nBFS vs. Risk-Aware Dijkstra")

        # 保存图片
        output = Path(__file__).parent / "results" / "bfs_dijkstra_comparison.png" #__file__：Python 内置变量，代表当前这个 `.py` 文件的路径
        output.parent.mkdir(exist_ok=True)
        fig.savefig(output, dpi=300) #要在plt.show()之前保存，否则有时候会存空白;每次savefig都会覆盖同名旧文件
        print("Figure saved:", output) #output这里，是一个 pathlib.Path 路径对象

        plt.show()    

visualize_path_comparison(grid, risk_grid, bfs_result, dijkstra_result)


# D3 — Metrics Visualization（指标可视化）
# 统计图展示两种算法的性能差异
# # --1 bar chart
# algorithms = ["BFS", "Dijkstra"]
# costs = [135.37, 109.73]

# plt.bar(
#     algorithms,
#     costs,
#     color=["steelblue", "seagreen"]
# )

# plt.ylabel("Total Cost")
# plt.title("Algorithm Cost Comparison")

# plt.show()

# # --2 为柱状图添加数值标签
# bars = ax.bar(algorithms, costs)
# ax.bar_label(bars, fmt="%.2f") # fmt="%.2f" 表示将标签显示为两位小数

# 将三个指标分别绘制为三个子图：
# 1. Path Length。
# 2. Cumulative Risk。
# 3. Total Cost。

def visualize_metrics_comparison(
    bfs_metrics, dijkstra_metrics
):
    # 新增：不可达路径的指标安全保护
    if bfs_metrics is None or dijkstra_metrics is None:
        print("No valid metrics available for comparison.")
        return
    
    fig, axes = plt.subplots(
        1,
        3,
        figsize = (14, 6),
        constrained_layout=True
    )

    path_length_bfs, cumulative_risk_bfs, total_cost_bfs = bfs_metrics # None 是不能进行元组解包的
    path_length_dijkstra, cumulative_risk_dijkstra, total_cost_dijkstra = dijkstra_metrics # None 是不能进行元组解包的
    algorithms = ["BFS", "Dijkstra"]
    Path_Length = [path_length_bfs, path_length_dijkstra]
    Cumulative_Risk = [cumulative_risk_bfs, cumulative_risk_dijkstra]
    Total_Cost = [total_cost_bfs, total_cost_dijkstra]

    bars_0 = axes[0].bar(
        algorithms,
        Path_Length,
        color=["steelblue", "seagreen"]
    )
    axes[0].bar_label(bars_0, fmt="%.2f")
    axes[0].set_title("Path Length")


    bars_1 = axes[1].bar(
        algorithms,
        Cumulative_Risk,
        color=["steelblue", "seagreen"]
    )
    axes[1].set_title("Cumulative Risk")
    axes[1].bar_label(bars_1, fmt="%.2f")


    bars_2 = axes[2].bar(
        algorithms,
        Total_Cost,
        color=["steelblue", "seagreen"]
    )    
    axes[2].set_title("Total Cost")
    axes[2].bar_label(bars_2, fmt="%.2f")

    fig.suptitle("MoonLab · Algorithm Metrics Comparison")

    output = Path(__file__).parent / "results" / "bfs_dijkstra_metrics.png" #__file__：Python 内置变量，代表当前这个 `.py` 文件的路径
    output.parent.mkdir(exist_ok=True)
    fig.savefig(output, dpi=300) #要在plt.show()之前保存，否则有时候会存空白;每次savefig都会覆盖同名旧文件
    print("Figure saved:", output) #output这里，是一个 pathlib.Path 路径对象

    plt.show()    

# 检查是否具备有效的对照实验数据
if bfs_metrics is None or dijkstra_metrics is None:
    print("No valid metrics available for comparison.")
else:
    visualize_metrics_comparison(bfs_metrics, dijkstra_metrics)
    # 实验结果分析
    # 后面我们会增加地图数量、随机种子和风险权重，开展更系统的实验
    if bfs_metrics[0] == 0:
        print("Risk reduction: N/A (zero baseline)")
    else:
        length_increase = (dijkstra_metrics[0] - bfs_metrics[0]) / dijkstra_metrics[0]
        print(f"Dijkstra算法相比于BFS算法,移动步数增加:{length_increase:.2%}")


    if bfs_metrics[1] == 0:
        print("Risk reduction: N/A (zero baseline)")
    else:    
        risk_reduction = (bfs_metrics[1] - dijkstra_metrics[1]) / bfs_metrics[1]
        print(f"Dijkstra算法相比于BFS算法,累计风险下降:{risk_reduction:.2%}")

    if bfs_metrics[2] == 0:  
        print("Risk reduction: N/A (zero baseline)")  
    else:    
        cost_reduction = (bfs_metrics[2] - dijkstra_metrics[2]) / bfs_metrics[2]  
        print(f"Dijkstra算法相比于BFS算法,综合代价下降:{cost_reduction:.2%}")

# # 临时测试：不可达路径对应的指标
# visualize_metrics_comparison(None, None)

# # 临时测试：只有一个算法返回有效指标
# visualize_metrics_comparison(
#     (38, 19.4741, 135.3703),
#     None
# )

# visualize_metrics_comparison(
#     None,
#     (38, 14.3463, 109.7317)
# )
