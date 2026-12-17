# Dijkstra Path Reconstruction & Functional Testing

# 月球车将真正具备在已知二维风险地图中，自主规划最低累计代价路线的能力
# 增加目标、提前终止、路径回溯
# 直接调用的路径规划接口

# --1 提前终止
# 当目标节点以有效的最低累计代价从“优先队列”出队时，才结束搜索 eg.[(2, 'A'), (5, 'G')] --> [(3, 'G'), (5, 'G')]   (3, 'G')出列即可
# 因为最小堆是最小的在最开头，边都是非负的，所以这么做是对的

# 先过滤过期记录，再判断是否到达目标


# --2 路径回溯
# Dijkstra 与 BFS 的路径回溯原理是完全相同的

# --3 工程规定(返回值)
# def dijkstra_path(grid, risk_grid, start, goal, risk_weight):
# 始终返回一个由两个元素组成的元组： -- 这样函数的返回结构始终一致，调用者无论搜索成功与否，都可以安全地使用元组解包
# 成功找到路径	(path, total_cost)
# 目标不可达	(None, None)
# 起点非法	(None, None)
# 终点非法	(None, None)
# 起点与终点相同且合法	([start], 0)


# --4 算法进行交叉验证(应当一致)
# dijkstra_path()：在搜索过程中逐步累加移动代价
# evaluate_path()：在获得完整路径之后，重新计算整条路径的代价
# 但是，由于计算机中的浮点数存在精度误差，数学上相同的结果并不总能通过 == 判断

# --5 新函数 math.isclose()
# import math

# print(0.1 + 0.2 == 0.3)
# print(math.isclose(0.1 + 0.2, 0.3)) # 比较两个"浮点数"计算结果，推荐使用
# # math.isclose(search_cost, evaluated_cost)

# taskA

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
    

# 暂时假设当前节点一定存在于 distances 中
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


# taskB 实现完整 Dijkstra 路径规划函数(dijkstra_search() 为基础进行改造)

# 增加目标、提前终止、路径回溯

# 始终返回一个由两个元素组成的元组： -- 这样函数的返回结构始终一致，调用者无论搜索成功与否，都可以安全地使用元组解包
# 成功找到路径	(path, total_cost)
# 目标不可达	(None, None)
# 起点非法	(None, None)
# 终点非法	(None, None)
# 起点与终点相同且合法	([start], 0)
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

# testing 1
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

path, total_cost = dijkstra_path(
    grid, risk_grid, start, goal, risk_weight
)

print("Path:", path)
print("Total cost:", total_cost)
print("Evaluation:", evaluate_path(path, risk_grid, risk_weight))

# testing 2
risk_weight = 0
path, total_cost = dijkstra_path(
    grid, risk_grid, start, goal, risk_weight
)

print("Path:", path)
print("Total cost:", total_cost)
print("Evaluation:", evaluate_path(path, risk_grid, risk_weight))


# testing 3
detour_grid = [
    [0, 1, 0],
    [0, 1, 0],
    [0, 0, 0]
]

detour_risk_grid = [
    [0.0, 1.0, 0.0],
    [0.0, 1.0, 0.0],
    [0.0, 0.0, 0.0]
]

risk_weight = 5
path, total_cost = dijkstra_path(
    detour_grid, detour_risk_grid, start, goal, risk_weight
)

print("Path:", path)


# testing 4
blocked_grid = [
    [0, 1, 0],
    [0, 1, 0]
]

blocked_risk_grid = [
    [0.1, 1.0, 0.1],
    [0.1, 1.0, 0.1]
]
risk_weight = 5
path, total_cost = dijkstra_path(
    blocked_grid, blocked_risk_grid, start, goal, risk_weight
)

print(path, total_cost)

# testing 5-10
path, total_cost = dijkstra_path(
    grid, risk_grid, (0, 0), (0, 0), risk_weight
)
print(path, total_cost)

path, total_cost = dijkstra_path(
    grid, risk_grid, (-1, 0), (0, 2), risk_weight
)
print(path, total_cost)

path, total_cost = dijkstra_path(
    grid, risk_grid, (0, 0), (5, 5), risk_weight
)
print(path, total_cost)

path, total_cost = dijkstra_path(
    blocked_grid, blocked_risk_grid, (0, 1), (0, 2), risk_weight
)
print(path, total_cost)

path, total_cost = dijkstra_path(
    blocked_grid, blocked_risk_grid, (0, 0), (0, 1), risk_weight
)
print(path, total_cost)

path, total_cost = dijkstra_path(
    blocked_grid, blocked_risk_grid, (0, 1), (0, 1), risk_weight
)
print(path, total_cost)

# testing 11
import math
start = (0, 0)
goal = (0, 2)
risk_weight = 5

path, total_cost = dijkstra_path(
    grid, risk_grid, start, goal, risk_weight
)

evaluation = evaluate_path(path, risk_grid, risk_weight)
# return (path_length, cumulative_risk, total_cost) 
# 如果 path is None，直接返回 None
if evaluation is not None:
    path_length, cumulative_risk, evaluated_cost = evaluation

    print("Cost consistent:",
          math.isclose(total_cost, evaluated_cost))

# 初步的算法对照实验
# 对实验结论适用范围的准确表达

# C4 是算法实现，D 是算法应用与阶段性成果展示
# P1.04-D 中亲手构建的 20×20 可复现地形地图