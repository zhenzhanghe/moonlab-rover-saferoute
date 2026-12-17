# A* 和 Dijkstra 的底层搜索机制非常相似，最核心的区别是：如何决定下一个探索哪个节点
# A* 并没有改变我们月球车的路径优化目标，它改变的是"寻找最优路径的搜索顺序"

# 搜索效率

import heapq
import math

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

def heuristic(current, goal):
    c_r, c_c = current
    g_r, g_c = goal
    return abs(c_r - g_r) + abs(c_c - g_c)


def calculate_f_score(current, goal, g_cost):
    f_cost = g_cost + heuristic(current, goal)
    return f_cost







# 交叉验证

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





# Task B：独立实现完整的 A*

# 成功找到路径	(path, total_cost)
# 无法到达目标	(None, None)
# 起点非法	(None, None)
# 终点非法	(None, None)
# 起终点相同且合法	([start], 0)

# 输入与之前的 Dijkstra 完全一致, 基于Dijkstra函数修改即可
def astar_path(grid, risk_grid, start, goal, risk_weight):
    if not(is_valid_position(grid, start) and is_valid_position(grid, goal)):
        return (None, None)

    elif (start == goal) and (is_valid_position(grid, start)):
        return ([start], 0)

    else:
        g_cost = {} # distances = {} --> g_cost
        parent = {}
        priority_queue = []

        g_cost[start] = 0
        parent[start] = None

        heapq.heappush(priority_queue, (calculate_f_score(start, goal, g_cost[start]), g_cost[start], start))    

        while priority_queue: 
            current_f_cost, current_g_cost, current = heapq.heappop(priority_queue)
            if current_g_cost > g_cost[current]: # 避免对已经失效的搜索记录进行不必要的邻居遍历和松弛计算
                continue

            if current == goal:
                path = reconstruct_path(parent, goal)
                total_cost = g_cost[goal]
                return (path, total_cost)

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
        
        return (None, None)   # 目标不可达

# 1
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

path, total_cost = astar_path(
    grid, risk_grid, start, goal, risk_weight
)

print("Path:", path)
print("Total cost:", total_cost)
print("Evaluation:", evaluate_path(path, risk_grid, risk_weight))    


# 2
risk_weight = 0
path, total_cost = astar_path(
    grid, risk_grid, start, goal, risk_weight
)
print("Path:", path)
print("Total cost:", total_cost)
print("Evaluation:", evaluate_path(path, risk_grid, risk_weight))   



# 3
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
path, total_cost = astar_path(
    detour_grid, detour_risk_grid, start, goal, risk_weight
)
print("Path:", path)
print("Total cost:", total_cost)
print("Evaluation:", evaluate_path(path, detour_risk_grid, risk_weight))   


# 4
blocked_grid = [
    [0, 1, 0],
    [0, 1, 0]
]

blocked_risk_grid = [
    [0.1, 1.0, 0.1],
    [0.2, 1.0, 0.2]
]

print(astar_path(blocked_grid, blocked_risk_grid, start, goal, risk_weight))

# 5
start = (0, 0)
goal = (0, 0)
risk_weight = 5
print(astar_path(grid, risk_grid, start, goal, risk_weight))

start = (0, 3)
print(astar_path(grid, risk_grid, start, goal, risk_weight))

start = (0, 0)
goal = (0, 3)
print(astar_path(grid, risk_grid, start, goal, risk_weight))


start = (0, 1)
goal = (0, 2)
print(astar_path(blocked_grid, blocked_risk_grid, start, goal, risk_weight))


start = (0, 0)
goal = (0, 1)
print(astar_path(blocked_grid, blocked_risk_grid, start, goal, risk_weight))

start = (0, 1)
goal = (0, 1)
print(astar_path(blocked_grid, blocked_risk_grid, start, goal, risk_weight))


# Task D：A* 与 Dijkstra 交叉验证

# 具有科研实验意义
# 希望验证: 在相同地图、相同起终点、相同代价模型以及正确启发式函数的条件下，A* 与 Dijkstra 应当获得相同的最低综合代价

start = (0, 0)
goal = (0, 2)
risk_weight = 5

dijkstra_route, dijkstra_cost = dijkstra_path(
    grid, risk_grid, start, goal, risk_weight
)

astar_route, astar_cost = astar_path(
    grid, risk_grid, start, goal, risk_weight
)

print("A* 与 Dijkstra 是否有相同的最低综合代价:", math.isclose(dijkstra_cost, astar_cost))


# 可以使用多个不同的风险权重
# A* 与 Dijkstra 的最优综合代价应当一致，但实际返回的路径不一定完全相同 -- 一张地图上可能存在多条等价的最优路线
risk_weights = [0, 1, 2, 5, 10]
for risk_weight in risk_weights:
    dijkstra_route, dijkstra_cost = dijkstra_path(grid, risk_grid, start, goal, risk_weight)
    astar_route, astar_cost = astar_path(grid, risk_grid, start, goal, risk_weight)
    print(f"risk weight:{risk_weight} | dijkstra cost:{dijkstra_cost} | astar cost:{astar_cost} | consistent:{math.isclose(dijkstra_cost, astar_cost)}")
    _, _, dijkstra_evaluated_cost = evaluate_path(
        dijkstra_route, risk_grid, risk_weight
    )

    _, _, astar_evaluated_cost = evaluate_path(
        astar_route, risk_grid, risk_weight
    )

    print(
        "Dijkstra cost consistent:",
        math.isclose(dijkstra_evaluated_cost, dijkstra_cost)
    )

    print(
        "A* cost consistent:",
        math.isclose(astar_evaluated_cost, astar_cost)
    )






