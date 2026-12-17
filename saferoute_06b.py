# 如何利用这份信息决定下一步探索哪个节点？
# 如何确保这份信息不会误导机器人，从而导致它错过真正的最优路径？

# g 是搜索过程中记录的已知代价，h 是估计值，而 f 是用于安排搜索顺序的优先级

# 之前是 (g_cost, position)
# 现在是 (f_cost, g_cost, position)

# eg. (13.0, 8.0, (3, 4))
# 这个节点位于 (3, 4)
# 从起点到这里，已知累计代价为 8
# 经这里到终点的估计总代价为 13
# 后续 A* 中的"过期记录"判断，依然应该使用 g_cost 与最新记录的距离比较，而不是拿 f_cost

# eg. B 的已知累计代价虽然较高，但"经过它到达目标的估计总代价最低"
# 当 A* 中两个节点的 f 值相同时，我们本项目暂时使用 g 值作为第二优先级，再使用坐标作为第三优先级 -- 最小堆


# 数学理论基础
# --1 Admissibility（可采纳性）-- 可以低估，也可以恰好估准，但不能高估 -- 曼哈顿距离具有可采纳性
# --2 Consistency （三角不等式）思想非常相似 -- 相邻两个节点之间的估计
# 推导出 -- 沿着某条候选路径继续向前扩展时，f 值不会突然下降
# f 是单调不减的，后面任何一条再走到这个节点的路径，它的 f 只会更大，不可能比第一次的更小。所以第一次弹出就是最优解
# **终点第一次被弹出队列时，就已经找到了最优路径，可以直接结束搜索**


# 任务 A：计算 f(n) 并模拟优先队列
def heuristic(current, goal):
    c_r, c_c = current
    g_r, g_c = goal
    return abs(c_r - g_r) + abs(c_c - g_c)

def calculate_f_score(current, goal, g_cost):
    f_cost = g_cost + heuristic(current, goal)
    return f_cost

goal = (4, 4)

node_a = (0, 1)
node_b = (2, 3)
node_c = (3, 3)

print(calculate_f_score(node_a, goal, 2))
print(calculate_f_score(node_b, goal, 5.5))
print(calculate_f_score(node_c, goal, 7))

import heapq

priority_queue = []
heapq.heappush(priority_queue, (calculate_f_score(node_a, goal, 2), 2, node_a))
heapq.heappush(priority_queue, (calculate_f_score(node_b, goal, 5.5), 5.5, node_b))
heapq.heappush(priority_queue, (calculate_f_score(node_c, goal, 7), 7, node_c))

while priority_queue:
    print(heapq.heappop(priority_queue))


# 任务 B：全图可采纳性验证 -- Admissibility (h^*(n)：从当前节点到目标的真实最低剩余代价)
# 验证实际地图中的所有可达节点是否满足可采纳性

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



# 核心实现：
# 返回 (is_admissible, checked_count, unreachable_count) 
# 所有已验证的可达节点(grid=0 且 可以走到终点)是否均满足可采纳性
# checked_count -- 已验证的可达节点数量,而不是通过可采纳性检查的节点数量
# 无法到达目标的可通行节点(grid=0 ，但到不了终点)数量

# PS：障碍物不参与验证，也不计入不可达节点
# 可通行但无法到达目标的节点需要单独统计
# 不要将 None 与数值直接比较 
# 发现违反条件的节点时记录 False，仍继续遍历，以便获得完整统计
def check_admissibility(
    grid, risk_grid, goal, risk_weight
):
    checked_count = 0
    unreachable_count = 0
    is_admissible = True

    for r in range(len(grid)):
        for c in range(len(grid[0])):

            if grid[r][c] == 1:
                continue
            path, h_cost_true = dijkstra_path(grid, risk_grid, (r, c), goal, risk_weight)
            if path is None: 
                unreachable_count = unreachable_count + 1
            else:    
                h_cost = heuristic((r, c), goal)
                checked_count = checked_count + 1
                if not(0 <= h_cost <= h_cost_true):
                    is_admissible = False

    return (is_admissible, checked_count, unreachable_count)

            
grid = [
    [0, 0, 0],
    [0, 0, 0]
]
risk_grid = [
    [0.8, 0.9, 0.1],
    [0.1, 0.1, 0.1]
]
goal = (0, 2)
risk_weight = 5
print(check_admissibility(grid, risk_grid, goal, risk_weight))



# 任务 C：全图一致性验证
# (is_consistent, checked_edges) 表示实际"检查过"(而不是 满足一致性的边)的"有向边"数量
def check_consistency(
    grid, risk_grid, goal, risk_weight
):
    is_consistent = (heuristic(goal, goal) == 0) # h_goal == 0?
    checked_edges = 0
    for r in range(len(grid)):
        for c in range(len(grid[0])):
            if grid[r][c] == 1:
                continue
            current_neighbors = get_neighbors(grid, r, c)
            if len(current_neighbors) == 0:
                continue
            for specific_neighbor in current_neighbors:
                s_r, s_c = specific_neighbor
                h_current = heuristic((r, c), goal) 
                h_neighbor = heuristic((s_r, s_c), goal)
                move_cost = 1 + risk_weight * risk_grid[s_r][s_c]
                checked_edges = checked_edges + 1 # 表示实际"检查过"(而不是 满足一致性的边)的"有向边"数量,满不满足都算进去
                # 实验统计的严谨性
                if not(h_current <= move_cost + h_neighbor): 
                    is_consistent = False

    return (is_consistent, checked_edges)                 

print(check_consistency(grid, risk_grid, goal, risk_weight))
    
risk_weight = 0
print(check_admissibility(grid, risk_grid, goal, risk_weight))
print(check_consistency(grid, risk_grid, goal, risk_weight))



blocked_grid = [
    [0, 1, 0],
    [0, 1, 0]
]

blocked_risk_grid = [
    [0.1, 1.0, 0.1],
    [0.2, 1.0, 0.2]
]
goal = (0, 2)
risk_weight = 5
print(check_admissibility(blocked_grid, blocked_risk_grid, goal, risk_weight))
print(check_consistency(blocked_grid, blocked_risk_grid, goal, risk_weight))

# 算法数学性质的证明与实验验证

# Negative Testing（反向测试），主动测试不满足条件的启发式函数
# 将曼哈顿距离乘以2

# 区分第一次发现与第一次有效出队







