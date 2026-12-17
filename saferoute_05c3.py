# current_cost, current = heapq.heappop(priority_queue)
# 在循环中
# if current_cost > distances[current]:
#     continue # 不用主动从堆中删除旧记录，而是在旧记录出队时跳过它

# 节点更新判断	(BFS)是否在 visited 中 --> (Dijkstra)新代价是否更低

# 风险地图描述的是格子自身的地形属性，而"累计代价地图"描述的是从起点到达这个格子需要付出的最低综合代价


# 正式编写Dijkstra Search Loop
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

# return distances, parent
# 先让机器人完成对所有可达格子的搜索，建立完整的 distances 与 parent 字典
def dijkstra_search(grid, risk_grid, start, risk_weight):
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

        current_row, current_col = current
        for neighbor in get_neighbors(grid, current_row, current_col):
            neighbor_row, neighbor_col = neighbor
            move_cost = 1 + risk_weight * risk_grid[neighbor_row][neighbor_col]
            relax(current, neighbor, move_cost, distances, parent, priority_queue)

    return distances, parent       


# testing 
grid = [
    [0, 0, 0],
    [0, 0, 0]
]

risk_grid = [
    [0.8, 0.9, 0.1],
    [0.1, 0.1, 0.1]
]

distances, parent = dijkstra_search(
    grid, risk_grid, (0, 0), 5
)

print("Distances:", distances)
print("Parent:", parent)
print("Goal cost:", distances[(0, 2)])

# testing2
distances, parent = dijkstra_search(
    grid, risk_grid, (0, 0), 0
)

print("Goal cost:", distances[(0, 2)]) #当风险权重为 0 时，Dijkstra 找到的最低累计代价等于 BFS 找到的最少移动步数

# testing3
blocked_grid = [
    [0, 1, 0],
    [0, 1, 0]
]

blocked_risk_grid = [
    [0.1, 1.0, 0.1],
    [0.2, 1.0, 0.1]
]

distances, parent = dijkstra_search(
    blocked_grid, blocked_risk_grid, (0, 0), 2
)

print(distances)
print(parent)
print("Goal reachable:", (0, 2) in distances)

# testing4
trapped_grid = [
    [1, 1, 1],
    [1, 0, 1],
    [1, 1, 1]
]

trapped_risk_grid = [
    [1.0, 1.0, 1.0],
    [1.0, 0.1, 1.0],
    [1.0, 1.0, 1.0]
]

distances, parent = dijkstra_search(
    trapped_grid, trapped_risk_grid, (1, 1), 5
)

print(distances)
print(parent)

# 研究Trade-off
# 距离与地形风险如何平衡？

# 风险权重在什么情况下会改变最优路线？

# 不同地图对风险权重的敏感程度是否相同？

# P0 解决的是机器人如何执行指令，P1 正在解决的是机器人如何自主决策
# relax() 负责维护最优解 -- 返回值还可以用于统计成功松弛的次数
# 下一课，只需要利用这些父节点关系进行路径回溯，月球车就能够获得真正可以执行的完整导航路线