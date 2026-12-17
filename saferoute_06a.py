# Heuristic Function (启发式函数:h(n)) & Manhattan Distance

# --1 Dijkstra 是**往四周均匀(准确点:优先扩展当前累计代价最小的节点)扩散搜索**，只看 “已经走了多少代价”；

# --2 A* 会看向终点，多一个预估，**优先往目标方向搜**，少搜很多无关格子 -->利用目标信息引导搜索
# 算法会优先往终点方向探索，不会瞎搜反方向的格子，整体搜索量小很多，速度更快，事实上(A* 不一定总是搜索得更少、运行得更快！！)
# “终点方向指南针”`h(n)`
# f(n) = g(n) + h(n)      g(n) 对应 Dijkstra 中的 distances

# 启发式函数是一种帮助算法"估计"剩余代价的函数 -- 启发函数"不需要估得很准"，只要不高估剩余代价就行(估计的小于等于真实的)

# Manhattan Distance 沿横纵方向移动的距离 -- 直接拿曼哈顿距离当启发函数，自动满足可采纳条件(每一步真实的代价大于等于1)

# task1 两个节点之间的曼哈顿距离
def heuristic(current, goal):
    c_r, c_c = current
    g_r, g_c = goal
    return abs(c_r - g_r) + abs(c_c - g_c)

print(heuristic((0, 0), (4, 4)))
print(heuristic((1, 2), (5, 5)))
print(heuristic((5, 5), (1, 2)))
print(heuristic((3, 3), (3, 3)))
print(heuristic((0, 0), (19, 19)))
print(heuristic((4, 1), (2, 5)))
print(heuristic((0, 0), (0, 2)))


# task2 建立启发式距离地图 -- 返回一张二维列表，其中每个格子的数值都代表它与目标之间的曼哈顿距离
goal = (2, 2) # 假设地图大小为 5×5
def generate_heuristic_grid(rows, cols, goal):
    heuristic_grid = [[0 for _ in range(cols)] for _ in range(rows)]
    for row_number in range(rows):
        for col_number in range(cols):
            heuristic_grid[row_number][col_number] = heuristic((row_number, col_number), goal)
    return heuristic_grid

heuristic_grid = generate_heuristic_grid(5, 5, goal)
for row in heuristic_grid:
    print(row)

# 启发式函数给每个格子提供了一种与目标的距离信息;A* 正是利用这种信息来引导搜索
# A* 每次从优先队列里选出 f(n)=g(n)+h(n) 最小 的节点扩展 -- f:预计到达目标的综合代价更低









