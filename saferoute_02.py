# # --1
# from collections import deque  # deque 创建队列

# # Ctrl + / ：一键多行注释

# queue = deque() 

# queue.append("A")
# queue.append("B")
# queue.append("C")

# first = queue.popleft() # 取出并删除队列最左侧的元素

# print(first)
# print(queue)


# # --2
# set(集合)：但搜索算法中，我们经常需要判断：这个坐标之前是否已经搜索过？ -- 防止在两个位置之间无限重复搜索
# visited = set() # 不允许重复元素，不区分元素顺序 -- 用于“ 判断是否已发现 ”； 且空集合必须这么写

# visited.add((0, 0))
# visited.add((0, 1))

# visited = {(0, 0), (0, 1)} #大括号

# print((0, 0) in visited)
# print((1, 1) not in visited)


# # --3
# # 但在 BFS 中，我们不知道整个搜索过程需要执行多少轮。因此使用 while
# from collections import deque

# queue = deque([10, 20, 30])

# while queue: # 只要队列非空，就继续循环
#     current = queue.popleft()
#     print(current)

from collections import deque

grid = [
    [0, 0, 0, 1, 0],
    [0, 0, 1, 0, 0],
    [0, 0, 1, 0, 0],
    [0, 0, 0, 0, 1],
    [0, 0, 0, 0, 0]
]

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

def get_neighbors(grid, row, col):
    neighbors = []
    rows = len(grid)
    cols = len(grid[0])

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

# 本课新增: Breadth-First Search 广度优先搜索
# 本课假设起点是一个合法的可通行位置。非法起点和目标的处理留到下一课
def bfs(grid, start): # start是起点坐标元组; 返回值是按实际处理顺序排列的所有可达节点-列表
    #三个数据容器+初始化
    queue = deque()
    queue.append(start)
    visited = set()
    visited.add(start)
    search_order = []

    while queue:
        head = queue.popleft()
        search_order.append(head)
        head_row = head[0]
        head_col = head[1]
        # head_row, head_col = head 解包赋值

        head_neighbors = get_neighbors(grid, head_row, head_col)

        for specific_neighbor in head_neighbors:
            if specific_neighbor in visited:
                continue
            else:
                queue.append(specific_neighbor)
                visited.add(specific_neighbor) #在节点入队时立即更新 visited，避免重复入队！！比如最后到终点的时候

    return search_order    

small_grid = [
    [0, 0, 0],
    [0, 1, 0],
    [0, 0, 0]
]
print(bfs(small_grid, (0, 0)))


trapped_grid = [
    [1, 1, 1],
    [1, 0, 1],
    [1, 1, 1]
]
print(bfs(trapped_grid, (1, 1)))


blocked_grid = [
    [0, 1, 0],
    [0, 1, 0]
]
print(bfs(blocked_grid, (0, 0)))


order = bfs(grid, (0, 0))
print("Search order:", order)
print("Total explored nodes:", len(order))

# 总格子数翻几倍，BFS 的最坏耗时就大概翻几倍