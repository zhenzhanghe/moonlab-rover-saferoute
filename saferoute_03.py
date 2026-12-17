# 让机器人真正自主生成一条从起点到终点的最短可通行路线 (父节点+Path Reconstruction)

# --1 字典用于保存一个对象与另一个对象之间的对应关系
# resources = {
#     "oxygen": 100,
#     "water": 80,
#     "energy": 95
# }
# print(resources["water"]) #通过 Key 查询对应的 Value
# # {} 默认创建的是字典，不是集合,空集合用set()

# parent = {}
# parent[(0, 1)] = (0, 0)  # 通过子节点查找对应的父节点(key找value)
# print(parent)
# print((0, 1) in parent)   # True，它是 key
# print((0, 0) in parent)   # False，(0,0) 只是 value，不是 key； 查询的是key

# parent = {}
# parent[(0, 0)] = None # 表示没有值或不存在对应的对象，起点是没有父节点的

# path.reverse()会直接修改原列表，它的返回值是 None

from collections import deque
import matplotlib.pyplot as plt 
from pathlib import Path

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
            continue # 立即结束当前循环，进入下一轮循环 -- 最佳
        elif grid[next_row][next_col] == 1:
            continue # 立即结束当前循环，进入下一轮循环 -- 最佳
        else:
            neighbors.append((next_row, next_col))

    return neighbors 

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

# bfs --> bfs_path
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

# testing
small_grid = [
    [0, 0, 0],
    [0, 1, 0],
    [0, 0, 0]
]
print(bfs_path(small_grid, (0, 0), (2, 2)))

path = bfs_path(grid, (0, 0), (4, 4))
print("Shortest path:", path)
print("Path length:", len(path) - 1)
    
detour_grid = [
    [0, 1, 0],
    [0, 1, 0],
    [0, 0, 0]
]
print(bfs_path(detour_grid, (0, 0), (0, 2)))

blocked_grid = [
    [0, 1, 0],
    [0, 1, 0]
]
print(bfs_path(blocked_grid , (0, 0), (0, 2)))

print(bfs_path(grid , (0, 0), (0, 0)))

print(bfs_path(grid , (-1, 0), (4, 4)))

print(bfs_path(grid , (0, 0), (1, 2)))

print(bfs_path(grid , (0, 0), (5, 5)))    


def visualize_path(grid, path):
    if path is None:
        print("No valid path")

    else:
        plt.figure(figsize = (6, 6))     
        plt.imshow(
            grid,
            cmap = "Reds", # Greys:灰度图，数值小偏白、大偏黑
            vmin = 0,
            vmax = 1, #规定数值 0 对应最浅，1 对应最深
            origin = "upper" #坐标 (0, 0) 放在左上角
        )
        path_rows = []
        path_cols = []

        for r, c in path:
            path_rows.append(r)
            path_cols.append(c)
        
        plt.plot(
        path_cols, # x,不要弄错，这里很容易错
        path_rows, # y
        color = "royalblue",
        marker = "o", # 每一个路径点画一个圆圈标记(每个轨迹点的形状)
        linewidth = 2,
        label = "Rover path" # 这条线的名字,plt.legend()就能显示图例
        )

        plt.scatter(
        path_cols[0],
        path_rows[0],
        color = "green",
        s = 100, #点的大小
        label = "Start",
        zorder = 3 # 控制图层顺序: imshow 0 ; plot 1; 这里设置为3
        )

        plt.scatter(
        path_cols[-1],
        path_rows[-1],
        color = "purple",
        s = 100, #点的大小
        label = "End",
        zorder = 3 # 控制图层顺序: imshow 0 ; plot 1; 这里设置为3
        )

        plt.title("MoonLab - Lunar Rover \nSafe Route 1")

        plt.xlabel("Column")
        plt.ylabel("Row") 

        plt.xticks(range(len(grid[0]))) #range(n)生成从 0 开始、到 n-1 的整数序列：0,1,2,...,n-1
        plt.yticks(range(len(grid)))

        plt.legend()
        plt.tight_layout() # 自动调整边距，防止标题、标签被截断

        output = Path(__file__).parent / "results" / "safe_route_1.png" #__file__：Python 内置变量，代表当前这个 `.py` 文件的路径
        output.parent.mkdir(exist_ok=True)
        plt.savefig(output, dpi=300) #要在plt.show()之前保存，否则有时候会存空白;每次savefig都会覆盖同名旧文件
        print("Figure saved:", output) #output这里，是一个 pathlib.Path 路径对象

        plt.show()

visualize_path(grid, path)    

# visualize_path(blocked_grid, bfs_path(blocked_grid, (0, 0), (0, 2)))   

# visualize_path(grid, bfs_path(grid , (0, 0), (0, 0))) 
