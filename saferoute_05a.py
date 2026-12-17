# BFS 能够找到最少步数路径 --> 有一个基本假设：每次合法移动的代价都相同
# 不同格子的风险不同，那么进入不同格子的代价也应该有所区别

# path[1:] 表示从索引 1 开始，取出列表剩余的所有元素  -->列表切片（List Slicing）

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


# testing 
risk_grid = [
    [0.8, 0.9, 0.1],
    [0.1, 0.1, 0.1]
]

path_a = [
    (0, 0),
    (0, 1),
    (0, 2)
]

path_b = [
    (0, 0),
    (1, 0),
    (1, 1),
    (1, 2),
    (0, 2)
]

print(evaluate_path(path_a, risk_grid, 0))
print(evaluate_path(path_b, risk_grid, 0))

print(evaluate_path(path_a, risk_grid, 2))
print(evaluate_path(path_b, risk_grid, 2))

print(evaluate_path(path_a, risk_grid, 5))
print(evaluate_path(path_b, risk_grid, 5))

print(evaluate_path([(0, 0)], risk_grid, 5))
print(evaluate_path(None, risk_grid, 5))

# 最少步数的路径，不一定是综合代价最低的路径

# 1、BFS：寻找最少步数的路径。
# 2、evaluate_path()：评价一条已有路径的综合代价

# 让机器人直接寻找综合代价最低的路径，而不是先找最少步数的路径？ --Dijkstra