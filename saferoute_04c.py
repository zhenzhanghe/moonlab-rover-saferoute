# random seed: 重复生成相同地图的方法

import random
# random.seed(42) # **全局共享** 固定起点，后面生成的一串随机数顺序永远一模一样，可复现
# risk = random.random() # 大于等于 0.0、小于 1.0 的浮点数
# print(random.random())
# print(random.random())
# print(random.random())

# 使用下面这一种
# rng = random.Random(42) #独立的随机数生成器
# print(rng.random())
# print(rng.random())

grid = [
    [0, 0, 0, 1, 0],
    [0, 0, 1, 0, 0],
    [0, 0, 1, 0, 0],
    [0, 0, 0, 0, 1],
    [0, 0, 0, 0, 0]
]

# 任务：随机风险地图生成函数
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

risk_a = generate_risk_grid(grid, 42)
risk_b = generate_risk_grid(grid, 42)
risk_c = generate_risk_grid(grid, 7)

print("Same seed:", risk_a == risk_b)
print("Different seeds:", risk_a != risk_c)




