# Reproducible 20×20 Terrain -- 后续科研对照实验所需要的基础仿真环境

# 04c里面：def generate_risk_grid(grid, seed): 的 grid 仍然由我们手工创建，障碍物始终出现在相同的位置
# Obstacle Grid & Risk Grid

# # 随机数来决定一个格子是否为障碍物
# import random
# rng = random.Random(42)

# value = rng.random()
# if value < 0.2:
#     cell = 1
# else:
#     cell = 0
# # 大约 20% 的概率生成障碍物(cell == 1)
# # 生成障碍物的概率为 20%，不意味着每张地图恰好有 20% 的障碍物

import random

import numpy as np

from pathlib import Path

import matplotlib.pyplot as plt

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



# 如果继续为每个格子显示数值，画面就会过于拥挤
# 新增一个参数: Default Parameter（默认参数） --> show_values = False
def visualize_risk_map(grid, risk_grid, show_values = False):
    grid_array = np.array(grid)
    risk_array = np.array(risk_grid)
    obstacle_mask = (grid_array == 1) # NumPy 可以直接对整个数组进行逐元素比较
    masked_risk = np.ma.masked_where(
        obstacle_mask,
        risk_array
    )
    cmap = plt.get_cmap("RdYlGn_r").copy()
    cmap.set_bad(color="dimgray")

    plt.figure(figsize = (8, 8))
    image = plt.imshow(
        masked_risk,
        cmap = cmap, #colormap
        vmin = 0, # 风险值0对应配色的最左端(value min)
        vmax = 1,
        origin="upper" #否则就象坐标系一样
    )

    plt.colorbar(image, label="Risk Score")

    # 在网格中显示风险数值，由于新增show_values，我们先判定
    if show_values: 
        for row_number in range(len(masked_risk)):
            for col_number in range(len(masked_risk[0])):
                if obstacle_mask[row_number][col_number] == False:
                    plt.text(
                    col_number, # x
                    row_number, # y
                    f"{risk_array[row_number][col_number]:.1f}", # :.1f,保留一位小数
                    ha="center",
                    va="center"
                    )
                else:
                    plt.text(
                    col_number, # x
                    row_number, # y
                    "X",
                    ha="center",
                    va="center",
                    color="white"                    
                    )    
    
    # 标记起点和终点
    plt.scatter(
        0,
        0,
        color = "black", #这个颜色在地图上更容易被发现
        s = 100, #点的大小
        label = "Start",
        zorder = 3 # 控制图层顺序: imshow 0 ; plot 1; 这里设置为3
    )

    end_row = len(grid) - 1
    end_col = len(grid[0]) - 1
    plt.scatter(
        end_col,
        end_row,
        color = "purple",
        s = 100, #点的大小
        label = "End",
        zorder = 3 # 控制图层顺序: imshow 0 ; plot 1; 这里设置为3
    )
    
    plt.title("MoonLab - Lunar Rover SafeRoute\nSynthetic Terrain Risk Map 20x20")

    plt.xlabel("Column")
    plt.ylabel("Row") 


    plt.xticks(range(len(grid[0]))) #range(n)生成从 0 开始、到 n-1 的整数序列：0,1,2,...,n-1
    plt.yticks(range(len(grid)))

    plt.legend()  
    plt.tight_layout() # 自动调整边距，防止标题、标签被截断
    output = Path(__file__).parent / "results" / "risk_map_20x20.png" #__file__：Python 内置变量，代表当前这个 `.py` 文件的路径
    output.parent.mkdir(exist_ok=True)
    plt.savefig(output, dpi=300) #要在plt.show()之前保存，否则有时候会存空白;每次savefig都会覆盖同名旧文件
    print("Figure saved:", output) #output这里，是一个 pathlib.Path 路径对象

    plt.show()    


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



# testing1
grid = generate_grid(20, 20, 0.2, 42)

print("Rows:", len(grid))
print("Columns:", len(grid[0]))
print("Start:", grid[0][0])
print("Goal:", grid[19][19])

# testing2
grid_a = generate_grid(20, 20, 0.2, 42, True)
grid_b = generate_grid(20, 20, 0.2, 42)
grid_c = generate_grid(20, 20, 0.2, 7, True)

print("Same seed:", grid_a == grid_b)
print("Different seeds:", grid_a != grid_c)

# testing3
generate_grid(5, 5, 0.0, 42, True)
generate_grid(5, 5, 1.0, 42, True)
generate_grid(3, 5, 0.2, 42, True)

# testing4 
generate_grid(1, 1, 1.0, 42, True)

# final_test
grid = generate_grid(20, 20, 0.2, 42)
risk_grid = generate_risk_grid(grid, 43)
visualize_risk_map(grid, risk_grid, show_values = False)