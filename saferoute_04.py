# grid 能不能通过
# risk_grid 如果可以通过,通过这里有多危险？
# 二者尺寸相同

grid = [
    [0, 0, 0, 1, 0],
    [0, 0, 1, 0, 0],
    [0, 0, 1, 0, 0],
    [0, 0, 0, 0, 1],
    [0, 0, 0, 0, 0]
]

# 首先判断能否通行，只有可以通行的格子才需要考虑风险-->grid中某个位置为1，那么对应的risk_grid数值可以是0.0–1.0之间的任意值，我们取1(为了方便)
risk_grid = [
    [0.1, 0.3, 0.6, 1.0, 0.1],
    [0.1, 0.8, 1.0, 0.3, 0.1],
    [0.1, 0.6, 1.0, 0.2, 0.2],
    [0.1, 0.1, 0.7, 0.3, 1.0],
    [0.1, 0.2, 0.2, 0.4, 0.1]
]


# 将抽象的风险数值转化为直观的地形风险热力图（Risk Heatmap）
# 既能够看见地形风险的分布，又能够明确区分不可通行的障碍物

# --1 colormap和colorbar
# import matplotlib.pyplot as plt

# demo = [
#     [0.1, 0.3],
#     [0.7, 0.9]
# ]

# image = plt.imshow(
#     demo,
#     cmap="RdYlGn_r", #colormap
#     vmin=0, # 风险值0对应配色的最左端(value min)
#     vmax=1,
#     origin="upper" #否则就象坐标系一样
# )

# plt.colorbar(image, label="Risk Score")
# plt.show()

# --2 掩码：不希望障碍物被显示成普通的高风险红色格子，而是希望它们单独显示为深灰色
# import numpy as np
# # NumPy数组 -- 一种更适合数学计算的列表
# grid_array = np.array(grid)
# risk_array = np.array(risk_grid)
# obstacle_mask = (grid_array == 1) #True和False组成的

# # np.ma是NumPy 里的一个子模块；
# # masked_where(condition, a) -- 按照条件condition，在数组a上打上掩码标记。只要condition对应位置是True，该位置就标记为 “被屏蔽”
# masked_risk = np.ma.masked_where(
#     obstacle_mask,
#     risk_array
# )

# cmap = plt.get_cmap("RdYlGn_r").copy()
# cmap.set_bad(color="dimgray")
# # set_bad() ：专门规定“无效/被掩码masked的格子” 该用什么颜色

import numpy as np
import matplotlib.pyplot as plt
from pathlib import Path

def visualize_risk_map(grid, risk_grid):
    grid_array = np.array(grid)
    risk_array = np.array(risk_grid)
    obstacle_mask = (grid_array == 1) # NumPy 可以直接对整个数组进行逐元素比较
    masked_risk = np.ma.masked_where(
        obstacle_mask,
        risk_array
    )
    cmap = plt.get_cmap("RdYlGn_r").copy()
    cmap.set_bad(color="dimgray")

    plt.figure(figsize = (6, 6))
    image = plt.imshow(
        masked_risk,
        cmap = cmap, #colormap
        vmin = 0, # 风险值0对应配色的最左端(value min)
        vmax = 1,
        origin="upper" #否则就象坐标系一样
    )

    plt.colorbar(image, label="Risk Score")

    # 在网格中显示风险数值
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

    
    plt.title("MoonLab - Lunar Rover SafeRoute\nSynthetic Terrain Risk Map")

    plt.xlabel("Column")
    plt.ylabel("Row") 

    plt.xticks(range(len(grid[0]))) #range(n)生成从 0 开始、到 n-1 的整数序列：0,1,2,...,n-1
    plt.yticks(range(len(grid)))    
    plt.tight_layout() # 自动调整边距，防止标题、标签被截断
    output = Path(__file__).parent / "results" / "risk_map_01.png" #__file__：Python 内置变量，代表当前这个 `.py` 文件的路径
    output.parent.mkdir(exist_ok=True)
    plt.savefig(output, dpi=300) #要在plt.show()之前保存，否则有时候会存空白;每次savefig都会覆盖同名旧文件
    print("Figure saved:", output) #output这里，是一个 pathlib.Path 路径对象

    plt.show()    

visualize_risk_map(grid, risk_grid)    