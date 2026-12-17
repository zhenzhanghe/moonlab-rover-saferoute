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


#测试
print(get_neighbors(grid, 1, 1))
print(get_neighbors(grid, 0, 0))
print(get_neighbors(grid, 3, 3))

trapped_grid = [
    [1, 1, 1],
    [1, 0, 1],
    [1, 1, 1]
]
print(get_neighbors(trapped_grid, 1, 1))