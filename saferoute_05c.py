# 月球车真正能够在有障碍物、有不同地形风险的地图上，寻找累计代价最低的路径

# --1 Dijkstra 需要三个核心数据结构:
# distances 从起点到某个节点，"目前"找到的最低累计代价
# parent 路径回溯(最优的前驱永远只有一个)
# priority_queue 每个元素都是 累计代价 + 节点坐标; 优先队列：高效选最小值

# --2 Dijkstra 核心思想 --- 新路径累计代价 = 当前累计代价 + 进入下一个格子的代价
# 要解决的是：边有权重（代价不一样）的图里，找从起点到各个点的**最小总代价路径**

# BFS 只能解决 “每步代价都一样” 的最短步数问题；一旦每步代价不同，就必须用 Dijkstra

# C1 任务A:初始化
import heapq

start = (0, 0)

distances = {}
parent = {}
priority_queue = []

distances[start] = 0
parent[start] = None
heapq.heappush(priority_queue, (0, start))

# C1 任务B:模拟发现一个邻居
current = (0, 0)
current_cost = 0

neighbor = (0, 1)
risk = 0.3
risk_weight = 2

move_cost = 1 + risk * risk_weight
distances[neighbor] = current_cost + move_cost
parent[neighbor] = current
heapq.heappush(priority_queue, (distances[neighbor], neighbor))

print(distances)
print(parent)
print(priority_queue)










