# Priority Queue：谁的优先级最高，谁先出队

# Python 如何实现 Priority Queue？
# 基于 Min-Heap（最小堆）的优先队列
# heapq.heappush()	添加元素
# heapq.heappop() 取出最小元素
# 在本项目中，累计代价越小，代表优先级越高

# import heapq

# priority_queue = []

# heapq.heappush(priority_queue, 8) # 第一个参数得是列表（list）
# heapq.heappush(priority_queue, 2) # 第二个参数 item，必须支持大小比较
# heapq.heappush(priority_queue, 5)

# print(heapq.heappop(priority_queue))

# 还需要知道这个代价对应哪个位置 使用 Tuple --> (cost, position)  eg. (8.5, (3, 4))
# 元组比大小， 先比第 0 个元素；如果能分出大小，直接得出结果，后面的元素完全不看
# 结合heapq 会优先取出累计代价最小的节点

import heapq

priority_queue = []
heapq.heappush(priority_queue, 8)
heapq.heappush(priority_queue, 2)
heapq.heappush(priority_queue, 5)
heapq.heappush(priority_queue, 1)
heapq.heappush(priority_queue, 6)

while priority_queue: # 只要 priority_queue 不是空列表，就继续循环
    print(heapq.heappop(priority_queue))


tuple_queue = []
heapq.heappush(tuple_queue, (8.5, (3, 4)))
heapq.heappush(tuple_queue, (2.3, (1, 2)))
heapq.heappush(tuple_queue, (5.1, (2, 3)))
heapq.heappush(tuple_queue, (1.8, (0, 1)))
while tuple_queue: 
    print(heapq.heappop(tuple_queue))

heapq.heappush(tuple_queue, (2.0, (1, 3)))    
heapq.heappush(tuple_queue, (2.0, (0, 2)))   
heapq.heappush(tuple_queue, (1.0, (2, 2)))   
while tuple_queue: 
    print(heapq.heappop(tuple_queue))

# 当两个 Tuple 的第一个元素相同时，Python 会如何比较它们
# Answer: 元组第一个元素相等时，继续往后比较下一个元素
# 比较元组，也是先比较第0个元素

# BFS 关心的是：谁离起点的步数最少
# Dijkstra 关心的是：谁离起点的累计代价最低