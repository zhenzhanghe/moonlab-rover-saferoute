# C2 Relaxation
# 之前:如何记录一条新发现的路线； 现在:如果同一个位置存在多条到达路线，机器人如何判断哪条路线更好，并更新之前的决策
# 同一个节点 B 可以同时拥有两条优先队列记录-->下一课C3

# -1 查询节点 dictionary.get(key, default)  存在返回value,不存在返回default
# -2 正无穷 infinity = float("inf")
# 在路径规划中，如果一个节点尚未被发现，我们可以认为 -- 其已知最短距离暂时为正无穷
# old_cost = distances.get(neighbor, float("inf"))

# 编写松弛函数
# current 当前节点
# distances 最低已知累计代价字典
# move_cost	当前节点到邻居的单步代价
import heapq
# 暂时假设当前节点一定存在于 distances 中
def relax(current, neighbor, move_cost, distances, parent, priority_queue):
    infinity = float("inf")
    current_cost = distances.get(current, infinity)
    new_cost = current_cost + move_cost
    old_cost = distances.get(neighbor, infinity)

    if new_cost < old_cost: #必须是严格小于
        distances[neighbor] = new_cost
        parent[neighbor] = current
        heapq.heappush(priority_queue, (new_cost, neighbor))
        return True
    else:
        return False

# testing
distances = {"S": 0}
parent = {"S": None}
priority_queue = []

heapq.heappush(priority_queue, (0, "S"))    

# 第一次发现 A 和 B
print(heapq.heappop(priority_queue))

print(relax("S", "A", 2, distances, parent, priority_queue))
print(relax("S", "B", 5, distances, parent, priority_queue))

print(distances)
print(parent)
print(priority_queue)

# 发现更优路线
print(heapq.heappop(priority_queue))

print(relax("A", "B", 1, distances, parent, priority_queue))

print(distances)
print(parent)
print(priority_queue)

# 发现更差路线
print(relax("A", "B", 4, distances, parent, priority_queue))

#发现等价路线
print(relax("A", "B", 1, distances, parent, priority_queue))

# 检查优先队列中的新旧记录
print(heapq.heappop(priority_queue))
print(heapq.heappop(priority_queue)) # 优先队列里原来累计代价为 5 的记录不会自动消失
print(priority_queue)

#不断比较候选路线，并维护当前最优解

# 思考: 当优先队列取出 (5, "B") 时，机器人如何利用 distances 字典判断这是一条已经过期的记录？ -- 比大小即可