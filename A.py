import heapq

# ---------------------- 1. 定义地图数据 ----------------------
# 城市邻接表 (图结构)
romania_map = {
    'Arad': {'Zerind': 75, 'Sibiu': 140, 'Timisoara': 118},
    'Zerind': {'Arad': 75, 'Oradea': 71},
    'Oradea': {'Zerind': 71, 'Sibiu': 151},
    'Sibiu': {'Arad': 140, 'Fagaras': 99, 'Oradea': 151, 'Rimnicu Vilcea': 80},
    'Timisoara': {'Arad': 118, 'Lugoj': 111},
    'Lugoj': {'Timisoara': 111, 'Mehadia': 70},
    'Mehadia': {'Lugoj': 70, 'Drobeta': 75},
    'Drobeta': {'Mehadia': 75, 'Craiova': 120},
    'Craiova': {'Drobeta': 120, 'Rimnicu Vilcea': 146, 'Pitesti': 138},
    'Rimnicu Vilcea': {'Sibiu': 80, 'Craiova': 146, 'Pitesti': 97},
    'Fagaras': {'Sibiu': 99, 'Bucharest': 211},
    'Pitesti': {'Rimnicu Vilcea': 97, 'Craiova': 138, 'Bucharest': 101},
    'Bucharest': {'Fagaras': 211, 'Pitesti': 101, 'Giurgiu': 90, 'Urziceni': 85},
    'Giurgiu': {'Bucharest': 90},
    'Urziceni': {'Bucharest': 85, 'Hirsova': 98, 'Vaslui': 142},
    'Hirsova': {'Urziceni': 98, 'Eforie': 86},
    'Eforie': {'Hirsova': 86},
    'Vaslui': {'Urziceni': 142, 'Iasi': 92},
    'Iasi': {'Vaslui': 92, 'Neamt': 87},
    'Neamt': {'Iasi': 87}
}

# 启发函数：各城市到 Bucharest 的直线距离 (h(n))
heuristic_distances = {
    'Arad': 366, 'Bucharest': 0, 'Craiova': 160, 'Drobeta': 242,
    'Eforie': 161, 'Fagaras': 178, 'Giurgiu': 77, 'Hirsova': 151,
    'Iasi': 226, 'Lugoj': 241, 'Neamt': 234, 'Oradea': 380,
    'Pitesti': 98, 'Rimnicu Vilcea': 193, 'Sibiu': 253, 'Timisoara': 329,
    'Urziceni': 80, 'Vaslui': 199, 'Zerind': 374
}

# ---------------------- 2. A* 算法核心实现 ----------------------
def a_star_search(graph, start, goal, heuristic):
    # 优先级队列：(f_score, city_name)
    priority_queue = []
    heapq.heappush(priority_queue, (0, start))

    # 路径回溯字典：记录每个城市的父节点
    came_from = {}
    # 实际代价字典：从起点到当前城市的实际距离 g(n)
    g_score = {city: float('inf') for city in graph}
    g_score[start] = 0

    while priority_queue:
        # 取出 f(n) 最小的城市
        current_f, current_city = heapq.heappop(priority_queue)

        # 到达目标节点，回溯路径
        if current_city == goal:
            path = []
            while current_city in came_from:
                path.append(current_city)
                current_city = came_from[current_city]
            path.append(start)
            path.reverse()
            total_cost = g_score[goal]
            return path, total_cost

        # 遍历邻居
        for neighbor, cost in graph[current_city].items():
            # 计算临时 g_score
            tentative_g_score = g_score[current_city] + cost

            # 发现更优路径则更新
            if tentative_g_score < g_score[neighbor]:
                came_from[neighbor] = current_city
                g_score[neighbor] = tentative_g_score
                # 计算 f_score = g(n) + h(n)
                f_score = tentative_g_score + heuristic[neighbor]
                heapq.heappush(priority_queue, (f_score, neighbor))

    return None, None  # 无路径

# ---------------------- 3. 运行并输出结果 ----------------------
if __name__ == "__main__":
    start_city = "Arad"
    goal_city = "Bucharest"

    path, total_cost = a_star_search(romania_map, start_city, goal_city, heuristic_distances)

    if path:
        print(f"✅ A* 算法找到最优路径:")
        print(" -> ".join(path))
        print(f"🏁 总距离: {total_cost} km")
    else:
        print("❌ 未找到路径")