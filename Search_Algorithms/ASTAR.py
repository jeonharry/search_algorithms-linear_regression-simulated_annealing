from math import sqrt

from env.env import play
import heapq

def astar(initial_state, weight=60):
    counter = 0
    start_h = heuristic(initial_state, weight)
    frontier = [(start_h, 0, counter, initial_state)]
    explored = {initial_state: (0, [])}

    while frontier:
        current_f, current_cost, _, current_state = heapq.heappop(frontier)

        if current_state.is_goal_state():
            return explored[current_state][1]

        if current_state.is_collision_state():
            continue

        for action, cost, successor in current_state.get_successors():
            total_cost = current_cost + cost
            if (successor not in explored
                    or total_cost < explored[successor][0]):
                explored[successor] = (total_cost, explored[current_state][1] + [action])
                counter += 1
                new_f = total_cost + heuristic(successor, weight)
                heapq.heappush(frontier, (new_f, total_cost, counter, successor))

    return []

class DisjointSet:
    def __init__(self, _n):
        self.parent = list(range(_n))
        self.rank = [0] * _n

    def find(self, x):
        if self.parent[x] != x:
            self.parent[x] = self.find(self.parent[x])
        return self.parent[x]

    def union(self, x, y):
        x_root = self.find(x)
        y_root = self.find(y)

        if x_root == y_root:
            return False

        if self.rank[x_root] < self.rank[y_root]:
            self.parent[x_root] = y_root
        elif self.rank[x_root] > self.rank[y_root]:
            self.parent[y_root] = x_root
        else:
            self.parent[y_root] = x_root
            self.rank[x_root] += 1
        return True


def mst(_edges, _n):
    _edges.sort(key=lambda x: x[2])
    ds = DisjointSet(_n)
    total_weight = 0
    edges_used = 0

    for u, v, w in _edges:
        if ds.union(u, v):
            edges_used += 1
            total_weight += w
            if edges_used == _n - 1:
                break
    return total_weight

def heuristic(state, weight):
    agent_pos = state.get_agent_position()
    nodes = [agent_pos] + state.get_targets_positions()
    edges = []
    for i in range(len(nodes)):
        for j in range(i + 1, len(nodes)):
            edges.append((i, j, sqrt((nodes[i][0] - nodes[j][0]) ** 2 + (nodes[i][1] - nodes[j][1]) ** 2)))
    n = len(nodes)
    length = mst(edges, n)

    return weight * length

if __name__ == "__main__":
    play("hard", astar, delay=100)