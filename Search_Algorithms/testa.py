import heapq
from env.env import play


def astar(initial_state):
    """
    A* Search Algorithm with aggressive non-admissible heuristic

    This heuristic is designed to minimize node expansions,
    not to guarantee optimal solution.
    """

    def heuristic(state):
        """
        Aggressive heuristic - NOT admissible but very effective

        Strategy:
        1. Heavily weight actual terrain costs
        2. Use aggressive MST with weighted edges
        3. Penalize detours and backtracking
        4. Strongly discourage enemy proximity
        5. Over-estimate bush costs in path
        """
        agent_pos = state.get_agent_position()
        targets = state.get_targets_positions()

        if not targets:
            return 0

        # Base costs
        base_cost = 5
        bush_cost = 100
        enemy_danger_zone = 10000

        # Get terrain info
        bushes = state.get_bushes_positions()
        enemy_pos = state.get_enemy_position()
        enemy_path = state.get_enemy_path()
        grid_size = state.get_grid_size()

        # 1. Calculate MST with WEIGHTED edges (considering terrain)
        points = [agent_pos] + list(targets)
        n = len(points)

        if n == 2:
            # Only one target - direct path estimation
            target = targets[0]
            base_dist = abs(agent_pos[0] - target[0]) + abs(agent_pos[1] - target[1])

            # Count bushes in rectangular path
            min_r, max_r = min(agent_pos[0], target[0]), max(agent_pos[0], target[0])
            min_c, max_c = min(agent_pos[1], target[1]), max(agent_pos[1], target[1])

            bushes_count = 0
            for bush in bushes:
                if min_r <= bush[0] <= max_r and min_c <= bush[1] <= max_c:
                    bushes_count += 1

            estimated_cost = base_dist * base_cost + bushes_count * bush_cost * 0.8
        else:
            # Multiple targets - weighted MST
            in_tree = [False] * n
            in_tree[0] = True
            total_cost = 0

            for _ in range(n - 1):
                min_cost = float('inf')
                min_idx = -1

                for i in range(n):
                    if in_tree[i]:
                        for j in range(n):
                            if not in_tree[j]:
                                # Manhattan distance
                                dist = abs(points[i][0] - points[j][0]) + \
                                       abs(points[i][1] - points[j][1])

                                # Weight by terrain
                                cost = dist * base_cost

                                # Check bushes in rectangular bounding box
                                min_r = min(points[i][0], points[j][0])
                                max_r = max(points[i][0], points[j][0])
                                min_c = min(points[i][1], points[j][1])
                                max_c = max(points[i][1], points[j][1])

                                bush_penalty = 0
                                for bush in bushes:
                                    if min_r <= bush[0] <= max_r and min_c <= bush[1] <= max_c:
                                        bush_penalty += bush_cost * 0.7

                                cost += bush_penalty

                                if cost < min_cost:
                                    min_cost = cost
                                    min_idx = j

                if min_idx != -1:
                    in_tree[min_idx] = True
                    total_cost += min_cost

            estimated_cost = total_cost

        # 2. Heavy penalty for targets on bushes
        targets_on_bushes = sum(1 for t in targets if t in bushes)
        estimated_cost += targets_on_bushes * bush_cost * 1.2

        # 3. Enemy avoidance - VERY aggressive
        if enemy_pos and enemy_path:
            # Check if agent or targets are near enemy path
            danger_positions = set(enemy_path)

            # Expand danger zone
            expanded_danger = set()
            for pos in danger_positions:
                for dr in [-1, 0, 1]:
                    for dc in [-1, 0, 1]:
                        new_r, new_c = pos[0] + dr, pos[1] + dc
                        if 0 <= new_r < grid_size[0] and 0 <= new_c < grid_size[1]:
                            expanded_danger.add((new_r, new_c))

            # Penalty for being in danger zone
            if agent_pos in expanded_danger:
                estimated_cost += enemy_danger_zone * 0.5

            # Penalty for targets in danger zone
            for target in targets:
                if target in expanded_danger:
                    estimated_cost += enemy_danger_zone * 0.3

            # Direct proximity to enemy
            enemy_dist = abs(agent_pos[0] - enemy_pos[0]) + \
                         abs(agent_pos[1] - enemy_pos[1])
            if enemy_dist <= 2:
                estimated_cost += enemy_danger_zone * 1.5
            elif enemy_dist <= 3:
                estimated_cost += enemy_danger_zone * 0.8

        # 4. Encourage moving towards center of remaining targets
        if len(targets) > 1:
            # Calculate centroid of targets
            centroid_r = sum(t[0] for t in targets) / len(targets)
            centroid_c = sum(t[1] for t in targets) / len(targets)

            # Distance from agent to centroid
            centroid_dist = abs(agent_pos[0] - centroid_r) + \
                            abs(agent_pos[1] - centroid_c)

            # Small penalty for being far from centroid
            estimated_cost += centroid_dist * base_cost * 0.3

        # 5. Penalize scattered targets (encourage collecting close ones first)
        if len(targets) > 2:
            max_spread = 0
            for i, t1 in enumerate(targets):
                for t2 in targets[i + 1:]:
                    spread = abs(t1[0] - t2[0]) + abs(t1[1] - t2[1])
                    max_spread = max(max_spread, spread)

            estimated_cost += max_spread * base_cost * 0.2

        # 6. Over-estimate by multiplication factor (makes it more greedy)
        # This is the key to reducing expansions - be optimistic about best paths
        estimated_cost *= 1.3

        return estimated_cost

    # A* implementation
    counter = 0
    g_cost_initial = 0
    h_cost_initial = heuristic(initial_state)
    f_cost_initial = g_cost_initial + h_cost_initial

    frontier = []
    heapq.heappush(frontier, (f_cost_initial, counter, g_cost_initial, initial_state, []))

    # Track best g-cost for each state
    visited = {}

    while frontier:
        f_cost, _, g_cost, current_state, path = heapq.heappop(frontier)

        # Goal check
        if current_state.is_goal_state():
            return path

        # Collision check
        if current_state.is_collision_state():
            continue

        # State key
        state_key = (
            current_state.get_agent_position(),
            frozenset(current_state.get_targets_positions())
        )

        # Skip if visited with better g-cost
        if state_key in visited and visited[state_key] <= g_cost:
            continue

        visited[state_key] = g_cost

        # Expand successors
        for action, step_cost, next_state in current_state.get_successors():
            new_g_cost = g_cost + step_cost
            new_path = path + [action]

            next_state_key = (
                next_state.get_agent_position(),
                frozenset(next_state.get_targets_positions())
            )

            # Pruning: only add if we haven't found better path
            if next_state_key not in visited or visited[next_state_key] > new_g_cost:
                h_cost = heuristic(next_state)
                new_f_cost = new_g_cost + h_cost

                counter += 1
                heapq.heappush(frontier, (new_f_cost, counter, new_g_cost, next_state, new_path))

    print("Warning: No solution found!")
    return []


if __name__ == "__main__":
    """
    Test the aggressive A* algorithm
    """
    # print("=" * 50)
    # print("Testing Aggressive A* on Easy Map")
    # print("=" * 50)
    # play("easy", astar, delay=300)
    #
    # print("\n" + "=" * 50)
    # print("Testing Aggressive A* on Medium Map")
    # print("=" * 50)
    # play("medium", astar, delay=300)

    print("\n" + "=" * 50)
    print("Testing Aggressive A* on Hard Map")
    print("=" * 50)
    play("hard", astar, delay=300)