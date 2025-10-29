import heapq
from env.env import play


def astar(initial_state):


    def calculate_weighted_distance(pos1, pos2, bushes):
        """
        Calculate actual estimated cost between two positions
        considering bushes in the path
        """
        manhattan = abs(pos1[0] - pos2[0]) + abs(pos1[1] - pos2[1])

        if manhattan == 0:
            return 0

        # Rectangle between two points
        min_r = min(pos1[0], pos2[0])
        max_r = max(pos1[0], pos2[0])
        min_c = min(pos1[1], pos2[1])
        max_c = max(pos1[1], pos2[1])

        # Count bushes in path
        bushes_in_path = 0
        for bush in bushes:
            if min_r <= bush[0] <= max_r and min_c <= bush[1] <= max_c:
                bushes_in_path += 1

        # Estimate: assume we cross some percentage of bushes
        area = (max_r - min_r + 1) * (max_c - min_c + 1)
        bush_density = bushes_in_path / max(area, 1)

        # Expected bush crossings
        expected_bushes = manhattan * bush_density

        base_cost = manhattan * 5
        bush_cost = expected_bushes * 95  # 100 - 5

        return base_cost + bush_cost

    def get_nearest_target_with_cost(pos, targets, bushes):
        """
        Find nearest target considering actual terrain cost
        """
        if not targets:
            return None, 0

        min_cost = float('inf')
        nearest = None

        for target in targets:
            cost = calculate_weighted_distance(pos, target, bushes)
            if cost < min_cost:
                min_cost = cost
                nearest = target

        return nearest, min_cost

    def heuristic(state):
        """
        Advanced multi-strategy heuristic
        """
        agent_pos = state.get_agent_position()
        targets = list(state.get_targets_positions())

        if not targets:
            return 0

        bushes = state.get_bushes_positions()
        enemy_pos = state.get_enemy_position()
        enemy_path = state.get_enemy_path() if state.get_enemy_path() else []

        # Strategy 1: Single target - direct weighted path
        if len(targets) == 1:
            target = targets[0]
            cost = calculate_weighted_distance(agent_pos, target, bushes)

            # Enemy penalty only if really close
            if enemy_pos:
                enemy_dist = abs(agent_pos[0] - enemy_pos[0]) + \
                             abs(agent_pos[1] - enemy_pos[1])
                if enemy_dist <= 1:
                    cost += 5000

            return cost

        # Strategy 2: Multiple targets - Greedy TSP with weighted edges
        remaining = targets.copy()
        current = agent_pos
        total_cost = 0

        # Greedy nearest neighbor tour
        while remaining:
            nearest, cost = get_nearest_target_with_cost(current, remaining, bushes)
            if nearest:
                total_cost += cost
                current = nearest
                remaining.remove(nearest)

        # Strategy 3: Cluster-based adjustment
        # If targets are clustered, reduce estimate (easier to collect)
        if len(targets) >= 3:
            # Calculate average pairwise distance
            total_dist = 0
            count = 0
            for i, t1 in enumerate(targets):
                for t2 in targets[i + 1:]:
                    total_dist += abs(t1[0] - t2[0]) + abs(t1[1] - t2[1])
                    count += 1

            avg_distance = total_dist / count if count > 0 else 0

            # If clustered (avg distance small), reduce estimate
            if avg_distance < 5:
                total_cost *= 0.85
            elif avg_distance > 15:
                total_cost *= 1.1

        # Strategy 4: Smart enemy avoidance
        if enemy_pos and enemy_path:
            # Only penalize if we MUST pass through enemy zone
            enemy_zone = set(enemy_path)

            # Check if any target is in enemy zone
            targets_in_danger = sum(1 for t in targets if t in enemy_zone)

            if targets_in_danger > 0:
                # Must deal with enemy - moderate penalty
                total_cost += targets_in_danger * 1000

            # Immediate danger
            agent_to_enemy = abs(agent_pos[0] - enemy_pos[0]) + \
                             abs(agent_pos[1] - enemy_pos[1])

            if agent_to_enemy <= 1:
                total_cost += 8000
            elif agent_to_enemy == 2:
                total_cost += 2000

        # Strategy 5: Weighted inflation based on complexity
        num_targets = len(targets)

        if num_targets <= 2:
            # Few targets - be more aggressive (greedy)
            inflation = 1.5
        elif num_targets <= 4:
            # Medium - balanced
            inflation = 1.3
        else:
            # Many targets - be more careful
            inflation = 1.2

        total_cost *= inflation

        return total_cost

    # A* main algorithm
    counter = 0
    g_cost_initial = 0
    h_cost_initial = heuristic(initial_state)
    f_cost_initial = g_cost_initial + h_cost_initial

    frontier = []
    heapq.heappush(frontier, (f_cost_initial, counter, g_cost_initial, initial_state, []))

    visited = {}

    while frontier:
        f_cost, _, g_cost, current_state, path = heapq.heappop(frontier)

        # Goal check
        if current_state.is_goal_state():
            return path

        # Collision check
        if current_state.is_collision_state():
            continue

        # State representation
        state_key = (
            current_state.get_agent_position(),
            frozenset(current_state.get_targets_positions())
        )

        # Visited check with tolerance
        if state_key in visited:
            if visited[state_key] <= g_cost:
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

            # Add to frontier if promising
            if next_state_key not in visited or visited[next_state_key] > new_g_cost:
                h_cost = heuristic(next_state)
                new_f_cost = new_g_cost + h_cost

                counter += 1
                heapq.heappush(frontier, (new_f_cost, counter, new_g_cost, next_state, new_path))

    print("Warning: No solution found!")
    return []


if __name__ == "__main__":
    """
    Test optimized A*
    """
    # print("=" * 60)
    # print("Testing OPTIMIZED A* on Easy Map")
    # print("=" * 60)
    # play("easy", astar, delay=200)
    #
    # print("\n" + "=" * 60)
    # print("Testing OPTIMIZED A* on Medium Map")
    # print("=" * 60)
    # play("medium", astar, delay=200)

    print("\n" + "=" * 60)
    print("Testing OPTIMIZED A* on Hard Map")
    print("=" * 60)
    play("hard", astar, delay=100)