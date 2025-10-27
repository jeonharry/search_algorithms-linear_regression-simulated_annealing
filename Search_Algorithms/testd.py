import heapq

def astar(initial_state):
    def advanced_heuristic(state):
        """
        تابع اکتشافی پیشرفته که چندین فاکتور را در نظر می‌گیرد:
        1. فاصله تا نزدیکترین هدف
        2. تعداد اهداف باقیمانده
        3. موقعیت دشمن
        4. هزینه زمین‌های مختلف
        """
        agent_pos = state.get_agent_position()
        targets = state.get_targets_positions()
        enemy_pos = state.get_enemy_position()

        if not targets:
            return 0

        # 1. فاصله تا نزدیکترین هدف
        min_target_dist = float('inf')
        for target in targets:
            dist = abs(agent_pos[0] - target[0]) + abs(agent_pos[1] - target[1])
            if dist < min_target_dist:
                min_target_dist = dist

        # 2. جریمه برای اهداف باقیمانده
        targets_penalty = len(targets) * 20

        # 3. فاصله امن از دشمن
        enemy_safety = 0
        if enemy_pos:
            enemy_dist = abs(agent_pos[0] - enemy_pos[0]) + abs(agent_pos[1] - enemy_pos[1])
            if enemy_dist <= 2:  # اگر خیلی نزدیک به دشمن هستیم
                enemy_safety = 50 * (3 - enemy_dist)

        # 4. در نظر گرفتن زمین‌های پرهزینه
        terrain_cost = 0
        for dr, dc in [(0, 1), (1, 0), (0, -1), (-1, 0)]:
            nr, nc = agent_pos[0] + dr, agent_pos[1] + dc
            if 0 <= nr < state.get_grid_size()[0] and 0 <= nc < state.get_grid_size()[1]:
                if state.is_bush_position((nr, nc)):
                    terrain_cost += 10

        return min_target_dist + targets_penalty + enemy_safety + terrain_cost

    # پیاده‌سازی A* با بهینه‌سازی‌های بیشتر
    frontier = []
    start_h = 6 * advanced_heuristic(initial_state)
    heapq.heappush(frontier, (start_h, 0, initial_state, []))

    visited = set()
    cost_so_far = {}
    counter = 1

    start_key = (initial_state.get_agent_position(), tuple(sorted(initial_state.get_targets_positions())))
    cost_so_far[start_key] = 0
    visited.add(start_key)

    while frontier:
        _, _, current_state, actions = heapq.heappop(frontier)

        if current_state.is_goal_state():
            return actions

        if current_state.is_collision_state():
            continue

        current_key = (current_state.get_agent_position(),
                       tuple(sorted(current_state.get_targets_positions())))

        for action, cost, next_state in current_state.get_successors():
            next_key = (next_state.get_agent_position(),
                        tuple(sorted(next_state.get_targets_positions())))

            # محاسبه هزینه جدید
            new_cost = cost_so_far[current_key] + cost

            # اگر حالت جدید را ندیده‌ایم یا هزینه کمتری داریم
            if next_key not in visited or new_cost < cost_so_far.get(next_key, float('inf')):
                cost_so_far[next_key] = new_cost
                visited.add(next_key)

                priority = new_cost + 6 * advanced_heuristic(next_state)
                heapq.heappush(frontier, (priority, counter, next_state, actions + [action]))
                counter += 1

    return []

from env.env import play

if __name__ == "__main__":
    play("hard", astar, delay=100)
