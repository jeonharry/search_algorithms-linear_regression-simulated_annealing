import heapq
import math
from env.env import play


def heuristic(state, target):
    """تابع اکتشافی برای فاصله تا یک هدف خاص"""
    agent_pos = state.get_agent_position()
    return abs(agent_pos[0] - target[0]) + abs(agent_pos[1] - target[1])


def simple_a_star(initial_state):
    """الگوریتم A* ساده که تمام ستاره‌ها را جمع می‌کند"""
    all_actions = []
    current_state = initial_state
    collected_targets = set()

    # تا زمانی که تمام ستاره‌ها جمع شوند
    while len(collected_targets) < len(initial_state.get_targets_positions()):
        remaining_targets = [t for t in current_state.get_targets_positions() if t not in collected_targets]

        if not remaining_targets:
            break  # تمام ستاره‌ها جمع شده‌اند

        # پیدا کردن نزدیکترین ستاره قابل دسترس
        closest_target = None
        shortest_path = None
        min_distance = float('inf')

        for target in remaining_targets:
            path = find_path_to_target(current_state, target)
            if path:
                path_length = len(path)
                if path_length < min_distance:
                    min_distance = path_length
                    closest_target = target
                    shortest_path = path

        if not shortest_path:
            print("Warning: No path found to any remaining target!")
            break

        # افزودن مسیر به لیست اکشن‌ها
        all_actions.extend(shortest_path)

        # شبیه‌سازی حرکت برای به‌روزرسانی حالت
        for action in shortest_path:
            moved = False
            for act, cost, next_state in current_state.get_successors():
                if act == action:
                    current_state = next_state
                    moved = True

                    # اگر به ستاره‌ای رسیدیم، آن را به لیست اضافه کنیم
                    if current_state.get_agent_position() in remaining_targets:
                        collected_targets.add(current_state.get_agent_position())
                    break

            if not moved:
                print(f"Warning: Failed to execute action {action}")
                break

        # بررسی وضعیت بازی
        if current_state.is_collision_state():
            print("Collision with enemy! Mission failed.")
            break

        if len(all_actions) > 1000:  # جلوگیری از حلقه بی‌نهایت
            print("Warning: Too many actions, stopping...")
            break

    return all_actions


def find_path_to_target(start_state, target):
    """پیدا کردن مسیر به یک هدف خاص با A*"""
    frontier = []
    counter = 0

    start_pos = start_state.get_agent_position()
    start_key = start_pos

    # ساختارهای داده برای پیگیری
    g_costs = {start_key: 0}
    came_from = {}
    heapq.heappush(frontier, (0, counter, start_state, []))

    visited = set([start_key])

    while frontier:
        _, _, current_state, path = heapq.heappop(frontier)
        current_pos = current_state.get_agent_position()

        # اگر به هدف رسیدیم
        if current_pos == target:
            return path

        for action, cost, next_state in current_state.get_successors():
            next_pos = next_state.get_agent_position()
            next_key = next_pos

            # جلوگیری از موقعیت‌های خطرناک
            enemy_pos = next_state.get_enemy_position()
            enemy_next_pos = next_state.get_enemy_next_position()

            if (next_pos == enemy_pos or next_pos == enemy_next_pos):
                continue

            # محاسبه هزینه جدید
            new_g = g_costs.get(current_pos, float('inf')) + cost

            if next_key not in g_costs or new_g < g_costs[next_key]:
                g_costs[next_key] = new_g
                priority = new_g + heuristic(next_state, target)
                counter += 1
                new_path = path + [action]

                heapq.heappush(frontier, (priority, counter, next_state, new_path))
                came_from[next_key] = (current_pos, action)

    return []  # هیچ مسیری پیدا نشد


# نسخه جایگزین با استراتژی متفاوت
def improved_a_star(initial_state):
    """الگوریتم A* بهبود یافته با استراتژی جمع‌آوری تدریجی"""
    all_actions = []
    current_state = initial_state

    # لیست تمام ستاره‌ها
    all_targets = set(initial_state.get_targets_positions())
    collected_targets = set()

    while collected_targets != all_targets:
        remaining_targets = all_targets - collected_targets

        if not remaining_targets:
            break

        # پیدا کردن مسیر به هر ستاره باقی‌مانده و انتخاب کوتاه‌ترین
        best_path = None
        best_target = None
        min_length = float('inf')

        for target in remaining_targets:
            path = find_safe_path(current_state, target)
            if path and len(path) < min_length:
                min_length = len(path)
                best_path = path
                best_target = target

        if not best_path:
            print("No safe path to any target!")
            break

        # اجرای مسیر
        for action in best_path:
            all_actions.append(action)
            # به روزرسانی حالت
            for act, cost, next_state in current_state.get_successors():
                if act == action:
                    current_state = next_state
                    break

            # بررسی اگر در حین حرکت ستاره‌ای جمع شده باشد
            if current_state.get_agent_position() in remaining_targets:
                collected_targets.add(current_state.get_agent_position())

        # بررسی برخورد
        if current_state.is_collision_state():
            print("Enemy collision!")
            break

    return all_actions


def find_safe_path(start_state, target):
    """پیدا کردن مسیر امن به یک هدف"""
    return find_path_to_target(start_state, target)  # از تابع اصلی استفاده می‌کند


if __name__ == "__main__":
    # تست با نقشه easy
    play("hard", improved_a_star, delay=100)

    # یا از نسخه ساده استفاده کنید:
    # play("easy", simple_a_star, delay=500)