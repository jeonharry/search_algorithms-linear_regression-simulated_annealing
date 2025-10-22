from collections import deque

from env.env import play

def check_existence(input_list, target):
    for item in input_list:
        if (item.get_agent_position() == target.get_agent_position()
                and item.get_targets_frozenset()==target.get_targets_frozenset()):
            return True
    return False

def bfs(initial_state):
    frontier = deque()
    frontier.append(initial_state)
    actions_frontier = deque()
    actions_frontier.append([])
    explored = []

    while frontier:
        current_state = frontier.popleft()
        actions = actions_frontier.popleft()

        if current_state.is_goal_state():
            return actions

        explored.append(current_state)

        for action, cost, successor in current_state.get_successors():
            if (not check_existence(explored, successor)
                    and not check_existence(frontier, successor)
                    and not successor.is_collision_state()):
                frontier.append(successor)
                actions_frontier.append(actions + [action])
    return None

if __name__ == "__main__":
    play('easy', bfs, delay=500)