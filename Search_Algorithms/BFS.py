from collections import deque

from env.env import play

def bfs(initial_state):
    frontier = deque()
    frontier.append((initial_state,[]))
    explored = set()
    explored.add(initial_state)

    while frontier:
        current_state, actions = frontier.popleft()

        if current_state.is_goal_state():
            return actions

        if current_state.is_collision_state():
            continue

        for action, cost, successor in current_state.get_successors():
            if successor not in explored:
                frontier.append((successor, actions + [action]))
                explored.add(successor)

    return []

if __name__ == "__main__":
    play('easy', bfs, delay=100)