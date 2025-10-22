from collections import deque

from env.env import play

def check_existence(list, item):
    for temp in list:
        if temp.get_agent_position() == item.get_agent_position() and temp.get_targets_frozenset()==item.get_targets_frozenset():
            return True
    return False

def bfs(state):
    frontier = deque()
    frontier.append(state)
    frontier_ac=deque()
    frontier_ac.append([])
    explored = []

    while frontier:
        current = frontier.popleft()
        actions=frontier_ac.popleft()
        if current.is_goal_state():
            return actions
        explored.append(current)
        for action,cost,successor in current.get_successors():
            if not check_existence(explored, successor) and not check_existence(frontier, successor) and not successor.is_collision_state():
                frontier.append(successor)
                frontier_ac.append(actions+[action])
    return None

if __name__ == "__main__":
    play('easy', bfs, delay=500)