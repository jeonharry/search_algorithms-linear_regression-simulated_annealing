from env.env import play

def dls(current, actions, depth, checked):
    if current.is_goal_state():
        return actions
    if depth==0:
        return None
    checked.append((current.get_agent_position(),current.get_targets_frozenset()))
    for action, cost, successor in current.get_successors():
        if (successor.get_agent_position(),successor.get_targets_frozenset()) not in checked and not successor.is_collision_state():
            result=dls(successor, actions + [action], depth - 1, checked.copy())
            if result is not None:
                return result
    return None

def ids(initial_state):
    depth = 0
    while True:
        result = dls(initial_state, [], depth,[])
        if result is not None:
            return result
        depth+=1

if __name__ == "__main__":
    play('easy', ids, delay=500)