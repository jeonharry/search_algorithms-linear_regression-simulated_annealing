from env.env import play


def dls(current_state, actions, limit, explored, transposition):
    if current_state.is_goal_state():
        return actions

    if current_state.is_collision_state():
        return None

    if current_state.get_step_count() >= limit:
        return None

    if (current_state.get_agent_position(), current_state.get_targets_frozenset()) in transposition and transposition[(current_state.get_agent_position(), current_state.get_targets_frozenset())] <= current_state.get_step_count():
        return None

    for action, cost, successor in current_state.get_successors():
        if (successor.get_agent_position(), successor.get_targets_frozenset()) not in explored:
            explored.add((successor.get_agent_position(), successor.get_targets_frozenset()))
            result = dls(successor, actions + [action], limit, explored, transposition)
            if result is not None:
                return result
            explored.remove((successor.get_agent_position(), successor.get_targets_frozenset()))

    #if it didnt work with more remaining depth it definitely wouldnt work with less remaining step
    transposition[(current_state.get_agent_position(), current_state.get_targets_frozenset())] = current_state.get_step_count()
    return None

def ids(initial_state):
    #limit based on previous runs is near 40 for medium map
    limit = 0
    while True:
        result = dls(initial_state, [], limit,{(initial_state.get_agent_position(), initial_state.get_targets_frozenset())}, {})
        if result is not None:
            return result
        limit += 1

if __name__ == "__main__":
    play('easy', ids, delay=100)