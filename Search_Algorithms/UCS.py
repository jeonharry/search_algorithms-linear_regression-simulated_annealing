from env.env import play
import heapq

def ucs(initial_state):
    counter = 0
    frontier = [(0, counter, initial_state)]
    explored = {(initial_state.get_agent_position(), initial_state.get_targets_frozenset()): (0, [])}


    while frontier:
        current_cost, _, current_state = heapq.heappop(frontier)

        if current_state.is_goal_state():
            return explored[(current_state.get_agent_position(), current_state.get_targets_frozenset())][1]
            #returns actions need to be done to reach this state

        if current_state.is_collision_state():
            continue

        for action, cost, successor in current_state.get_successors():
            total_cost = current_cost + cost
            if ( (successor.get_agent_position(), successor.get_targets_frozenset()) not in explored
                    or total_cost < explored[(successor.get_agent_position(), successor.get_targets_frozenset())][0]):
                explored[(successor.get_agent_position(), successor.get_targets_frozenset())] = (total_cost, explored[(current_state.get_agent_position(), current_state.get_targets_frozenset())][1] + [action])
                counter += 1
                heapq.heappush(frontier, (total_cost, counter, successor))

    return []

if __name__ == "__main__":
    play('easy', ucs, delay = 500)