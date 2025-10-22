import itertools

from env.env import play
import heapq

def ucs(initial_state):
    counter = itertools.count()
    priority_queue = [(0, next(counter), initial_state)]
    explored = {(initial_state.get_agent_position(), initial_state.get_targets_frozenset()): (0, [])}


    while priority_queue:
        current_cost, _,current_state = heapq.heappop(priority_queue)
        if current_state.is_goal_state():
            return explored[(current_state.get_agent_position(), current_state.get_targets_frozenset())][1]
        for action, cost, successor in current_state.get_successors():
            total_cost = current_cost + cost
            if (successor.get_agent_position(),successor.get_targets_frozenset()) not in explored or total_cost<explored[(successor.get_agent_position(),successor.get_targets_frozenset())][0] and not successor.is_collision_state():
                explored[(successor.get_agent_position(),successor.get_targets_frozenset())] = (total_cost,explored[(current_state.get_agent_position(), current_state.get_targets_frozenset())][1]+[action])
                heapq.heappush(priority_queue, (total_cost,next(counter),successor))
    return None

if __name__ == "__main__":
    play('easy', ucs, delay = 500)