from env.env import play
from collections import deque

def bfs(initial_state):
    queue = deque()
    visited = set()
    
    start_position = initial_state.get_agent_position()
    targets = frozenset(initial_state.get_targets_positions())
    enemy_position = initial_state.get_enemy_position()
    initial_state_tuple = (start_position, targets, enemy_position)
    
    queue.append((initial_state, []))
    visited.add(initial_state_tuple)
    
    while queue:
        current_state, path = queue.popleft()
        
        if current_state.is_goal_state():
            return path
        
        successors = current_state.get_successors()
        
        for action, cost, next_state in successors:
            if next_state.is_collision_state():
                continue
            
            next_position = next_state.get_agent_position()
            remaining_targets = frozenset(next_state.get_targets_positions())
            next_enemy_position = next_state.get_enemy_position()
            next_state_tuple = (next_position, remaining_targets, next_enemy_position)
            
            if next_state_tuple not in visited:
                visited.add(next_state_tuple)
                new_path = path + [action]
                queue.append((next_state, new_path))
    
    return []

from collections import deque

def bfs_with_wait(initial_state):
    
    def manhattan_distance(pos1, pos2):
        return abs(pos1[0] - pos2[0]) + abs(pos1[1] - pos2[1])
    
    def is_enemy_blocking(agent_pos, successors, enemy_pos):
        if enemy_pos is None:
            return False
        
        if manhattan_distance(agent_pos, enemy_pos) > 3:
            return False
        
        safe_moves = 0
        for action, cost, next_state in successors:
            if not next_state.is_collision_state():
                next_pos = next_state.get_agent_position()
                dist_before = manhattan_distance(agent_pos, enemy_pos)
                dist_after = manhattan_distance(next_pos, enemy_pos)
                if dist_after >= dist_before:
                    safe_moves += 1
        
        return safe_moves == 0
    
    queue = deque()
    visited = set()
    
    start_position = initial_state.get_agent_position()
    targets = frozenset(initial_state.get_targets_positions())
    enemy_position = initial_state.get_enemy_position()
    initial_state_tuple = (start_position, targets, enemy_position)
    
    queue.append((initial_state, []))
    visited.add(initial_state_tuple)
    
    while queue:
        current_state, path = queue.popleft()
        
        if current_state.is_goal_state():
            return path
        
        current_position = current_state.get_agent_position()
        current_targets = frozenset(current_state.get_targets_positions())
        enemy_position = current_state.get_enemy_position()
        
        successors = list(current_state.get_successors())
        all_successors = current_state.get_all_successors()
        
        has_wall = len(all_successors) > len(successors)
        
        if has_wall and enemy_position is not None:
            if is_enemy_blocking(current_position, successors, enemy_position):
                for action, cost, next_state in all_successors:
                    next_position = next_state.get_agent_position()
                    if next_position == current_position:
                        if not next_state.is_collision_state():
                            successors.append((action, cost, next_state))
        
        for action, cost, next_state in successors:
            if next_state.is_collision_state():
                continue
            
            next_position = next_state.get_agent_position()
            remaining_targets = frozenset(next_state.get_targets_positions())
            next_enemy_position = next_state.get_enemy_position()
            next_state_tuple = (next_position, remaining_targets, next_enemy_position)
            
            if next_state_tuple not in visited:
                visited.add(next_state_tuple)
                queue.append((next_state, path + [action]))
    
    return []

if __name__ == "__main__":
    play('easy', bfs, delay=50)