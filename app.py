from flask import Flask, request, jsonify
from flask_cors import CORS
import heapq
from collections import deque

app = Flask(__name__)
CORS(app)

BASE_STATION = (0, 0)
MAX_ENERGY = 100

ENERGY_COST = {
    "MOVE_FLAT": 2,
    "MOVE_SAND": 3,
    "COLLECT_SAMPLE": 5,
    "RECHARGE": 0
}

class RoverState:
    def __init__(self, pos, bat, samples, energy_used, steps=0, parent=None, action=None):
        self.pos = pos
        self.bat = bat
        self.samples = samples # Tuple of booleans
        self.energy_used = energy_used
        self.steps = steps
        self.parent = parent
        self.action = action
        self.h = 0
        self.f = 0

    def __lt__(self, other):
        return self.f < other.f

    def __hash__(self):
        return hash((self.pos, self.samples, self.bat))

    def __eq__(self, other):
        return (self.pos, self.samples, self.bat) == (other.pos, other.samples, other.bat)

def get_heuristic(pos, samples, targets):
    uncollected = [targets[i] for i, s in enumerate(samples) if not s]
    if not uncollected:
        return (abs(pos[0]) + abs(pos[1])) * ENERGY_COST["MOVE_FLAT"]
    
    # Manhattan distance to nearest target
    min_dist = min(abs(pos[0]-t[0]) + abs(pos[1]-t[1]) for t in uncollected)
    return (min_dist * ENERGY_COST["MOVE_FLAT"]) + ENERGY_COST["COLLECT_SAMPLE"]

def get_successors(state, terrain, targets, modifier=0):
    succ = []
    r, c = state.pos
    
    # 1. Movement & Automatic Collection
    for dr, dc in [(-1,0), (1,0), (0,-1), (0,1)]:
        nr, nc = r+dr, c+dc
        if 0 <= nr < len(terrain) and 0 <= nc < len(terrain[0]) and terrain[nr][nc] != 9:
            move_cost = (ENERGY_COST["MOVE_FLAT"] if terrain[nr][nc] == 0 else ENERGY_COST["MOVE_SAND"]) + modifier
            
            # Check if destination is an uncollected sample
            new_samples = list(state.samples)
            total_action_cost = move_cost
            action_desc = f"Move to ({nr},{nc})"
            
            if (nr, nc) in targets:
                idx = targets.index((nr, nc))
                if not new_samples[idx]:
                    total_action_cost += ENERGY_COST["COLLECT_SAMPLE"]
                    new_samples[idx] = True
                    action_desc = f"Move & Collect at ({nr},{nc})"
            
            if state.bat >= total_action_cost:
                succ.append(RoverState(
                    (nr, nc), 
                    state.bat - total_action_cost, 
                    tuple(new_samples), 
                    state.energy_used + total_action_cost,
                    state.steps + 1,
                    state, 
                    action_desc
                ))
    
    # 2. Recharge (only at base)
    if state.pos == BASE_STATION and state.bat < MAX_ENERGY:
        succ.append(RoverState(
            state.pos, 
            MAX_ENERGY, 
            state.samples, 
            state.energy_used, 
            state.steps,
            state, 
            "Recharge Battery"
        ))
        
    return succ

@app.route('/solve', methods=['POST'])
def solve():
    data = request.json
    algo = data.get('algorithm', 'astar')
    terrain = data.get('map')
    targets = [tuple(t) for t in data.get('targets')]
    modifier = data.get('weather_modifier', 0)
    
    start = RoverState(BASE_STATION, MAX_ENERGY, tuple([False]*len(targets)), 0)
    
    frontier = []
    if algo == 'astar':
        start.h = get_heuristic(start.pos, start.samples, targets)
        start.f = start.energy_used + start.h
        heapq.heappush(frontier, (start.f, start))
    elif algo == 'ucs':
        start.f = start.energy_used
        heapq.heappush(frontier, (start.f, start))
    elif algo == 'bfs':
        # BFS uses steps as the priority (Queue)
        frontier = deque([start])
    else: # DFS
        frontier = [start]
        
    explored = {}
    expansion_trace = []
    nodes_expanded = 0
    
    while frontier:
        nodes_expanded += 1
        if algo == 'astar' or algo == 'ucs':
            _, curr = heapq.heappop(frontier)
        elif algo == 'bfs':
            curr = frontier.popleft()
        else: # DFS
            curr = frontier.pop()
            
        expansion_trace.append(list(curr.pos))
        
        # Mission Goal: All samples collected AND returned to base
        if all(curr.samples) and curr.pos == BASE_STATION:
            path = []
            temp = curr
            while temp:
                path.append({
                    "loc": list(temp.pos), 
                    "bat": temp.bat, 
                    "collected": list(temp.samples), 
                    "cost": temp.energy_used, 
                    "action": temp.action or "Start"
                })
                temp = temp.parent
            return jsonify({
                "status": "success", 
                "path": path[::-1], 
                "expansion_trace": expansion_trace, 
                "nodes_expanded": nodes_expanded
            })
            
        if nodes_expanded > 10000: break
            
        for s in get_successors(curr, terrain, targets, modifier):
            # For A*/UCS, we track minimal energy
            # For BFS, we track minimal steps
            # For DFS, we just track visited states
            state_key = (s.pos, s.samples, s.bat)
            
            if algo == 'bfs':
                if (s.pos, s.samples) not in explored: # Simple visited for BFS
                    explored[(s.pos, s.samples)] = True
                    frontier.append(s)
            elif algo == 'dfs':
                if (s.pos, s.samples, s.bat) not in explored:
                    explored[(s.pos, s.samples, s.bat)] = True
                    frontier.append(s)
            else: # A* or UCS
                if s.energy_used < explored.get(state_key, float('inf')):
                    explored[state_key] = s.energy_used
                    s.h = get_heuristic(s.pos, s.samples, targets) if algo == 'astar' else 0
                    s.f = s.energy_used + s.h
                    heapq.heappush(frontier, (s.f, s))
                    
    return jsonify({"status": "error", "message": "No solution found. Check if paths are blocked!"})

if __name__ == '__main__':
    app.run(debug=True, port=5000)
