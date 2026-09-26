"""
Mars Rover Autonomous Mission - Flask Backend API
=================================================
Provides the /solve endpoint consumed by the web frontend.
Supports A*, UCS, BFS, and DFS search algorithms on a dynamic terrain grid.

Start the server:  python app.py
Endpoint:          POST /solve
"""

import heapq
from collections import deque

from flask import Flask, request, jsonify
from flask_cors import CORS

app = Flask(__name__)
CORS(app)

# ---------------------------------------------------------------------------
# Configuration Constants
# ---------------------------------------------------------------------------
BASE_STATION = (0, 0)
MAX_ENERGY = 100

ENERGY_COST = {
    "MOVE_FLAT": 2,
    "MOVE_SAND": 3,
    "COLLECT_SAMPLE": 5,
    "RECHARGE": 0,
}

# Terrain cell type identifiers
TERRAIN_OBSTACLE = 9
TERRAIN_FLAT = 0

# Algorithm name constants (avoids raw-string comparisons throughout the code)
ALGO_ASTAR = "astar"
ALGO_UCS   = "ucs"
ALGO_BFS   = "bfs"
ALGO_DFS   = "dfs"
SUPPORTED_ALGORITHMS = {ALGO_ASTAR, ALGO_UCS, ALGO_BFS, ALGO_DFS}

# Safety cap on search iterations
MAX_SEARCH_ITERATIONS = 10_000


# ---------------------------------------------------------------------------
# Rover State
# ---------------------------------------------------------------------------
class RoverState:
    """
    Represents one node in the search tree.

    Attributes:
        pos        -- (row, col) grid position
        battery    -- remaining energy units
        samples    -- tuple of bools, True where sample has been collected
        energy_used-- cumulative energy spent (g-cost)
        steps      -- number of actions taken (used by BFS)
        parent     -- parent RoverState (None for start node)
        action     -- human-readable description of the action that led here
        h          -- heuristic estimate h(n) (A* only)
        f          -- total cost estimate f(n) = g(n) + h(n)
    """

    def __init__(self, pos, battery, samples, energy_used,
                 steps=0, parent=None, action=None):
        self.pos = pos
        self.battery = battery
        self.samples = samples      # tuple of bools
        self.energy_used = energy_used
        self.steps = steps
        self.parent = parent
        self.action = action
        self.h = 0
        self.f = 0

    # heapq ordering
    def __lt__(self, other):
        return self.f < other.f

    # visited-set / visited-dict hashing
    def __hash__(self):
        return hash((self.pos, self.samples, self.battery))

    def __eq__(self, other):
        return (self.pos, self.samples, self.battery) == (other.pos, other.samples, other.battery)

    def is_goal(self):
        """Return True when all samples are collected and rover is at base."""
        return all(self.samples) and self.pos == BASE_STATION


# ---------------------------------------------------------------------------
# Heuristic
# ---------------------------------------------------------------------------
def compute_heuristic(pos, samples, targets):
    """
    Admissible heuristic for A*: lower bound on remaining energy from pos.

    When samples remain: (Manhattan dist to nearest target * cheapest move) + collect cost.
    When all collected:  Manhattan dist to base * cheapest move cost.
    """
    min_move_cost = ENERGY_COST["MOVE_FLAT"]   # MOVE_FLAT is always <= MOVE_SAND

    uncollected = [targets[i] for i, collected in enumerate(samples) if not collected]

    if not uncollected:
        dist_to_base = abs(pos[0] - BASE_STATION[0]) + abs(pos[1] - BASE_STATION[1])
        return dist_to_base * min_move_cost

    nearest_dist = min(
        abs(pos[0] - t[0]) + abs(pos[1] - t[1])
        for t in uncollected
    )
    return (nearest_dist * min_move_cost) + ENERGY_COST["COLLECT_SAMPLE"]


# ---------------------------------------------------------------------------
# Successor Generation
# ---------------------------------------------------------------------------
def get_successors(state, terrain, targets, weather_penalty=0):
    """
    Return all states reachable from state in one action.

    Actions:
      1. Move to an adjacent cell (cost = terrain cost + weather_penalty).
         If the destination is an uncollected target, the sample is
         automatically collected in the same action.
      2. Recharge at base station (only when battery is not full).

    Parameters:
        state          -- current RoverState
        terrain        -- 2-D list (grid) of terrain cell values
        targets        -- list of (row, col) target positions
        weather_penalty-- extra energy cost per move (e.g., during dust storms)
    """
    successors = []
    r, c = state.pos
    rows, cols = len(terrain), len(terrain[0])

    # --- Movement (and automatic sample collection on arrival) ---
    for delta_r, delta_c in [(-1, 0), (1, 0), (0, -1), (0, 1)]:
        nr, nc = r + delta_r, c + delta_c

        if not (0 <= nr < rows and 0 <= nc < cols):
            continue
        if terrain[nr][nc] == TERRAIN_OBSTACLE:
            continue

        move_cost = (
            (ENERGY_COST["MOVE_FLAT"] if terrain[nr][nc] == TERRAIN_FLAT else ENERGY_COST["MOVE_SAND"])
            + weather_penalty
        )

        new_samples = list(state.samples)
        total_cost = move_cost
        action_desc = f"Move to ({nr},{nc})"

        # Collect sample automatically if arriving at an uncollected target
        if (nr, nc) in targets:
            idx = targets.index((nr, nc))
            if not new_samples[idx]:
                total_cost += ENERGY_COST["COLLECT_SAMPLE"]
                new_samples[idx] = True
                action_desc = f"Move & Collect at ({nr},{nc})"

        if state.battery >= total_cost:
            successors.append(RoverState(
                pos=(nr, nc),
                battery=state.battery - total_cost,
                samples=tuple(new_samples),
                energy_used=state.energy_used + total_cost,
                steps=state.steps + 1,
                parent=state,
                action=action_desc,
            ))

    # --- Recharge at base ---
    if state.pos == BASE_STATION and state.battery < MAX_ENERGY:
        successors.append(RoverState(
            pos=state.pos,
            battery=MAX_ENERGY,
            samples=state.samples,
            energy_used=state.energy_used,   # recharge is free
            steps=state.steps,
            parent=state,
            action="Recharge Battery",
        ))

    return successors


# ---------------------------------------------------------------------------
# Request Parsing and Validation
# ---------------------------------------------------------------------------
def parse_request(data):
    """
    Extract and validate the fields from the incoming JSON request.

    Returns a dict with keys: algorithm, terrain, targets, weather_penalty.
    Raises ValueError with a descriptive message on invalid input.
    """
    if not data:
        raise ValueError("Request body is missing or not valid JSON.")

    algorithm = data.get("algorithm", ALGO_ASTAR).lower()
    if algorithm not in SUPPORTED_ALGORITHMS:
        raise ValueError(
            f"Unknown algorithm '{algorithm}'. "
            f"Supported: {sorted(SUPPORTED_ALGORITHMS)}"
        )

    terrain = data.get("map")
    if not terrain or not isinstance(terrain, list):
        raise ValueError("'map' field is required and must be a 2-D list.")

    raw_targets = data.get("targets")
    if not raw_targets or not isinstance(raw_targets, list):
        raise ValueError("'targets' field is required and must be a list of [row, col] pairs.")

    targets = [tuple(t) for t in raw_targets]
    weather_penalty = int(data.get("weather_modifier", 0))

    return {
        "algorithm": algorithm,
        "terrain": terrain,
        "targets": targets,
        "weather_penalty": weather_penalty,
    }


# ---------------------------------------------------------------------------
# Path Reconstruction
# ---------------------------------------------------------------------------
def reconstruct_path(goal_state):
    """
    Walk parent pointers from goal back to start and return the path as a
    list of step-dicts ordered from start to goal.

    Each dict matches the frontend contract:
        loc       -- [row, col]
        bat       -- remaining battery
        collected -- list of bools
        cost      -- cumulative energy used
        action    -- action description
    """
    steps = []
    node = goal_state
    while node:
        steps.append({
            "loc":       list(node.pos),
            "bat":       node.battery,
            "collected": list(node.samples),
            "cost":      node.energy_used,
            "action":    node.action or "Start",
        })
        node = node.parent
    steps.reverse()
    return steps


# ---------------------------------------------------------------------------
# Search Execution
# ---------------------------------------------------------------------------
def run_search(algorithm, terrain, targets, weather_penalty):
    """
    Execute the selected search algorithm and return the result dict.

    Returns:
        On success: {"status": "success", "path": [...], "expansion_trace": [...], "nodes_expanded": N}
        On failure: {"status": "error",   "message": "..."}
    """
    initial_samples = tuple([False] * len(targets))
    start = RoverState(
        pos=BASE_STATION,
        battery=MAX_ENERGY,
        samples=initial_samples,
        energy_used=0,
    )

    frontier, explored = _initialise_frontier(algorithm, start, targets)
    expansion_trace = []
    nodes_expanded = 0

    while frontier:
        nodes_expanded += 1
        current = _pop_frontier(algorithm, frontier)

        expansion_trace.append(list(current.pos))

        if current.is_goal():
            return {
                "status": "success",
                "path": reconstruct_path(current),
                "expansion_trace": expansion_trace,
                "nodes_expanded": nodes_expanded,
            }

        if nodes_expanded > MAX_SEARCH_ITERATIONS:
            break

        for successor in get_successors(current, terrain, targets, weather_penalty):
            _push_if_better(algorithm, frontier, explored, successor, targets)

    return {"status": "error", "message": "No solution found. Check if paths are blocked!"}


def _initialise_frontier(algorithm, start, targets):
    """
    Create and populate the initial frontier and explored structures
    appropriate for the chosen algorithm.

    Returns (frontier, explored).
    """
    explored = {}

    if algorithm == ALGO_ASTAR:
        start.h = compute_heuristic(start.pos, start.samples, targets)
        start.f = start.energy_used + start.h
        frontier = []
        heapq.heappush(frontier, (start.f, start))

    elif algorithm == ALGO_UCS:
        start.f = start.energy_used
        frontier = []
        heapq.heappush(frontier, (start.f, start))

    elif algorithm == ALGO_BFS:
        frontier = deque([start])

    else:  # ALGO_DFS
        frontier = [start]

    return frontier, explored


def _pop_frontier(algorithm, frontier):
    """Remove and return the next state from the frontier."""
    if algorithm in (ALGO_ASTAR, ALGO_UCS):
        _, state = heapq.heappop(frontier)
        return state
    if algorithm == ALGO_BFS:
        return frontier.popleft()
    return frontier.pop()  # DFS


def _push_if_better(algorithm, frontier, explored, successor, targets):
    """
    Add successor to the frontier only if it improves on any previously
    seen path to the same state (algorithm-specific definition of "better").
    """
    if algorithm == ALGO_BFS:
        key = (successor.pos, successor.samples)
        if key not in explored:
            explored[key] = True
            frontier.append(successor)

    elif algorithm == ALGO_DFS:
        key = (successor.pos, successor.samples, successor.battery)
        if key not in explored:
            explored[key] = True
            frontier.append(successor)

    else:  # A* or UCS: improve on lowest energy seen for this state
        state_key = (successor.pos, successor.samples, successor.battery)
        if successor.energy_used < explored.get(state_key, float("inf")):
            explored[state_key] = successor.energy_used
            successor.h = compute_heuristic(successor.pos, successor.samples, targets) \
                          if algorithm == ALGO_ASTAR else 0
            successor.f = successor.energy_used + successor.h
            heapq.heappush(frontier, (successor.f, successor))


# ---------------------------------------------------------------------------
# Flask Route
# ---------------------------------------------------------------------------
@app.route("/solve", methods=["POST"])
def solve():
    """
    POST /solve

    Request JSON:
        algorithm        -- "astar" | "ucs" | "bfs" | "dfs"  (default: "astar")
        map              -- 2-D list of terrain values (0=flat, 1=sand, 9=obstacle)
        targets          -- list of [row, col] sample locations
        weather_modifier -- integer extra cost per move (default: 0)

    Response JSON (success):
        status           -- "success"
        path             -- list of step objects {loc, bat, collected, cost, action}
        expansion_trace  -- list of [row, col] showing search expansion order
        nodes_expanded   -- integer total nodes expanded

    Response JSON (error):
        status           -- "error"
        message          -- human-readable error description
    """
    try:
        params = parse_request(request.json)
    except ValueError as exc:
        return jsonify({"status": "error", "message": str(exc)}), 400

    result = run_search(
        algorithm=params["algorithm"],
        terrain=params["terrain"],
        targets=params["targets"],
        weather_penalty=params["weather_penalty"],
    )
    return jsonify(result)


# ---------------------------------------------------------------------------
# Entry Point
# ---------------------------------------------------------------------------
if __name__ == "__main__":
    app.run(debug=True, port=5000)
