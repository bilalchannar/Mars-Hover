"""
Mars Rover Autonomous Mission - CLI Search Comparison
======================================================
Standalone script that runs A* (informed) and DFS (uninformed) search
on a fixed 5x5 Martian terrain grid and compares their performance.

Run directly:   python Project.py
"""

import heapq

# ---------------------------------------------------------------------------
# Environment Configuration
# ---------------------------------------------------------------------------
GRID_SIZE = 5
BASE_STATION = (0, 0)
MAX_ENERGY = 100

# Terrain cell types
TERRAIN_FLAT = 0
TERRAIN_SAND = 1
TERRAIN_OBSTACLE = 9

ENERGY_COST = {
    "MOVE_FLAT": 2,
    "MOVE_SAND": 3,
    "COLLECT_SAMPLE": 5,
    "RECHARGE": 0,
}

# Grid Map: 0 = flat, 1 = sand dune, 9 = impassable obstacle
TERRAIN_MAP = [
    [0, 0, 1, 0, 0],
    [0, 1, 1, 1, 0],
    [0, 0, 9, 0, 0],
    [0, 1, 0, 1, 0],
    [0, 0, 0, 0, 0],
]

TARGET_LOCATIONS = [(1, 1), (0, 2), (3, 3)]
NUM_TARGETS = len(TARGET_LOCATIONS)

# Trace output: always show first N expansions, then every Kth after that
TRACE_ALWAYS_SHOW_FIRST = 10
TRACE_PERIODIC_INTERVAL = 100

# Safety cap so the search never loops indefinitely
MAX_NODE_EXPANSIONS = 50_000


# ---------------------------------------------------------------------------
# Rover State
# ---------------------------------------------------------------------------
class RoverState:
    """
    Represents a single search node capturing the complete rover state:
    position on the grid, remaining battery, which samples have been
    collected, and cumulative energy spent to reach this state.
    """

    def __init__(
        self,
        position,
        battery,
        samples_collected,
        energy_used,
        parent=None,
        action=None,
    ):
        self.position = position            # (row, col) on the grid
        self.battery = battery              # remaining energy units
        self.samples_collected = samples_collected  # tuple of bools, one per target
        self.energy_used = energy_used      # total energy consumed so far (g-cost)
        self.parent = parent                # previous RoverState in the search tree
        self.action = action                # human-readable description of last action

        # A* cost components (set by the search algorithm)
        self.heuristic_estimate = 0         # h(n): estimated remaining cost
        self.total_cost = energy_used       # f(n) = g(n) + h(n)

    # Comparison for heapq ordering
    def __lt__(self, other):
        return (self.total_cost, self.energy_used) < (other.total_cost, other.energy_used)

    # Hashing for visited sets / dicts
    def __hash__(self):
        return hash((self.position, self.battery, self.samples_collected))

    def __eq__(self, other):
        return (
            self.position == other.position
            and self.battery == other.battery
            and self.samples_collected == other.samples_collected
        )

    def is_mission_complete(self):
        """Return True when all samples are collected and rover is at base."""
        return all(self.samples_collected) and self.position == BASE_STATION

    def reconstruct_path(self):
        """
        Walk parent pointers back to start and return path as a list of dicts
        (ordered start to goal), each with action, position, battery,
        energy_used, and total_cost fields.
        """
        path = []
        node = self
        while node:
            path.append({
                "action": node.action or "Start",
                "position": node.position,
                "battery": node.battery,
                "energy_used": node.energy_used,
                "total_cost": node.total_cost,
            })
            node = node.parent
        path.reverse()
        return path


# ---------------------------------------------------------------------------
# Environment Logic: Successors and Heuristic
# ---------------------------------------------------------------------------

def _move_cost(terrain_cell):
    """Return the energy cost to move onto a given terrain cell type."""
    return ENERGY_COST["MOVE_FLAT"] if terrain_cell == TERRAIN_FLAT else ENERGY_COST["MOVE_SAND"]


def _generate_movement_successors(state):
    """
    Generate all valid move actions from the current state.
    Returns a list of new RoverState objects for each reachable neighbour.
    """
    successors = []
    row, col = state.position

    for delta_row, delta_col in [(-1, 0), (1, 0), (0, -1), (0, 1)]:
        next_row = row + delta_row
        next_col = col + delta_col

        if not (0 <= next_row < GRID_SIZE and 0 <= next_col < GRID_SIZE):
            continue
        if TERRAIN_MAP[next_row][next_col] == TERRAIN_OBSTACLE:
            continue

        cost = _move_cost(TERRAIN_MAP[next_row][next_col])
        if state.battery < cost:
            continue

        new_position = (next_row, next_col)
        successors.append(RoverState(
            position=new_position,
            battery=state.battery - cost,
            samples_collected=state.samples_collected,
            energy_used=state.energy_used + cost,
            parent=state,
            action=f"Move to {new_position}",
        ))

    return successors


def _generate_collection_successor(state):
    """
    If the rover is on an uncollected target, return the post-collection state.
    Returns None when collection is not applicable.
    """
    if state.position == BASE_STATION:
        return None  # Cannot collect at base

    try:
        sample_index = TARGET_LOCATIONS.index(state.position)
    except ValueError:
        return None  # Not a target location

    if state.samples_collected[sample_index]:
        return None  # Already collected

    cost = ENERGY_COST["COLLECT_SAMPLE"]
    if state.battery < cost:
        return None

    new_samples = list(state.samples_collected)
    new_samples[sample_index] = True

    return RoverState(
        position=state.position,
        battery=state.battery - cost,
        samples_collected=tuple(new_samples),
        energy_used=state.energy_used + cost,
        parent=state,
        action=f"Collect Sample {sample_index + 1}",
    )


def _generate_recharge_successor(state):
    """
    If at base with non-full battery, return a fully recharged state.
    Returns None when recharge is not applicable.
    """
    if state.position == BASE_STATION and state.battery < MAX_ENERGY:
        return RoverState(
            position=BASE_STATION,
            battery=MAX_ENERGY,
            samples_collected=state.samples_collected,
            energy_used=state.energy_used,  # recharge costs 0 energy
            parent=state,
            action="Recharge at Base",
        )
    return None


def generate_successors(state):
    """
    Return all states reachable from the given state in one action:
    movement, sample collection, or recharging at base.
    """
    successors = _generate_movement_successors(state)

    collection = _generate_collection_successor(state)
    if collection:
        successors.append(collection)

    recharge = _generate_recharge_successor(state)
    if recharge:
        successors.append(recharge)

    return successors


def compute_heuristic(state):
    """
    Admissible A* heuristic: lower bound on remaining energy needed.

    When samples remain: Manhattan distance to nearest uncollected target
    (using cheapest move cost) + one collection cost.
    When all collected: Manhattan distance back to base.

    Using the minimum move cost ensures we never overestimate, keeping A* optimal.
    """
    min_move_cost = min(ENERGY_COST["MOVE_FLAT"], ENERGY_COST["MOVE_SAND"])
    row, col = state.position

    uncollected = [
        TARGET_LOCATIONS[i]
        for i, collected in enumerate(state.samples_collected)
        if not collected
    ]

    if not uncollected:
        dist_to_base = abs(row - BASE_STATION[0]) + abs(col - BASE_STATION[1])
        return dist_to_base * min_move_cost

    nearest_dist = min(
        abs(row - t_row) + abs(col - t_col)
        for t_row, t_col in uncollected
    )
    return (nearest_dist * min_move_cost) + ENERGY_COST["COLLECT_SAMPLE"]


# ---------------------------------------------------------------------------
# Search Algorithms
# ---------------------------------------------------------------------------

def run_astar(initial_state):
    """
    A* search minimising total energy used.
    Uses compute_heuristic as h(n) and actual energy_used as g(n).
    Returns (goal_state, nodes_expanded, states_visited).
    goal_state is None if no solution is found within MAX_NODE_EXPANSIONS.
    """
    initial_state.heuristic_estimate = compute_heuristic(initial_state)
    initial_state.total_cost = initial_state.energy_used + initial_state.heuristic_estimate

    frontier = []
    heapq.heappush(frontier, (initial_state.total_cost, initial_state))

    # Maps each state to the best (lowest) energy_used seen so far
    best_cost = {initial_state: initial_state.energy_used}
    nodes_expanded = 0

    print("\n--- EXECUTION TRACE: A* ---")

    while frontier:
        nodes_expanded += 1
        _, current = heapq.heappop(frontier)

        # Discard stale frontier entries
        if current.energy_used > best_cost.get(current, float("inf")):
            continue

        _print_trace_line(current, nodes_expanded, len(frontier) + 1)

        if current.is_mission_complete():
            print(
                f"Mission Complete! Total Energy Used: {current.energy_used}. "
                f"Nodes Expanded: {nodes_expanded}."
            )
            return current, nodes_expanded, len(best_cost)

        if nodes_expanded >= MAX_NODE_EXPANSIONS:
            break

        for successor in generate_successors(current):
            if successor.energy_used < best_cost.get(successor, float("inf")):
                best_cost[successor] = successor.energy_used
                successor.heuristic_estimate = compute_heuristic(successor)
                successor.total_cost = successor.energy_used + successor.heuristic_estimate
                heapq.heappush(frontier, (successor.total_cost, successor))

    return None, nodes_expanded, len(best_cost)


def run_dfs(initial_state):
    """
    Depth-First Search (uninformed).
    Uses a stack and visited set to avoid revisiting identical states.
    Not guaranteed to find the optimal (lowest energy) solution.
    Returns (goal_state, nodes_expanded, states_visited).
    """
    frontier = [initial_state]
    visited = {initial_state}
    nodes_expanded = 0

    print("\n--- EXECUTION TRACE: DFS ---")

    while frontier:
        nodes_expanded += 1
        current = frontier.pop()

        _print_trace_line(current, nodes_expanded, len(frontier))

        if current.is_mission_complete():
            print(
                f"Mission Complete! Total Energy Used: {current.energy_used}. "
                f"Nodes Expanded: {nodes_expanded}."
            )
            return current, nodes_expanded, len(visited)

        if nodes_expanded >= MAX_NODE_EXPANSIONS:
            break

        for successor in generate_successors(current):
            if successor not in visited:
                visited.add(successor)
                frontier.append(successor)

    return None, nodes_expanded, len(visited)


def _print_trace_line(state, expanded, frontier_size):
    """
    Print trace output for the first TRACE_ALWAYS_SHOW_FIRST expansions,
    then once every TRACE_PERIODIC_INTERVAL expansions.
    """
    if expanded < TRACE_ALWAYS_SHOW_FIRST or expanded % TRACE_PERIODIC_INTERVAL == 0:
        print(
            f"Exp:{expanded:>5}, Pos:{state.position}, "
            f"Battery:{state.battery:>3}, Used:{state.energy_used:>5.1f}, "
            f"Est:{state.total_cost:>5.1f}, Frontier:{frontier_size}"
        )
    elif expanded == TRACE_ALWAYS_SHOW_FIRST:
        print(f"  ... (showing every {TRACE_PERIODIC_INTERVAL}th expansion) ...")


# ---------------------------------------------------------------------------
# Result Printing
# ---------------------------------------------------------------------------

def _print_section_header(title):
    """Print a formatted section divider with a title."""
    print("\n" + "=" * 52)
    print(f"  {title}")
    print("=" * 52)


def print_astar_results(goal_state):
    """Print the step-by-step A* solution path."""
    _print_section_header("A* SEARCH RESULTS  (Optimal Path)")
    if not goal_state:
        print("  No solution found.")
        return
    for i, step in enumerate(goal_state.reconstruct_path()):
        print(
            f"[{i:02d}] {step['action']:<30} | "
            f"Pos:{step['position']} | "
            f"Battery:{step['battery']:03d} | "
            f"Used:{step['energy_used']:>5.1f} | "
            f"Est:{step['total_cost']:>5.1f}"
        )


def print_dfs_results(goal_state):
    """
    Print the DFS solution path. For long paths, the middle section is
    omitted because DFS can produce very lengthy non-optimal routes.
    """
    _print_section_header("DFS SEARCH RESULTS  (Non-Optimal Path)")
    if not goal_state:
        print("  No solution found.")
        return

    path = goal_state.reconstruct_path()
    total_steps = len(path)
    SHOW_HEAD = 10
    SHOW_TAIL = 5

    for i, step in enumerate(path):
        if i < SHOW_HEAD or i >= total_steps - SHOW_TAIL:
            print(
                f"[{i:02d}] {step['action']:<30} | "
                f"Pos:{step['position']} | "
                f"Battery:{step['battery']:03d} | "
                f"Used:{step['energy_used']:>5.1f}"
            )
        elif i == SHOW_HEAD and total_steps > SHOW_HEAD + SHOW_TAIL:
            print(f"  ... ({total_steps - SHOW_HEAD - SHOW_TAIL} steps omitted) ...")


def print_comparison_summary(
    goal_astar, exp_astar, visited_astar,
    goal_dfs, exp_dfs, visited_dfs,
):
    """Print a side-by-side performance comparison table for A* versus DFS."""
    _print_section_header("PERFORMANCE COMPARISON SUMMARY")

    W_METRIC, W_ASTAR, W_DFS = 20, 26, 26
    header = f"{'Metric':<{W_METRIC}}| {'A* (Informed)':<{W_ASTAR}}| {'DFS (Uninformed)':<{W_DFS}}|"
    print(header)
    print("-" * len(header))

    energy_astar = f"{goal_astar.energy_used:.2f}" if goal_astar else "N/A"
    energy_dfs   = f"{goal_dfs.energy_used:.2f}"   if goal_dfs   else "N/A"

    rows = [
        ("Final Energy Used", energy_astar, energy_dfs),
        ("Nodes Expanded",    str(exp_astar),       str(exp_dfs)),
        ("States Visited",    str(visited_astar),   str(visited_dfs)),
        ("Optimality",        "Optimal (Min Energy)", "Not Optimal"),
    ]
    for metric, val_a, val_d in rows:
        print(f"{metric:<{W_METRIC}}| {val_a:<{W_ASTAR}}| {val_d:<{W_DFS}}|")

    print("\nConclusion: A* finds the minimum-energy path by using an informed")
    print("heuristic, typically expanding far fewer nodes than DFS.")


# ---------------------------------------------------------------------------
# Entry Point
# ---------------------------------------------------------------------------

def _create_initial_state():
    """Create the standard start state: rover at base, full battery, no samples."""
    return RoverState(
        position=BASE_STATION,
        battery=MAX_ENERGY,
        samples_collected=tuple([False] * NUM_TARGETS),
        energy_used=0,
    )


def run_comparison():
    """
    Run A* and DFS on the configured terrain, then print individual results
    and a side-by-side performance summary.
    """
    goal_astar, exp_astar, visited_astar = run_astar(_create_initial_state())
    goal_dfs,   exp_dfs,   visited_dfs   = run_dfs(_create_initial_state())

    print_astar_results(goal_astar)
    print_dfs_results(goal_dfs)
    print_comparison_summary(
        goal_astar, exp_astar, visited_astar,
        goal_dfs,   exp_dfs,   visited_dfs,
    )


if __name__ == "__main__":
    run_comparison()
