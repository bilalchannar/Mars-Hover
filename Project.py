import heapq

GRID_SIZE = 5
BASE_STATION = (0, 0)
MAX_ENERGY = 100

ENERGY_COST = {
    "MOVE_FLAT": 2,
    "MOVE_SAND": 3,
    "COLLECT_SAMPLE": 5,
    "RECHARGE": 0
}

# Grid Map: 0 = flat, 1 = sand, 9 = obstacle
TERRAIN_MAP = [
    [0, 0, 1, 0, 0],
    [0, 1, 1, 1, 0],
    [0, 0, 9, 0, 0],
    [0, 1, 0, 1, 0],
    [0, 0, 0, 0, 0]
]

TARGET_LOCATIONS = [(1, 1), (0, 2), (3, 3)]
NUM_TARGETS = len(TARGET_LOCATIONS)

class RoverState:
    def __init__(self, rover_position, energy_level, samples_collected, energy_used, parent=None, last_action=None):
        self.rover_position = rover_position
        self.energy_level = energy_level
        self.samples_collected = samples_collected
        self.energy_used = energy_used
        self.parent = parent
        self.last_action = last_action
        self.estimated_energy = 0
        self.total_cost_estimate = energy_used

    def __lt__(self, other):
        return (self.total_cost_estimate, self.energy_used) < (other.total_cost_estimate, other.energy_used)

    def __hash__(self):
        return hash((self.rover_position, self.energy_level, self.samples_collected))

    def __eq__(self, other):
        return (self.rover_position == other.rover_position and
                self.energy_level == other.energy_level and
                self.samples_collected == other.samples_collected)

    def mission_complete(self):
        return all(self.samples_collected) and self.rover_position == BASE_STATION

    def get_mission_path(self):
        path = []
        node = self
        while node:
            path.append((node.last_action, node.rover_position, node.energy_level, node.energy_used, node.total_cost_estimate))
            node = node.parent
        return path[::-1]

def generate_next_states(state):
    next_states = []
    row, column = state.rover_position

    for rowChange, columnChange in [(-1, 0), (1, 0), (0, -1), (0, 1)]:
        nextRow, nextColumn = row + rowChange, column + columnChange

        if 0 <= nextRow < GRID_SIZE and 0 <= nextColumn < GRID_SIZE and TERRAIN_MAP[nextRow][nextColumn] != 9:
            terrain = TERRAIN_MAP[nextRow][nextColumn]
            move_cost = ENERGY_COST["MOVE_FLAT"] if terrain == 0 else ENERGY_COST["MOVE_SAND"]

            if state.energy_level >= move_cost:
                new_energy = state.energy_level - move_cost
                total_energy_used = state.energy_used + move_cost
                new_position = (nextRow, nextColumn)

                next_states.append(
                    RoverState(new_position, new_energy, state.samples_collected, total_energy_used, state, f"Move to {new_position}")
                )

    if state.rover_position != BASE_STATION:
        try:
            sample_index = TARGET_LOCATIONS.index(state.rover_position)
            if not state.samples_collected[sample_index]:
                collect_cost = ENERGY_COST["COLLECT_SAMPLE"]
                if state.energy_level >= collect_cost:
                    new_energy = state.energy_level - collect_cost
                    total_energy_used = state.energy_used + collect_cost
                    new_samples = list(state.samples_collected)
                    new_samples[sample_index] = True
                    new_samples = tuple(new_samples)

                    next_states.append(
                        RoverState(state.rover_position, new_energy, new_samples, total_energy_used, state, f"Collect Sample {sample_index + 1}")
                    )
        except ValueError:
            pass

    if state.rover_position == BASE_STATION and state.energy_level < MAX_ENERGY:
        next_states.append(
            RoverState(BASE_STATION, MAX_ENERGY, state.samples_collected, state.energy_used, state, "Recharge at Base")
        )

    return next_states

def heuristic(state):
    min_move_energy = min(ENERGY_COST["MOVE_FLAT"], ENERGY_COST["MOVE_SAND"])
    collect_energy = ENERGY_COST["COLLECT_SAMPLE"]
    current_position = state.rover_position

    uncollected_targets = [TARGET_LOCATIONS[i] for i, collected in enumerate(state.samples_collected) if not collected]
    energy_to_samples = 0
    energy_to_base = 0

    if not uncollected_targets:
        base_dist = abs(current_position[0] - BASE_STATION[0]) + abs(current_position[1] - BASE_STATION[1])
        energy_to_base = base_dist * min_move_energy
    else:
        min_dist = float('inf')
        for targetRow, targetColumn in uncollected_targets:
            dist = abs(current_position[0] - targetRow) + abs(current_position[1] - targetColumn)
            min_dist = min(min_dist, dist)
        energy_to_samples = (min_dist * min_move_energy) + collect_energy

    return energy_to_samples + energy_to_base

def run_search(initial_state, algorithm):
    if algorithm == 'DFS':
        mission_frontier = [initial_state]
        visited_states = {initial_state}
    else:
        mission_frontier = []
        heapq.heappush(mission_frontier, (initial_state.total_cost_estimate, initial_state))
        visited_states = {initial_state: initial_state.energy_used}

    nodes_expanded = 0
    print(f"\n--- EXECUTION TRACE: {algorithm} ---")

    while mission_frontier:
        nodes_expanded += 1

        if algorithm == 'DFS':
            current_state = mission_frontier.pop()
        else:
            _, current_state = heapq.heappop(mission_frontier)
            if current_state.energy_used > visited_states.get(current_state, float('inf')) and current_state.energy_used != initial_state.energy_used:
                continue

        if current_state.mission_complete():
            print(f"Mission Complete! Rover returned to base. Total Energy Used: {current_state.energy_used}. Nodes Expanded: {nodes_expanded}.")
            return current_state, nodes_expanded, len(visited_states)

        if nodes_expanded < 10 or nodes_expanded % 100 == 0:
            size = len(mission_frontier) if algorithm == 'DFS' else len(mission_frontier) + 1
            print(f"Exp: {nodes_expanded}, Pos: {current_state.rover_position}, Energy: {current_state.energy_level}, Used: {current_state.energy_used}, Est: {current_state.total_cost_estimate}, Frontier: {size}")
        elif nodes_expanded == 11:
            print("  ... Skipping long trace ...")

        for next_state in generate_next_states(current_state):
            if algorithm == 'DFS':
                if next_state not in visited_states:
                    visited_states.add(next_state)
                    mission_frontier.append(next_state)
            else:
                if next_state.energy_used < visited_states.get(next_state, float('inf')):
                    visited_states[next_state] = next_state.energy_used
                    next_state.estimated_energy = heuristic(next_state)
                    next_state.total_cost_estimate = next_state.energy_used + next_state.estimated_energy
                    heapq.heappush(mission_frontier, (next_state.total_cost_estimate, next_state))

    return None, nodes_expanded, len(visited_states)

def compare_search_algorithms():
    initial_samples = tuple([False] * NUM_TARGETS)

    start_a_star = RoverState(BASE_STATION, MAX_ENERGY, initial_samples, 0)
    start_a_star.estimated_energy = heuristic(start_a_star)
    start_a_star.total_cost_estimate = start_a_star.energy_used + start_a_star.estimated_energy

    start_dfs = RoverState(BASE_STATION, MAX_ENERGY, initial_samples, 0)

    goal_astar, exp_astar, visited_astar = run_search(start_a_star, "A*")
    goal_dfs, exp_dfs, visited_dfs = run_search(start_dfs, "DFS")

    if goal_astar:
        print("\n" + "="*50)
        print("        A* SEARCH RESULTS (Optimal Path)")
        print("="*50)
        for i, step in enumerate(goal_astar.get_mission_path()):
            action = step[0] if step[0] else "Start"
            pos, batt, g, f = step[1], step[2], step[3], step[4]
            print(f"[{i:02d}] {action:<25} | Pos:{pos} | Energy:{batt:03d} | Used:{g:.2f} | Est:{f:.2f}")

    if goal_dfs:
        print("\n" + "="*50)
        print("        DFS SEARCH RESULTS (Non-Optimal Path)")
        print("="*50)
        for i, step in enumerate(goal_dfs.get_mission_path()):
            action = step[0] if step[0] else "Start"
            pos, batt, g = step[1], step[2], step[3]
            if i < 10 or i > len(goal_dfs.get_mission_path()) - 6:
                print(f"[{i:02d}] {action:<25} | Pos:{pos} | Energy:{batt:03d} | Used:{g:.2f}")
            elif i == 10:
                print("... Skipping long output ...")

    print("\n" + "="*50)
    print("       PERFORMANCE COMPARISON SUMMARY")
    print("="*50)
    print(f"{'Metric':<18}| {'A* (Informed)':<22}| {'DFS (Uninformed)':<25}|")
    print("-"*70)
    print(f"{'Final Energy Used':<18}| {goal_astar.energy_used if goal_astar else 0:<22.2f}| {goal_dfs.energy_used if goal_dfs else 0:<25.2f}|")
    print(f"{'Nodes Expanded':<18}| {exp_astar:<22}| {exp_dfs:<25}|")
    print(f"{'States Visited':<18}| {visited_astar:<22}| {visited_dfs:<25}|")
    print(f"{'Optimality':<18}| {'Optimal (Minimum Energy)':<22}| {'Not Optimal':<25}|")
    print("\nA* performs better due to fewer node expansions and minimal energy consumption.")

compare_search_algorithms()
