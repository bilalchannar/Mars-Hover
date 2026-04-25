# 🤖 Mars Rover Mission (AI Pathfinding)

A web-based simulation and Python implementation of a Mars Rover mission. The rover's objective is to navigate a challenging Martian terrain, collect three geological samples, and return to the base station while managing its energy levels.

This project demonstrates the performance and efficiency differences between **A* Search** (Informed) and **Depth-First Search (DFS)** (Uninformed).

## 🚀 Features

- **Interactive Grid Map**: A 5x5 Martian terrain with different terrain types (Flat, Sand, Obstacles).
- **Energy Management**: The rover consumes more energy when moving through sand or collecting samples.
- **Base Station Recharging**: The rover can return to the base station to recharge its battery.
- **Algorithm Comparison**: Visualize the efficiency of A* vs DFS in terms of energy consumption and nodes expanded.
- **Execution Trace**: Detailed logs showing every step the rover takes.

## 🧠 Algorithms Compared

### 1. A* Search (Informed)
- Uses a heuristic function (Manhattan distance to targets/base) to guide its search.
- **Optimality**: Guaranteed to find the minimum energy path.
- **Efficiency**: Significantly fewer nodes expanded compared to uninformed search.

### 2. Depth-First Search (DFS) (Uninformed)
- Explores paths as deeply as possible before backtracking.
- **Optimality**: Not guaranteed; often takes extremely long and inefficient routes.
- **Efficiency**: High node expansion and high energy consumption.

## 🛠️ Project Structure

- `Project.html`: The main web interface for the simulation.
- `Project.css`: Custom styling for the Martian grid and dashboard.
- `Project.js`: Frontend logic for animating the rover's mission and handling UI interactions.
- `Project.py`: Core AI logic and algorithm implementation for performance analysis.

## ⚙️ Terrain & Energy Costs

| Action | Energy Cost |
| :--- | :--- |
| Move (Flat) | 2 units |
| Move (Sand) | 3 units |
| Collect Sample | 5 units |
| Recharge | 0 units |
| Obstacle | Impassable |

## 🏃 How to Run

### Web Simulation
1. Open `Project.html` in any modern web browser.
2. Select an algorithm (A* or DFS) from the dropdown.
3. Click **▶ Start** to begin the mission.
4. Watch the rover navigate the grid and track its stats in real-time.

### Python Analysis
1. Ensure you have Python installed.
2. Run the analysis script:
   ```bash
   python Project.py
   ```
3. The terminal will output a detailed comparison summary of both algorithms.

---
Developed as an AI exploration project.
