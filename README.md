# 🤖 Mars Hover AI: Advanced Pathfinding Mission

A state-of-the-art, interactive Mars Rover simulation that integrates a **Python AI backend** with a **premium Glassmorphic web interface**. This project explores various search algorithms and AI principles in a challenging Martian environment.

![Mars Hover Preview](https://github.com/bilalchannar/Mars-Hover/raw/main/preview.png) *(Note: Placeholder for your own screenshot)*

## 🚀 Advanced Features

1.  **📊 Real-Time Performance Analytics**: Powered by `Chart.js`, the dashboard tracks energy consumption dynamically as the rover explores.
2.  **🌪️ Dynamic Martian Weather**: A procedural weather engine triggers random **Dust Storms**, increasing movement costs and forcing the AI to adapt.
3.  **🕸️ Search Visualization (AI Frontier)**: Witness the AI's "thought process" with a glowing expansion trace that shows every path considered before deciding on the optimal route.
4.  **🔊 Immersive Generative Audio**: A custom-built sci-fi soundscape using the Web Audio API provides real-time feedback for movement, collection, and atmospheric changes.
5.  **🛠️ Interactive Terrain Editor**: Customize the Martian surface in real-time. Toggle between flat ground, sand dunes, and impassable rocks.
6.  **🏆 Mission Control Logs**: A persistent history panel that logs mission data, energy efficiency, and algorithm performance.

## 🧠 Supported Algorithms

-   **A* (Informed Search)**: Uses Manhattan distance heuristics to find the **guaranteed optimal energy path** with maximum efficiency.
-   **UCS (Uniform Cost Search)**: Also known as Dijkstra's Algorithm. Finds the cheapest energy path without a heuristic.
-   **BFS (Breadth-First Search)**: Ignores energy costs to find the **path with the fewest total steps**.
-   **DFS (Depth-First Search)**: Explores paths as deeply as possible—useful for seeing how inefficient uninformed search can be!

## ⚙️ Terrain & Energy Model

| Action | Energy Cost | Description |
| :--- | :--- | :--- |
| **Move (Flat)** | 2 units | Standard movement across rocky plains. |
| **Move (Sand)** | 3 units | Higher friction movement through dunes. |
| **Collect Sample**| 5 units | Automatic collection upon arrival at target. |
| **Dust Storm** | +2 units | Global penalty applied during weather events. |
| **Recharge** | 0 units | Fully restore battery at the Base Station. |

## 🏃 How to Run

### 1. Prerequisites
Ensure you have Python installed and install the required dependencies:
```bash
pip install flask flask-cors
```

### 2. Start the AI Engine
Run the Flask backend server:
```bash
python app.py
```

### 3. Launch Mission Control
Open `index.html` in any modern web browser to start your mission.

---
Developed as an advanced exploration of Agentic AI and Search Algorithms.
