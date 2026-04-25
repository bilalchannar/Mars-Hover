var GRID_SIZE = 5;
var BASE = [4, 0];
var MAX_BATTERY = 100;
var COSTS = { MOVE_FLAT: 2, MOVE_SAND: 3, COLLECT: 5 };

var MAP = [
  [0, 0, 1, 0, 0],
  [0, 1, 1, 1, 0],
  [0, 0, 9, 0, 0],
  [0, 1, 0, 1, 0],
  [0, 0, 0, 0, 0],
];

var SAMPLES = [
  [1, 1],
  [0, 2],
  [3, 3],
];

var path = [];
var currentStep = 0;
var isRunning = false;
var intervalId = null;

function Node(loc, bat, collected, cost, parent, action) {
  this.loc = loc;
  this.bat = bat;
  this.collected = collected;
  this.cost = cost;
  this.parent = parent;
  this.action = action;
  this.h = 0;
  this.f = cost;
}

Node.prototype.isGoal = function () {
  return (
    this.collected.every(function (x) {
      return x;
    }) &&
    this.loc[0] === BASE[0] &&
    this.loc[1] === BASE[1]
  );
};

Node.prototype.key = function () {
  return (
    this.loc[0] +
    "," +
    this.loc[1] +
    "," +
    this.bat +
    "," +
    this.collected.join("")
  );
};

function getSuccessors(node) {
  var succ = [];
  var r = node.loc[0];
  var c = node.loc[1];

  var dirs = [
    [-1, 0],
    [1, 0],
    [0, -1],
    [0, 1],
  ];
  for (var i = 0; i < dirs.length; i++) {
    var dr = dirs[i][0];
    var dc = dirs[i][1];
    var nr = r + dr;
    var nc = c + dc;

    if (
      nr >= 0 &&
      nr < GRID_SIZE &&
      nc >= 0 &&
      nc < GRID_SIZE &&
      MAP[nr][nc] !== 9
    ) {
      var moveCost = MAP[nr][nc] === 0 ? COSTS.MOVE_FLAT : COSTS.MOVE_SAND;
      if (node.bat >= moveCost) {
        succ.push(
          new Node(
            [nr, nc],
            node.bat - moveCost,
            node.collected.slice(),
            node.cost + moveCost,
            node,
            "Move to (" + nr + "," + nc + ")"
          )
        );
      }
    }
  }

  var idx = -1;
  for (var j = 0; j < SAMPLES.length; j++) {
    if (SAMPLES[j][0] === r && SAMPLES[j][1] === c) {
      idx = j;
      break;
    }
  }

  if (idx !== -1 && !node.collected[idx] && node.bat >= COSTS.COLLECT) {
    var newCollected = node.collected.slice();
    newCollected[idx] = true;
    succ.push(
      new Node(
        node.loc,
        node.bat - COSTS.COLLECT,
        newCollected,
        node.cost + COSTS.COLLECT,
        node,
        "Collect sample " + (idx + 1)
      )
    );
  }

  if (r === BASE[0] && c === BASE[1] && node.bat < MAX_BATTERY) {
    succ.push(
      new Node(
        node.loc,
        MAX_BATTERY,
        node.collected,
        node.cost,
        node,
        "Recharge battery"
      )
    );
  }

  return succ;
}

function heuristic(node) {
  var uncollected = [];
  for (var i = 0; i < SAMPLES.length; i++) {
    if (!node.collected[i]) {
      uncollected.push(SAMPLES[i]);
    }
  }

  if (uncollected.length === 0) {
    return (
      (Math.abs(node.loc[0] - BASE[0]) + Math.abs(node.loc[1] - BASE[1])) * 2
    );
  }

  var minDist = Infinity;
  for (var j = 0; j < uncollected.length; j++) {
    var s = uncollected[j];
    var dist = Math.abs(node.loc[0] - s[0]) + Math.abs(node.loc[1] - s[1]);
    minDist = Math.min(minDist, dist);
  }
  return minDist * 2 + 5;
}

function search(algo) {
  var start = new Node(
    BASE,
    MAX_BATTERY,
    [false, false, false],
    0,
    null,
    "Start"
  );
  if (algo === "astar") {
    start.h = heuristic(start);
    start.f = start.cost + start.h;
  }

  var frontier = [start];
  var explored = {};
  explored[start.key()] = start.cost;

  while (frontier.length > 0) {
    var curr;
    if (algo === "dfs") {
      curr = frontier.pop();
    } else {
      frontier.sort(function (a, b) {
        return a.f - b.f;
      });
      curr = frontier.shift();
    }

    if (curr.isGoal()) {
      var p = [];
      var n = curr;
      while (n) {
        p.push(n);
        n = n.parent;
      }
      return p.reverse();
    }

    var successors = getSuccessors(curr);
    for (var i = 0; i < successors.length; i++) {
      var succ = successors[i];
      var key = succ.key();

      if (algo === "dfs") {
        if (!explored[key]) {
          explored[key] = succ.cost;
          frontier.push(succ);
        }
      } else {
        if (succ.cost < (explored[key] || Infinity)) {
          explored[key] = succ.cost;
          succ.h = heuristic(succ);
          succ.f = succ.cost + succ.h;
          frontier.push(succ);
        }
      }
    }
  }
  return null;
}

function renderGrid() {
  var grid = document.getElementById("grid");
  grid.innerHTML = "";

  var visited = {};
  for (var i = 0; i <= currentStep && i < path.length; i++) {
    visited[path[i].loc[0] + "," + path[i].loc[1]] = true;
  }

  var curr = path[currentStep];

  for (var r = 0; r < GRID_SIZE; r++) {
    for (var c = 0; c < GRID_SIZE; c++) {
      var cell = document.createElement("div");
      cell.className = "cell";

      if (MAP[r][c] === 9) {
        cell.classList.add("obstacle");
      } else if (r === BASE[0] && c === BASE[1]) {
        cell.classList.add("base");
      } else if (MAP[r][c] === 1) {
        cell.classList.add("sand");
      } else {
        cell.classList.add("flat");
      }

      if (visited[r + "," + c] && !(r === BASE[0] && c === BASE[1])) {
        cell.classList.add("visited");
      }

      if (curr && curr.loc[0] === r && curr.loc[1] === c) {
        cell.textContent = "🤖";
      } else if (r === BASE[0] && c === BASE[1]) {
        cell.textContent = "🏠";
      } else {
        var idx = -1;
        for (var j = 0; j < SAMPLES.length; j++) {
          if (SAMPLES[j][0] === r && SAMPLES[j][1] === c) {
            idx = j;
            break;
          }
        }
        if (idx !== -1) {
          cell.textContent = curr && curr.collected[idx] ? "✓" : "💎";
        }
      }

      grid.appendChild(cell);
    }
  }
}

function updateStats() {
  var curr = path[currentStep];
  document.getElementById("battery").textContent = curr.bat + " / 100";
  document.getElementById("battery-bar").style.width = curr.bat + "%";

  var collected = 0;
  for (var i = 0; i < curr.collected.length; i++) {
    if (curr.collected[i]) collected++;
  }
  document.getElementById("samples").textContent = collected + " / 3";
  document.getElementById("energy").textContent = curr.cost;
  document.getElementById("step").textContent =
    currentStep + 1 + " / " + path.length;
  document.getElementById("action").textContent = curr.action || "Start";
}

function step() {
  if (currentStep < path.length - 1) {
    currentStep++;
    renderGrid();
    updateStats();
  } else {
    stop();
    document.getElementById("action").textContent = "✅ Mission Complete!";
  }
}

function start() {
  if (!path.length) {
    var algo = document.getElementById("algo").value;
    path = search(algo);
    if (!path) {
      alert("No solution found!");
      return;
    }
  }

  if (!isRunning) {
    isRunning = true;
    document.getElementById("start").textContent = "⏸ Pause";
    intervalId = setInterval(step, 500);
  } else {
    stop();
  }
}

function stop() {
  isRunning = false;
  document.getElementById("start").textContent = "▶ Start";
  if (intervalId) {
    clearInterval(intervalId);
    intervalId = null;
  }
}

function reset() {
  stop();
  path = [];
  currentStep = 0;
  renderGrid();
  document.getElementById("battery").textContent = "100 / 100";
  document.getElementById("battery-bar").style.width = "100%";
  document.getElementById("samples").textContent = "0 / 3";
  document.getElementById("energy").textContent = "0";
  document.getElementById("step").textContent = "0";
  document.getElementById("action").textContent = "Ready to start mission";
}

document.addEventListener("DOMContentLoaded", function () {
  document.getElementById("start").addEventListener("click", start);
  document.getElementById("reset").addEventListener("click", reset);
  document.getElementById("algo").addEventListener("change", reset);
  renderGrid();
});
