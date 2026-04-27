const GRID_SIZE = 5;
let mapData = [
    [0, 0, 1, 0, 0],
    [0, 1, 1, 1, 0],
    [0, 0, 9, 0, 0],
    [0, 1, 0, 1, 0],
    [0, 0, 0, 0, 0]
];

let basePos = [0, 0];
let targetLocs = [[1, 1], [0, 2], [3, 3]];
let path = [];
let expansionTrace = [];
let currentStep = 0;
let isRunning = false;
let missionInterval = null;
let weatherModifier = 0;
let analyticsChart = null;

// Audio context placeholders (using Oscillator for "sci-fi" sounds since we can't upload mp3s)
const audioCtx = new (window.AudioContext || window.webkitAudioContext)();

function playSound(freq, type = 'sine', duration = 0.1) {
    if (!document.getElementById('sound-toggle').checked) return;
    const osc = audioCtx.createOscillator();
    const gain = audioCtx.createGain();
    osc.type = type;
    osc.frequency.setValueAtTime(freq, audioCtx.currentTime);
    gain.gain.setValueAtTime(0.1, audioCtx.currentTime);
    gain.gain.exponentialRampToValueAtTime(0.01, audioCtx.currentTime + duration);
    osc.connect(gain);
    gain.connect(audioCtx.destination);
    osc.start();
    osc.stop(audioCtx.currentTime + duration);
}

// Elements
const gridEl = document.getElementById('mission-grid');
const startBtn = document.getElementById('start-btn');
const resetBtn = document.getElementById('reset-btn');
const editModeToggle = document.getElementById('edit-mode');
const dualRoverToggle = document.getElementById('dual-rover-mode');
const algoSelect = document.getElementById('algo-select');
const speedRange = document.getElementById('speed-range');
const weatherIcon = document.getElementById('weather-icon');
const weatherText = document.getElementById('weather-text');
const missionLogs = document.getElementById('mission-logs');

// Init Analytics Chart
function initChart() {
    const ctx = document.getElementById('analytics-chart').getContext('2d');
    analyticsChart = new Chart(ctx, {
        type: 'line',
        data: {
            labels: [],
            datasets: [{
                label: 'Energy Consumption',
                data: [],
                borderColor: '#ff6b35',
                tension: 0.4,
                fill: true,
                backgroundColor: 'rgba(255, 107, 53, 0.1)'
            }]
        },
        options: {
            responsive: true,
            maintainAspectRatio: false,
            scales: {
                y: { beginAtZero: true, grid: { color: 'rgba(255,255,255,0.05)' }, ticks: { color: '#666' } },
                x: { grid: { display: false }, ticks: { color: '#666' } }
            },
            plugins: { legend: { display: false } }
        }
    });
}

function initGrid() {
    gridEl.innerHTML = '';
    for (let r = 0; r < GRID_SIZE; r++) {
        for (let c = 0; c < GRID_SIZE; c++) {
            const cell = document.createElement('div');
            cell.className = 'cell';
            cell.dataset.r = r;
            cell.dataset.c = c;
            updateCellVisuals(cell, r, c);
            cell.addEventListener('click', () => handleCellClick(r, c));
            gridEl.appendChild(cell);
        }
    }
    // Initial Rover
    renderRover(basePos[0], basePos[1], 'rover-1', '🤖');
}

function renderRover(r, c, id, icon) {
    let rover = document.getElementById(id);
    if (!rover) {
        rover = document.createElement('div');
        rover.id = id;
        rover.className = 'rover';
        rover.textContent = icon;
    }
    const cell = document.querySelector(`.cell[data-r="${r}"][data-c="${c}"]`);
    cell.appendChild(rover);
}

function updateCellVisuals(cell, r, c) {
    cell.classList.remove('flat', 'sand', 'obstacle', 'base', 'sample', 'visited', 'expanded');
    cell.innerHTML = '';
    const type = mapData[r][c];
    if (type === 0) cell.classList.add('flat');
    else if (type === 1) cell.classList.add('sand');
    else if (type === 9) cell.classList.add('obstacle');
    if (r === basePos[0] && c === basePos[1]) cell.classList.add('base'), cell.innerHTML = '🏠';
    if (targetLocs.some(l => l[0] === r && l[1] === c)) cell.classList.add('sample'), cell.innerHTML = '💎';
}

function handleCellClick(r, c) {
    if (!editModeToggle.checked || isRunning) return;
    
    // Protect Base and Samples from being turned into obstacles
    const isBase = r === basePos[0] && c === basePos[1];
    const isSample = targetLocs.some(l => l[0] === r && l[1] === c);
    
    if (isBase || isSample) {
        showToast("Cannot place obstacles on critical mission targets!");
        return;
    }

    mapData[r][c] = mapData[r][c] === 0 ? 1 : mapData[r][c] === 1 ? 9 : 0;
    updateCellVisuals(document.querySelector(`.cell[data-r="${r}"][data-c="${c}"]`), r, c);
    playSound(440, 'triangle', 0.05);
}

async function startMission() {
    if (isRunning) return pauseMission();
    
    if (path.length === 0) {
        // Clear previous search visualization
        document.querySelectorAll('.cell.expanded').forEach(c => c.classList.remove('expanded'));
        document.querySelectorAll('.cell.visited').forEach(c => c.classList.remove('visited'));
        
        setStatus("AI Thinking...", "warning");
        try {
            const response = await fetch('http://localhost:5000/solve', {
                method: 'POST',
                headers: { 'Content-Type': 'application/json' },
                body: JSON.stringify({
                    algorithm: algoSelect.value,
                    map: mapData,
                    targets: targetLocs,
                    weather_modifier: weatherModifier
                })
            });
            const data = await response.json();
            if (data.status === 'success') {
                path = data.path;
                expansionTrace = data.expansion_trace;
                await visualizeSearch();
            } else {
                showToast(data.message);
                return;
            }
        } catch (e) {
            showToast("Backend Offline!");
            return;
        }
    }

    isRunning = true;
    startBtn.textContent = "⏸ PAUSE";
    missionInterval = setInterval(step, 1100 - speedRange.value);
}

async function visualizeSearch() {
    setStatus("Visualizing AI Frontier...", "info");
    for (let pos of expansionTrace) {
        const cell = document.querySelector(`.cell[data-r="${pos[0]}"][data-c="${pos[1]}"]`);
        cell.classList.add('expanded');
        playSound(880, 'sine', 0.01);
        await new Promise(r => setTimeout(r, 20));
    }
}

function step() {
    if (currentStep >= path.length) return completeMission();

    // Weather Randomness
    if (Math.random() < 0.05) toggleWeather();

    const data = path[currentStep];
    const { loc, bat, collected, cost, action } = data;

    updateStats(data);
    
    // Update sample visuals on grid
    collected.forEach((isCollected, idx) => {
        const sLoc = targetLocs[idx];
        const sCell = document.querySelector(`.cell[data-r="${sLoc[0]}"][data-c="${sLoc[1]}"]`);
        if (sCell) {
            if (isCollected) {
                sCell.innerHTML = '✅';
                sCell.classList.add('collected');
            } else {
                sCell.innerHTML = '💎';
            }
        }
    });

    // Render rover and track path
    renderRover(loc[0], loc[1], 'rover-1', '🤖');
    document.querySelector(`.cell[data-r="${loc[0]}"][data-c="${loc[1]}"]`).classList.add('visited');
    
    // Update Chart
    analyticsChart.data.labels.push(currentStep);
    analyticsChart.data.datasets[0].data.push(cost);
    analyticsChart.update();
    
    playSound(200 + (cost * 2), 'sawtooth', 0.1);
    currentStep++;
}

function toggleWeather() {
    if (weatherModifier === 0) {
        weatherModifier = 2;
        weatherIcon.textContent = '🌪️';
        weatherText.textContent = 'Dust Storm (+2 Cost)';
        weatherText.style.color = '#ff4d4d';
        showToast("Warning: Dust Storm detected!");
        playSound(100, 'noise', 0.5);
    } else {
        weatherModifier = 0;
        weatherIcon.textContent = '☀️';
        weatherText.textContent = 'Clear Skies';
        weatherText.style.color = '#fff';
    }
}

function updateStats(data) {
    document.getElementById('battery-bar').style.width = `${data.bat}%`;
    document.getElementById('battery-text').textContent = `${data.bat}%`;
    document.getElementById('energy-used').textContent = data.cost;
    document.getElementById('samples-count').textContent = `${data.collected.filter(c => c).length} / ${targetLocs.length}`;
    document.getElementById('status-text').textContent = data.action;
}

function completeMission() {
    pauseMission();
    setStatus("✅ Mission Accomplished", "success");
    addLog(algoSelect.value, path[path.length-1].cost);
    showToast("Victory! Rover returned to base.");
    playSound(1200, 'sine', 0.5);
}

function addLog(algo, cost) {
    const log = document.createElement('div');
    log.className = 'log-entry';
    log.innerHTML = `<span>${algo.toUpperCase()}</span> <span>${cost} Energy</span>`;
    missionLogs.prepend(log);
}

function setStatus(text, type) {
    const el = document.getElementById('status-text');
    el.textContent = text;
    el.className = `value status ${type}`;
}

function pauseMission() {
    isRunning = false;
    startBtn.textContent = "▶ START";
    clearInterval(missionInterval);
}

function resetMission() {
    pauseMission();
    path = [];
    expansionTrace = [];
    currentStep = 0;
    analyticsChart.data.labels = [];
    analyticsChart.data.datasets[0].data = [];
    analyticsChart.update();
    initGrid();
    setStatus("Standby...", "");
}

function showToast(m) {
    const t = document.getElementById('toast');
    t.textContent = m; t.classList.add('show');
    setTimeout(() => t.classList.remove('show'), 3000);
}

startBtn.addEventListener('click', startMission);
resetBtn.addEventListener('click', resetMission);
document.addEventListener('DOMContentLoaded', () => {
    initGrid();
    initChart();
});
