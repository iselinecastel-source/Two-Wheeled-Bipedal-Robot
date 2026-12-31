// Phone controller: the ESP32 creates a Wi-Fi access point and serves a web page
// with a virtual gamepad. The page sends its state as JSON over WebSocket at 20 Hz.

#include <WiFi.h>
#include <ESPAsyncWebServer.h>
#include <ArduinoJson.h>
#include <Arduino.h>
#include "web_controller.h"
#include "types.h"
#include "zero_angle.h"
#include "level.h"
#include "settings.h"
#include "wifi_config.h"   // copy it from wifi_config.h.example

AsyncWebServer server(80);
AsyncWebSocket ws("/ws");

ControllerState controller;

// The web server runs in its own task. Commands go through a queue, so that only loop() changes the gains.
static QueueHandle_t commands = xQueueCreate(8, COMMAND_SIZE);
static volatile bool phone_connected = false;

// ==================== WEB PAGE (HTML + CSS + JS) ====================
const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
  <meta charset="UTF-8">
  <meta name="viewport" content="width=device-width, initial-scale=1.0, user-scalable=no, viewport-fit=cover">
  <title>ESP32 DS4 Controller</title>
  <style>
    * { margin:0; padding:0; box-sizing:border-box; user-select:none; -webkit-user-select:none; touch-action:none; -webkit-tap-highlight-color:transparent; }
    html, body { height:100%; overflow:hidden; background:#0d1117; }
    body { color:#e6edf3; font-family:'Segoe UI',sans-serif; display:flex; flex-direction:column; }

    #topBar {
      position:fixed; top:6px; left:50%; transform:translateX(-50%); z-index:30;
      display:flex; align-items:center; gap:6px;
    }
    #topBar button {
      min-width:66px; height:38px; padding:0 6px; border-radius:8px; border:2px solid #30363d;
      background:#21262d; color:#e6edf3; font-size:14px; font-weight:bold;
    }
    #runBtn { background:#1a7f37 !important; }
    #runBtn.running { background:#b62324 !important; }
    #topBar button:disabled { opacity:0.35; }

    /* ---- Gains ---- */
    #gainsPanel {
      display:none; position:fixed; inset:0; z-index:20; background:#0d1117; padding:48px 12px 16px;
      flex-wrap:wrap; align-items:center; align-content:center; justify-content:center; gap:6px 28px;
    }
    #gainsPanel.open { display:flex; }

    /* ---- Zero calibration and maximum height ---- */
    #zerosPanel {
      display:none; position:fixed; inset:0; z-index:20; background:#0d1117; padding:50px 10px 20px;
      flex-direction:column; align-items:center; justify-content:center; gap:12px;
    }
    #zerosPanel.open { display:flex; }
    #zerosPanel > * { flex-shrink:0; }
    #zerosPanel .gain-btn { height:46px; width:56px; }
    #zerosPanel .gain-btn.active { background:#388bfd; }
    #zerosPanel .gain-value { width:48px; font-size:22px; }
    #hipSettings { display:flex; flex-wrap:wrap; justify-content:center; gap:8px 26px; }
    #maxBtn { width:96px !important; font-size:14px !important; }
    #zeroPoints { display:flex; gap:6px; }
    .zero-point {
      width:clamp(64px, 14vw, 100px); padding:6px 4px; border-radius:10px; border:2px solid #30363d;
      display:flex; flex-direction:column; align-items:center; gap:4px;
    }
    .zero-point.here { border-color:#58a6ff; }
    .zero-height { font-size:13px; color:#8b949e; }
    .zero-angle { font-size:18px; font-weight:bold; }
    .zero-gains { width:100%; height:32px; border-radius:8px; border:2px solid #30363d; background:none; color:#8b949e; font-size:13px; }
    .zero-gains.own { color:#e6edf3; border-color:#d29922; font-weight:bold; }
    #gainsTitle { width:100%; display:flex; justify-content:center; align-items:center; gap:10px; font-size:14px; }
    #gainsTitle button { height:26px; padding:0 12px; border-radius:8px; border:2px solid #30363d; background:#21262d; color:#e6edf3; font-weight:bold; }
    .zero-go { width:100%; height:40px; border-radius:8px; border:2px solid #30363d; background:#21262d; color:#e6edf3; font-weight:bold; }
    #zeroBtn { width:min(340px, 90vw); height:48px; border-radius:12px; border:0; background:#1f6feb; color:#fff; font-size:16px; font-weight:bold; }
    #zerosPanel button:disabled { opacity:0.35; }
    #zeroHelp { font-size:12px; color:#8b949e; text-align:center; min-height:16px; }
    @media (max-height: 330px) {
      #zerosPanel { gap:5px; }
      .zero-go { height:34px; }
      #zeroBtn { height:40px; }
    }
    .gain-group { display:flex; flex-direction:column; gap:6px; }
    .gain-title { text-align:center; font-size:14px; color:#8b949e; }
    .gain-row { display:flex; align-items:center; gap:8px; }
    .gain-name { width:38px; font-size:17px; font-weight:bold; color:#8b949e; }
    .gain-value { width:76px; text-align:center; font-size:26px; font-weight:bold; font-variant-numeric:tabular-nums; }
    .gain-btn {
      width:76px; height:46px; border-radius:12px; border:2px solid #30363d;
      background:#21262d; color:#e6edf3; font-size:17px; font-weight:bold;
    }
    @media (max-width: 640px) and (orientation: landscape) {
      #gainsPanel { gap:4px 14px; }
      .gain-btn { width:64px; }
      .gain-value { width:62px; font-size:22px; }
    }
    .gain-btn:active { background:#388bfd; }
    .gain-btn:disabled { opacity:0.35; }

    #status {
      font-size:11px; padding:4px 10px; border-radius:14px; background:#21262d; text-align:center;
    }
    #status.connected { background:#1a7f37; }
    #status.disconnected { background:#8b1a1a; }

    #rotateWarning {
      display:none; height:100%; width:100%; flex-direction:column;
      align-items:center; justify-content:center; text-align:center; padding:20px; gap:14px;
    }
    #rotateWarning .icon { font-size:48px; }

    .controller-layout {
      display:flex; flex:1; justify-content:space-between; align-items:stretch;
      padding:2vmin 3vmin; gap:2vmin;
    }
    .column { display:flex; flex-direction:column; flex:1; gap:1.5vmin; }
    .right-column { align-items:flex-end; }
    .left-column { align-items:flex-start; }

    /* ---- Gachettes analogiques L2/R2 ---- */
    .trigger-row { display:flex; }
    .trigger-bar {
      position:relative; width:11vmin; height:20vmin;
      background:#161b22; border:2px solid #30363d; border-radius:8px;
      overflow:hidden; display:flex; align-items:flex-start; justify-content:center;
    }
    .trigger-fill {
      position:absolute; bottom:0; left:0; width:100%; height:0%;
      background:linear-gradient(180deg, #ff8a3d, #d2691e); transition:height 0.03s linear;
    }
    .trigger-label { position:relative; z-index:2; font-size:11px; font-weight:bold; margin-top:4px; color:#8b949e; }
    .trigger-value {
      position:absolute; bottom:4px; left:0; width:100%; text-align:center;
      font-size:11px; font-weight:bold; z-index:2;
    }

    /* ---- Boutons d'epaule L1/R1 ---- */
    .shoulder-btn {
      width:11vmin; height:6vmin; border-radius:6px; border:2px solid #30363d;
      background:#21262d; color:#e6edf3; font-weight:bold; font-size:13px;
    }
    .shoulder-btn.active { background:#388bfd; border-color:#58a6ff; }

    .main-row { display:flex; flex:1; align-items:center; justify-content:space-between; align-self:stretch; }
    .right-column .main-row { flex-direction:row-reverse; }

    /* ---- D-pad ---- */
    .dpad {
      display:grid; grid-template-columns:repeat(3, 7.5vmin); grid-template-rows:repeat(3, 7.5vmin);
      grid-template-areas: ".  up    ." "left .  right" ".  down  .";
    }
    .dpad-btn { background:#21262d; border:2px solid #30363d; color:#e6edf3; font-size:16px; }
    .dpad-up { grid-area:up; border-radius:6px 6px 0 0; }
    .dpad-down { grid-area:down; border-radius:0 0 6px 6px; }
    .dpad-left { grid-area:left; border-radius:6px 0 0 6px; }
    .dpad-right { grid-area:right; border-radius:0 6px 6px 0; }
    .dpad-btn.active { background:#388bfd; }

    /* ---- Boutons face (triangle/cercle/croix/carre) ---- */
    .face-buttons {
      display:grid; grid-template-columns:repeat(3, 7.5vmin); grid-template-rows:repeat(3, 7.5vmin);
      grid-template-areas: ".  tri  ." "sqr .  cir" ".  crs  .";
    }
    .face-btn {
      border-radius:50%; border:2px solid; font-size:20px; font-weight:bold;
      background:#161b22; display:flex; align-items:center; justify-content:center;
    }
    .face-btn.active { filter:brightness(1.6); }
    #btnTriangle { grid-area:tri; border-color:#2ea043; color:#2ea043; }
    #btnCircle   { grid-area:cir; border-color:#da3633; color:#da3633; }
    #btnCross    { grid-area:crs; border-color:#58a6ff; color:#58a6ff; }
    #btnSquare   { grid-area:sqr; border-color:#e879c9; color:#e879c9; }

    /* ---- Sticks analogiques ---- */
    .stick-zone {
      position:relative; width:26vmin; height:26vmin; border-radius:50%;
      background:#161b22; border:2px solid #30363d;
    }
    .stick {
      position:absolute; width:10vmin; height:10vmin; border-radius:50%;
      background:#58a6ff; top:50%; left:50%; margin:-5vmin;
      box-shadow:0 0 12px rgba(88,166,255,0.6);
    }
    .stick-label {
      position:absolute; bottom:-2.2vmin; left:50%; transform:translateX(-50%);
      font-size:10px; color:#8b949e;
    }

    #debug {
      position:fixed; bottom:2px; left:50%; transform:translateX(-50%);
      font-size:11px; color:#8b949e; text-align:center; z-index:30; width:96vw; pointer-events:none;
    }

    @media (orientation: portrait) {
      .controller-layout { display:none; }
      #rotateWarning { display:flex; }
      #gainsPanel { flex-direction:column; flex-wrap:nowrap; justify-content:center; }
    }
  </style>
</head>
<body>
  <div id="topBar">
    <button id="gainsBtn">Gains</button>
    <button id="zerosBtn">Zeros</button>
    <div id="status" class="disconnected">Connecting...</div>
    <button id="initBtn" disabled>Re-init</button>
    <button id="runBtn" disabled>START</button>
  </div>

  <div id="gainsPanel"></div>

  <div id="zerosPanel">
    <div id="zeroPoints"></div>
    <button id="zeroBtn" disabled>Set zero here</button>
    <div id="zeroHelp"></div>
    <div id="hipSettings">
      <div class="gain-row">
        <span class="gain-title">Max<br><span id="maxAngle">-</span></span>
        <button class="gain-btn" id="maxDown" disabled>&#9660;</button>
        <button class="gain-btn" id="maxUp" disabled>&#9650;</button>
        <button class="gain-btn" id="maxBtn" disabled>Set max</button>
      </div>
    </div>
  </div>

  <div id="rotateWarning">
    <div class="icon">&#128241;&#8635;</div>
    <div>Turn your phone to landscape mode</div>
  </div>

  <div class="controller-layout">
    <div class="column left-column">
      <div class="trigger-row">
        <div class="trigger-bar" id="l2Bar">
          <div class="trigger-fill" id="l2Fill"></div>
          <span class="trigger-label">L2</span>
          <span class="trigger-value" id="l2Value">0</span>
        </div>
      </div>
      <button class="shoulder-btn" id="l1Btn">L1</button>
      <div class="main-row">
        <div class="dpad">
          <button class="dpad-btn dpad-up" id="dpadUp">&#9650;</button>
          <button class="dpad-btn dpad-left" id="dpadLeft">&#9664;</button>
          <button class="dpad-btn dpad-right" id="dpadRight">&#9654;</button>
          <button class="dpad-btn dpad-down" id="dpadDown">&#9660;</button>
        </div>
        <div class="stick-zone" id="leftStickZone">
          <div class="stick" id="leftStick"></div>
          <span class="stick-label">L3</span>
        </div>
      </div>
    </div>

    <div class="column right-column">
      <div class="trigger-row">
        <div class="trigger-bar" id="r2Bar">
          <div class="trigger-fill" id="r2Fill"></div>
          <span class="trigger-label">R2</span>
          <span class="trigger-value" id="r2Value">0</span>
        </div>
      </div>
      <button class="shoulder-btn" id="r1Btn">R1</button>
      <div class="main-row">
        <div class="face-buttons">
          <button class="face-btn" id="btnTriangle">&#9651;</button>
          <button class="face-btn" id="btnCircle">&#9675;</button>
          <button class="face-btn" id="btnCross">&#10005;</button>
          <button class="face-btn" id="btnSquare">&#9633;</button>
        </div>
        <div class="stick-zone" id="rightStickZone">
          <div class="stick" id="rightStick"></div>
          <span class="stick-label">R3</span>
        </div>
      </div>
    </div>
  </div>

  <div id="debug">-</div>

<script>
  const statusEl = document.getElementById('status');
  const debugEl = document.getElementById('debug');

  let state = {
    lx:0, ly:0, rx:0, ry:0,
    l1:false, r1:false, l2:0, r2:0,
    triangle:false, circle:false, cross:false, square:false,
    dpadUp:false, dpadDown:false, dpadLeft:false, dpadRight:false, raiseBeyondMax:false
  };

  let ws;
  function connect() {
    ws = new WebSocket(`ws://${location.hostname}/ws`);
    ws.onmessage = e => showGains(JSON.parse(e.data));
    ws.onopen = () => { statusEl.textContent = "Connected"; statusEl.className = "connected"; };
    ws.onclose = () => {
      statusEl.textContent = "Disconnected - reconnecting...";
      statusEl.className = "disconnected";
      showGains(null);
      setTimeout(connect, 1000);
    };
    ws.onerror = () => ws.close();
  }

  // ==================== GAINS ====================
  const gainsPanel = document.getElementById('gainsPanel');
  const gainsBtn = document.getElementById('gainsBtn');
  const runBtn = document.getElementById('runBtn');
  const initBtn = document.getElementById('initBtn');
  const GAIN_GROUPS = {
    'Angle, max km/h': { AP:0.5, AI:1, AD:0.02, KM:0.1 },
    'Speed, hip stiffness': { VP:0.05, VI:0.02, VD:0.01, HS:0.25 },
    'Side level, leg speed in %/s': { RI:0.25, RD:0.01, LS:5 }
  };
  const GAIN_LABELS = { HS:'HIP', KM:'MAX', LS:'LEG' };
  const HEIGHTS = [0, 25, 50, 75, 100];
  const gainValues = {}, gainRows = {}, gainGroups = [];
  let sideGains = false;   // the side level gains are on their own page: no room for all of them
  let gainHeight = null;   // index of the height shown, null for the base gains
  let robotState = null;

  function sendCommand(command) {
    if (ws && ws.readyState === WebSocket.OPEN) ws.send(JSON.stringify({ command }));
  }

  const gainsTitle = document.createElement('div');
  gainsTitle.id = 'gainsTitle';
  gainsTitle.innerHTML = '<span></span><button id="toSide">Side level</button><button id="toBase">Base gains</button><button id="toZeros">Back</button>';
  gainsPanel.appendChild(gainsTitle);
  const sendGain = (name, change) => sendCommand((gainHeight === null ? '' : `G${gainHeight}:`) + name + change);

  for (const [title, steps] of Object.entries(GAIN_GROUPS)) {
    const group = document.createElement('div');
    group.className = 'gain-group';
    group.innerHTML = `<div class="gain-title">${title}</div>`;
    gainsPanel.appendChild(group);
    gainGroups.push(group);

    for (const [name, step] of Object.entries(steps)) {
      const row = document.createElement('div');
      row.className = 'gain-row';
      row.innerHTML = `<span class="gain-name">${GAIN_LABELS[name] || name}</span>
        <button class="gain-btn" disabled>&minus; ${step}</button>
        <span class="gain-value">-</span>
        <button class="gain-btn" disabled>+ ${step}</button>`;
      const [minus, plus] = row.querySelectorAll('button');
      minus.addEventListener('pointerdown', () => sendGain(name, `-${step}`));
      plus.addEventListener('pointerdown', () => sendGain(name, `+${step}`));
      gainValues[name] = row.querySelector('.gain-value');
      gainRows[name] = row;
      group.appendChild(row);
    }
  }

  // ==================== ZEROS ====================
  const zerosPanel = document.getElementById('zerosPanel');
  const zerosBtn = document.getElementById('zerosBtn');
  const zeroBtn = document.getElementById('zeroBtn');
  const zeroHelp = document.getElementById('zeroHelp');
  const zeroPoints = HEIGHTS.map((height, i) => {
    const point = document.createElement('div');
    point.className = 'zero-point';
    point.innerHTML = `<span class="zero-height">${height} %</span><span class="zero-angle">-</span>
      <button class="zero-go" disabled>Go</button><button class="zero-gains" disabled>Gains</button>`;
    point.querySelector('.zero-gains').addEventListener('click', () => openPanel(gainsPanel, i));
    point.querySelector('button').addEventListener('click', () => sendCommand('H' + height));
    document.getElementById('zeroPoints').appendChild(point);
    return { height, point, angle: point.querySelector('.zero-angle') };
  });
  zeroBtn.addEventListener('click', () => sendCommand('ZERO'));
  const maxBtn = document.getElementById('maxBtn');
  maxBtn.addEventListener('click', () => sendCommand('HMAX'));

  function showZeros(robot) {
    zerosPanel.querySelectorAll('button').forEach(b => b.disabled = !robot);
    let here = false;
    zeroPoints.forEach(({ height, point, angle }, i) => {
      const value = robot && robot.zeros[i];
      angle.textContent = typeof value === 'number' ? value.toFixed(2) + '\u00b0' : '-';
      const close = !!robot && Math.abs(robot.height - height) <= 5;
      point.classList.toggle('here', close);
      here = here || close;
      point.querySelector('button').disabled = !robot || !robot.hips;
      const own = !!robot && robot.custom[i] !== null;
      const gainsOfPoint = point.querySelector('.zero-gains');
      gainsOfPoint.classList.toggle('own', own);
      gainsOfPoint.textContent = own ? 'Custom' : 'Base';
    });
    const measuring = !!robot && robot.zeroProgress >= 0;
    document.getElementById('maxAngle').textContent = robot ? robot.maxAngle.toFixed(1) + '\u00b0' : '-';
    const canSetMax = !!robot && robot.hips && !robot.running;
    document.getElementById('maxUp').disabled = !canSetMax;
    const free = !!robot && robot.released;   // legs moved by hand, from where they were locked
    maxBtn.disabled = !(canSetMax || free) || Math.min(robot.leg1, robot.leg2) < 7;
    zeroBtn.disabled = !robot || !robot.running || !here || measuring;
    zeroBtn.textContent = measuring ? `Measuring ${robot.zeroProgress} %` : 'Set zero here';
    zeroHelp.textContent = !robot ? '' :
      robot.hipFault ? 'Hips: ' + robot.hipFault :
      robot.blocked ? 'A leg is blocked' :
      free ? `Legs free: ${robot.leg1.toFixed(1)}\u00b0 and ${robot.leg2.toFixed(1)}\u00b0. At the top: "Set max". Then at the bottom: "Lock"` :
      robot.stiffness === null && robot.hips && !robot.running ? 'Stiffness not measured yet: hold the robot upright, wheels on the ground, and raise it a little with \u25b2' :
      !robot.running && Math.abs(robot.height - 100) > 3 && robot.height > 100 ? 'Above the max: "Set max" erases the zeros' :
      !robot.running ? 'START to calibrate. Max: hold the robot, raise it with \u25b2, then "Set max"' :
      measuring ? 'Do not touch the robot' :
      robot.waiting ? 'The legs wait until the robot is stable' :
      robot.unsaved ? 'Will be saved at the next STOP' :
      `Height ${robot.height.toFixed(0)} %` + (here ? '' : ': go to one of the 5 heights');
  }

  // Shows what the robot really uses, null when it is not connected
  function showGains(gains) {
    showZeros(gains);
    robotState = gains;
    const own = gains && gainHeight !== null ? gains.custom[gainHeight] : null;
    const shown = gains && (own || gains.base);
    for (const name in gainValues) {
      const unknown = name === 'HS' && gains && gains.stiffness === null;   // the motors keep their own PID
      gainValues[name].textContent = !gains ? '-' : unknown ? '?' : +(shown[name] ?? 0).toFixed(2);
    }
    gainRows.KM.style.display = gainRows.LS.style.display = gainHeight === null ? '' : 'none';   // same speeds at every height
    gainsPanel.querySelectorAll('button').forEach(b => b.disabled = !gains);
    gainsTitle.querySelector('span').textContent = gainHeight === null ? 'Base gains, for every height' + (gains && gains.unsaved ? ' (saved at the next STOP)' : '')
      : `Gains at ${HEIGHTS[gainHeight]} %: ` + (own ? 'custom' : 'base, change a value to customize');
    gainGroups.forEach((group, i) => group.style.display = (i === 2) === sideGains ? '' : 'none');
    document.getElementById('toSide').textContent = sideGains ? 'Balance' : 'Side level';
    if (sideGains && gains && !gains.level)
      gainsTitle.querySelector('span').textContent = 'Off: first press "Set zero here" on a flat floor';
    document.getElementById('toBase').style.display = own ? '' : 'none';
    document.getElementById('toZeros').style.display = gainHeight === null ? 'none' : '';
    const problems = [];
    if (gains && !gains.wheel1) problems.push('Wheel 1');
    if (gains && !gains.wheel2) problems.push('Wheel 2');
    if (gains && !gains.imu) problems.push('IMU');
    if (gains && !gains.hips) problems.push('Hips');
    runBtn.disabled = !gains || gains.initializing || problems.length > 0;
    initBtn.textContent = gains && gains.released ? 'Lock' : 'Re-init';
    initBtn.disabled = !gains || gains.initializing || gains.running;
    const running = !!gains && gains.running;
    runBtn.textContent = running ? 'STOP' : 'START';
    if (gains) {
      statusEl.textContent = gains.initializing ? 'Initializing, keep still' :
        gains.released ? 'Legs free: set the height, then lock' :
        problems.length ? 'Not ready: ' + problems.join(', ') + ' (Re-init to try again)' : 'Connected';
      statusEl.className = problems.length ? 'disconnected' : 'connected';
      const show = value => value === null ? '?' : value.toFixed(1);   // null: the sensor gives no valid number
      debugEl.textContent = `Height ${gains.height.toFixed(0)} % | Angle ${show(gains.pitch)}\u00b0 | Side ${show(gains.roll)}\u00b0 | Wheels ${show(gains.speed)} rad/s | Command ${show(gains.command)} rad/s | `
        + `FOC ${gains.focRate} Hz | Hips ${show(gains.hipVoltage)} V, ${show(gains.hipCurrent)} A`
        + (gains.hipFault ? ` | HIPS: ${gains.hipFault}` : '');
    }
    runBtn.classList.toggle('running', running);
  }

  runBtn.addEventListener('pointerdown', () => sendCommand(runBtn.textContent));
  initBtn.addEventListener('click', () => sendCommand('INIT'));
  document.getElementById('toBase').addEventListener('click', () => sendCommand(`G${gainHeight}:BASE`));
  document.getElementById('toSide').addEventListener('click', () => { sideGains = !sideGains; showGains(robotState); });
  document.getElementById('toZeros').addEventListener('click', () => openPanel(zerosPanel));

  function openPanel(panel, height = null) {   // null: the gamepad
    gainHeight = height;
    showGains(robotState);
    debugEl.style.display = panel && innerHeight < 315 ? 'none' : '';   // no room for both
    gainsPanel.classList.toggle('open', panel === gainsPanel);
    zerosPanel.classList.toggle('open', panel === zerosPanel);
    gainsBtn.textContent = panel === gainsPanel && height === null ? 'Gamepad' : 'Gains';
    zerosBtn.textContent = panel === zerosPanel ? 'Gamepad' : 'Zeros';
  }
  for (const [button, panel] of [[gainsBtn, gainsPanel], [zerosBtn, zerosPanel]])
    button.addEventListener('pointerdown', () => openPanel(panel.classList.contains('open') && gainHeight === null ? null : panel));

  connect();

  function sendState() {
    if (ws && ws.readyState === WebSocket.OPEN) {
      ws.send(JSON.stringify(state));
    }
  }
  setInterval(sendState, 50); // 20Hz

  // ==================== ANALOG STICKS ====================
  function bindStick(zone, knob, xKey, yKey) {
    let activeId = null;

    function applyPosition(clientX, clientY) {
      const rect = zone.getBoundingClientRect();
      const cx = rect.left + rect.width / 2;
      const cy = rect.top + rect.height / 2;
      const maxDist = rect.width / 2 - knob.clientWidth / 2;

      let dx = clientX - cx;
      let dy = clientY - cy;
      const dist = Math.min(Math.hypot(dx, dy), maxDist);
      const angle = Math.atan2(dy, dx);
      const px = Math.cos(angle) * dist;
      const py = Math.sin(angle) * dist;

      knob.style.transform = `translate(${px}px, ${py}px)`;
      state[xKey] = +(px / maxDist).toFixed(2);
      state[yKey] = +(-py / maxDist).toFixed(2);
    }

    function reset() {
      knob.style.transform = 'translate(0px, 0px)';
      state[xKey] = 0;
      state[yKey] = 0;
    }

    zone.addEventListener('pointerdown', e => {
      activeId = e.pointerId;
      zone.setPointerCapture(activeId);
      applyPosition(e.clientX, e.clientY);
    });
    zone.addEventListener('pointermove', e => {
      if (e.pointerId === activeId) applyPosition(e.clientX, e.clientY);
    });
    const end = e => { if (e.pointerId === activeId) { activeId = null; reset(); } };
    zone.addEventListener('pointerup', end);
    zone.addEventListener('pointercancel', end);
  }

  bindStick(document.getElementById('leftStickZone'), document.getElementById('leftStick'), 'lx', 'ly');
  bindStick(document.getElementById('rightStickZone'), document.getElementById('rightStick'), 'rx', 'ry');

  // ==================== ANALOG TRIGGERS L2/R2 ====================
  function bindTrigger(bar, fill, valueEl, key) {
    let activeId = null;

    function applyPosition(clientY) {
      const rect = bar.getBoundingClientRect();
      let ratio = 1 - (clientY - rect.top) / rect.height;
      ratio = Math.max(0, Math.min(1, ratio));
      const value = Math.round(ratio * 255);

      state[key] = value;
      fill.style.height = (ratio * 100) + '%';
      valueEl.textContent = value;
    }

    function reset() {
      state[key] = 0;
      fill.style.height = '0%';
      valueEl.textContent = '0';
    }

    bar.addEventListener('pointerdown', e => {
      activeId = e.pointerId;
      bar.setPointerCapture(activeId);
      applyPosition(e.clientY);
    });
    bar.addEventListener('pointermove', e => {
      if (e.pointerId === activeId) applyPosition(e.clientY);
    });
    const end = e => { if (e.pointerId === activeId) { activeId = null; reset(); } };
    bar.addEventListener('pointerup', end);
    bar.addEventListener('pointercancel', end);
  }

  bindTrigger(document.getElementById('l2Bar'), document.getElementById('l2Fill'), document.getElementById('l2Value'), 'l2');
  bindTrigger(document.getElementById('r2Bar'), document.getElementById('r2Fill'), document.getElementById('r2Value'), 'r2');

  // ==================== DIGITAL BUTTONS (L1/R1, face, D-pad) ====================
  function bindButton(el, key) {
    let activeId = null;
    const press = e => {
      activeId = e.pointerId;
      el.setPointerCapture(activeId);
      state[key] = true;
      el.classList.add('active');
    };
    const release = e => {
      if (activeId !== null && (!e || e.pointerId === activeId)) {
        activeId = null;
        state[key] = false;
        el.classList.remove('active');
      }
    };
    el.addEventListener('pointerdown', press);
    el.addEventListener('pointerup', release);
    el.addEventListener('pointercancel', release);
  }

  bindButton(document.getElementById('l1Btn'), 'l1');
  bindButton(document.getElementById('r1Btn'), 'r1');
  bindButton(document.getElementById('btnTriangle'), 'triangle');
  bindButton(document.getElementById('btnCircle'), 'circle');
  bindButton(document.getElementById('btnCross'), 'cross');
  bindButton(document.getElementById('btnSquare'), 'square');
  bindButton(document.getElementById('dpadUp'), 'dpadUp');   // held: moves continuously
  document.getElementById('dpadUp').addEventListener('pointerdown', () => sendCommand('UP'));   // tap: 1 %
  document.getElementById('dpadDown').addEventListener('pointerdown', () => sendCommand('DOWN'));
  bindButton(document.getElementById('dpadDown'), 'dpadDown');
  bindButton(document.getElementById('dpadLeft'), 'dpadLeft');
  bindButton(document.getElementById('dpadRight'), 'dpadRight');
  bindButton(document.getElementById('maxUp'), 'raiseBeyondMax');
  bindButton(document.getElementById('maxDown'), 'dpadDown');
</script>
</body>
</html>
)rawliteral";

static bool verbose_state = false;

// ==================== WEBSOCKET ====================

void handleMessage(char* json) {
  JsonDocument doc;
  DeserializationError err = deserializeJson(doc, json);

  if (err) {
    Serial.print("[JSON ERROR] ");
    Serial.println(err.c_str());
  }

  // Message from the gains section, not from the gamepad
  if (doc["command"].is<const char*>()) {
    char command[COMMAND_SIZE];
    strlcpy(command, doc["command"], COMMAND_SIZE);
    xQueueSend(commands, command, 0);
    return;
  }

  controller.lx = doc["lx"] | 0.0;
  controller.ly = doc["ly"] | 0.0;
  controller.rx = doc["rx"] | 0.0;
  controller.ry = doc["ry"] | 0.0;
  controller.l2 = doc["l2"] | 0;
  controller.r2 = doc["r2"] | 0;
  controller.l1 = doc["l1"] | false;
  controller.r1 = doc["r1"] | false;
  controller.triangleBtn = doc["triangle"] | false;
  controller.circleBtn   = doc["circle"] | false;
  controller.crossBtn    = doc["cross"] | false;
  controller.squareBtn   = doc["square"] | false;
  controller.dpadUp    = doc["dpadUp"] | false;
  controller.dpadDown  = doc["dpadDown"] | false;
  controller.dpadLeft  = doc["dpadLeft"] | false;
  controller.dpadRight = doc["dpadRight"] | false;
  controller.raiseBeyondMax = doc["raiseBeyondMax"] | false;
  controller.lastUpdate = millis();
  if (verbose_state) {
    Serial.printf(
      "[RECEIVED] LX:%.2f LY:%.2f RX:%.2f RY:%.2f | L2:%3d R2:%3d | L1:%d R1:%d | TRI:%d CIR:%d CRO:%d SQR:%d | DPAD U:%d D:%d L:%d R:%d\n",
      controller.lx, controller.ly, controller.rx, controller.ry,
      controller.l2, controller.r2,
      controller.l1, controller.r1,
      controller.triangleBtn, controller.circleBtn, controller.crossBtn, controller.squareBtn,
      controller.dpadUp, controller.dpadDown, controller.dpadLeft, controller.dpadRight
    );
    }
}

void onWsEvent(AsyncWebSocket *server, AsyncWebSocketClient *client,
               AwsEventType type, void *arg, uint8_t *data, size_t len) {

  if (type == WS_EVT_CONNECT) {
    phone_connected = true;
    Serial.printf("[WS] Client connected, IP: %s\n", client->remoteIP().toString().c_str());
  } else if (type == WS_EVT_DISCONNECT) {
    Serial.println("[WS] Client disconnected");
  } else if (type == WS_EVT_DATA) {
    AwsFrameInfo *info = (AwsFrameInfo*)arg;
    if (info->final && info->index == 0 && info->len == len && info->opcode == WS_TEXT) {
      data[len] = 0;
      handleMessage((char*)data);
    }
  }
}

// ==================== PUBLIC FUNCTIONS ====================

void web_controller_init(bool verbose) {

  verbose_state = verbose;

  if (verbose) {
      Serial.println("\n=== ESP32-S3: DS4 web controller ===");
    }

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASSWORD);

  if (verbose) {
      Serial.printf(">>> Wi-Fi access point created: %s\n", AP_SSID);
      Serial.print(">>> IP to open in the browser of the phone: ");
      Serial.println(WiFi.softAPIP());
    }

  ws.onEvent(onWsEvent);
  server.addHandler(&ws);

  server.on("/", HTTP_GET, [](AsyncWebServerRequest *request) {
    request->send_P(200, "text/html", INDEX_HTML);
  });

  server.begin();

  if (verbose) {
      Serial.println(">>> Server started. Connect to the Wi-Fi, then open http://192.168.4.1 in landscape mode\n");
      delay(5000);
    }
}

bool web_controller_command(char *command) {
  return xQueueReceive(commands, command, 0) == pdTRUE;
}

bool web_controller_connected() {
  if (!phone_connected)
    return false;
  phone_connected = false;
  return true;
}

static void add_gains(JsonObject object, const Gains &gains) {
  object["AP"] = gains.AP;
  object["AI"] = gains.AI;
  object["AD"] = gains.AD;
  object["VP"] = gains.VP;
  object["VI"] = gains.VI;
  object["VD"] = gains.VD;
  object["HS"] = gains.HS;
  object["RI"] = gains.RI;
  object["RD"] = gains.RD;
}

void web_controller_send_status(const BalanceGains &gains, const RobotStatus &status) {
  JsonDocument doc;
  add_gains(doc["base"].to<JsonObject>(), settings_base());
  doc["base"]["KM"] = gains.max_speed;
  doc["base"]["LS"] = settings_leg_speed();
  JsonArray custom = doc["custom"].to<JsonArray>();
  for (int i = 0; i < ZERO_COUNT; i++) {
    if (settings_custom(i))
      add_gains(custom.add<JsonObject>(), *settings_custom(i));
    else
      custom.add(nullptr);
  }
  doc["running"] = gains.running;
  doc["initializing"] = status.initializing;
  doc["wheel1"] = status.wheel1_ok;
  doc["wheel2"] = status.wheel2_ok;
  doc["imu"] = status.imu_ok;
  doc["hips"] = status.hips_ok;
  doc["released"] = status.hips_released;
  doc["height"] = status.height;
  doc["blocked"] = status.legs_blocked;
  doc["maxAngle"] = status.max_leg_angle;
  doc["leg1"] = status.leg1_angle;
  doc["leg2"] = status.leg2_angle;
  doc["stiffness"] = status.hip_stiffness;
  JsonArray zeros = doc["zeros"].to<JsonArray>();
  for (int i = 0; i < ZERO_COUNT; i++)
    zeros.add(zero_angle_get(i));   // null if not calibrated
  doc["zeroProgress"] = balance_zero_progress();
  doc["unsaved"] = zero_angle_unsaved() || level_unsaved() || settings_unsaved();
  doc["waiting"] = status.legs_waiting;
  doc["pitch"] = status.pitch;
  doc["roll"] = status.roll;
  doc["level"] = level_calibrated();
  doc["speed"] = status.wheel_speed;
  doc["command"] = status.command;
  doc["focRate"] = status.foc_rate;
  doc["hipVoltage"] = status.hip_voltage;
  doc["hipCurrent"] = status.hip_current;
  doc["hipFault"] = status.hip_fault;

  String json;
  serializeJson(doc, json);
  ws.textAll(json);
}

void cleanup_clients() {
  ws.cleanupClients();
}

void watchdog() {
  // If nothing was received for 500 ms, release every stick and button
  // (signed, because a message can arrive between the two readings of the time)
  if (controller.lastUpdate != 0 && (long)(millis() - controller.lastUpdate) > 500) {
    controller.lx = 0; controller.ly = 0;
    controller.rx = 0; controller.ry = 0;
    controller.l2 = 0; controller.r2 = 0;
    controller.l1 = false; controller.r1 = false;
    controller.triangleBtn = false; controller.circleBtn = false;
    controller.crossBtn = false; controller.squareBtn = false;
    controller.dpadUp = false; controller.dpadDown = false;
    controller.dpadLeft = false; controller.dpadRight = false;
    controller.raiseBeyondMax = false;
  }
}
