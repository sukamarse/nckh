"""Web Bridge Node — HTTP control interface for AGV Robot.

Provides a mobile-friendly web dashboard to:
  - Switch between Manual and Auto (line-following) mode
  - Control motors directly with directional buttons
  - Monitor robot state, sensor data, and RFID tags
  - Adjust speed in real-time

Runs an embedded HTTP server on port 8080 (configurable).
No external dependencies — uses Python's built-in http.server.
"""

import os
import json
import time
import threading
from http.server import HTTPServer, BaseHTTPRequestHandler, ThreadingHTTPServer
from functools import partial

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


# ═══════════════════════════════════════════════════════════════
#  Embedded HTML — Mobile-first AGV Control Panel
# ═══════════════════════════════════════════════════════════════

HTML_PAGE = r"""<!DOCTYPE html>
<html lang="vi">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0, user-scalable=no">
<title>AGV Robot Dashboard</title>
<style>
:root {
  --bg: #0a0f1e;
  --card: #1a2235;
  --border: #1e3a5f;
  --accent: #3b82f6;
  --green: #10b981;
  --red: #ef4444;
  --yellow: #f59e0b;
  --purple: #8b5cf6;
  --text: #f3f4f6;
  --text-muted: #9ca3af;
}
* { box-sizing: border-box; margin: 0; padding: 0; font-family: 'Segoe UI', Tahoma, Geneva, Verdana, sans-serif; }
body { background: var(--bg); color: var(--text); display: flex; height: 100vh; overflow: hidden; }

/* Sidebar */
.sidebar { width: 220px; background: var(--card); border-right: 1px solid var(--border); display: flex; flex-direction: column; }
.logo { padding: 20px; font-size: 1.2rem; font-weight: bold; border-bottom: 1px solid var(--border); display: flex; align-items: center; gap: 10px; }
.nav { flex: 1; padding: 15px 0; }
.nav-item { padding: 12px 20px; cursor: pointer; display: flex; align-items: center; gap: 10px; transition: 0.2s; }
.nav-item:hover, .nav-item.active { background: var(--border); border-left: 4px solid var(--accent); }
.conn-status { padding: 15px; border-top: 1px solid var(--border); display: flex; align-items: center; gap: 10px; font-size: 0.9rem; }
.pulse { width: 10px; height: 10px; border-radius: 50%; background: var(--red); box-shadow: 0 0 0 0 rgba(239, 68, 68, 0.7); animation: pulse 1.5s infinite; }
.pulse.connected { background: var(--green); box-shadow: 0 0 0 0 rgba(16, 185, 129, 0.7); }
@keyframes pulse { 70% { box-shadow: 0 0 0 6px rgba(0,0,0,0); } 100% { box-shadow: 0 0 0 0 rgba(0,0,0,0); } }

/* Main Content */
.main { flex: 1; display: flex; flex-direction: column; overflow-y: auto; padding: 20px; }
.page { display: none; }
.page.active { display: block; }
.topbar { display: flex; justify-content: flex-end; margin-bottom: 20px; }
.chip { padding: 6px 12px; border-radius: 20px; background: var(--border); font-size: 0.9rem; font-weight: bold; }

/* Dashboard Cards */
.cards { display: grid; grid-template-columns: repeat(auto-fit, minmax(200px, 1fr)); gap: 15px; margin-bottom: 20px; }
.card { background: var(--card); border: 1px solid var(--border); border-radius: 8px; padding: 15px; }
.card-title { font-size: 0.85rem; color: var(--text-muted); margin-bottom: 5px; text-transform: uppercase; }
.card-value { font-size: 1.2rem; font-weight: bold; }

/* Two Col */
.two-col { display: grid; grid-template-columns: 1fr 1fr; gap: 20px; }
.panel { background: var(--card); border: 1px solid var(--border); border-radius: 8px; padding: 15px; }
.panel-title { font-size: 1rem; margin-bottom: 15px; border-bottom: 1px solid var(--border); padding-bottom: 10px; }

/* Sensors */
.sensors { display: flex; justify-content: center; gap: 5px; margin-bottom: 20px; }
.sensor-cell { width: 40px; height: 60px; border: 2px solid var(--border); border-radius: 4px; display: flex; flex-direction: column; justify-content: flex-end; align-items: center; background: #000; position: relative; overflow: hidden; }
.sensor-val { width: 100%; background: var(--green); transition: height 0.1s; }
.sensor-lbl { position: absolute; top: 2px; font-size: 0.7rem; color: #fff; z-index: 2; }
.pos-bar-container { height: 20px; background: #000; border: 1px solid var(--border); border-radius: 10px; position: relative; }
.pos-cursor { width: 10px; height: 100%; background: var(--accent); position: absolute; left: 50%; transform: translateX(-50%); transition: left 0.1s; border-radius: 5px; }

/* Motors */
.motor-row { margin-bottom: 15px; }
.motor-lbl { display: flex; justify-content: space-between; font-size: 0.85rem; margin-bottom: 5px; }
.motor-bar-bg { height: 10px; background: #000; border-radius: 5px; overflow: hidden; display: flex; }
.motor-bar-left, .motor-bar-right { flex: 1; }
.motor-bar-left { display: flex; justify-content: flex-end; }
.motor-fill { height: 100%; background: var(--accent); transition: width 0.1s; width: 0%; }
.motor-fill.rev { background: var(--red); }

/* Control Page */
.ctrl-layout { display: flex; gap: 30px; align-items: flex-start; }
.dpad { display: grid; grid-template-columns: repeat(3, 60px); grid-template-rows: repeat(3, 60px); gap: 10px; }
.btn { background: var(--card); border: 1px solid var(--border); border-radius: 8px; color: white; font-size: 1.2rem; cursor: pointer; transition: 0.1s; }
.btn:active { background: var(--border); transform: scale(0.95); }
.btn-stop { background: rgba(239, 68, 68, 0.2); border-color: var(--red); color: var(--red); font-size: 0.9rem; font-weight: bold; }
.btn-stop:active { background: var(--red); color: white; }
.controls-right { flex: 1; display: flex; flex-direction: column; gap: 20px; }

/* Toggle */
.mode-toggle { display: flex; background: #000; border-radius: 8px; overflow: hidden; border: 1px solid var(--border); }
.mode-btn { flex: 1; padding: 10px; text-align: center; cursor: pointer; font-weight: bold; color: var(--text-muted); transition: 0.2s; }
.mode-btn.active { background: var(--accent); color: white; }

/* Slider */
.slider-container { display: flex; flex-direction: column; gap: 10px; }
.slider { -webkit-appearance: none; width: 100%; height: 8px; background: var(--border); outline: none; border-radius: 4px; }
.slider::-webkit-slider-thumb { -webkit-appearance: none; width: 20px; height: 20px; background: var(--accent); border-radius: 50%; cursor: pointer; }

/* RFID */
.scan-box { text-align: center; padding: 30px; background: rgba(59, 130, 246, 0.1); border: 2px dashed var(--accent); border-radius: 8px; margin-bottom: 20px; transition: all 0.3s; }
.scan-box.scanned { border-style: solid; border-color: var(--green); background: rgba(16,185,129,0.08); }
.ring { display: inline-block; width: 60px; height: 60px; border: 4px solid rgba(59,130,246,0.3); border-top-color: var(--accent); border-radius: 50%; animation: spin 1s linear infinite; margin-bottom: 10px; }
@keyframes spin { 100% { transform: rotate(360deg); } }
.scan-tag { font-family: 'Courier New', monospace; font-size: 1.8rem; font-weight: 700; color: var(--accent); letter-spacing: 0.1em; }
.scan-ago { font-size: 0.8rem; color: var(--text-muted); margin-top: 4px; }
.table { width: 100%; border-collapse: collapse; margin-top: 10px; }
.table th, .table td { padding: 10px; text-align: left; border-bottom: 1px solid var(--border); }
.table th { color: var(--text-muted); font-weight: normal; }
.badge { padding: 4px 8px; border-radius: 4px; font-size: 0.8rem; font-weight: bold; }
.badge.straight { background: rgba(16,185,129,0.2); color: var(--green); }
.badge.left { background: rgba(59,130,246,0.2); color: var(--accent); }
.badge.right { background: rgba(245,158,11,0.2); color: var(--yellow); }
.badge.stop { background: rgba(239,68,68,0.2); color: var(--red); }
.badge.uturn { background: rgba(139,92,246,0.2); color: var(--purple); }

/* Intersection visual */
.intersection-box { position: relative; width: 200px; height: 200px; margin: 0 auto 20px; }
.road { position: absolute; background: #1a2235; border: 1px solid var(--border); }
.road-h { left: 0; right: 0; top: 50%; transform: translateY(-50%); height: 40px; border-radius: 4px; }
.road-v { top: 0; bottom: 0; left: 50%; transform: translateX(-50%); width: 40px; border-radius: 4px; }
.road-center { position: absolute; top: 50%; left: 50%; transform: translate(-50%,-50%); width: 44px; height: 44px; background: var(--card); border: 2px solid var(--border); border-radius: 8px; z-index: 2; display: flex; align-items: center; justify-content: center; }
.road-center .rc-icon { font-size: 1.4rem; }
.road-label { position: absolute; font-size: 0.7rem; color: var(--text-muted); font-weight: 600; z-index: 3; }
.rl-top { top: 25px; left: 50%; transform: translateX(-50%); }
.rl-bottom { bottom: 25px; left: 50%; transform: translateX(-50%); }
.rl-left { left: 25px; top: 50%; transform: translateY(-50%); }
.rl-right { right: 25px; top: 50%; transform: translateY(-50%); }
/* Direction action buttons */
.dir-btn { position: absolute; width: 44px; height: 44px; border-radius: 10px; border: 2px solid var(--border);
  background: var(--card); cursor: pointer; display: flex; align-items: center; justify-content: center;
  font-size: 1.2rem; transition: all 0.15s; z-index: 4; color: var(--text-muted); }
.dir-btn:hover { border-color: var(--accent); color: var(--accent); background: rgba(59,130,246,0.1); transform: scale(1.08); }
.dir-btn.selected { border-color: var(--green); color: var(--green); background: rgba(16,185,129,0.15); box-shadow: 0 0 12px rgba(16,185,129,0.3); }
.dir-up { top: 0; left: 50%; transform: translateX(-50%); }
.dir-up.selected { transform: translateX(-50%) scale(1.08); }
.dir-down { bottom: 0; left: 50%; transform: translateX(-50%); }
.dir-down.selected { transform: translateX(-50%) scale(1.08); }
.dir-left { left: 0; top: 50%; transform: translateY(-50%); }
.dir-left.selected { transform: translateY(-50%) scale(1.08); }
.dir-right { right: 0; top: 50%; transform: translateY(-50%); }
.dir-right.selected { transform: translateY(-50%) scale(1.08); }
.dir-stop { top: 50%; left: 50%; transform: translate(-50%,-50%); background: rgba(239,68,68,0.1); border-color: var(--border); z-index: 5; }
.dir-stop:hover { border-color: var(--red); color: var(--red); }
.dir-stop.selected { border-color: var(--red); color: var(--red); background: rgba(239,68,68,0.2); box-shadow: 0 0 12px rgba(239,68,68,0.3); }
/* Route cards */
.route-cards { display: flex; flex-direction: column; gap: 8px; }
.route-card { display: flex; align-items: center; gap: 12px; padding: 12px; background: var(--card);
  border: 1px solid var(--border); border-radius: 8px; border-left: 4px solid var(--accent); transition: all 0.15s; }
.route-card:hover { border-color: var(--accent); }
.route-card.act-left { border-left-color: var(--accent); }
.route-card.act-right { border-left-color: var(--yellow); }
.route-card.act-straight { border-left-color: var(--green); }
.route-card.act-stop { border-left-color: var(--red); }
.route-card.act-uturn { border-left-color: var(--purple); }
.rc-tag { font-family: 'Courier New', monospace; font-weight: 700; color: var(--accent); font-size: 0.95rem; flex: 1; }
.rc-arrow { font-size: 1.4rem; width: 32px; text-align: center; }
.rc-label { font-size: 0.8rem; color: var(--text-muted); }
.rc-del { background: none; border: none; color: var(--text-muted); cursor: pointer; font-size: 1rem; padding: 4px 8px; border-radius: 6px; transition: 0.15s; }
.rc-del:hover { background: rgba(239,68,68,0.2); color: var(--red); }
.route-count { font-size: 0.8rem; color: var(--text-muted); text-align: center; margin-top: 10px; }
/* Assign section */
.assign-section { display: none; margin-bottom: 20px; padding: 16px; background: var(--card); border: 1px solid var(--green); border-radius: 8px; }
.assign-section.show { display: block; }
.assign-header { display: flex; justify-content: space-between; align-items: center; margin-bottom: 12px; font-size: 0.9rem; }
.assign-tag { font-family: 'Courier New', monospace; font-weight: 700; color: var(--green); font-size: 1.1rem; }
.assign-hint { font-size: 0.75rem; color: var(--text-muted); text-align: center; margin-top: 10px; }

.add-form { display: flex; gap: 10px; margin-bottom: 15px; }
.input { flex: 1; padding: 10px; background: var(--bg); border: 1px solid var(--border); color: white; border-radius: 4px; }
.select { padding: 10px; background: var(--bg); border: 1px solid var(--border); color: white; border-radius: 4px; }
.btn-primary { background: var(--accent); color: white; border: none; padding: 10px 15px; border-radius: 4px; cursor: pointer; font-weight: bold; }
.btn-danger { background: var(--red); color: white; border: none; padding: 5px 10px; border-radius: 4px; cursor: pointer; font-size: 0.8rem; }

/* ── Mobile Responsive (<768px) ────────────────────── */
@media (max-width: 768px) {
  body { flex-direction: column; }

  /* Sidebar → bottom tab bar */
  .sidebar { width: 100%; flex-direction: row; align-items: center;
    border-right: none; border-top: 1px solid var(--border);
    position: fixed; bottom: 0; left: 0; z-index: 100;
    order: 2; height: 56px; }
  .logo { display: none; }
  .nav { display: flex; flex: 1; padding: 0; justify-content: space-around; }
  .nav-item { flex: 1; padding: 8px 4px; justify-content: center;
    font-size: 0.75rem; gap: 0; flex-direction: column; text-align: center;
    border-left: none !important; border-top: 3px solid transparent; }
  .nav-item:hover, .nav-item.active { background: var(--border);
    border-left: none !important; border-top: 3px solid var(--accent); }
  .conn-status { display: none; }

  /* Main content: add bottom padding for tab bar */
  .main { padding: 12px 12px 68px 12px; order: 1; }

  /* Topbar: show connection dot */
  .topbar { justify-content: space-between; }

  /* Cards: 2 columns on mobile */
  .cards { grid-template-columns: repeat(2, 1fr); gap: 8px; margin-bottom: 12px; }
  .card { padding: 10px; }
  .card-title { font-size: 0.75rem; }
  .card-value { font-size: 1rem; }

  /* Two-col → single col */
  .two-col { grid-template-columns: 1fr; gap: 12px; }

  /* D-Pad: bigger touch targets */
  .ctrl-layout { flex-direction: column; align-items: center; gap: 20px; }
  .dpad { grid-template-columns: repeat(3, 70px); grid-template-rows: repeat(3, 70px); gap: 8px; }
  .btn { font-size: 1.5rem; border-radius: 12px; }
  .btn-stop { font-size: 1rem; }
  .controls-right { width: 100%; }

  /* Sensors */
  .sensor-cell { width: 36px; height: 50px; }

  /* Scan box */
  .scan-tag { font-size: 1.2rem; }
  .scan-box { padding: 20px; }

  /* Intersection box */
  .intersection-box { width: 180px; height: 180px; }
  .dir-btn { width: 40px; height: 40px; font-size: 1.1rem; }

  /* Panels */
  .panel { padding: 12px; }
  .panel-title { font-size: 0.9rem; margin-bottom: 10px; padding-bottom: 8px; }

  /* Route cards */
  .route-card { padding: 10px; gap: 8px; }
  .rc-tag { font-size: 0.8rem; }

  /* Assign section */
  .assign-header { flex-direction: column; gap: 4px; align-items: flex-start; }
  .assign-tag { font-size: 0.9rem; }
}

/* Extra small phones (<400px) */
@media (max-width: 400px) {
  .cards { grid-template-columns: 1fr; }
  .dpad { grid-template-columns: repeat(3, 60px); grid-template-rows: repeat(3, 60px); }
  .scan-tag { font-size: 1rem; letter-spacing: 0.05em; }
}
</style>
</head>
<body>

<div class="sidebar">
  <div class="logo">🤖 AGV Robot</div>
  <div class="nav">
    <div class="nav-item active" onclick="showPage('dash',this)">📊 Dashboard</div>
    <div class="nav-item" onclick="showPage('ctrl',this)">🎮 Điều khiển</div>
    <div class="nav-item" onclick="showPage('rfid',this)">🏷️ RFID</div>
  </div>
  <div class="conn-status">
    <div id="conn-pulse" class="pulse"></div>
    <span id="conn-label">Đang kết nối...</span>
  </div>
</div>

<div class="main">
  <!-- DASHBOARD -->
  <div id="page-dash" class="page active">
    <div class="topbar"><div id="chip-dash" class="chip">Trạng thái: ...</div></div>
    
    <div class="cards">
      <div class="card"><div class="card-title">Trạng thái</div><div id="s-state" class="card-value">-</div></div>
      <div class="card"><div class="card-title">Chế độ</div><div id="s-mode" class="card-value">-</div></div>
      <div class="card"><div class="card-title">Motor</div><div id="s-motors" class="card-value">-</div></div>
      <div class="card"><div class="card-title">RFID</div><div id="s-rfid" class="card-value">-</div></div>
    </div>
    
    <div class="two-col">
      <div class="panel">
        <div class="panel-title">Cảm biến vạch</div>
        <div class="sensors">
          <div class="sensor-cell"><div class="sensor-lbl">L2</div><div id="d0" class="sensor-val" style="height:0%"></div></div>
          <div class="sensor-cell"><div class="sensor-lbl">L1</div><div id="d1" class="sensor-val" style="height:0%"></div></div>
          <div class="sensor-cell"><div class="sensor-lbl">C</div><div id="d2" class="sensor-val" style="height:0%"></div></div>
          <div class="sensor-cell"><div class="sensor-lbl">R1</div><div id="d3" class="sensor-val" style="height:0%"></div></div>
          <div class="sensor-cell"><div class="sensor-lbl">R2</div><div id="d4" class="sensor-val" style="height:0%"></div></div>
        </div>
        <div style="font-size: 0.85rem; margin-bottom: 5px;">Vị trí line:</div>
        <div class="pos-bar-container"><div id="pos-cursor" class="pos-cursor"></div></div>
      </div>
      <div class="panel">
        <div class="panel-title">Motor PWM & Route</div>
        <div class="motor-row">
          <div class="motor-lbl"><span>Trái</span><span id="ml-val">0</span></div>
          <div class="motor-bar-bg">
            <div class="motor-bar-left"><div id="ml-bar-rev" class="motor-fill rev"></div></div>
            <div class="motor-bar-right"><div id="ml-bar" class="motor-fill"></div></div>
          </div>
        </div>
        <div class="motor-row">
          <div class="motor-lbl"><span>Phải</span><span id="mr-val">0</span></div>
          <div class="motor-bar-bg">
            <div class="motor-bar-left"><div id="mr-bar-rev" class="motor-fill rev"></div></div>
            <div class="motor-bar-right"><div id="mr-bar" class="motor-fill"></div></div>
          </div>
        </div>
        <div style="margin-top: 20px; font-size: 0.9rem; color: var(--text-muted);" id="route-summary">
          Chưa có lộ trình
        </div>
      </div>
    </div>
  </div>

  <!-- CONTROL -->
  <div id="page-ctrl" class="page">
    <div class="topbar"><div id="chip-ctrl" class="chip">Điều khiển</div></div>
    
    <div class="ctrl-layout">
      <div class="dpad">
        <div></div><button id="btn-up" class="btn" onmousedown="sendCmd('forward')" onmouseup="sendCmd('stop')" ontouchstart="sendCmd('forward')" ontouchend="sendCmd('stop')">▲</button><div></div>
        <button id="btn-left" class="btn" onmousedown="sendCmd('left')" onmouseup="sendCmd('stop')" ontouchstart="sendCmd('left')" ontouchend="sendCmd('stop')">◄</button>
        <button id="btn-stop" class="btn btn-stop" onmousedown="sendCmd('stop')" ontouchstart="sendCmd('stop')">STOP</button>
        <button id="btn-right" class="btn" onmousedown="sendCmd('right')" onmouseup="sendCmd('stop')" ontouchstart="sendCmd('right')" ontouchend="sendCmd('stop')">►</button>
        <div></div><button id="btn-down" class="btn" onmousedown="sendCmd('backward')" onmouseup="sendCmd('stop')" ontouchstart="sendCmd('backward')" ontouchend="sendCmd('stop')">▼</button><div></div>
      </div>
      
      <div class="controls-right">
        <div class="panel">
          <div class="mode-toggle">
            <div id="mode-manual" class="mode-btn active" onclick="setMode('manual')">MANUAL</div>
            <div id="mode-auto" class="mode-btn" onclick="setMode('auto')">AUTO</div>
          </div>
        </div>
        <div class="panel slider-container">
          <div style="display:flex; justify-content:space-between;"><span>Tốc độ:</span><span id="speed-display">40</span></div>
          <input type="range" id="speed-slider" class="slider" min="0" max="100" value="40" oninput="document.getElementById('speed-display').innerText=this.value">
        </div>
        <div class="panel">
          <div style="font-size:0.9rem; display:grid; grid-template-columns:1fr 1fr; gap:10px;">
            <div>Chế độ: <b id="info-mode">-</b></div>
            <div>Trạng thái: <b id="info-state">-</b></div>
            <div>RFID: <b id="info-rfid">-</b></div>
            <div>Motor: <b id="info-motors">-</b></div>
          </div>
          <div class="sensors" style="margin-top:15px; transform:scale(0.8); transform-origin: top left;">
            <div class="sensor-cell"><div class="sensor-lbl">L2</div><div id="c0" class="sensor-val" style="height:0%"></div></div>
            <div class="sensor-cell"><div class="sensor-lbl">L1</div><div id="c1" class="sensor-val" style="height:0%"></div></div>
            <div class="sensor-cell"><div class="sensor-lbl">C</div><div id="c2" class="sensor-val" style="height:0%"></div></div>
            <div class="sensor-cell"><div class="sensor-lbl">R1</div><div id="c3" class="sensor-val" style="height:0%"></div></div>
            <div class="sensor-cell"><div class="sensor-lbl">R2</div><div id="c4" class="sensor-val" style="height:0%"></div></div>
          </div>
        </div>
      </div>
    </div>
  </div>

  <!-- RFID -->
  <div id="page-rfid" class="page">
    <div class="two-col">
      <div>
        <!-- Scan box -->
        <div class="panel" style="margin-bottom: 20px;">
          <div class="panel-title">📡 Quét thẻ RFID</div>
          <div id="rfid-scan-box" class="scan-box">
            <div class="ring"></div>
            <div style="font-size:0.9rem; color: var(--text-muted);">Đưa thẻ vào đầu đọc...</div>
          </div>
        </div>

        <!-- Assign action (hidden until scan) -->
        <div id="assign-section" class="assign-section">
          <div class="assign-header">
            <span>Gán hành động cho thẻ:</span>
            <span id="assign-tag" class="assign-tag"></span>
          </div>
          <div style="display:flex;gap:8px;align-items:center;margin-bottom:12px;">
            <span style="font-size:0.85rem;color:var(--text-muted);white-space:nowrap;">📝 Tên:</span>
            <input type="text" id="tag-name-input" class="input" placeholder="VD: Ngã tư 1, Kho hàng..."
              style="font-size:0.9rem;padding:8px;flex:1;" onkeydown="if(event.key==='Enter')saveTagName()" onblur="saveTagName()">
          </div>
          <div class="intersection-box">
            <div class="road road-h"></div>
            <div class="road road-v"></div>
            <div class="road-label rl-top">Thẳng</div>
            <div class="road-label rl-left">Trái</div>
            <div class="road-label rl-right">Phải</div>
            <div class="road-label rl-bottom">Quay đầu</div>
            <button class="dir-btn dir-up" onclick="assignAction('straight')" title="Đi thẳng">↑</button>
            <button class="dir-btn dir-left" onclick="assignAction('left')" title="Rẽ trái">←</button>
            <button class="dir-btn dir-right" onclick="assignAction('right')" title="Rẽ phải">→</button>
            <button class="dir-btn dir-down" onclick="assignAction('uturn')" title="Quay đầu">↩</button>
            <button class="dir-btn dir-stop" onclick="assignAction('stop')" title="Dừng lại">⏹</button>
          </div>
          <div class="assign-hint">Bấm hướng muốn xe đi khi gặp thẻ này tại ngã tư</div>
        </div>

        <!-- Tag log -->
        <div class="panel" id="tag-log-panel" style="display:none">
          <div class="panel-title">🕐 Thẻ vừa quét</div>
          <div id="tag-log"></div>
        </div>
      </div>

      <!-- Route table -->
      <div class="panel">
        <div class="panel-title">🗺️ Bảng lộ trình</div>
        <div class="route-cards" id="route-body"></div>
        <div class="route-count" id="route-footer"></div>
      </div>
    </div>
  </div>
</div>

<script>
function showPage(pageId, el) {
  document.querySelectorAll('.page').forEach(p => p.classList.remove('active'));
  document.querySelectorAll('.nav-item').forEach(n => n.classList.remove('active'));
  document.getElementById('page-' + pageId).classList.add('active');
  if (el) el.classList.add('active');
  // Scroll to top on page change
  document.querySelector('.main').scrollTop = 0;
}

// ── D-Pad: hold-to-repeat (send every 50ms while pressed) ──
let cmdInterval = null;
let currentAction = null;

document.querySelectorAll('.btn[id^="btn-"]').forEach(btn => {
  function startCmd(e) {
    if(e.type === 'touchstart') e.preventDefault();
    const id = btn.id;
    let action;
    if(id === 'btn-up') action = 'forward';
    else if(id === 'btn-down') action = 'backward';
    else if(id === 'btn-left') action = 'left';
    else if(id === 'btn-right') action = 'right';
    else if(id === 'btn-stop') { sendCmd('stop'); stopRepeating(); return; }
    else return;
    currentAction = action;
    sendCmd(action);
    stopRepeating();
    cmdInterval = setInterval(() => sendCmd(action), 50);
  }
  function stopCmd(e) {
    if(e.type === 'touchend') e.preventDefault();
    if(btn.id !== 'btn-stop') {
      stopRepeating();
      sendCmd('stop');
    }
  }
  // Remove old inline handlers
  btn.removeAttribute('onmousedown');
  btn.removeAttribute('onmouseup');
  btn.removeAttribute('ontouchstart');
  btn.removeAttribute('ontouchend');
  btn.addEventListener('mousedown', startCmd);
  btn.addEventListener('mouseup', stopCmd);
  btn.addEventListener('mouseleave', stopCmd);
  btn.addEventListener('touchstart', startCmd);
  btn.addEventListener('touchend', stopCmd);
});

function stopRepeating() {
  if(cmdInterval) { clearInterval(cmdInterval); cmdInterval = null; }
}

function sendCmd(action) {
  const speed = parseInt(document.getElementById('speed-slider').value);
  fetch('/api/cmd', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ action: action, speed: speed })
  }).catch(() => {});
}

function setMode(mode) {
  fetch('/api/mode', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ mode: mode })
  }).catch(() => {});
}

function addRoute() {
  const tag = lastScannedTag;
  const act = selectedAction;
  if (!tag || !act) return;
  fetch('/api/routes', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ tag: tag, action: act })
  }).then(() => {
    pollRoutes();
  }).catch(() => {});
}

function deleteRoute(tag) {
  fetch('/api/routes/delete', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ tag: tag })
  }).then(() => pollRoutes()).catch(() => {});
}

// ── RFID visual intersection flow ──
let lastScannedTag = '';
let selectedAction = '';
const ACT_ARROWS = {straight:'↑', left:'←', right:'→', stop:'⏹', uturn:'↩'};
const ACT_LABELS = {straight:'Đi thẳng', left:'Rẽ trái', right:'Rẽ phải', stop:'Dừng lại', uturn:'Quay đầu'};

function assignAction(action) {
  if (!lastScannedTag) return;
  selectedAction = action;
  // Visual: highlight selected direction
  document.querySelectorAll('.dir-btn').forEach(b => b.classList.remove('selected'));
  const dirMap = {straight:'dir-up', left:'dir-left', right:'dir-right', uturn:'dir-down', stop:'dir-stop'};
  const btn = document.querySelector('.' + dirMap[action]);
  if (btn) btn.classList.add('selected');
  // Auto-save
  addRoute();
}

function saveTagName() {
  if (!lastScannedTag) return;
  const name = document.getElementById('tag-name-input').value.trim();
  fetch('/api/tag/name', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ tag: lastScannedTag, name: name })
  }).then(() => pollRoutes()).catch(() => {});
}

function pollRoutes() {
  fetch('/api/routes').then(r => r.json()).then(data => {
    const routes = data.routes || {};
    const names = data.names || {};

    // Helper: display name or tag
    function displayTag(tag) {
      const n = names[tag];
      return n ? n + ' <span style="font-size:0.7rem;color:var(--text-muted);">(' + tag + ')</span>' : tag;
    }
    function displayTagPlain(tag) {
      return names[tag] ? names[tag] + ' (' + tag + ')' : tag;
    }

    // Route cards
    const body = document.getElementById('route-body');
    const keys = Object.keys(routes);
    if (keys.length === 0) {
      body.innerHTML = '<div style="text-align:center;padding:20px;color:var(--text-muted);">Chưa có lộ trình nào. Quét thẻ và bấm hướng để thêm.</div>';
    } else {
      body.innerHTML = keys.map(tag => {
        const act = routes[tag];
        const tagName = names[tag];
        return '<div class="route-card act-' + act + '">' +
          '<div class="rc-arrow">' + (ACT_ARROWS[act] || '?') + '</div>' +
          '<div style="flex:1">' +
            (tagName ? '<div style="font-weight:600;font-size:0.95rem;color:var(--text);">' + tagName + '</div>' : '') +
            '<div class="rc-tag">' + tag + '</div>' +
            '<div class="rc-label">' + (ACT_LABELS[act] || act) + '</div>' +
          '</div>' +
          '<button class="rc-del" onclick="deleteRoute(\'' + tag + '\')" title="Xóa">🗑️</button>' +
          '</div>';
      }).join('');
    }
    document.getElementById('route-footer').textContent = keys.length > 0 ? '✅ ' + keys.length + ' lộ trình đã cấu hình' : '';

    // Dashboard summary
    let sum = 'Tổng: ' + keys.length + ' route(s)';
    if (keys.length > 0) {
      sum = keys.map(t => displayTagPlain(t) + ' → ' + (ACT_ARROWS[routes[t]] || '?')).join('  |  ');
    }
    document.getElementById('route-summary').innerText = sum;

    // Scan box + history
    if (data.recent && data.recent.length > 0) {
      const latest = data.recent[data.recent.length - 1];
      const ago = Math.round((Date.now()/1000) - latest.time);
      const agoText = ago < 60 ? ago + 's trước' : Math.round(ago/60) + ' phút trước';
      const latestName = names[latest.tag];

      // Update scan box
      const scanBox = document.getElementById('rfid-scan-box');
      scanBox.classList.add('scanned');
      scanBox.innerHTML = (latestName ? '<div style="font-size:1rem;font-weight:600;color:var(--green);margin-bottom:4px;">' + latestName + '</div>' : '') +
        '<div class="scan-tag">' + latest.tag + '</div><div class="scan-ago">' + agoText + '</div>';

      // Show assign section
      lastScannedTag = latest.tag;
      const assignSec = document.getElementById('assign-section');
      assignSec.classList.add('show');
      document.getElementById('assign-tag').textContent = latest.tag;

      // Load existing name into input (only if not focused — avoid overwriting while typing)
      const nameInput = document.getElementById('tag-name-input');
      if (document.activeElement !== nameInput) {
        nameInput.value = latestName || '';
      }

      // Highlight if already has route
      const existingAct = routes[latest.tag];
      document.querySelectorAll('.dir-btn').forEach(b => b.classList.remove('selected'));
      if (existingAct) {
        const dirMap = {straight:'dir-up', left:'dir-left', right:'dir-right', uturn:'dir-down', stop:'dir-stop'};
        const btn = document.querySelector('.' + dirMap[existingAct]);
        if (btn) btn.classList.add('selected');
      }

      // Tag history log
      const logPanel = document.getElementById('tag-log-panel');
      logPanel.style.display = 'block';
      const history = data.recent.slice().reverse().slice(0, 6);
      document.getElementById('tag-log').innerHTML = history.map(t => {
        const a = Math.round((Date.now()/1000) - t.time);
        const at = a < 60 ? a + 's' : Math.round(a/60) + 'p';
        const act = routes[t.tag];
        const tName = names[t.tag];
        return '<div style="display:flex;align-items:center;gap:8px;padding:6px 0;border-bottom:1px solid var(--border);font-size:0.85rem;">' +
          '<span style="font-family:Courier New;font-weight:700;color:var(--accent);">' + (tName || t.tag) + '</span>' +
          (act ? '<span class="badge ' + act + '">' + (ACT_ARROWS[act] || '') + ' ' + (ACT_LABELS[act] || act) + '</span>' : '<span style="color:var(--text-muted);">chưa gán</span>') +
          '<span style="margin-left:auto;color:var(--text-muted);font-size:0.75rem;">' + at + ' trước</span></div>';
      }).join('');
    }
  }).catch(()=>{});
}

function updateMotorBar(id, val) {
  const bar = document.getElementById(id + '-bar');
  const barRev = document.getElementById(id + '-bar-rev');
  if(!bar || !barRev) return;
  document.getElementById(id + '-val').innerText = val;
  if (val >= 0) {
    bar.style.width = Math.min(val, 100) + '%';
    barRev.style.width = '0%';
  } else {
    bar.style.width = '0%';
    barRev.style.width = Math.min(-val, 100) + '%';
  }
}

function updateSensors(dPrefix, cPrefix, sensors) {
  let weightedSum = 0;
  let activeCount = 0;
  const weights = [-2, -1, 0, 1, 2];
  for(let i=0; i<5; i++) {
    // Sensors are binary (0 or 1), map to 0% or 100%
    const on = sensors[i] === 1;
    const h = on ? '100%' : '0%';
    const elD = document.getElementById(dPrefix + i);
    const elC = document.getElementById(cPrefix + i);
    if(elD) elD.style.height = h;
    if(elC) elC.style.height = h;
    if(on) {
      activeCount++;
      weightedSum += weights[i];
    }
  }
  let pos = 50;
  if(activeCount > 0) {
    pos = 50 + ((weightedSum / activeCount) * 25);
    pos = Math.max(5, Math.min(95, pos));
  }
  const cursor = document.getElementById('pos-cursor');
  if(cursor) cursor.style.left = pos + '%';
}

// ── Polling (lightweight, no innerHTML in status) ──
let _prevState = '';
function pollStatus() {
  fetch('/api/status').then(r => r.json()).then(data => {
    document.getElementById('conn-pulse').classList.add('connected');
    document.getElementById('conn-label').innerText = 'Đã kết nối';

    const st = data.state || 'IDLE';
    document.getElementById('chip-dash').innerText = st;
    document.getElementById('chip-ctrl').innerText = st;
    document.getElementById('s-state').innerText = st;
    document.getElementById('info-state').innerText = st;

    const mode = (data.mode || 'manual').toUpperCase();
    document.getElementById('s-mode').innerText = mode;
    document.getElementById('info-mode').innerText = mode;

    document.getElementById('s-motors').innerText = data.motors || '0 / 0';
    document.getElementById('info-motors').innerText = data.motors || '0 / 0';
    document.getElementById('s-rfid').innerText = data.rfid || '-';
    document.getElementById('info-rfid').innerText = data.rfid || '-';

    if (data.mode === 'manual') {
      document.getElementById('mode-manual').classList.add('active');
      document.getElementById('mode-auto').classList.remove('active');
    } else {
      document.getElementById('mode-auto').classList.add('active');
      document.getElementById('mode-manual').classList.remove('active');
    }

    if(data.motors) {
      const parts = data.motors.split('/');
      if(parts.length === 2) {
        updateMotorBar('ml', parseInt(parts[0]) || 0);
        updateMotorBar('mr', parseInt(parts[1]) || 0);
      }
    }

    if(data.sensors && data.sensors.length === 5) {
      updateSensors('d', 'c', data.sensors);
    }
  }).catch(() => {
    document.getElementById('conn-pulse').classList.remove('connected');
    document.getElementById('conn-label').innerText = 'Mất kết nối';
  });
}




setInterval(pollStatus, 150);
setInterval(pollRoutes, 1000);
pollStatus();
pollRoutes();
</script>
</body>
</html>"""


# ═══════════════════════════════════════════════════════════════
#  HTTP Request Handler
# ═══════════════════════════════════════════════════════════════

class _Handler(BaseHTTPRequestHandler):
    """Handles HTTP requests for AGV control panel."""

    def __init__(self, node, *args, **kwargs):
        self.node = node
        super().__init__(*args, **kwargs)

    def do_GET(self):
        if self.path == '/':
            self._send(200, 'text/html', HTML_PAGE.encode())
        elif self.path == '/api/status':
            status = {
                'state': self.node.robot_state,
                'mode': self.node.mode,
                'rfid': self.node.last_rfid,
                'motors': self.node.last_motors,
                'sensors': self.node.last_sensors,
            }
            self._send(200, 'application/json', json.dumps(status).encode())
        elif self.path == '/api/routes':
            data = {
                'routes': self.node._route_table,
                'names': self.node._tag_names,
                'recent': self.node._recent_tags[-10:],
            }
            self._send(200, 'application/json', json.dumps(data).encode())
        else:
            self.send_error(404)

    def do_POST(self):
        length = int(self.headers.get('Content-Length', 0))
        body = self.rfile.read(length).decode()

        if self.path == '/api/cmd':
            try:
                data = json.loads(body)
                self.node.handle_web_cmd(
                    data.get('action', 'stop'),
                    int(data.get('speed', self.node.speed))
                )
                self._send_json({'ok': True})
            except Exception as e:
                self._send_json({'ok': False, 'error': str(e)}, 400)

        elif self.path == '/api/mode':
            try:
                data = json.loads(body)
                self.node.set_mode(data.get('mode', 'manual'))
                self._send_json({'ok': True, 'mode': self.node.mode})
            except Exception as e:
                self._send_json({'ok': False, 'error': str(e)}, 400)

        elif self.path == '/api/routes':
            try:
                data = json.loads(body)
                tag = data.get('tag', '').strip().upper()
                action = data.get('action', 'straight')
                if tag and action in ('straight', 'left', 'right', 'stop', 'uturn'):
                    self.node._route_table[tag] = action
                    self.node._save_routes()
                    self.node._publish_route_table()
                    self._send_json({'ok': True, 'routes': self.node._route_table})
                else:
                    self._send_json({'ok': False, 'error': 'Invalid tag or action'}, 400)
            except Exception as e:
                self._send_json({'ok': False, 'error': str(e)}, 400)

        elif self.path == '/api/routes/delete':
            try:
                data = json.loads(body)
                tag = data.get('tag', '').strip().upper()
                if tag in self.node._route_table:
                    del self.node._route_table[tag]
                if tag in self.node._tag_names:
                    del self.node._tag_names[tag]
                self.node._save_routes()
                self.node._publish_route_table()
                self._send_json({'ok': True, 'routes': self.node._route_table})
            except Exception as e:
                self._send_json({'ok': False, 'error': str(e)}, 400)

        elif self.path == '/api/tag/name':
            try:
                data = json.loads(body)
                tag = data.get('tag', '').strip().upper()
                name = data.get('name', '').strip()
                if tag:
                    if name:
                        self.node._tag_names[tag] = name
                    elif tag in self.node._tag_names:
                        del self.node._tag_names[tag]
                    self.node._save_routes()
                    self._send_json({'ok': True, 'names': self.node._tag_names})
                else:
                    self._send_json({'ok': False, 'error': 'No tag'}, 400)
            except Exception as e:
                self._send_json({'ok': False, 'error': str(e)}, 400)
        else:
            self.send_error(404)

    # ── Helpers ───────────────────────────────────────────────

    def _send(self, code, content_type, data):
        self.send_response(code)
        self.send_header('Content-Type', content_type)
        self.send_header('Access-Control-Allow-Origin', '*')
        self.end_headers()
        self.wfile.write(data)

    def _send_json(self, obj, code=200):
        self._send(code, 'application/json', json.dumps(obj).encode())

    def log_message(self, format, *args):
        pass  # Suppress noisy HTTP access logs


# ═══════════════════════════════════════════════════════════════
#  ROS 2 Node
# ═══════════════════════════════════════════════════════════════

class WebBridgeNode(Node):
    """Web-based control interface for AGV Robot."""

    def __init__(self):
        super().__init__('web_bridge')

        # ── Parameters ────────────────────────────────────────
        self.declare_parameter('web_port', 8080)
        self.port = self.get_parameter('web_port').value

        # ── Shared state (read by HTTP handler) ───────────────
        self.mode = 'manual'
        self.speed = 40
        self.robot_state = 'IDLE'
        self.last_rfid = ''
        self.last_motors = '0 / 0'
        self.last_sensors = [0, 0, 0, 0, 0]

        # ── Publishers ────────────────────────────────────────
        self._pub_cmd = self.create_publisher(String, '/cmd_pwm', 10)
        self._pub_robot_cmd = self.create_publisher(String, '/robot_cmd', 10)

        # ── Route Table Management ─────────────────────────────
        self.declare_parameter('route_file', '/home/nckh/agv_routes.json')
        self._route_file = self.get_parameter('route_file').value
        self._route_table, self._tag_names = self._load_routes()
        self._recent_tags = []  # Last 10 scanned tags
        self._pub_route = self.create_publisher(String, '/route_table', 10)

        # ── Subscribers ───────────────────────────────────────
        self.create_subscription(String, '/robot_state', self._on_state, 10)
        self.create_subscription(String, '/rfid_tag', self._on_rfid, 10)

        # ── HTTP Server (background thread) ───────────────────
        handler = partial(_Handler, self)
        self._httpd = ThreadingHTTPServer(('0.0.0.0', self.port), handler)
        self._http_thread = threading.Thread(
            target=self._httpd.serve_forever, daemon=True
        )
        self._http_thread.start()

        self.get_logger().info(
            f'Web bridge ready → http://0.0.0.0:{self.port}'
        )

        # Send initial commands once (manual mode + route table)
        self._init_timer = self.create_timer(1.0, self._send_init)

    def _send_init(self):
        """Send initial 'manual' command and route table, then cancel."""
        cmd = String()
        cmd.data = 'manual'
        self._pub_robot_cmd.publish(cmd)
        self._publish_route_table()
        self._init_timer.cancel()

    # ── Route Table Persistence ───────────────────────────────

    def _load_routes(self) -> tuple:
        """Load route table + tag names from JSON file.

        File format: {"routes": {...}, "names": {...}}
        Backward compatible: if file is a flat dict, treat as routes only.
        """
        routes = {}
        names = {}
        try:
            if os.path.exists(self._route_file):
                with open(self._route_file, 'r') as f:
                    data = json.load(f)
                if isinstance(data, dict):
                    if 'routes' in data:
                        routes = data.get('routes', {})
                        names = data.get('names', {})
                    else:
                        # Old format: flat dict of {tag: action}
                        routes = data
                    self.get_logger().info(f'Loaded {len(routes)} routes from {self._route_file}')
        except (json.JSONDecodeError, OSError) as e:
            self.get_logger().warn(f'Could not load routes: {e}')
        return routes, names

    def _save_routes(self):
        """Save route table + tag names to JSON file."""
        try:
            os.makedirs(os.path.dirname(self._route_file), exist_ok=True)
            with open(self._route_file, 'w') as f:
                json.dump({'routes': self._route_table, 'names': self._tag_names}, f, indent=2)
        except OSError as e:
            self.get_logger().warn(f'Could not save routes: {e}')

    def _publish_route_table(self):
        """Publish current route table to /route_table for logic_core."""
        msg = String()
        msg.data = json.dumps(self._route_table)
        self._pub_route.publish(msg)

    # ── Web Command Handler ───────────────────────────────────

    def handle_web_cmd(self, action: str, speed: int):
        """Process command from web dashboard."""
        self.speed = speed

        # Allow stop in any mode (safety)
        if action == 'stop' or self.mode == 'manual':
            msg = String()
            left = right = 0

            if action == 'forward':
                left = right = speed
            elif action == 'backward':
                left = right = -speed
            elif action == 'left':
                left, right = -speed, speed
            elif action == 'right':
                left, right = speed, -speed
            # 'stop' → left=right=0

            msg.data = json.dumps({'left': left, 'right': right})
            self._pub_cmd.publish(msg)
            self.last_motors = f'{left} / {right}'

    def set_mode(self, mode: str):
        """Switch between 'manual' and 'auto' mode."""
        self.mode = mode
        cmd = String()

        if mode == 'auto':
            cmd.data = 'start'
            self.get_logger().info('Mode → AUTO (line following)')
        else:
            cmd.data = 'manual'
            self.get_logger().info('Mode → MANUAL (web control)')
            # Stop motors immediately when switching to manual
            stop_msg = String()
            stop_msg.data = json.dumps({'left': 0, 'right': 0})
            self._pub_cmd.publish(stop_msg)
            self.last_motors = '0 / 0'

        self._pub_robot_cmd.publish(cmd)

    # ── Subscriber Callbacks ──────────────────────────────────

    def _on_state(self, msg: String):
        """Parse robot_state JSON for dashboard display."""
        try:
            data = json.loads(msg.data)
            self.robot_state = data.get('state', 'UNKNOWN')
            self.last_sensors = data.get('sensors', self.last_sensors)
            motors = data.get('motors', {})
            if motors:
                self.last_motors = f"{motors.get('left', 0)} / {motors.get('right', 0)}"
        except (json.JSONDecodeError, AttributeError):
            self.robot_state = msg.data

    def _on_rfid(self, msg: String):
        self.last_rfid = msg.data
        self._recent_tags.append({'tag': msg.data, 'time': time.time()})
        self._recent_tags = self._recent_tags[-10:]  # Keep last 10

    # ── Cleanup ───────────────────────────────────────────────

    def destroy_node(self):
        self._httpd.shutdown()
        self.get_logger().info('Web bridge shut down')
        super().destroy_node()


# ═══════════════════════════════════════════════════════════════
#  Entry Point
# ═══════════════════════════════════════════════════════════════

def main(args=None):
    rclpy.init(args=args)
    node = WebBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
