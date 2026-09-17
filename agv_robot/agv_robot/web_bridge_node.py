"""Web Bridge Node — HTTP control interface for AGV Robot.

Provides a mobile-friendly web dashboard to:
  - Switch between Manual and Auto (line-following) mode
  - Control motors directly with directional buttons
  - Monitor robot state, sensor data, and RFID tags
  - Adjust speed in real-time

Runs an embedded HTTP server on port 8080 (configurable).
No external dependencies — uses Python's built-in http.server.
"""

import json
import time
import threading
from http.server import HTTPServer, BaseHTTPRequestHandler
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
<title>AGV Robot Control</title>
<style>
:root {
  --bg: #0f172a;
  --card: #1e293b;
  --accent: #38bdf8;
  --green: #22c55e;
  --red: #ef4444;
  --yellow: #eab308;
  --text: #f1f5f9;
  --muted: #94a3b8;
  --radius: 12px;
}
* { box-sizing: border-box; margin: 0; padding: 0; }
body {
  font-family: -apple-system, BlinkMacSystemFont, 'Segoe UI', sans-serif;
  background: var(--bg);
  color: var(--text);
  min-height: 100vh;
  display: flex; flex-direction: column; align-items: center;
  padding: 16px;
  -webkit-user-select: none; user-select: none;
}
h1 { font-size: 1.5rem; margin-bottom: 4px; }
.subtitle { color: var(--muted); font-size: 0.85rem; margin-bottom: 16px; }

/* ── Status Bar ─────────────────────────────── */
.status-bar {
  display: flex; gap: 10px; flex-wrap: wrap;
  justify-content: center; margin-bottom: 16px;
}
.badge {
  padding: 6px 14px; border-radius: 20px;
  font-size: 0.8rem; font-weight: 600;
  background: var(--card); border: 1px solid #334155;
}
.badge .dot {
  display: inline-block; width: 8px; height: 8px;
  border-radius: 50%; margin-right: 6px;
}
.dot-green { background: var(--green); box-shadow: 0 0 6px var(--green); }
.dot-red { background: var(--red); box-shadow: 0 0 6px var(--red); }
.dot-yellow { background: var(--yellow); box-shadow: 0 0 6px var(--yellow); }

/* ── Mode Toggle ────────────────────────────── */
.mode-toggle {
  display: flex; background: var(--card); border-radius: var(--radius);
  overflow: hidden; margin-bottom: 20px; border: 1px solid #334155;
}
.mode-btn {
  flex: 1; padding: 12px 24px; text-align: center;
  font-size: 0.95rem; font-weight: 600; cursor: pointer;
  background: transparent; color: var(--muted); border: none;
  transition: all 0.2s;
}
.mode-btn.active {
  background: var(--accent); color: var(--bg);
}

/* ── D-Pad ──────────────────────────────────── */
.dpad {
  display: grid;
  grid-template-areas:
    ".  up  ."
    "left stop right"
    ".  down  .";
  grid-template-columns: 80px 80px 80px;
  grid-template-rows: 80px 80px 80px;
  gap: 8px;
  margin-bottom: 20px;
}
.dpad-btn {
  border: none; border-radius: var(--radius);
  font-size: 1.8rem; cursor: pointer;
  display: flex; align-items: center; justify-content: center;
  transition: all 0.1s; color: white;
  background: var(--card); border: 2px solid #334155;
}
.dpad-btn:active, .dpad-btn.pressed {
  transform: scale(0.92);
  border-color: var(--accent);
  box-shadow: 0 0 15px rgba(56, 189, 248, 0.3);
}
.dpad-btn.disabled { opacity: 0.3; pointer-events: none; }
#btn-up    { grid-area: up; }
#btn-down  { grid-area: down; }
#btn-left  { grid-area: left; }
#btn-right { grid-area: right; }
#btn-stop  {
  grid-area: stop;
  background: var(--red); border-color: var(--red);
  font-size: 1.2rem; font-weight: 700;
}
#btn-stop:active { background: #dc2626; }

/* ── Speed Slider ───────────────────────────── */
.speed-section {
  width: 100%; max-width: 280px; margin-bottom: 20px;
  background: var(--card); padding: 16px; border-radius: var(--radius);
  border: 1px solid #334155;
}
.speed-label {
  display: flex; justify-content: space-between;
  margin-bottom: 8px; font-size: 0.85rem;
}
.speed-val { color: var(--accent); font-weight: 700; font-size: 1.1rem; }
input[type="range"] {
  width: 100%; -webkit-appearance: none; appearance: none;
  height: 8px; border-radius: 4px; background: #334155;
  outline: none;
}
input[type="range"]::-webkit-slider-thumb {
  -webkit-appearance: none; appearance: none;
  width: 24px; height: 24px; border-radius: 50%;
  background: var(--accent); cursor: pointer;
  box-shadow: 0 0 8px rgba(56, 189, 248, 0.5);
}

/* ── Info Panel ─────────────────────────────── */
.info-panel {
  width: 100%; max-width: 280px;
  background: var(--card); padding: 16px; border-radius: var(--radius);
  border: 1px solid #334155; font-size: 0.8rem;
}
.info-row {
  display: flex; justify-content: space-between;
  padding: 6px 0; border-bottom: 1px solid #334155;
}
.info-row:last-child { border: none; }
.info-key { color: var(--muted); }
.info-val { font-weight: 600; font-family: 'Courier New', monospace; }

/* ── Sensor Visualizer ──────────────────────── */
.sensor-bar {
  display: flex; gap: 6px; justify-content: center; margin-top: 10px;
}
.sensor-dot {
  width: 30px; height: 30px; border-radius: 6px;
  background: #334155; transition: background 0.15s;
  display: flex; align-items: center; justify-content: center;
  font-size: 0.65rem; color: var(--muted);
}
.sensor-dot.active { background: var(--green); color: var(--bg); font-weight: 700; }
</style>
</head>
<body>

<h1>🤖 AGV Robot Control</h1>
<p class="subtitle">Proto Phase — Web Dashboard</p>

<div class="status-bar">
  <div class="badge"><span class="dot dot-green" id="conn-dot"></span><span id="conn-text">Connected</span></div>
  <div class="badge"><span class="dot dot-yellow" id="state-dot"></span><span id="state-text">IDLE</span></div>
  <div class="badge" id="rfid-badge" style="display:none">🏷️ <span id="rfid-text"></span></div>
</div>

<div class="mode-toggle">
  <button class="mode-btn active" id="mode-manual" onclick="setMode('manual')">🕹️ Manual</button>
  <button class="mode-btn" id="mode-auto" onclick="setMode('auto')">🤖 Auto</button>
</div>

<div class="dpad" id="dpad">
  <button class="dpad-btn" id="btn-up" data-action="forward">▲</button>
  <button class="dpad-btn" id="btn-left" data-action="left">◄</button>
  <button class="dpad-btn" id="btn-stop" data-action="stop">STOP</button>
  <button class="dpad-btn" id="btn-right" data-action="right">►</button>
  <button class="dpad-btn" id="btn-down" data-action="backward">▼</button>
</div>

<div class="speed-section">
  <div class="speed-label">
    <span>⚡ Speed</span>
    <span class="speed-val" id="speed-display">40%</span>
  </div>
  <input type="range" id="speed-slider" min="10" max="100" value="40"
         oninput="document.getElementById('speed-display').textContent=this.value+'%'">
</div>

<div class="info-panel">
  <div class="info-row"><span class="info-key">Mode</span><span class="info-val" id="info-mode">MANUAL</span></div>
  <div class="info-row"><span class="info-key">State</span><span class="info-val" id="info-state">IDLE</span></div>
  <div class="info-row"><span class="info-key">Last RFID</span><span class="info-val" id="info-rfid">—</span></div>
  <div class="info-row"><span class="info-key">Left / Right</span><span class="info-val" id="info-motors">0 / 0</span></div>
  <div class="sensor-bar">
    <div class="sensor-dot" id="s0">L2</div>
    <div class="sensor-dot" id="s1">L1</div>
    <div class="sensor-dot" id="s2">C</div>
    <div class="sensor-dot" id="s3">R1</div>
    <div class="sensor-dot" id="s4">R2</div>
  </div>
</div>

<script>
let currentMode = 'manual';
let cmdInterval = null;
let currentAction = null;

// ── D-Pad Controls ─────────────────────────────
document.querySelectorAll('.dpad-btn').forEach(btn => {
  const action = btn.dataset.action;

  function startCmd() {
    btn.classList.add('pressed');
    if (action === 'stop') {
      sendCmd('stop');
      stopRepeating();
    } else {
      currentAction = action;
      sendCmd(action);
      stopRepeating();
      cmdInterval = setInterval(() => sendCmd(action), 50);
    }
  }
  function stopCmd() {
    btn.classList.remove('pressed');
    if (action !== 'stop') {
      stopRepeating();
      sendCmd('stop');
    }
  }

  btn.addEventListener('mousedown', startCmd);
  btn.addEventListener('mouseup', stopCmd);
  btn.addEventListener('mouseleave', stopCmd);
  btn.addEventListener('touchstart', e => { e.preventDefault(); startCmd(); });
  btn.addEventListener('touchend', e => { e.preventDefault(); stopCmd(); });
});

function stopRepeating() {
  if (cmdInterval) { clearInterval(cmdInterval); cmdInterval = null; }
}

// ── API Calls ──────────────────────────────────
function sendCmd(action) {
  const speed = parseInt(document.getElementById('speed-slider').value);
  fetch('/api/cmd', {
    method: 'POST',
    headers: {'Content-Type': 'application/json'},
    body: JSON.stringify({action: action, speed: speed})
  }).catch(() => {});
}

function setMode(mode) {
  currentMode = mode;
  document.getElementById('mode-manual').classList.toggle('active', mode === 'manual');
  document.getElementById('mode-auto').classList.toggle('active', mode === 'auto');
  document.querySelectorAll('.dpad-btn').forEach(b => {
    if (b.id !== 'btn-stop') b.classList.toggle('disabled', mode === 'auto');
  });
  document.getElementById('info-mode').textContent = mode.toUpperCase();

  fetch('/api/mode', {
    method: 'POST',
    headers: {'Content-Type': 'application/json'},
    body: JSON.stringify({mode: mode})
  }).catch(() => {});
}

// ── Status Polling ─────────────────────────────
function pollStatus() {
  fetch('/api/status')
    .then(r => r.json())
    .then(d => {
      document.getElementById('conn-dot').className = 'dot dot-green';
      document.getElementById('conn-text').textContent = 'Connected';

      const st = d.state || 'IDLE';
      document.getElementById('state-text').textContent = st;
      document.getElementById('info-state').textContent = st;
      const dotEl = document.getElementById('state-dot');
      dotEl.className = 'dot ' + (st === 'FOLLOWING_LINE' ? 'dot-green' :
                                   st === 'STOPPED' ? 'dot-red' : 'dot-yellow');

      if (d.rfid) {
        document.getElementById('rfid-badge').style.display = '';
        document.getElementById('rfid-text').textContent = d.rfid;
        document.getElementById('info-rfid').textContent = d.rfid;
      }

      if (d.motors) {
        document.getElementById('info-motors').textContent = d.motors;
      }

      if (d.sensors && d.sensors.length === 5) {
        for (let i = 0; i < 5; i++) {
          const el = document.getElementById('s' + i);
          el.classList.toggle('active', d.sensors[i] === 1);
        }
      }
    })
    .catch(() => {
      document.getElementById('conn-dot').className = 'dot dot-red';
      document.getElementById('conn-text').textContent = 'Disconnected';
    });
}
setInterval(pollStatus, 150);
pollStatus();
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

        # ── Subscribers ───────────────────────────────────────
        self.create_subscription(String, '/robot_state', self._on_state, 10)
        self.create_subscription(String, '/rfid_tag', self._on_rfid, 10)

        # ── HTTP Server (background thread) ───────────────────
        handler = partial(_Handler, self)
        self._httpd = HTTPServer(('0.0.0.0', self.port), handler)
        self._http_thread = threading.Thread(
            target=self._httpd.serve_forever, daemon=True
        )
        self._http_thread.start()

        self.get_logger().info(
            f'Web bridge ready → http://0.0.0.0:{self.port}'
        )

        # Tell logic_core to enter MANUAL mode on startup (one-shot)
        self._init_timer = self.create_timer(1.0, self._send_init_manual)

    def _send_init_manual(self):
        """Send initial 'manual' command once, then cancel the timer."""
        cmd = String()
        cmd.data = 'manual'
        self._pub_robot_cmd.publish(cmd)
        self._init_timer.cancel()

    # ── Web Command Handler ───────────────────────────────────

    def handle_web_cmd(self, action: str, speed: int):
        """Process command from web dashboard."""
        self.speed = speed

        if self.mode != 'manual':
            return  # In auto mode, only stop is allowed via logic_core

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
