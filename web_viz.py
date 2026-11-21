"""
Web visualization + control server.
- LiDAR polar plot + MJPEG camera feed are always visible.
- Top bar: mode radio (Manual / Follow / Home / Go To) + STOP button.
- Mode sub-panel: arrows+slider (Manual), label dropdown (Follow), GO HOME (Home),
  "click on the SLAM map" (Go To). A click on the SLAM map is a goal for the
  navigation (NavigateController): the robot plans its way there and goes.
Endpoints:
  GET  /                 → HTML UI
  GET  /api/state        → telemetry + control state
  GET  /stream           → MJPEG camera
  POST /api/stop         → kill running flag
  GET  /api/slam_map.png → SLAM map; header X-Map-View: [left, top, scale] of this picture
  POST /api/mode         → {'mode': 'manual'|'follow'|'home'|'goto'}
  POST /api/goto         → {'column', 'row', 'view'}: a click on a map picture, with its X-Map-View
  POST /api/manual       → {'fwd': -1..1, 'turn': -1..1, 'speed': 0..100}
  POST /api/follow_target→ {'target': '<coco label>'}
"""
import io
import json
import math
import time
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

PORT = 8080
_state = None

# Subset of COCO labels the SSD MobileNetV2 model can detect — pick the common ones
_COCO_LABELS = [
    'person', 'bicycle', 'car', 'motorcycle', 'bus', 'truck',
    'cat', 'dog', 'horse', 'sheep', 'cow', 'bird',
    'backpack', 'umbrella', 'handbag', 'bottle', 'cup', 'chair',
    'couch', 'potted plant', 'bed', 'dining table', 'tv', 'laptop',
    'cell phone', 'book', 'teddy bear',
]


class _Handler(BaseHTTPRequestHandler):
    def log_message(self, *args): pass

    # ── routing ──
    def do_GET(self):
        if self.path == '/':
            self._send(200, 'text/html; charset=utf-8', _HTML.encode())
        elif self.path == '/api/state':
            self._serve_state()
        elif self.path == '/stream':
            self._serve_mjpeg()
        elif self.path.startswith('/api/slam_map.png'):     # ?t=… only defeats the browser cache
            self._serve_slam_map()
        else:
            self.send_response(404); self.end_headers()

    def do_POST(self):
        if self.path == '/api/stop':
            if _state is not None: _state.running = False
            self._send_json({'ok': True})
        elif self.path == '/api/mode':
            body = self._read_json()
            mode = body.get('mode')
            if _state is not None and mode in ('manual', 'follow', 'home', 'goto'):
                _set_mode(mode)
            self._send_json({'ok': True, 'mode': getattr(_state, 'mode', None)})
        elif self.path == '/api/goto':
            self._goto(self._read_json())
        elif self.path == '/api/manual':
            body = self._read_json()
            if _state is not None:
                cmd = dict(_state.manual_cmd)
                if 'fwd'   in body: cmd['fwd']   = max(-1.0, min(1.0, float(body['fwd'])))
                if 'turn'  in body: cmd['turn']  = max(-1.0, min(1.0, float(body['turn'])))
                if 'speed' in body: cmd['speed'] = max(0, min(100, int(body['speed'])))
                _state.manual_cmd = cmd
                print(f"[HTTP] /api/manual fwd={cmd['fwd']:+.0f} turn={cmd['turn']:+.0f} speed={cmd['speed']}", flush=True)
            self._send_json({'ok': True})
        elif self.path == '/api/follow_target':
            body = self._read_json()
            tgt = body.get('target')
            if _state is not None and isinstance(tgt, str) and tgt:
                _state.follow_target = tgt
            self._send_json({'ok': True, 'target': getattr(_state, 'follow_target', None)})
        else:
            self.send_response(404); self.end_headers()

    def _goto(self, body):
        """A click on the SLAM map picture: its point becomes the navigation goal."""
        slam = _state.slam if _state is not None else None
        try:
            column, row = float(body['column']), float(body['row'])
            view = tuple(float(value) for value in body['view'])
        except (KeyError, TypeError, ValueError):
            self._send(400, 'application/json', b'{"ok": false, "error": "column, row, view"}')
            return
        if slam is None or not slam.has_map or len(view) != 3:
            self._send(409, 'application/json', b'{"ok": false, "error": "no map yet"}')
            return
        x, y = slam.picture_to_world(column, row, view)
        _state.nav_goal = (x, y, None)       # the goal first: the controller reads it at once
        _set_mode('goto')
        print(f"[HTTP] /api/goto x={x:+.2f} y={y:+.2f} m", flush=True)
        self._send_json({'ok': True, 'x': x, 'y': y})

    # ── helpers ──
    def _read_json(self):
        try:
            n = int(self.headers.get('Content-Length', '0'))
            return json.loads(self.rfile.read(n) or b'{}')
        except Exception:
            return {}

    def _send(self, code, ctype, body, headers=None):
        self.send_response(code)
        self.send_header('Content-Type', ctype)
        self.send_header('Content-Length', len(body))
        for name, value in (headers or {}).items():
            self.send_header(name, value)
        self.send_header('Access-Control-Allow-Origin', '*')
        self.end_headers()
        self.wfile.write(body)

    def _send_json(self, obj):
        self._send(200, 'application/json', json.dumps(obj).encode())

    def _serve_state(self):
        s = _state
        if s is None:
            data = {}
        else:
            data = {
                'scan':         getattr(s, 'last_scan', []),
                'detections':   getattr(s, 'last_detections', []),
                'targetDist':   s.targetDistance,
                'frontDist':    s.frontObstacleDistance,
                'targetAngle':  float(s.targetPose.angle_rad),
                'running':      bool(s.running),
                'pose': {
                    'x':     float(s.pose.x),
                    'y':     float(s.pose.y),
                    'angle': float(s.pose.angle_rad),
                },
                'slam_pose': None if s.slam_pose is None else {
                    'x':     float(s.slam_pose.x),
                    'y':     float(s.slam_pose.y),
                    'angle': float(s.slam_pose.angle_rad),
                },
                'slam_update_ms': s.slam_update_secs * 1000,
                # collision guard: free room in the robot's corridor (None = nothing seen)
                'front_clearance': None if math.isinf(s.front_clearance_m) else s.front_clearance_m,
                'rear_clearance':  None if math.isinf(s.rear_clearance_m) else s.rear_clearance_m,
                'blocked':         s.blocked,
                'mode':         s.mode,
                'manual_cmd':   s.manual_cmd,
                'follow_target': s.follow_target,
                'labels':       _COCO_LABELS,
                'nav_status':   s.nav_status,
                'nav_goal':     None if s.nav_goal is None else list(s.nav_goal[:2]),
                'nav_path':     s.nav_path,
                'nav_plan_ms':  s.nav_plan_secs * 1000,
            }
        self._send_json(data)

    def _serve_slam_map(self):
        """The SLAM map with the robot, its trail, the planned path and the
        goal (LidarSlam.map_view_image), as PNG. The X-Map-View header tells
        where the picture was cut from the map: the page sends it back with
        a click (/api/goto)."""
        slam = _state.slam if _state is not None else None
        if slam is None or not slam.trail:
            self.send_response(404); self.end_headers()
            return
        image, view = slam.map_view_image(path=_state.nav_path, goal=_nav_goal_point(_state))
        picture = io.BytesIO()
        image.save(picture, format='PNG')
        self._send(200, 'image/png', picture.getvalue(), {'X-Map-View': json.dumps(view)})

    def _serve_mjpeg(self):
        self.send_response(200)
        self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
        self.send_header('Cache-Control', 'no-cache')
        self.send_header('Access-Control-Allow-Origin', '*')
        self.end_headers()
        try:
            while True:
                if _state:
                    _state.last_frame_request = time.monotonic()   # tells Camera to keep encoding
                frame = getattr(_state, 'last_frame', None) if _state else None
                if frame:
                    header = (
                        b'--frame\r\n'
                        b'Content-Type: image/jpeg\r\n'
                        b'Content-Length: ' + str(len(frame)).encode() + b'\r\n\r\n'
                    )
                    self.wfile.write(header + frame + b'\r\n')
                    self.wfile.flush()
                time.sleep(0.05)
        except (BrokenPipeError, ConnectionResetError):
            pass


def _set_mode(mode):
    _state.mode = mode
    # release manual command when leaving manual mode
    if mode != 'manual':
        _state.manual_cmd = {'fwd': 0.0, 'turn': 0.0,
                             'speed': _state.manual_cmd.get('speed', 30)}


def _nav_goal_point(state):
    """(x, y) of the navigation goal, None without one."""
    goal = state.nav_goal
    return None if goal is None else (goal[0], goal[1])


def start(state, port=PORT):
    global _state
    _state = state
    server = ThreadingHTTPServer(('0.0.0.0', port), _Handler)
    t = threading.Thread(target=server.serve_forever, daemon=True)
    t.start()
    print(f"Web viz running at http://0.0.0.0:{port}")
    return server


# ── Embedded HTML ──────────────────────────────────────────────────────────────
_HTML = """<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<title>Robot Vision</title>
<style>
  * { box-sizing: border-box; margin: 0; padding: 0; }
  body { background: #080c08; color: #0f0; font-family: monospace; padding: 12px; }
  h1 { font-size: 13px; color: #0a0; margin-bottom: 8px; letter-spacing: 2px; }
  .topbar { display: flex; gap: 18px; align-items: center; margin-bottom: 10px;
            padding: 8px 10px; border: 1px solid #1a3a1a; background: #0c140c; }
  .topbar label { font-size: 12px; cursor: pointer; }
  .topbar input[type=radio] { accent-color: #0f0; margin-right: 4px; }
  .mode-panel { margin-bottom: 12px; padding: 10px; border: 1px solid #1a3a1a;
                background: #0c140c; min-height: 80px; }
  .mode-panel h3 { font-size: 11px; color: #060; margin-bottom: 8px; letter-spacing: 1px; }
  .panels { display: flex; gap: 12px; align-items: flex-start; flex-wrap: wrap; }
  .panel-label { font-size: 11px; color: #060; margin-bottom: 4px; }
  canvas { display: block; border: 1px solid #1a3a1a; }
  .cam-wrap { position: relative; width: 500px; height: 500px; }
  .cam-wrap img { display: block; width: 500px; height: 500px; border: 1px solid #1a3a1a; }
  .cam-wrap canvas { position: absolute; top: 0; left: 0; pointer-events: none; border: none; }
  #info { margin-top: 10px; font-size: 12px; color: #080; line-height: 1.8; }
  .val { color: #0f0; }
  button.action {
    padding: 6px 16px; background: #0a1a0a; color: #0f0;
    border: 1px solid #1a4a1a; font-family: monospace; font-size: 12px; cursor: pointer;
    letter-spacing: 1px;
  }
  button.action:hover { background: #143; }
  #stopBtn {
    margin-left: auto;
    padding: 6px 18px; background: #3a0000; color: #f00; border: 1px solid #800;
    font-family: monospace; font-size: 13px; cursor: pointer; letter-spacing: 1px;
  }
  #stopBtn:hover { background: #600; }
  #stopBtn:disabled { opacity: 0.4; cursor: default; }
  /* Manual arrows */
  .arrows { display: grid; grid-template-columns: 60px 60px 60px; gap: 4px; }
  .arrow {
    width: 60px; height: 60px; border: 1px solid #1a4a1a; background: #0a1a0a;
    color: #0f0; font-size: 22px; cursor: pointer; user-select: none;
    display: flex; align-items: center; justify-content: center;
  }
  .arrow.active { background: #1a5a1a; box-shadow: 0 0 8px #0f0; }
  .arrow.placeholder { border: none; background: transparent; cursor: default; }
  .manual-row { display: flex; gap: 24px; align-items: center; }
  .speed-block { display: flex; flex-direction: column; gap: 6px; }
  .speed-block input[type=range] { width: 200px; accent-color: #0f0; }
  .speed-label { font-size: 12px; }
  select {
    background: #0a1a0a; color: #0f0; border: 1px solid #1a4a1a;
    padding: 6px 10px; font-family: monospace; font-size: 12px;
  }
</style>
</head>
<body>
<h1>&#9632; ROBOT VISION</h1>

<div class="topbar">
  <span style="color:#060;font-size:11px;letter-spacing:1px;">MODE:</span>
  <label><input type="radio" name="mode" value="manual" checked>Manual</label>
  <label><input type="radio" name="mode" value="follow">Follow Object</label>
  <label><input type="radio" name="mode" value="home">Go Home</label>
  <label><input type="radio" name="mode" value="goto">Go To</label>
  <button id="stopBtn" onclick="stopRobot()">&#9632; STOP ROBOT</button>
</div>

<div class="mode-panel">
  <!-- Manual -->
  <div id="panel-manual" style="display:none">
    <h3>MANUAL CONTROL — arrow keys or click</h3>
    <div class="manual-row">
      <div class="arrows">
        <div class="arrow placeholder"></div>
        <div class="arrow" data-dir="up">&#9650;</div>
        <div class="arrow placeholder"></div>
        <div class="arrow" data-dir="left">&#9664;</div>
        <div class="arrow placeholder"></div>
        <div class="arrow" data-dir="right">&#9654;</div>
        <div class="arrow placeholder"></div>
        <div class="arrow" data-dir="down">&#9660;</div>
        <div class="arrow placeholder"></div>
      </div>
      <div class="speed-block">
        <div class="speed-label">Speed: <span id="speedVal" class="val">30</span></div>
        <input type="range" id="speed" min="0" max="100" step="5" value="30">
      </div>
    </div>
  </div>
  <!-- Follow -->
  <div id="panel-follow" style="display:none">
    <h3>FOLLOW OBJECT</h3>
    <label>Target: <select id="targetSel"></select></label>
  </div>
  <!-- Home -->
  <div id="panel-home" style="display:none">
    <h3>GO HOME</h3>
    <div>Returning to (0,0) &mdash; <span id="homeStatus" class="val">--</span></div>
  </div>
  <!-- Go To -->
  <div id="panel-goto" style="display:none">
    <h3>GO TO &mdash; click a point on the SLAM map</h3>
    <div>Status: <span id="gotoStatus" class="val">--</span></div>
  </div>
</div>

<div class="panels">
  <div>
    <div class="panel-label">LIDAR</div>
    <canvas id="lidar" width="500" height="500"></canvas>
  </div>
  <div>
    <div class="panel-label">MAP &mdash; odometry (top-down, home = center)</div>
    <canvas id="map" width="360" height="360"></canvas>
  </div>
  <div>
    <div class="panel-label">SLAM MAP &mdash; click: go there &mdash; trail red, robot green, path blue, goal yellow</div>
    <img id="slamMap" alt="no SLAM map yet" style="display:block;max-width:500px;max-height:500px;border:1px solid #1a3a1a;cursor:crosshair">
  </div>
  <div>
    <div class="panel-label">CAMERA &mdash; 320&times;320 (scaled 500&times;500)</div>
    <div class="cam-wrap">
      <img id="videoFeed" src="/stream" alt="camera">
      <canvas id="cam" width="500" height="500"></canvas>
    </div>
  </div>
</div>
<div id="info">Connecting...</div>

<script>
const MAX_DIST = 8000;
const lc = document.getElementById('lidar').getContext('2d');
const cc = document.getElementById('cam').getContext('2d');
const W = 500, H = 500, CX = 250, CY = 250;

// ── LiDAR helpers ─────────────────────────────────────────────────────────────
function dts(d) { return (d / MAX_DIST) * (W/2 - 22); }
function ptColor(d) {
  const t = Math.min(d / MAX_DIST, 1);
  return `rgb(${Math.round(80*(1-t)+20*t)},${Math.round(255*(1-t)+140*t)},${Math.round(120*(1-t)+60*t)})`;
}
function drawGrid() {
  lc.fillStyle = '#080c08'; lc.fillRect(0, 0, W, H);
  [0.25, 0.5, 0.75, 1.0].forEach(f => {
    const r = (W/2 - 22) * f;
    lc.beginPath(); lc.arc(CX, CY, r, 0, 2*Math.PI);
    lc.strokeStyle = '#004a1a'; lc.lineWidth = 1; lc.stroke();
    lc.fillStyle = '#00c040'; lc.font = '10px monospace';
    lc.fillText(`${Math.round(MAX_DIST*f)}mm`, CX + 5, CY - r + 11);
  });
  lc.strokeStyle = '#006a20'; lc.lineWidth = 1;
  lc.beginPath(); lc.moveTo(CX, 8);    lc.lineTo(CX, H-8);   lc.stroke();
  lc.beginPath(); lc.moveTo(8,  CY);   lc.lineTo(W-8, CY);   lc.stroke();
  lc.fillStyle = '#00ff60'; lc.font = 'bold 12px monospace';
  [[0,'0°'],[90,'90°'],[180,'180°'],[270,'270°']].forEach(([a, t]) => {
    const rad = (a - 90) * Math.PI / 180;
    lc.fillText(t, CX + Math.cos(rad)*(W/2-13) - 8, CY + Math.sin(rad)*(H/2-13) + 4);
  });
}
function drawScan(scan) {
  scan.forEach(([q, a, d]) => {
    if (d <= 0 || d > MAX_DIST || q < 3) return;
    const r = dts(d), rad = (a - 90) * Math.PI / 180;
    lc.fillStyle = ptColor(d);
    lc.beginPath(); lc.arc(CX + Math.cos(rad)*r, CY + Math.sin(rad)*r, 2.5, 0, 2*Math.PI); lc.fill();
  });
}
function drawTargetRay(angleDeg) {
  const rad = (angleDeg - 90) * Math.PI / 180;
  lc.strokeStyle = 'rgba(255,60,0,0.5)'; lc.lineWidth = 1.5;
  lc.beginPath(); lc.moveTo(CX, CY);
  lc.lineTo(CX + Math.cos(rad)*(W/2-22), CY + Math.sin(rad)*(H/2-22));
  lc.stroke();
}

// ── Camera overlay ───────────────────────────────────────────────────────────
const CAM_SRC = 320, CAM_DST = 500, CAM_SCALE = CAM_DST / CAM_SRC;
let followTarget = 'person';
function drawOverlay(detections, targetAngle) {
  cc.clearRect(0, 0, CAM_DST, CAM_DST);
  const cx = CAM_DST/2 + Math.tan(targetAngle) * CAM_DST/2;
  cc.strokeStyle = 'rgba(255,60,0,0.6)'; cc.lineWidth = 1.5;
  cc.beginPath(); cc.moveTo(CAM_DST/2, 0); cc.lineTo(cx, CAM_DST); cc.stroke();
  detections.forEach(d => {
    // the one the robot follows (Camera._choose_target); others yellow, even of the same kind
    const isTarget = d.followed === true;
    cc.strokeStyle = isTarget ? '#00ff00' : '#ffff00';
    cc.lineWidth   = isTarget ? 2.5 : 1.5;
    cc.strokeRect(d.x * CAM_SCALE, d.y * CAM_SCALE, d.w * CAM_SCALE, d.h * CAM_SCALE);
    cc.font = `bold ${Math.round(11 * CAM_SCALE)}px monospace`;
    cc.fillStyle = isTarget ? '#00ff00' : '#ffff00';
    cc.fillText(`${d.label} ${(d.score*100).toFixed(0)}%`, d.x * CAM_SCALE + 3, d.y * CAM_SCALE + 14);
  });
}

// ── Map (odometry) ────────────────────────────────────────────────────────────
const mc = document.getElementById('map').getContext('2d');
const MW = 360, MH = 360, MCX = MW/2, MCY = MH/2;
const MAP_MARGIN = 24;
let mapTrail = [];         // [{x, y}] in meters
const MAP_TRAIL_MAX = 400;
let mapScale = 1.0;        // meters shown from center → edge

function mapUpdateScale(x, y) {
  const r = Math.hypot(x, y);
  const target = Math.max(1.0, r * 1.25);   // keep robot inside ~80% of radius
  // smooth zoom out only (never zoom in — avoids jitter)
  if (target > mapScale) mapScale = mapScale + (target - mapScale) * 0.1;
}
function m2px(m) { return (m / mapScale) * (Math.min(MW, MH)/2 - MAP_MARGIN); }

function drawMap(pose) {
  mc.fillStyle = '#080c08'; mc.fillRect(0, 0, MW, MH);

  // world → canvas: +x world = up, +y world = left
  const px = (wx, wy) => [MCX - m2px(wy), MCY - m2px(wx)];

  // grid rings + labels (steps of ~1/4 of scale)
  const step = mapScale / 4;
  for (let i = 1; i <= 4; i++) {
    const r = m2px(step * i);
    mc.beginPath(); mc.arc(MCX, MCY, r, 0, 2*Math.PI);
    mc.strokeStyle = '#004a1a'; mc.lineWidth = 1; mc.stroke();
    mc.fillStyle = '#00c040'; mc.font = '10px monospace';
    mc.fillText((step*i).toFixed(1)+'m', MCX + 4, MCY - r + 11);
  }
  // axes
  mc.strokeStyle = '#006a20';
  mc.beginPath(); mc.moveTo(MCX, 6); mc.lineTo(MCX, MH-6); mc.stroke();
  mc.beginPath(); mc.moveTo(6, MCY); mc.lineTo(MW-6, MCY); mc.stroke();
  mc.fillStyle = '#00ff60'; mc.font = 'bold 11px monospace';
  mc.fillText('+x', MCX + 4, 14);
  mc.fillText('+y', 4, MCY - 4);

  // home marker (origin)
  mc.strokeStyle = '#0f0'; mc.lineWidth = 2;
  mc.beginPath();
  mc.moveTo(MCX - 6, MCY); mc.lineTo(MCX + 6, MCY);
  mc.moveTo(MCX, MCY - 6); mc.lineTo(MCX, MCY + 6);
  mc.stroke();
  mc.fillStyle = '#0a0'; mc.font = '10px monospace';
  mc.fillText('HOME', MCX + 8, MCY + 12);

  if (!pose) return;

  // trail
  if (mapTrail.length > 1) {
    mc.strokeStyle = 'rgba(0,255,80,0.35)'; mc.lineWidth = 1.5;
    mc.beginPath();
    const [x0, y0] = px(mapTrail[0].x, mapTrail[0].y);
    mc.moveTo(x0, y0);
    for (let i = 1; i < mapTrail.length; i++) {
      const [xi, yi] = px(mapTrail[i].x, mapTrail[i].y);
      mc.lineTo(xi, yi);
    }
    mc.stroke();
  }

  // robot arrow
  const [rx, ry] = px(pose.x, pose.y);
  const heading = pose.angle;   // world angle: 0 = +x
  // Screen: +x world = up, so screen dir for angle=0 is up (-y screen).
  // Screen angle = -heading + 90°  (because world CCW → screen CCW too, but axes swap)
  // Simpler: direction vector = (cos h, sin h) in world; on screen dx = -sin h, dy = -cos h
  const dx = -Math.sin(heading), dy = -Math.cos(heading);
  const len = 14;
  mc.save();
  mc.translate(rx, ry);
  mc.fillStyle = '#0f0'; mc.strokeStyle = '#0f0'; mc.lineWidth = 1.5;
  // triangle pointing along (dx,dy)
  const tipx = dx * len, tipy = dy * len;
  const leftx  = -dy * (len*0.55) - dx * (len*0.4);
  const lefty  =  dx * (len*0.55) - dy * (len*0.4);
  const rightx =  dy * (len*0.55) - dx * (len*0.4);
  const righty = -dx * (len*0.55) - dy * (len*0.4);
  mc.beginPath();
  mc.moveTo(tipx, tipy); mc.lineTo(leftx, lefty); mc.lineTo(rightx, righty); mc.closePath();
  mc.fill();
  mc.restore();
}

function pushTrail(x, y) {
  const last = mapTrail[mapTrail.length - 1];
  if (last && Math.hypot(last.x - x, last.y - y) < 0.02) return;   // 2 cm resample
  mapTrail.push({x, y});
  if (mapTrail.length > MAP_TRAIL_MAX) mapTrail.shift();
}

// ── Stop ──────────────────────────────────────────────────────────────────────
async function stopRobot() {
  const btn = document.getElementById('stopBtn'); btn.disabled = true;
  try { await fetch('/api/stop', { method: 'POST' }); } catch(e) {}
}

// ── Mode switching ────────────────────────────────────────────────────────────
let currentMode = 'manual';
function showPanel(mode) {
  ['manual','follow','home','goto'].forEach(m => {
    document.getElementById('panel-'+m).style.display = (m === mode) ? '' : 'none';
  });
}
async function setMode(mode) {
  currentMode = mode;
  showPanel(mode);
  // reset key state if leaving manual
  if (mode !== 'manual') { keys = {up:false,down:false,left:false,right:false}; updateArrowsUI(); sendManual(); }
  try {
    await fetch('/api/mode', {method:'POST', headers:{'Content-Type':'application/json'},
                              body: JSON.stringify({mode})});
  } catch(e) {}
}
document.querySelectorAll('input[name=mode]').forEach(el => {
  el.addEventListener('change', e => setMode(e.target.value));
});

// ── Manual control ────────────────────────────────────────────────────────────
let keys = {up:false, down:false, left:false, right:false};
let speed = 30;
let lastSent = '';
function computeCmd() {
  const fwd  = (keys.up   ? 1 : 0) - (keys.down  ? 1 : 0);
  const turn = (keys.right? 1 : 0) - (keys.left  ? 1 : 0);
  return { fwd, turn, speed };
}
function updateArrowsUI() {
  document.querySelectorAll('.arrow[data-dir]').forEach(el => {
    el.classList.toggle('active', !!keys[el.dataset.dir]);
  });
}
// Serialize manual POSTs — parallel fetches can arrive out of order,
// leaving stale turn=1 after the user's turn=0 release.
let sendPending = null;
let sendInFlight = false;
async function sendManual() {
  const cmd = computeCmd();
  const sig = JSON.stringify(cmd);
  if (sig === lastSent && !sendInFlight) return;
  sendPending = sig;
  if (sendInFlight) return;
  sendInFlight = true;
  while (sendPending !== null) {
    const body = sendPending; sendPending = null;
    lastSent = body;
    try {
      await fetch('/api/manual', {method:'POST', headers:{'Content-Type':'application/json'},
                                  body});
    } catch(e) {}
  }
  sendInFlight = false;
}
function setKey(dir, on) {
  if (currentMode !== 'manual') return;
  if (keys[dir] === on) return;
  keys[dir] = on;
  updateArrowsUI();
  sendManual();
}
const KEY_MAP = {ArrowUp:'up', ArrowDown:'down', ArrowLeft:'left', ArrowRight:'right',
                 w:'up', s:'down', a:'left', d:'right'};
window.addEventListener('keydown', e => {
  const dir = KEY_MAP[e.key]; if (!dir) return;
  e.preventDefault();
  if (e.repeat) return;
  setKey(dir, true);
}, { passive: false });
window.addEventListener('keyup', e => {
  const dir = KEY_MAP[e.key]; if (!dir) return;
  e.preventDefault(); setKey(dir, false);
}, { passive: false });
window.addEventListener('blur', () => {
  keys = {up:false,down:false,left:false,right:false}; updateArrowsUI(); sendManual();
});
// Pointer events on arrow buttons (mouse + touch)
document.querySelectorAll('.arrow[data-dir]').forEach(el => {
  const dir = el.dataset.dir;
  el.addEventListener('pointerdown', e => { e.preventDefault(); el.setPointerCapture(e.pointerId); setKey(dir, true); });
  el.addEventListener('pointerup',   e => { e.preventDefault(); setKey(dir, false); });
  el.addEventListener('pointercancel', () => setKey(dir, false));
  el.addEventListener('pointerleave',  e => { if (e.buttons === 0) setKey(dir, false); });
});
// Speed slider
const speedEl = document.getElementById('speed');
speedEl.addEventListener('input', e => {
  speed = parseInt(e.target.value, 10);
  document.getElementById('speedVal').textContent = speed;
  sendManual();
});

// ── Follow target dropdown ────────────────────────────────────────────────────
let labelsInit = false;
const sel = document.getElementById('targetSel');
sel.addEventListener('change', async e => {
  followTarget = e.target.value;
  try {
    await fetch('/api/follow_target', {method:'POST',
        headers:{'Content-Type':'application/json'},
        body: JSON.stringify({target: followTarget})});
  } catch(e) {}
});
function initLabels(labels, current) {
  if (labelsInit || !labels?.length) return;
  labelsInit = true;
  labels.forEach(l => {
    const o = document.createElement('option');
    o.value = l; o.textContent = l;
    if (l === current) o.selected = true;
    sel.appendChild(o);
  });
}

// ── Poll loop ────────────────────────────────────────────────────────────────
let serverModeSynced = false;
async function update() {
  try {
    const d = await fetch('/api/state').then(r => r.json());
    drawGrid();
    if (d.scan?.length)        drawScan(d.scan);
    if (d.targetAngle != null) drawTargetRay((d.targetAngle * 180/Math.PI) % 360);
    drawOverlay(d.detections ?? [], d.targetAngle ?? 0);
    if (d.pose) {
      pushTrail(d.pose.x, d.pose.y);
      mapUpdateScale(d.pose.x, d.pose.y);
    }
    drawMap(d.pose);

    if (d.follow_target) followTarget = d.follow_target;
    initLabels(d.labels, d.follow_target);

    // Sync mode from server on first load, and if server auto-switches (e.g. home → manual)
    if (d.mode && d.mode !== currentMode) {
      const radio = document.querySelector(`input[name=mode][value=${d.mode}]`);
      if (radio) { radio.checked = true; currentMode = d.mode; showPanel(d.mode); }
    }

    const td  = d.targetDist  != null ? d.targetDist.toFixed(0)  + ' mm' : '--';
    const fd  = d.frontDist   != null ? d.frontDist.toFixed(0)   + ' mm' : '--';
    const ta  = d.targetAngle != null ? (d.targetAngle*180/Math.PI).toFixed(1) + '°' : '--';
    const px  = d.pose ? d.pose.x.toFixed(2)+'m' : '--';
    const py  = d.pose ? d.pose.y.toFixed(2)+'m' : '--';
    const pa  = d.pose ? (d.pose.angle*180/Math.PI).toFixed(1)+'°' : '--';
    const sp  = d.slam_pose;
    const slamText = sp
      ? `x=<span class="val">${sp.x.toFixed(2)}m</span> y=<span class="val">${sp.y.toFixed(2)}m</span> `+
        `heading=<span class="val">${(sp.angle*180/Math.PI).toFixed(1)}°</span> `+
        `(update <span class="val">${d.slam_update_ms.toFixed(0)} ms</span>)`
      : '--';
    const cm = v => v != null ? (v * 100).toFixed(0) + ' cm' : 'free';
    const blockedText = d.blocked
      ? ` &nbsp;<span style="color:#f33;font-weight:bold">&#9888; BLOCKED ${d.blocked.toUpperCase()}</span>`
      : '';
    document.getElementById('info').innerHTML =
      `Mode: <span class="val">${d.mode ?? '--'}</span> &nbsp;|&nbsp; `+
      `Target: <span class="val">${td}</span> &nbsp;|&nbsp; `+
      `Front: <span class="val">${fd}</span> &nbsp;|&nbsp; `+
      `Cam angle: <span class="val">${ta}</span><br>`+
      `Pose: x=<span class="val">${px}</span> y=<span class="val">${py}</span> `+
      `heading=<span class="val">${pa}</span><br>`+
      `SLAM: ${slamText}<br>`+
      `Room: front <span class="val">${cm(d.front_clearance)}</span> `+
      `rear <span class="val">${cm(d.rear_clearance)}</span>${blockedText}`;

    const navText = (d.nav_status ?? '--') +
      (d.nav_path ? ` (${d.nav_path.length} waypoints, planned in ${d.nav_plan_ms.toFixed(0)} ms)` : '');
    document.getElementById('homeStatus').textContent = navText;
    document.getElementById('gotoStatus').textContent = navText;

    if (d.running === false) {
      const b = document.getElementById('stopBtn'); b.disabled = true; b.textContent = '■ STOPPED';
    }
  } catch(e) {}
}
showPanel('manual');
setInterval(update, 100);
update();
// SLAM map: a new picture every second (?t= defeats the browser cache).
// Each picture comes with its view (X-Map-View: where it was cut from the
// map), kept with the picture on display: a click is turned into x, y with
// the view of the picture clicked on, not of the next one.
const slamMap = document.getElementById('slamMap');
let slamMapView = null;
async function refreshSlamMap() {
  try {
    const response = await fetch('/api/slam_map.png?t=' + Date.now());
    if (!response.ok) return;
    const view = JSON.parse(response.headers.get('X-Map-View'));
    const url = URL.createObjectURL(await response.blob());
    slamMap.onload = () => {
      const previous = slamMap.dataset.url;
      if (previous) URL.revokeObjectURL(previous);
      slamMap.dataset.url = url;
      slamMapView = view;
    };
    slamMap.src = url;
  } catch(e) {}
}
setInterval(refreshSlamMap, 1000);
refreshSlamMap();
slamMap.addEventListener('click', async e => {
  if (!slamMapView) return;
  const box = slamMap.getBoundingClientRect();
  const column = (e.clientX - box.left) * slamMap.naturalWidth / box.width;
  const row = (e.clientY - box.top) * slamMap.naturalHeight / box.height;
  try {
    const response = await fetch('/api/goto', {method:'POST', headers:{'Content-Type':'application/json'},
                                               body: JSON.stringify({column, row, view: slamMapView})});
    if (response.ok) {
      currentMode = 'goto';
      document.querySelector('input[name=mode][value=goto]').checked = true;
      showPanel('goto');
      keys = {up:false,down:false,left:false,right:false}; updateArrowsUI();
    }
  } catch(e) {}
});
</script>
</body>
</html>"""
