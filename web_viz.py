"""
Web visualization server — LiDAR polar plot + live camera feed with detections.
Serves a single-page HTML/Canvas UI at http://<pi-ip>:8080
No external dependencies (stdlib http.server only).
"""
import json
import time
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

PORT = 8080
_state = None


class _Handler(BaseHTTPRequestHandler):
    def log_message(self, *args): pass  # silence access logs

    def do_GET(self):
        if self.path == '/':
            body = _HTML.encode()
            self.send_response(200)
            self.send_header('Content-Type', 'text/html; charset=utf-8')
            self.send_header('Content-Length', len(body))
            self.end_headers()
            self.wfile.write(body)
        elif self.path == '/api/state':
            self._serve_state()
        elif self.path == '/stream':
            self._serve_mjpeg()
        else:
            self.send_response(404)
            self.end_headers()

    def do_POST(self):
        if self.path == '/api/stop':
            if _state is not None:
                _state.running = False
            self.send_response(200)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Access-Control-Allow-Origin', '*')
            self.end_headers()
            self.wfile.write(b'{"ok":true}')
        else:
            self.send_response(404)
            self.end_headers()

    def _serve_state(self):
        s = _state
        if s is None:
            data = {}
        else:
            data = {
                'scan':        getattr(s, 'last_scan', []),
                'detections':  getattr(s, 'last_detections', []),
                'targetDist':  s.targetDistance,
                'frontDist':   s.frontObstacleDistance,
                'targetAngle': float(s.targetPose.angle_rad),
                'running':     bool(s.running),
                'pose': {
                    'x':     float(s.pose.x),
                    'y':     float(s.pose.y),
                    'angle': float(s.pose.angle_rad),
                },
            }
        body = json.dumps(data).encode()
        self.send_response(200)
        self.send_header('Content-Type', 'application/json')
        self.send_header('Content-Length', len(body))
        self.send_header('Access-Control-Allow-Origin', '*')
        self.end_headers()
        self.wfile.write(body)

    def _serve_mjpeg(self):
        self.send_response(200)
        self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
        self.send_header('Cache-Control', 'no-cache')
        self.send_header('Access-Control-Allow-Origin', '*')
        self.end_headers()
        try:
            while True:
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
  .panels { display: flex; gap: 12px; align-items: flex-start; }
  .panel-label { font-size: 11px; color: #060; margin-bottom: 4px; }
  canvas { display: block; border: 1px solid #1a3a1a; }
  .cam-wrap { position: relative; width: 500px; height: 500px; }
  .cam-wrap img { display: block; width: 500px; height: 500px; border: 1px solid #1a3a1a; }
  .cam-wrap canvas { position: absolute; top: 0; left: 0; pointer-events: none; border: none; }
  #info { margin-top: 10px; font-size: 12px; color: #080; line-height: 1.8; }
  .val { color: #0f0; }
  #stopBtn {
    margin-top: 10px; padding: 6px 18px;
    background: #3a0000; color: #f00; border: 1px solid #800;
    font-family: monospace; font-size: 13px; cursor: pointer; letter-spacing: 1px;
  }
  #stopBtn:hover { background: #600; }
  #stopBtn:disabled { opacity: 0.4; cursor: default; }
</style>
</head>
<body>
<h1>&#9632; ROBOT VISION</h1>
<div class="panels">
  <div>
    <div class="panel-label">LIDAR</div>
    <canvas id="lidar" width="500" height="500"></canvas>
  </div>
  <div>
    <div class="panel-label">CAMERA — 320×320 (scaled 500×500)</div>
    <div class="cam-wrap">
      <img id="videoFeed" src="/stream" alt="camera">
      <canvas id="cam" width="500" height="500"></canvas>
    </div>
  </div>
</div>
<div id="info">Connecting...</div>
<button id="stopBtn" onclick="stopRobot()">&#9632; STOP ROBOT</button>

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
  lc.fillStyle = '#080c08';
  lc.fillRect(0, 0, W, H);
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

// ── Camera overlay helpers ────────────────────────────────────────────────────
const CAM_SRC = 320, CAM_DST = 500, CAM_SCALE = CAM_DST / CAM_SRC;

function drawOverlay(detections, targetAngle) {
  cc.clearRect(0, 0, CAM_DST, CAM_DST);
  // target angle line (center of display = CAM_DST/2)
  const cx = CAM_DST/2 + Math.tan(targetAngle) * CAM_DST/2;
  cc.strokeStyle = 'rgba(255,60,0,0.6)'; cc.lineWidth = 1.5;
  cc.beginPath(); cc.moveTo(CAM_DST/2, 0); cc.lineTo(cx, CAM_DST); cc.stroke();

  detections.forEach(d => {
    const person = d.label === 'person';
    cc.strokeStyle = person ? '#00ff00' : '#ffff00';
    cc.lineWidth   = person ? 2.5 : 1.5;
    cc.strokeRect(d.x * CAM_SCALE, d.y * CAM_SCALE, d.w * CAM_SCALE, d.h * CAM_SCALE);
    cc.font = `bold ${Math.round(11 * CAM_SCALE)}px monospace`;
    cc.fillStyle = person ? '#00ff00' : '#ffff00';
    cc.fillText(`${d.label} ${(d.score*100).toFixed(0)}%`, d.x * CAM_SCALE + 3, d.y * CAM_SCALE + 14);
  });
}

// ── Stop button ───────────────────────────────────────────────────────────────
async function stopRobot() {
  const btn = document.getElementById('stopBtn');
  btn.disabled = true;
  try {
    await fetch('/api/stop', { method: 'POST' });
  } catch(e) {}
}

// ── Poll loop ─────────────────────────────────────────────────────────────────
async function update() {
  try {
    const d = await fetch('/api/state').then(r => r.json());
    drawGrid();
    if (d.scan?.length)       drawScan(d.scan);
    if (d.targetAngle != null) drawTargetRay((d.targetAngle * 180/Math.PI) % 360);
    drawOverlay(d.detections ?? [], d.targetAngle ?? 0);

    const td  = d.targetDist  != null ? d.targetDist.toFixed(0)  + ' mm' : '--';
    const fd  = d.frontDist   != null ? d.frontDist.toFixed(0)   + ' mm' : '--';
    const ta  = d.targetAngle != null ? (d.targetAngle*180/Math.PI).toFixed(1) + '°' : '--';
    const px  = d.pose ? d.pose.x.toFixed(2)+'m' : '--';
    const py  = d.pose ? d.pose.y.toFixed(2)+'m' : '--';
    const pa  = d.pose ? (d.pose.angle*180/Math.PI).toFixed(1)+'°' : '--';
    document.getElementById('info').innerHTML =
      `Target: <span class="val">${td}</span> &nbsp;|&nbsp; `+
      `Front obstacle: <span class="val">${fd}</span> &nbsp;|&nbsp; `+
      `Camera angle: <span class="val">${ta}</span><br>`+
      `Pose: x=<span class="val">${px}</span> y=<span class="val">${py}</span> heading=<span class="val">${pa}</span>`;

    if (d.running === false) {
      document.getElementById('stopBtn').disabled = true;
      document.getElementById('stopBtn').textContent = '■ STOPPED';
    }
  } catch(e) { /* connection not ready */ }
}

setInterval(update, 100);
update();
</script>
</body>
</html>"""
