"""Zero-dependency LAN Web Dashboard (:8080) for live waveforms, calibration, and safe control."""

from __future__ import annotations

import json
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any, Callable, Dict


HTML_PAGE = r"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8"/>
<meta name="viewport" content="width=device-width,initial-scale=1"/>
<title>肩关节助力外骨骼 · 实时控制面板</title>
<style>
  :root {
    --bg: #0f172a; --card: #1e293b; --border: #334155;
    --text: #e2e8f0; --muted: #94a3b8;
    --blue: #38bdf8; --green: #22c55e; --amber: #f59e0b; --red: #ef4444; --purple: #a78bfa;
  }
  * { box-sizing: border-box; }
  body { margin: 0; font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", sans-serif; background: var(--bg); color: var(--text); padding: 14px; }
  h1 { font-size: 18px; margin: 0 0 12px 0; display: flex; align-items: center; gap: 10px; flex-wrap: wrap; }
  .badge { padding: 3px 10px; border-radius: 999px; font-size: 12px; font-weight: 700; background: #334155; }
  .badge.ACTIVE, .badge.LIFT { background: #14532d; color: #86efac; }
  .badge.HOLD { background: #1e3a8a; color: #93c5fd; }
  .badge.LOWER { background: #78350f; color: #fde68a; }
  .badge.FAULT, .badge.STOPPING, .badge.DISCONNECTED { background: #7f1d1d; color: #fecaca; }
  .grid { display: grid; grid-template-columns: repeat(auto-fit, minmax(290px, 1fr)); gap: 12px; margin-bottom: 12px; }
  .card { background: var(--card); border: 1px solid var(--border); border-radius: 10px; padding: 12px; }
  .card h2 { font-size: 14px; color: var(--muted); margin: 0 0 10px 0; font-weight: 600; }
  .metrics { display: grid; grid-template-columns: repeat(2, 1fr); gap: 8px; }
  .metric { background: #0f172a; padding: 8px 10px; border-radius: 8px; }
  .metric .k { font-size: 11px; color: var(--muted); }
  .metric .v { font-size: 20px; font-weight: 700; margin-top: 2px; font-variant-numeric: tabular-nums; }
  .btn-row { display: flex; flex-wrap: wrap; gap: 8px; margin-top: 8px; }
  button { border: 1px solid var(--border); background: #334155; color: var(--text); padding: 8px 12px; border-radius: 8px; font-weight: 600; cursor: pointer; font-size: 13px; }
  button:hover { filter: brightness(1.15); }
  button.primary { background: #0284c7; border-color: #38bdf8; }
  button.success { background: #15803d; border-color: #22c55e; }
  button.warn { background: #b45309; border-color: #f59e0b; }
  button.danger { background: #dc2626; border-color: #f87171; font-size: 15px; padding: 10px 18px; }
  button.active-opt { outline: 2px solid var(--blue); background: #0c4a6e; }
  .cal-box { background: #0f172a; padding: 10px; border-radius: 8px; font-size: 13px; min-height: 44px; color: #bae6fd; margin-bottom: 8px; }
  canvas { width: 100%; height: 210px; background: #0b1220; border-radius: 8px; display: block; }
  label { font-size: 12px; color: var(--muted); display: flex; align-items: center; gap: 8px; margin-top: 8px; }
  input[type=range] { flex: 1; }
</style>
</head>
<body>
  <h1>
    肩关节助力外骨骼 · MPC+PID 分层控制面板
    <span id="b-daemon" class="badge">--</span>
    <span id="b-intent" class="badge">--</span>
    <span id="b-sim" class="badge">--</span>
  </h1>

  <div class="grid">
    <div class="card">
      <h2>安全与使能控制</h2>
      <div class="btn-row">
        <button class="danger" onclick="act('estop')">急停 E-STOP</button>
        <button class="success" onclick="act('enable')">使能控制</button>
        <button onclick="act('disable')">卸力待机</button>
        <button class="warn" onclick="act('reset_fault')">故障复位</button>
        <button onclick="act('zero_motor')">电机回零</button>
      </div>
      <div style="margin-top:10px;font-size:12px;color:var(--muted)">
        故障码: <b id="v-fault" style="color:#fca5a5">NONE</b> &nbsp;|&nbsp;
        守护频率: <b id="v-dhz">0</b> Hz &nbsp;|&nbsp;
        IMU频率: <b id="v-imuhz">0</b> Hz
      </div>
    </div>

    <div class="card">
      <h2>初次使用 · 上下限幅姿态标定</h2>
      <div id="cal-msg" class="cal-box">未开始标定</div>
      <div class="btn-row">
        <button class="primary" onclick="act('cal_start')">1. 开始下限标定 (0°)</button>
        <button class="success" onclick="act('cal_confirm_high')">2. 确认上限位</button>
        <button onclick="act('cal_cancel')">取消</button>
      </div>
      <div style="margin-top:8px;font-size:12px;color:var(--muted)">
        已标定行程: <b id="v-span">0° ~ 150°</b>
      </div>
    </div>

    <div class="card">
      <h2>运行模式与助力参数</h2>
      <div class="btn-row" id="mode-btns">
        <button id="m-bench_track" onclick="act('set_mode',{mode:'bench_track'})">台架跟随</button>
        <button id="m-bench_torque_feel" onclick="act('set_mode',{mode:'bench_torque_feel'})">台架手感</button>
        <button id="m-exo_coupled" onclick="act('set_mode',{mode:'exo_coupled'})">装机耦合</button>
      </div>
      <div class="btn-row">
        <button id="a-0" onclick="act('set_assist',{level:0.0})">0%</button>
        <button id="a-40" onclick="act('set_assist',{level:0.4})">40%</button>
        <button id="a-70" onclick="act('set_assist',{level:0.7})">70%</button>
        <button id="a-100" onclick="act('set_assist',{level:1.0})">100%</button>
      </div>
      <label>缓降速度: <b id="v-ldps">50</b> °/s
        <input type="range" id="r-ldps" min="30" max="90" step="5" value="50" onchange="act('set_lower_speed',{dps:Number(this.value)})"/>
      </label>
      <label>附加阻尼: <b id="v-ldamp">1.5</b> N·m
        <input type="range" id="r-ldamp" min="0" max="5" step="0.5" value="1.5" onchange="act('set_lower_damping',{nm:Number(this.value)})"/>
      </label>
    </div>
  </div>

  <div class="grid">
    <div class="card">
      <h2>实时状态读数</h2>
      <div class="metrics">
        <div class="metric"><div class="k">肩关节角 θ (°)</div><div class="v" id="v-theta">0.0</div></div>
        <div class="metric"><div class="k">屈曲角速度 ω (°/s)</div><div class="v" id="v-omega">0.0</div></div>
        <div class="metric"><div class="k">MPC 肩部助力矩 (N·m)</div><div class="v" id="v-taush">0.00</div></div>
        <div class="metric"><div class="k">电机输出力矩指令 (N·m)</div><div class="v" id="v-taum">0.00</div></div>
        <div class="metric"><div class="k">电机输出角 q_out (°)</div><div class="v" id="v-mq">0.0</div></div>
        <div class="metric"><div class="k">MPC 求解耗时 / 温度</div><div class="v" id="v-ms">0.0 ms</div></div>
      </div>
    </div>
    <div class="card">
      <h2>实时角度波形 (青: IMU θ | 紫: MPC θ_ref | 绿: 电机 q_out)</h2>
      <canvas id="c-angle" width="600" height="210"></canvas>
    </div>
    <div class="card">
      <h2>实时力矩波形 (橙: 肩部助力矩 | 红: 重力前馈 | 蓝: 电机力矩×5)</h2>
      <canvas id="c-torque" width="600" height="210"></canvas>
    </div>
  </div>

<script>
async function act(action, extra={}) {
  await fetch('/api/action', {
    method: 'POST',
    headers: {'Content-Type': 'application/json'},
    body: JSON.stringify({action, ...extra})
  });
}

function drawChart(canvasId, seriesList, yMin, yMax) {
  const c = document.getElementById(canvasId);
  const ctx = c.getContext('2d');
  const W = c.width, H = c.height;
  ctx.clearRect(0, 0, W, H);
  // grid
  ctx.strokeStyle = '#1e293b'; ctx.lineWidth = 1;
  ctx.font = '11px monospace'; ctx.fillStyle = '#64748b';
  for (let i = 0; i <= 4; i++) {
    const y = 12 + (H - 24) * i / 4;
    ctx.beginPath(); ctx.moveTo(36, y); ctx.lineTo(W - 8, y); ctx.stroke();
    const val = yMax - (yMax - yMin) * i / 4;
    ctx.fillText(val.toFixed(0), 4, y + 4);
  }
  for (const s of seriesList) {
    if (!s.data || s.data.length < 2) continue;
    ctx.strokeStyle = s.color; ctx.lineWidth = 2;
    ctx.beginPath();
    const n = s.data.length;
    for (let i = 0; i < n; i++) {
      const x = 36 + (W - 44) * i / Math.max(1, n - 1);
      const v = Math.max(yMin, Math.min(yMax, s.data[i]));
      const y = 12 + (H - 24) * (1 - (v - yMin) / (yMax - yMin));
      if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
    }
    ctx.stroke();
  }
}

async function poll() {
  try {
    const r = await fetch('/api/state');
    const d = await r.json();
    const s = d.latest || {};
    const bd = document.getElementById('b-daemon');
    bd.textContent = '电机: ' + (s.daemon_state || '--');
    bd.className = 'badge ' + (s.daemon_state || '');
    const bi = document.getElementById('b-intent');
    bi.textContent = '意图: ' + (s.intent_state || '--');
    bi.className = 'badge ' + (s.intent_state || '');
    document.getElementById('b-sim').textContent = (s.sim_motor ? '仿真电机' : '实机电机') + ' / ' + (s.sim_imu ? '仿真IMU' : '实机IMU');

    document.getElementById('v-fault').textContent = s.fault_code || 'NONE';
    document.getElementById('v-dhz').textContent = (s.daemon_hz || 0).toFixed(0);
    document.getElementById('v-imuhz').textContent = (s.imu_hz || 0).toFixed(1);
    document.getElementById('cal-msg').textContent = '[' + (s.cal_stage || 'IDLE') + '] ' + (s.cal_msg || '');
    document.getElementById('v-span').textContent = (s.theta_min_deg || 0).toFixed(0) + '° ~ ' + (s.theta_max_deg || 150).toFixed(1) + '°';

    document.getElementById('v-theta').textContent = (s.theta_deg || 0).toFixed(1);
    document.getElementById('v-omega').textContent = (s.omega_dps || 0).toFixed(1);
    document.getElementById('v-taush').textContent = (s.mpc_tau_shoulder_nm || 0).toFixed(2);
    document.getElementById('v-taum').textContent = (s.motor_tau_cmd_nm || 0).toFixed(2);
    document.getElementById('v-mq').textContent = ((s.motor_q_out_rad || 0) * 57.2958).toFixed(1);
    document.getElementById('v-ms').textContent = (s.mpc_solve_ms || 0).toFixed(2) + ' ms / ' + (s.motor_temp_c || 0) + '°C';
    document.getElementById('v-ldps').textContent = (s.lower_target_dps || 50).toFixed(0);
    document.getElementById('v-ldamp').textContent = (s.lower_extra_damping_nm || 0).toFixed(1);

    ['bench_track','bench_torque_feel','exo_coupled'].forEach(m => {
      document.getElementById('m-' + m).className = (s.op_mode === m) ? 'active-opt' : '';
    });
    [[0,'a-0'],[0.4,'a-40'],[0.7,'a-70'],[1.0,'a-100']].forEach(([v, id]) => {
      document.getElementById(id).className = (Math.abs((s.assist_level||0) - v) < 0.05) ? 'active-opt' : '';
    });

    const h = d.history || {};
    drawChart('c-angle', [
      {color: '#38bdf8', data: h.theta_deg},
      {color: '#a78bfa', data: h.mpc_theta_ref_deg},
      {color: '#22c55e', data: h.motor_q_deg}
    ], -10, 170);
    drawChart('c-torque', [
      {color: '#f59e0b', data: h.tau_shoulder},
      {color: '#ef4444', data: h.tau_gravity},
      {color: '#38bdf8', data: (h.tau_motor_cmd || []).map(x => x * 5)}
    ], -5, 20);
  } catch (e) {}
}
setInterval(poll, 150);
poll();
</script>
</body>
</html>
"""


class WebDashboardServer:
    def __init__(
        self,
        host: str,
        port: int,
        state_provider: Callable[[], Dict[str, Any]],
        action_handler: Callable[[Dict[str, Any]], Dict[str, Any]],
    ):
        self.host = host
        self.port = port
        self._state_provider = state_provider
        self._action_handler = action_handler
        self._server: ThreadingHTTPServer | None = None
        self._thread: threading.Thread | None = None

    def start(self) -> None:
        state_provider = self._state_provider
        action_handler = self._action_handler

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, format: str, *args: Any) -> None:
                return  # quiet console so SSH CLI stays clean

            def do_GET(self) -> None:
                if self.path == "/" or self.path.startswith("/index"):
                    body = HTML_PAGE.encode("utf-8")
                    self.send_response(200)
                    self.send_header("Content-Type", "text/html; charset=utf-8")
                    self.send_header("Content-Length", str(len(body)))
                    self.end_headers()
                    self.wfile.write(body)
                elif self.path == "/api/state":
                    body = json.dumps(state_provider(), ensure_ascii=False).encode("utf-8")
                    self.send_response(200)
                    self.send_header("Content-Type", "application/json")
                    self.send_header("Content-Length", str(len(body)))
                    self.end_headers()
                    self.wfile.write(body)
                else:
                    self.send_response(404)
                    self.end_headers()

            def do_POST(self) -> None:
                if self.path == "/api/action":
                    n = int(self.headers.get("Content-Length", "0"))
                    raw = self.rfile.read(n).decode("utf-8", "replace")
                    try:
                        req = json.loads(raw) if raw else {}
                        res = action_handler(req)
                        body = json.dumps(res, ensure_ascii=False).encode("utf-8")
                        self.send_response(200)
                    except Exception as exc:
                        body = json.dumps({"ok": False, "error": str(exc)}).encode("utf-8")
                        self.send_response(400)
                    self.send_header("Content-Type", "application/json")
                    self.send_header("Content-Length", str(len(body)))
                    self.end_headers()
                    self.wfile.write(body)
                else:
                    self.send_response(404)
                    self.end_headers()

        ThreadingHTTPServer.allow_reuse_address = True
        self._server = ThreadingHTTPServer((self.host, self.port), Handler)
        self._thread = threading.Thread(target=self._server.serve_forever, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        if self._server is not None:
            self._server.shutdown()
            self._server.server_close()
            self._server = None
