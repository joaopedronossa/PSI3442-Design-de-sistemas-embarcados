"""Visualizador 3D interativo dos voos simulados (Projeto 1 e Projeto 2).

Execução (na raiz do repositório):
  python -m src.simulator.viewer_3d --port 8090

Características:
- 100% offline (Canvas 3D nativo sem CDNs externos) e sem novas dependências Python.
- Carrega automaticamente todos os cenários em `logs/simulation/projeto1/` e
  `logs/simulation/projeto2/` (e também `logs/real_flight/` quando houver voos reais).
- Renderiza o DJI Mini 4 Pro com hélices animadas, envelope externo (298 x 373 x 101 mm),
  trajetória estimada vs. verdade de referência, quadrado de 1,50 m (P1), obstáculos e
  balões 3D com oscilação e mudança visual após neutralização (P2 / R04).
- Câmera orbitável com mouse + presets (3D, Topo XY, Zoom Lateral 5 cm) + controles de
  velocidade (1x a 50x) e HUD de telemetria/eventos ao vivo.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any
from urllib.parse import parse_qs, urlparse

REPO_ROOT = Path(__file__).resolve().parents[2]
SIM_LOGS_DIR = REPO_ROOT / "logs" / "simulation"
REAL_LOGS_DIR = REPO_ROOT / "logs" / "real_flight"
SCENARIOS_DIR = REPO_ROOT / "config" / "cenarios_simulacao"
P1_CONFIG_PATH = REPO_ROOT / "config" / "projeto1_quadrado" / "mission_config.json"


def list_available_runs() -> list[dict[str, str]]:
    """Lista todas as execuções com summary.json + telemetry.csv disponíveis."""
    runs: list[dict[str, str]] = []
    for env_label, base in (("simulation", SIM_LOGS_DIR), ("real_flight", REAL_LOGS_DIR)):
        if not base.exists():
            continue
        for summary_path in sorted(base.rglob("summary.json")):
            run_dir = summary_path.parent
            if not (run_dir / "telemetry.csv").exists():
                continue
            try:
                summary = json.loads(summary_path.read_text(encoding="utf-8"))
            except Exception:
                continue
            rel_id = run_dir.relative_to(REPO_ROOT / "logs").as_posix()
            runs.append(
                {
                    "id": rel_id,
                    "project": str(summary.get("project", "unknown")),
                    "environment": str(summary.get("environment", env_label)),
                    "scenario": str(summary.get("scenario", run_dir.name)),
                    "final_state": str(summary.get("final_state", "?")),
                    "success": str(summary.get("success", False)),
                }
            )
    return runs


def load_run_payload(run_id: str) -> dict[str, Any]:
    """Carrega telemetria, verdade de referência, eventos e geometria 3D de um cenário."""
    run_dir = (REPO_ROOT / "logs" / run_id).resolve()
    logs_root = (REPO_ROOT / "logs").resolve()
    if logs_root not in run_dir.parents or not run_dir.exists():
        raise FileNotFoundError(f"Execução não encontrada: {run_id}")

    summary = json.loads((run_dir / "summary.json").read_text(encoding="utf-8"))
    project = str(summary.get("project", ""))
    scenario_name = str(summary.get("scenario", run_dir.name))

    # Subamostra suavemente para ~1200 frames máx. (animação 60 fps leve no navegador)
    with (run_dir / "telemetry.csv").open(encoding="utf-8") as fh:
        telem_all = list(csv.DictReader(fh))
    gt_all: list[dict[str, str]] = []
    gt_file = run_dir / "ground_truth_eval.csv"
    if gt_file.exists():
        with gt_file.open(encoding="utf-8") as fh:
            gt_all = list(csv.DictReader(fh))

    stride = max(1, len(telem_all) // 1200)
    frames: list[dict[str, Any]] = []
    for idx in range(0, len(telem_all), stride):
        r = telem_all[idx]
        g = gt_all[idx] if idx < len(gt_all) else None
        is_p2 = "est_distance_m" in r
        frame: dict[str, Any] = {
            "t": float(r["timestamp_s"]),
            "state": r["state"],
            "x": float(r["x_m"]),
            "y": float(r["y_m"]),
            "z": float(r["z_m"]),
            "yaw": float(r["yaw_deg"]),
            "bat": float(r["battery_pct"]),
            "link": int(r["link_ok"]),
            "fly": int(r["is_flying"]),
            "hold": float(r.get("hold_elapsed_s") or r.get("hover_elapsed_s") or 0.0),
            "resets": int(r.get("hold_resets") or r.get("hover_resets") or 0),
        }
        if is_p2:
            frame["target"] = r.get("active_target_id", "")
            frame["color"] = r.get("active_target_color", "")
            frame["est_d"] = float(r["est_distance_m"]) if r.get("est_distance_m") else None
            frame["est_unc"] = float(r["est_uncertainty_m"]) if r.get("est_uncertainty_m") else None
            frame["in_5cm"] = int(r.get("in_5cm_band", 0))
            frame["done_n"] = int(r.get("neutralized_count", 0))
        else:
            frame["wp"] = r.get("waypoint_id", "")
            frame["in_tol"] = int(r.get("in_hover_tol", 0))

        if g is not None:
            frame["gx"] = float(g["x_gt_m"])
            frame["gy"] = float(g["y_gt_m"])
            frame["gz"] = float(g["z_gt_m"])
            frame["gyaw"] = float(g["yaw_gt_deg"])
            if "nearest_target_dist_gt_m" in g and g["nearest_target_dist_gt_m"]:
                frame["gt_d"] = float(g["nearest_target_dist_gt_m"])
            if "collision" in g:
                frame["col"] = int(g["collision"])
        frames.append(frame)

    events: list[dict[str, Any]] = []
    ev_file = run_dir / "events.jsonl"
    if ev_file.exists():
        for line in ev_file.read_text(encoding="utf-8").splitlines():
            if line.strip():
                events.append(json.loads(line))

    # Carrega geometria da cena (quadrado P1 ou balões + obstáculos P2)
    scene: dict[str, Any] = {"kind": "p2" if project == "projeto2_baloes" else "p1"}
    if scene["kind"] == "p1":
        p1_cfg = json.loads(P1_CONFIG_PATH.read_text(encoding="utf-8"))
        scene["waypoints"] = p1_cfg["trajectory"]["waypoints"]
        scene["room"] = {"x_min": -0.8, "x_max": 2.3, "y_min": -0.8, "y_max": 2.3, "z_max": 2.6}
    else:
        sc_file = SCENARIOS_DIR / f"{scenario_name}.json"
        if sc_file.exists():
            sc_raw = json.loads(sc_file.read_text(encoding="utf-8"))
            scene["balloons"] = sc_raw.get("balloons", [])
            scene["obstacles"] = sc_raw.get("obstacles", [])
            scene["room"] = sc_raw.get(
                "room_bounds_m",
                {"x_min": -1.5, "x_max": 3.8, "y_min": -1.8, "y_max": 3.0, "z_max": 2.8},
            )
            scene["target_colors"] = summary.get("target_colors", ["red", "yellow"])
        else:
            scene["balloons"] = []
            scene["obstacles"] = []
            scene["room"] = {"x_min": -1.5, "x_max": 3.8, "y_min": -1.8, "y_max": 3.0, "z_max": 2.8}

    return {
        "run_id": run_id,
        "summary": summary,
        "scene": scene,
        "frames": frames,
        "events": events,
    }


_VIEWER_HTML = r"""<!doctype html>
<html lang="pt-BR">
<head>
<meta charset="utf-8"/>
<title>PSI3442 — Simulador 3D Interativo (DJI Mini 4 Pro)</title>
<style>
  * { box-sizing: border-box; }
  body {
    margin: 0; font-family: system-ui, -apple-system, Segoe UI, sans-serif;
    background: #0b1120; color: #e2e8f0; display: flex; flex-direction: column; height: 100vh; overflow: hidden;
  }
  header {
    display: flex; align-items: center; gap: 12px; padding: 10px 16px;
    background: #111827; border-bottom: 1px solid #1f2937; flex-wrap: wrap;
  }
  header h1 { font-size: 16px; margin: 0; color: #38bdf8; white-space: nowrap; }
  select, button {
    background: #1e293b; color: #f8fafc; border: 1px solid #334155;
    border-radius: 6px; padding: 6px 10px; font-size: 13px; cursor: pointer;
  }
  button:hover { background: #334155; }
  button.primary { background: #2563eb; border-color: #3b82f6; }
  button.primary:hover { background: #1d4ed8; }
  button.active { background: #0f766e; border-color: #14b8a6; }
  main { display: flex; flex: 1; min-height: 0; }
  #viewport { flex: 1; position: relative; background: radial-gradient(circle at 50% 35%, #172554 0%, #090d16 80%); }
  canvas { width: 100%; height: 100%; display: block; cursor: grab; }
  canvas:active { cursor: grabbing; }
  #hint {
    position: absolute; bottom: 10px; left: 12px; font-size: 11px; color: #94a3b8;
    background: rgba(15, 23, 42, 0.78); padding: 6px 10px; border-radius: 6px; pointer-events: none;
  }
  aside {
    width: 330px; background: #111827; border-left: 1px solid #1f2937;
    padding: 12px; overflow-y: auto; display: flex; flex-direction: column; gap: 10px;
  }
  .card { background: #1e293b; border: 1px solid #334155; border-radius: 8px; padding: 10px; }
  .card h3 { margin: 0 0 8px 0; font-size: 12px; text-transform: uppercase; color: #94a3b8; letter-spacing: .04em; }
  .kv { display: flex; justify-content: space-between; font-size: 13px; margin: 4px 0; font-family: ui-monospace, Consolas, monospace; }
  .badge { display: inline-block; padding: 2px 7px; border-radius: 999px; font-size: 11px; font-weight: 700; }
  .ok { background: #14532d; color: #86efac; }
  .warn { background: #78350f; color: #fde68a; }
  .bad { background: #7f1d1d; color: #fca5a5; }
  .bar-bg { background: #0f172a; height: 12px; border-radius: 6px; overflow: hidden; margin-top: 6px; border: 1px solid #334155; }
  .bar-fill { background: linear-gradient(90deg, #22c55e, #4ade80); height: 100%; width: 0%; transition: width .08s; }
  #eventsBox {
    font-family: ui-monospace, Consolas, monospace; font-size: 11px; line-height: 1.45;
    max-height: 220px; overflow-y: auto; color: #cbd5e1; white-space: pre-wrap;
  }
  footer {
    display: flex; align-items: center; gap: 10px; padding: 8px 16px;
    background: #111827; border-top: 1px solid #1f2937;
  }
  input[type=range] { flex: 1; accent-color: #38bdf8; }
</style>
</head>
<body>
<header>
  <h1>PSI3442 — Simulador 3D (DJI Mini 4 Pro)</h1>
  <select id="runSelect"></select>
  <button id="btnView3d" class="active">3D Perspectiva</button>
  <button id="btnViewTop">Topo XY</button>
  <button id="btnViewSide">Zoom Lateral (5 cm)</button>
  <button id="btnFollow">Seguir Drone: OFF</button>
</header>

<main>
  <div id="viewport">
    <canvas id="cv"></canvas>
    <div id="hint">Arraste para girar a câmera 3D • Scroll para zoom • Verde = Verdade de referência | Azul = Pose estimada | Caixa ciano = Envelope das hélices (298×373×101 mm)</div>
  </div>
  <aside>
    <div class="card">
      <h3>Cenário Selecionado</h3>
      <div class="kv"><span>Projeto</span><span id="stProj">—</span></div>
      <div class="kv"><span>Ambiente / Escala</span><span id="stEnv">—</span></div>
      <div class="kv"><span>Semente / Veredito</span><span id="stSeed">—</span></div>
    </div>
    <div class="card">
      <h3>Estado da Missão</h3>
      <div class="kv"><span>Estado</span><span id="stState" class="badge ok">—</span></div>
      <div class="kv"><span>Tempo</span><span id="stTime">0.00 s</span></div>
      <div class="kv"><span>Posição GT (m)</span><span id="stPos">0.00, 0.00, 0.00</span></div>
      <div class="kv"><span>Yaw</span><span id="stYaw">0.0°</span></div>
      <div class="kv"><span>Bateria / Link</span><span id="stBat">—</span></div>
    </div>
    <div class="card">
      <h3>Objetivo & Permanência (60 s)</h3>
      <div class="kv"><span>Alvo / Vértice</span><span id="stTarget">—</span></div>
      <div class="kv"><span>Dist. Estimada</span><span id="stDistEst">—</span></div>
      <div class="kv"><span>Dist. Real (GT)</span><span id="stDistGt">—</span></div>
      <div class="kv"><span>Contagem 60 s</span><span id="stHold">0.0 / 60.0 s</span></div>
      <div class="bar-bg"><div id="holdBar" class="bar-fill"></div></div>
      <div class="kv" style="margin-top:6px;"><span>Resets / Colisões</span><span id="stResets">0 / 0</span></div>
    </div>
    <div class="card" style="flex:1;">
      <h3>Eventos de Supervisão</h3>
      <div id="eventsBox">Carregando cenário...</div>
    </div>
  </aside>
</main>

<footer>
  <button id="btnPlay" class="primary">⏸ Pausar</button>
  <button id="btnRestart">↺ Reiniciar</button>
  <select id="speedSelect">
    <option value="1">1x (Tempo Real)</option>
    <option value="5">5x</option>
    <option value="10" selected>10x</option>
    <option value="25">25x</option>
    <option value="50">50x</option>
  </select>
  <input id="scrubber" type="range" min="0" max="100" value="0"/>
  <span id="timeLabel" style="font-family:monospace;font-size:12px;min-width:110px;text-align:right;">0.0 / 0.0 s</span>
</footer>

<script>
const cv = document.getElementById('cv');
const ctx = cv.getContext('2d');

let runsList = [];
let runData = null;
let playing = true;
let simTime = 0;
let speed = 10;
let followDrone = false;
let viewMode = '3d';
let lastRaf = performance.now();

// Câmera orbital 3D (sistema ENU: +X frente, +Y esquerda, +Z cima)
let cam = { azim: -0.68, elev: 0.48, dist: 4.3, cx: 1.0, cy: 0.3, cz: 1.1 };
let dragging = false, lastMx = 0, lastMy = 0;

function resize() {
  const r = cv.parentElement.getBoundingClientRect();
  const dpr = window.devicePixelRatio || 1;
  cv.width = Math.max(300, Math.floor(r.width * dpr));
  cv.height = Math.max(200, Math.floor(r.height * dpr));
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
}
window.addEventListener('resize', resize);
resize();

cv.addEventListener('mousedown', e => { dragging = true; lastMx = e.clientX; lastMy = e.clientY; });
window.addEventListener('mouseup', () => dragging = false);
window.addEventListener('mousemove', e => {
  if (!dragging) return;
  const dx = e.clientX - lastMx, dy = e.clientY - lastMy;
  lastMx = e.clientX; lastMy = e.clientY;
  cam.azim -= dx * 0.008;
  cam.elev = Math.max(0.05, Math.min(1.52, cam.elev + dy * 0.008));
});
cv.addEventListener('wheel', e => {
  e.preventDefault();
  cam.dist = Math.max(0.65, Math.min(12.0, cam.dist * (1 + Math.sign(e.deltaY) * 0.12)));
}, { passive: false });
cv.addEventListener('touchstart', e => {
  if (e.touches.length === 1) { dragging = true; lastMx = e.touches[0].clientX; lastMy = e.touches[0].clientY; }
}, { passive: true });
window.addEventListener('touchend', () => dragging = false);
cv.addEventListener('touchmove', e => {
  if (!dragging || e.touches.length !== 1) return;
  const dx = e.touches[0].clientX - lastMx, dy = e.touches[0].clientY - lastMy;
  lastMx = e.touches[0].clientX; lastMy = e.touches[0].clientY;
  cam.azim -= dx * 0.008;
  cam.elev = Math.max(0.05, Math.min(1.52, cam.elev + dy * 0.008));
}, { passive: true });

function setCameraPreset(mode) {
  viewMode = mode;
  document.getElementById('btnView3d').classList.toggle('active', mode === '3d');
  document.getElementById('btnViewTop').classList.toggle('active', mode === 'top');
  document.getElementById('btnViewSide').classList.toggle('active', mode === 'side');
  if (mode === '3d') {
    cam = { azim: -0.68, elev: 0.48, dist: 4.4, cx: 1.0, cy: 0.4, cz: 1.0 };
    followDrone = false;
  } else if (mode === 'top') {
    cam = { azim: -Math.PI / 2, elev: 1.50, dist: 4.8, cx: 1.0, cy: 0.5, cz: 0.8 };
    followDrone = false;
  } else if (mode === 'side') {
    cam = { azim: -Math.PI / 2, elev: 0.10, dist: 1.25, cx: 1.4, cy: 0.0, cz: 1.42 };
    followDrone = true;
  }
  document.getElementById('btnFollow').textContent = 'Seguir Drone: ' + (followDrone ? 'ON' : 'OFF');
}

document.getElementById('btnView3d').onclick = () => setCameraPreset('3d');
document.getElementById('btnViewTop').onclick = () => setCameraPreset('top');
document.getElementById('btnViewSide').onclick = () => setCameraPreset('side');
document.getElementById('btnFollow').onclick = () => {
  followDrone = !followDrone;
  document.getElementById('btnFollow').textContent = 'Seguir Drone: ' + (followDrone ? 'ON' : 'OFF');
};
document.getElementById('btnPlay').onclick = () => {
  playing = !playing;
  document.getElementById('btnPlay').textContent = playing ? '⏸ Pausar' : '▶ Reproduzir';
};
document.getElementById('btnRestart').onclick = () => { simTime = 0; playing = true; document.getElementById('btnPlay').textContent = '⏸ Pausar'; };
document.getElementById('speedSelect').onchange = e => { speed = Number(e.target.value); };
document.getElementById('scrubber').oninput = e => {
  if (!runData) return;
  const maxT = runData.frames[runData.frames.length - 1].t;
  simTime = (Number(e.target.value) / 1000) * maxT;
};

function project(wx, wy, wz) {
  const W = cv.clientWidth, H = cv.clientHeight;
  const ex = cam.cx + cam.dist * Math.cos(cam.elev) * Math.cos(cam.azim);
  const ey = cam.cy + cam.dist * Math.cos(cam.elev) * Math.sin(cam.azim);
  const ez = cam.cz + cam.dist * Math.sin(cam.elev);

  // Vetor forward da câmera -> centro
  let fx = cam.cx - ex, fy = cam.cy - ey, fz = cam.cz - ez;
  const fl = Math.hypot(fx, fy, fz) || 1;
  fx /= fl; fy /= fl; fz /= fl;

  // Right = forward x worldUp(0,0,1)
  let rx = fy, ry = -fx, rz = 0;
  const rl = Math.hypot(rx, ry) || 1;
  rx /= rl; ry /= rl;

  // Up = right x forward
  const ux = ry * fz - rz * fy;
  const uy = rz * fx - rx * fz;
  const uz = rx * fy - ry * fx;

  const dx = wx - ex, dy = wy - ey, dz = wz - ez;
  const camZ = dx * fx + dy * fy + dz * fz;
  const camX = dx * rx + dy * ry + dz * rz;
  const camY = dx * ux + dy * uy + dz * uz;
  if (camZ <= 0.08) return null;

  const focal = Math.min(W, H) * 0.92;
  return { x: W * 0.5 + (camX / camZ) * focal, y: H * 0.5 - (camY / camZ) * focal, depth: camZ, scale: focal / camZ };
}

function drawLine3D(a, b, color, width = 1.5, dash = []) {
  const p1 = project(a[0], a[1], a[2]);
  const p2 = project(b[0], b[1], b[2]);
  if (!p1 || !p2) return;
  ctx.save();
  ctx.strokeStyle = color;
  ctx.lineWidth = width;
  if (dash.length) ctx.setLineDash(dash);
  ctx.beginPath();
  ctx.moveTo(p1.x, p1.y);
  ctx.lineTo(p2.x, p2.y);
  ctx.stroke();
  ctx.restore();
}

function drawBox3D(x0, x1, y0, y1, z0, z1, stroke, fill = null) {
  const pts = [
    [x0,y0,z0],[x1,y0,z0],[x1,y1,z0],[x0,y1,z0],
    [x0,y0,z1],[x1,y0,z1],[x1,y1,z1],[x0,y1,z1],
  ];
  const edges = [[0,1],[1,2],[2,3],[3,0],[4,5],[5,6],[6,7],[7,4],[0,4],[1,5],[2,6],[3,7]];
  if (fill) {
    const faces = [[4,5,6,7],[0,1,5,4],[1,2,6,5],[2,3,7,6],[3,0,4,7]];
    for (const f of faces) {
      const pr = f.map(i => project(pts[i][0], pts[i][1], pts[i][2]));
      if (pr.some(p => !p)) continue;
      ctx.fillStyle = fill;
      ctx.beginPath();
      ctx.moveTo(pr[0].x, pr[0].y);
      for (let k = 1; k < 4; k++) ctx.lineTo(pr[k].x, pr[k].y);
      ctx.closePath();
      ctx.fill();
    }
  }
  for (const [i, j] of edges) drawLine3D(pts[i], pts[j], stroke, 1.3);
}

function balloonPosAt(b, t) {
  const amp = b.sway_amp_xy_m || 0;
  const freq = b.sway_freq_hz || 0;
  if (amp <= 0 || freq <= 0) return [b.x_m, b.y_m, b.z_m];
  const w = 2 * Math.PI * freq;
  let sum = 0;
  for (let i = 0; i < b.id.length; i++) sum += b.id.charCodeAt(i);
  const phase = (sum % 17) * 0.37;
  return [
    b.x_m + amp * Math.sin(w * t + phase),
    b.y_m + 0.7 * amp * Math.cos(0.85 * w * t + phase),
    b.z_m,
  ];
}

function drawDrone3D(x, y, z, yawDeg, t, in5cm) {
  const yr = yawDeg * Math.PI / 180;
  const c = Math.cos(yr), s = Math.sin(yr);
  const toW = (bx, by, bz) => [x + bx * c - by * s, y + bx * s + by * c, z + bz];

  // Envelope externo oficial das hélices (298 x 373 x 101 mm)
  const hx = 0.149, hy = 0.1865, zd = -0.025, zu = 0.076;
  const corners = [
    toW(-hx,-hy,zd), toW(hx,-hy,zd), toW(hx,hy,zd), toW(-hx,hy,zd),
    toW(-hx,-hy,zu), toW(hx,-hy,zu), toW(hx,hy,zu), toW(-hx,hy,zu),
  ];
  const envColor = in5cm ? '#4ade80' : 'rgba(56, 189, 248, 0.75)';
  const edges = [[0,1],[1,2],[2,3],[3,0],[4,5],[5,6],[6,7],[7,4],[0,4],[1,5],[2,6],[3,7]];
  for (const [i, j] of edges) drawLine3D(corners[i], corners[j], envColor, in5cm ? 2.0 : 1.2, [4, 3]);

  // Corpo central + 4 braços do Mini 4 Pro
  const center = toW(0, 0, 0.02);
  const arms = [
    toW(0.095, 0.115, 0.025),
    toW(0.095, -0.115, 0.025),
    toW(-0.095, 0.105, 0.015),
    toW(-0.095, -0.105, 0.015),
  ];
  for (const a of arms) {
    drawLine3D(center, a, '#cbd5e1', 3.2);
    const p = project(a[0], a[1], a[2]);
    if (p) {
      const rProp = Math.max(4, 0.068 * p.scale);
      ctx.save();
      ctx.strokeStyle = 'rgba(226,232,240,0.85)';
      ctx.fillStyle = 'rgba(148,163,184,0.22)';
      ctx.lineWidth = 1.4;
      ctx.beginPath();
      ctx.ellipse(p.x, p.y, rProp, rProp * Math.max(0.28, Math.sin(cam.elev)), 0, 0, Math.PI * 2);
      ctx.fill();
      ctx.stroke();
      // Pá girando
      const ang = t * 28;
      ctx.beginPath();
      ctx.moveTo(p.x - Math.cos(ang) * rProp, p.y - Math.sin(ang) * rProp * 0.35);
      ctx.lineTo(p.x + Math.cos(ang) * rProp, p.y + Math.sin(ang) * rProp * 0.35);
      ctx.stroke();
      ctx.restore();
    }
  }
  // Nariz (+X, direção da câmera frontal)
  drawLine3D(center, toW(0.24, 0, 0.02), '#f97316', 2.6);
  // Sombra no piso
  drawLine3D([x, y, 0], [x, y, z], 'rgba(148,163,184,0.28)', 1, [3, 4]);
}

function getFrameIndexAt(t) {
  const arr = runData.frames;
  let lo = 0, hi = arr.length - 1;
  while (lo < hi) {
    const mid = (lo + hi + 1) >> 1;
    if (arr[mid].t <= t) lo = mid; else hi = mid - 1;
  }
  return lo;
}

function render(now) {
  const dtWall = Math.min(0.05, (now - lastRaf) / 1000);
  lastRaf = now;

  if (runData && runData.frames.length > 0) {
    const maxT = runData.frames[runData.frames.length - 1].t;
    if (playing) {
      simTime += dtWall * speed;
      if (simTime >= maxT) { simTime = maxT; playing = false; document.getElementById('btnPlay').textContent = '▶ Reproduzir'; }
    }
    const idx = getFrameIndexAt(simTime);
    const f = runData.frames[idx];
    const dx = f.gx !== undefined ? f.gx : f.x;
    const dy = f.gy !== undefined ? f.gy : f.y;
    const dz = f.gz !== undefined ? f.gz : f.z;
    const dyaw = f.gyaw !== undefined ? f.gyaw : f.yaw;

    if (followDrone) {
      cam.cx += (dx - cam.cx) * 0.15;
      cam.cy += (dy - cam.cy) * 0.15;
      cam.cz += (dz - cam.cz) * 0.15;
    }

    const W = cv.clientWidth, H = cv.clientHeight;
    ctx.clearRect(0, 0, W, H);

    // 1. Grade do piso da sala (z = 0)
    const rm = runData.scene.room;
    const x0 = Math.floor(rm.x_min), x1 = Math.ceil(rm.x_max);
    const y0 = Math.floor(rm.y_min), y1 = Math.ceil(rm.y_max);
    for (let x = x0; x <= x1; x += 0.5) drawLine3D([x, y0, 0], [x, y1, 0], 'rgba(148,163,184,0.14)', 1);
    for (let y = y0; y <= y1; y += 0.5) drawLine3D([x0, y, 0], [x1, y, 0], 'rgba(148,163,184,0.14)', 1);
    // Eixos da origem (0,0,0)
    drawLine3D([0,0,0], [0.6,0,0], '#ef4444', 2.2);
    drawLine3D([0,0,0], [0,0.6,0], '#22c55e', 2.2);
    drawLine3D([0,0,0], [0,0,0.6], '#3b82f6', 2.2);
    // Limites da sala
    drawBox3D(rm.x_min, rm.x_max, rm.y_min, rm.y_max, 0, rm.z_max, 'rgba(71,85,105,0.45)');

    // 2. Elementos da cena (P1: quadrado | P2: obstáculos + balões)
    if (runData.scene.kind === 'p1') {
      const wps = runData.scene.waypoints || [];
      for (let i = 0; i < wps.length - 1; i++) {
        const a = wps[i], b = wps[i + 1];
        drawLine3D([a.x_m, a.y_m, a.z_m], [b.x_m, b.y_m, b.z_m], 'rgba(250,204,21,0.75)', 2, [6, 4]);
      }
      for (const w of wps.slice(0, 4)) {
        const p = project(w.x_m, w.y_m, w.z_m);
        if (p) {
          ctx.fillStyle = '#facc15';
          ctx.beginPath(); ctx.arc(p.x, p.y, 5, 0, Math.PI * 2); ctx.fill();
          ctx.font = 'bold 12px sans-serif';
          ctx.fillText(w.id + ' (1,80m)', p.x + 8, p.y - 6);
        }
      }
    } else {
      for (const o of (runData.scene.obstacles || [])) {
        drawBox3D(o.x_min, o.x_max, o.y_min, o.y_max, o.z_min, o.z_max, '#94a3b8', 'rgba(100,116,139,0.42)');
      }
      // Verifica quantos alvos já foram neutralizados até simTime
      const neutralizedPos = runData.events
        .filter(ev => ev.event_type === 'BALLOON_NEUTRALIZED' && ev.timestamp_s <= simTime)
        .map(ev => ev.details && ev.details.position_est_m);

      const palette = { red: '#ef4444', yellow: '#eab308', blue: '#3b82f6', green: '#22c55e' };
      const targetColors = new Set(runData.scene.target_colors || ['red', 'yellow']);
      for (const b of (runData.scene.balloons || [])) {
        const [bx, by, bz] = balloonPosAt(b, simTime);
        drawLine3D([bx, by, 0], [bx, by, bz], 'rgba(203,213,225,0.35)', 1);
        const p = project(bx, by, bz);
        if (!p) continue;
        const rPx = Math.max(6, (b.radius_m || 0.12) * p.scale);
        const isDone = neutralizedPos.some(pos => pos && Math.hypot(pos[0] - bx, pos[1] - by) < 0.75);
        ctx.save();
        const grad = ctx.createRadialGradient(p.x - rPx * 0.3, p.y - rPx * 0.3, rPx * 0.15, p.x, p.y, rPx);
        grad.addColorStop(0, '#ffffff');
        grad.addColorStop(0.28, palette[b.color] || '#9ca3af');
        grad.addColorStop(1, '#0f172a');
        ctx.globalAlpha = isDone ? 0.38 : 0.95;
        ctx.fillStyle = grad;
        ctx.beginPath(); ctx.arc(p.x, p.y, rPx, 0, Math.PI * 2); ctx.fill();
        ctx.globalAlpha = 1.0;
        ctx.strokeStyle = isDone ? '#4ade80' : (targetColors.has(b.color) ? '#f8fafc' : '#64748b');
        ctx.lineWidth = isDone ? 2.5 : 1.4;
        ctx.stroke();
        ctx.fillStyle = isDone ? '#86efac' : '#f8fafc';
        ctx.font = 'bold 11px sans-serif';
        ctx.fillText(b.id + (isDone ? ' ✓' : (targetColors.has(b.color) ? ' (ALVO)' : ' (NÃO-ALVO)')), p.x + rPx + 4, p.y + 4);
        ctx.restore();
      }
    }

    // 3. Trilhas da trajetória (Estimada azul + Verdade de referência verde)
    for (let i = 1; i <= idx; i++) {
      const a = runData.frames[i - 1], b = runData.frames[i];
      drawLine3D([a.x, a.y, a.z], [b.x, b.y, b.z], 'rgba(59,130,246,0.65)', 1.4);
      if (a.gx !== undefined && b.gx !== undefined) {
        drawLine3D([a.gx, a.gy, a.gz], [b.gx, b.gy, b.gz], 'rgba(34,197,94,0.85)', 1.8);
      }
    }

    // 4. Drone 3D
    drawDrone3D(dx, dy, dz, dyaw, simTime, Boolean(f.in_5cm));

    // 5. Atualiza HUD e barra de tempo
    document.getElementById('scrubber').value = Math.round((simTime / Math.max(0.01, maxT)) * 1000);
    document.getElementById('timeLabel').textContent = `${simTime.toFixed(1)} / ${maxT.toFixed(1)} s`;

    const stEl = document.getElementById('stState');
    stEl.textContent = f.state;
    stEl.className = 'badge ' + (f.state === 'FAILSAFE' ? 'bad' : (f.state === 'HOLD_5CM' || f.state === 'HOVER_VERTEX' || f.state === 'DONE' ? 'ok' : 'warn'));
    document.getElementById('stTime').textContent = `${f.t.toFixed(2)} s`;
    document.getElementById('stPos').textContent = `${dx.toFixed(2)}, ${dy.toFixed(2)}, ${dz.toFixed(2)}`;
    document.getElementById('stYaw').textContent = `${dyaw.toFixed(1)}°`;
    document.getElementById('stBat').textContent = `${f.bat.toFixed(0)}% | ${f.link ? 'LINK OK' : 'LINK LOST'}`;
    document.getElementById('stTarget').textContent = f.target || f.wp || '—';
    document.getElementById('stDistEst').textContent = f.est_d != null ? `${(f.est_d * 100).toFixed(1)} ± ${((f.est_unc || 0) * 100).toFixed(1)} cm` : 'N/D';
    document.getElementById('stDistGt').textContent = f.gt_d != null ? `${(f.gt_d * 100).toFixed(2)} cm` : 'N/D';
    document.getElementById('stHold').textContent = `${f.hold.toFixed(1)} / 60.0 s`;
    document.getElementById('holdBar').style.width = `${Math.min(100, (f.hold / 60.0) * 100)}%`;
    document.getElementById('stResets').textContent = `${f.resets} / ${runData.summary.metrics.collisions_count ?? 0}`;

    const recentEv = runData.events.filter(e => e.timestamp_s <= simTime).slice(-10).reverse();
    document.getElementById('eventsBox').textContent = recentEv.map(e => `[${e.timestamp_s.toFixed(1)}s] ${e.event_type}: ${e.message}`).join('\n') || 'Iniciando...';
  }
  requestAnimationFrame(render);
}

async function loadRun(id) {
  if (window.__STANDALONE_DATA__ && window.__STANDALONE_DATA__.payloads[id]) {
    runData = window.__STANDALONE_DATA__.payloads[id];
  } else {
    const r = await fetch('/api/run?id=' + encodeURIComponent(id));
    runData = await r.json();
  }
  simTime = 0;
  playing = true;
  document.getElementById('btnPlay').textContent = '⏸ Pausar';
  const sm = runData.summary || {};
  document.getElementById('stProj').textContent = sm.project === 'projeto2_baloes' ? 'Projeto 2 (Balões)' : 'Projeto 1 (Quadrado)';
  const ts = sm.time_scale != null ? `${sm.time_scale}x` : '1x';
  document.getElementById('stEnv').textContent = `${sm.environment || 'simulation'} (${ts})`;
  const seed = sm.seed != null ? `seed ${sm.seed}` : '—';
  const verdict = sm.final_state === 'FAILSAFE' ? 'FAILSAFE OK' : (sm.success ? 'PASS' : (sm.final_state || '?'));
  document.getElementById('stSeed').textContent = `${seed} • ${verdict}`;
  setCameraPreset('3d');
}

async function init() {
  if (window.__STANDALONE_DATA__) {
    runsList = window.__STANDALONE_DATA__.runs;
  } else {
    const r = await fetch('/api/runs');
    runsList = await r.json();
  }
  const sel = document.getElementById('runSelect');
  sel.innerHTML = '';
  for (const item of runsList) {
    const opt = document.createElement('option');
    opt.value = item.id;
    opt.textContent = `[${item.project === 'projeto2_baloes' ? 'P2' : 'P1'}] ${item.scenario} (${item.final_state})`;
    sel.appendChild(opt);
  }
  sel.onchange = () => loadRun(sel.value);
  // Abre por padrão o cenário de múltiplos balões do Projeto 2 (mais visual!)
  const preferred = runsList.find(x => x.scenario === 'projeto2_02_multiplos_e_nao_alvos') || runsList[0];
  if (preferred) {
    sel.value = preferred.id;
    await loadRun(preferred.id);
  }
  requestAnimationFrame(render);
}
init();
</script>
</body>
</html>
"""


def _round_compact(obj: Any) -> Any:
    if isinstance(obj, float):
        return round(obj, 4)
    if isinstance(obj, dict):
        return {k: _round_compact(v) for k, v in obj.items()}
    if isinstance(obj, list):
        return [_round_compact(v) for v in obj]
    return obj


def export_standalone_html(output_path: Path, max_frames_per_run: int = 800) -> Path:
    """Exporta um único arquivo HTML 100% offline com todos os cenários embutidos."""
    runs = list_available_runs()
    payloads: dict[str, Any] = {}
    for item in runs:
        run_id = item["id"]
        payload = load_run_payload(run_id)
        frames = payload.get("frames", [])
        if len(frames) > max_frames_per_run:
            step = max(1, len(frames) // max_frames_per_run)
            sampled = frames[::step]
            if sampled[-1] is not frames[-1]:
                sampled.append(frames[-1])
            payload["frames"] = sampled
        payloads[run_id] = _round_compact(payload)

    embedded_json = json.dumps(
        {"runs": runs, "payloads": payloads},
        ensure_ascii=False,
        separators=(",", ":"),
    ).replace("</", r"<\/")

    inject = f"<script>window.__STANDALONE_DATA__ = {embedded_json};</script>\n<script>"
    standalone_html = _VIEWER_HTML.replace("<script>", inject, 1)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text(standalone_html, encoding="utf-8")
    return output_path


def start_viewer_server(host: str = "127.0.0.1", port: int = 8090) -> ThreadingHTTPServer:
    class _Handler(BaseHTTPRequestHandler):
        def do_GET(self) -> None:  # noqa: N802
            parsed = urlparse(self.path)
            if parsed.path == "/api/runs":
                body = json.dumps(list_available_runs(), ensure_ascii=False).encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "application/json; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            elif parsed.path == "/api/run":
                qs = parse_qs(parsed.query)
                run_id = qs.get("id", [""])[0]
                try:
                    payload = load_run_payload(run_id)
                    body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
                    self.send_response(200)
                    self.send_header("Content-Type", "application/json; charset=utf-8")
                    self.send_header("Content-Length", str(len(body)))
                    self.end_headers()
                    self.wfile.write(body)
                except Exception as exc:
                    body = json.dumps({"error": str(exc)}).encode("utf-8")
                    self.send_response(404)
                    self.send_header("Content-Type", "application/json; charset=utf-8")
                    self.send_header("Content-Length", str(len(body)))
                    self.end_headers()
                    self.wfile.write(body)
            else:
                body = _VIEWER_HTML.encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)

        def log_message(self, _format: str, *_args: object) -> None:
            return

    return ThreadingHTTPServer((host, port), _Handler)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Visualizador 3D interativo dos voos PSI3442.")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8090)
    parser.add_argument(
        "--export-html",
        type=Path,
        default=None,
        help="Exporta o simulador 3D como arquivo HTML único 100%% offline com todos os cenários.",
    )
    args = parser.parse_args(argv)

    if args.export_html is not None:
        out = export_standalone_html(args.export_html)
        size_kb = out.stat().st_size / 1024.0
        print(f"[PSI3442 Viewer 3D] HTML standalone exportado em: {out} ({size_kb:.1f} KB)", flush=True)
        return 0

    srv = start_viewer_server(host=args.host, port=args.port)
    print(f"[PSI3442 Viewer 3D] Rodando em http://{args.host}:{args.port} (Ctrl+C para encerrar)", flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        print("\nEncerrando Viewer 3D...")
    finally:
        srv.server_close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
