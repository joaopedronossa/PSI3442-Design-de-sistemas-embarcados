"""Painel de observabilidade ao vivo (CLI + servidor web local opcional) — R08.

Apresenta em tempo real:
- Estado atual da missão
- Alvo atual (ID e cor)
- Distância estimada ao envelope das hélices ± incerteza
- Tempo contínuo válido na faixa 0 < d <= 0,05 m (progresso para 60 s)
- Quantidade de alvos neutralizados, reinícios, bateria, eventos e falhas.
"""

from __future__ import annotations

import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any

_DASHBOARD_HTML = """<!doctype html>
<html lang="pt-BR">
<head>
<meta charset="utf-8"/>
<title>PSI3442 — Painel de Observabilidade (Projeto 2)</title>
<style>
  body { font-family: system-ui, sans-serif; background: #0f172a; color: #e2e8f0; margin: 20px; }
  .grid { display: grid; grid-template-columns: repeat(auto-fit, minmax(220px, 1fr)); gap: 12px; }
  .card { background: #1e293b; border-radius: 10px; padding: 14px; border: 1px solid #334155; }
  .label { font-size: 12px; color: #94a3b8; text-transform: uppercase; }
  .value { font-size: 22px; font-weight: 700; margin-top: 6px; }
  .bar-bg { background: #334155; height: 14px; border-radius: 7px; overflow: hidden; margin-top: 8px; }
  .bar-fill { background: #22c55e; height: 100%; width: 0%; transition: width 0.2s; }
  pre { background: #020617; padding: 12px; border-radius: 8px; max-height: 240px; overflow: auto; font-size: 12px; }
</style>
</head>
<body>
  <h2>PSI3442 — Painel ao Vivo da Missão de Balões (R08)</h2>
  <div class="grid">
    <div class="card"><div class="label">Estado da Missão</div><div class="value" id="state">—</div></div>
    <div class="card"><div class="label">Alvo Atual</div><div class="value" id="target">—</div></div>
    <div class="card"><div class="label">Distância Estimada (Envelope)</div><div class="value" id="dist">—</div></div>
    <div class="card">
      <div class="label">Permanência 5 cm (60 s)</div>
      <div class="value" id="hold">0.0 s</div>
      <div class="bar-bg"><div class="bar-fill" id="bar"></div></div>
    </div>
    <div class="card"><div class="label">Balões Concluídos</div><div class="value" id="done">0</div></div>
    <div class="card"><div class="label">Bateria / Enlace</div><div class="value" id="bat">—</div></div>
  </div>
  <h3>Últimos Eventos e Falhas</h3>
  <pre id="events">Aguardando telemetria...</pre>
<script>
async function refresh() {
  try {
    const r = await fetch('/api/status');
    const d = await r.json();
    document.getElementById('state').textContent = d.state + (d.failsafe_reason ? ' (' + d.failsafe_reason + ')' : '');
    document.getElementById('target').textContent = d.active_target || 'Nenhum';
    document.getElementById('dist').textContent = d.distance_m !== null ? (d.distance_m.toFixed(3) + ' ± ' + d.uncertainty_m.toFixed(3) + ' m') : 'N/D';
    document.getElementById('hold').textContent = d.hold_elapsed_s.toFixed(1) + ' / ' + d.hold_target_s.toFixed(0) + ' s';
    document.getElementById('bar').style.width = Math.min(100, (100 * d.hold_elapsed_s / Math.max(1, d.hold_target_s))) + '%';
    document.getElementById('done').textContent = d.neutralized_count + ' (resets: ' + d.hold_resets + ')';
    document.getElementById('bat').textContent = d.battery_pct.toFixed(0) + '% | ' + (d.link_ok ? 'LINK OK' : 'LINK LOST');
    document.getElementById('events').textContent = (d.recent_events || []).join('\\n');
  } catch (e) {}
}
setInterval(refresh, 300);
refresh();
</script>
</body>
</html>
"""


class LiveMissionDashboard:
    """Mantém estado ao vivo para exibição no terminal e painel HTTP opcional (R08)."""

    def __init__(
        self,
        enable_console: bool = False,
        web_port: int | None = None,
        console_period_s: float = 0.5,
    ) -> None:
        self.enable_console = enable_console
        self.web_port = web_port
        self.console_period_s = console_period_s

        self._lock = threading.Lock()
        self._last_console_m: float = 0.0
        self._server: ThreadingHTTPServer | None = None
        self._thread: threading.Thread | None = None
        self._snapshot: dict[str, Any] = {
            "timestamp_s": 0.0,
            "state": "INIT",
            "active_target": None,
            "distance_m": None,
            "uncertainty_m": 0.0,
            "hold_elapsed_s": 0.0,
            "hold_target_s": 60.0,
            "hold_resets": 0,
            "neutralized_count": 0,
            "battery_pct": 0.0,
            "link_ok": False,
            "failsafe_reason": None,
            "recent_events": [],
        }

    def start(self) -> int | None:
        if self.web_port is None:
            return None

        dashboard = self

        class _Handler(BaseHTTPRequestHandler):
            def do_GET(self) -> None:  # noqa: N802
                if self.path == "/api/status":
                    body = json.dumps(dashboard.get_snapshot(), ensure_ascii=False).encode("utf-8")
                    self.send_response(200)
                    self.send_header("Content-Type", "application/json; charset=utf-8")
                    self.send_header("Content-Length", str(len(body)))
                    self.end_headers()
                    self.wfile.write(body)
                else:
                    body = _DASHBOARD_HTML.encode("utf-8")
                    self.send_response(200)
                    self.send_header("Content-Type", "text/html; charset=utf-8")
                    self.send_header("Content-Length", str(len(body)))
                    self.end_headers()
                    self.wfile.write(body)

            def log_message(self, _format: str, *_args: object) -> None:
                return

        self._server = ThreadingHTTPServer(("127.0.0.1", self.web_port), _Handler)
        bound_port = int(self._server.server_address[1])
        self._thread = threading.Thread(
            target=self._server.serve_forever,
            name="LiveDashboardHTTP",
            daemon=True,
        )
        self._thread.start()
        return bound_port

    def stop(self) -> None:
        if self._server is not None:
            self._server.shutdown()
            self._server.server_close()
            self._server = None
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=1.5)
        self._thread = None

    def get_snapshot(self) -> dict[str, Any]:
        with self._lock:
            return dict(self._snapshot)

    def push_event(self, text: str) -> None:
        with self._lock:
            events: list[str] = list(self._snapshot["recent_events"])
            events.append(text)
            self._snapshot["recent_events"] = events[-20:]

    def update(
        self,
        timestamp_s: float,
        state: str,
        active_target: str | None,
        distance_m: float | None,
        uncertainty_m: float,
        hold_elapsed_s: float,
        hold_target_s: float,
        hold_resets: int,
        neutralized_count: int,
        battery_pct: float,
        link_ok: bool,
        failsafe_reason: str | None = None,
    ) -> None:
        with self._lock:
            self._snapshot.update(
                {
                    "timestamp_s": round(timestamp_s, 3),
                    "state": state,
                    "active_target": active_target,
                    "distance_m": round(distance_m, 4) if distance_m is not None else None,
                    "uncertainty_m": round(uncertainty_m, 4),
                    "hold_elapsed_s": round(hold_elapsed_s, 2),
                    "hold_target_s": round(hold_target_s, 1),
                    "hold_resets": hold_resets,
                    "neutralized_count": neutralized_count,
                    "battery_pct": round(battery_pct, 1),
                    "link_ok": link_ok,
                    "failsafe_reason": failsafe_reason,
                }
            )

        if self.enable_console:
            now_m = time.monotonic()
            if (now_m - self._last_console_m) >= self.console_period_s:
                self._last_console_m = now_m
                d_str = f"{distance_m:.3f}±{uncertainty_m:.3f}m" if distance_m is not None else "N/D"
                print(
                    f"[t={timestamp_s:6.1f}s] {state:12s} | alvo={str(active_target or '-'):10s} "
                    f"| d={d_str:14s} | 60s={hold_elapsed_s:5.1f}s (resets={hold_resets}) "
                    f"| concluidos={neutralized_count} | bat={battery_pct:4.0f}%"
                )
