"""Logger de missão (CSV, JSONL, summary.json e relatório visual SVG sem dependências externas)."""

from __future__ import annotations

import csv
import json
from pathlib import Path
from typing import TYPE_CHECKING, Any

from src.adapters.common.config_loader import MissionConfig
from src.adapters.common.types import EventRecord, Pose3D, SimGroundTruth, TelemetryFrame

if TYPE_CHECKING:
    from src.mission_core.supervision.mission_supervisor import SupervisorResult


class MissionLogger:
    """Grava logs estruturados separados por ambiente (simulation vs real_flight)."""

    def __init__(
        self,
        output_dir: str | Path,
        environment: str,
        scenario_name: str,
        time_scale: float,
        seed: int | None = None,
    ) -> None:
        self.output_dir = Path(output_dir)
        self.output_dir.mkdir(parents=True, exist_ok=True)
        self.environment = environment
        self.scenario_name = scenario_name
        self.time_scale = time_scale
        self.seed = seed

        self.telemetry_path = self.output_dir / "telemetry.csv"
        self.events_path = self.output_dir / "events.jsonl"
        self.gt_path = self.output_dir / "ground_truth_eval.csv"
        self.summary_path = self.output_dir / "summary.json"
        self.svg_path = self.output_dir / "trajectory_report.svg"

        self._telemetry_rows: list[dict[str, Any]] = []
        self._gt_rows: list[dict[str, Any]] = []
        self._events: list[dict[str, Any]] = []

    def log_event(self, event: EventRecord) -> None:
        self._events.append(event.to_dict())

    def log_telemetry(
        self,
        timestamp_s: float,
        sim_time_scale: float,
        state: str,
        waypoint_id: str,
        pose: Pose3D,
        ref_xyz: tuple[float, float, float],
        err_xy: float,
        err_z: float,
        in_hover_tol: bool,
        hover_elapsed_s: float,
        hover_resets: int,
        telemetry: TelemetryFrame,
        gt: SimGroundTruth | None = None,
    ) -> None:
        self._telemetry_rows.append(
            {
                "timestamp_s": round(timestamp_s, 4),
                "sim_time_scale": sim_time_scale,
                "state": state,
                "waypoint_id": waypoint_id,
                "x_m": round(pose.x_m, 4),
                "y_m": round(pose.y_m, 4),
                "z_m": round(pose.z_m, 4),
                "x_ref_m": round(ref_xyz[0], 4),
                "y_ref_m": round(ref_xyz[1], 4),
                "z_ref_m": round(ref_xyz[2], 4),
                "vx_mps": round(pose.vx_mps, 4),
                "vy_mps": round(pose.vy_mps, 4),
                "vz_mps": round(pose.vz_mps, 4),
                "speed_3d_mps": round(pose.speed_3d_mps, 4),
                "yaw_deg": round(pose.yaw_deg, 3),
                "err_xy_m": round(err_xy, 4),
                "err_z_m": round(err_z, 4),
                "in_hover_tol": int(in_hover_tol),
                "hover_elapsed_s": round(hover_elapsed_s, 3),
                "hover_resets": hover_resets,
                "battery_pct": round(telemetry.battery_pct, 2),
                "link_ok": int(telemetry.link_ok),
                "is_flying": int(telemetry.is_flying),
                "motors_on": int(telemetry.motors_on),
                "ultrasonic_m": (
                    round(telemetry.ultrasonic_height_m, 3)
                    if telemetry.ultrasonic_height_m is not None
                    else ""
                ),
            }
        )
        if gt is not None:
            self._gt_rows.append(
                {
                    "timestamp_s": round(gt.timestamp_s, 4),
                    "x_gt_m": round(gt.x_m, 4),
                    "y_gt_m": round(gt.y_m, 4),
                    "z_gt_m": round(gt.z_m, 4),
                    "vx_gt_mps": round(gt.vx_mps, 4),
                    "vy_gt_mps": round(gt.vy_mps, 4),
                    "vz_gt_mps": round(gt.vz_mps, 4),
                    "yaw_gt_deg": round(gt.yaw_deg, 3),
                    "is_flying": int(gt.is_flying),
                    "motors_on": int(gt.motors_on),
                }
            )

    def finalize(self, result: SupervisorResult, config: MissionConfig) -> Path:
        """Persiste todos os arquivos de log e o resumo de aceitação P01-P06."""
        if self._telemetry_rows:
            with self.telemetry_path.open("w", newline="", encoding="utf-8") as fh:
                writer = csv.DictWriter(fh, fieldnames=list(self._telemetry_rows[0].keys()))
                writer.writeheader()
                writer.writerows(self._telemetry_rows)

        with self.events_path.open("w", encoding="utf-8") as fh:
            for ev in self._events:
                fh.write(json.dumps(ev, ensure_ascii=False) + "\n")

        if self._gt_rows:
            with self.gt_path.open("w", newline="", encoding="utf-8") as fh:
                writer = csv.DictWriter(fh, fieldnames=list(self._gt_rows[0].keys()))
                writer.writeheader()
                writer.writerows(self._gt_rows)

        acc = config.acceptance
        checks = {
            "P01_P02_height_within_tol": result.max_height_err_m <= acc.altitude_z_tol_m,
            "P02_crosstrack_within_tol": result.max_crosstrack_err_m <= acc.position_xy_path_crosstrack_tol_m,
            "P03_all_vertices_60s": all(
                result.vertex_hover_durations_s.get(w.id, 0.0) >= w.hover_s
                for w in config.waypoints
                if w.hover_s > 0.0
            ),
            "P04_touchdown_confirmed": result.touchdown_confirmed,
            "P04_P05_soft_landing_vz": result.max_final_zone_vz_mps <= acc.soft_landing_touchdown_vz_max_mps,
            "P05_closure_est_within_tol": result.closure_err_est_m <= acc.square_closure_external_tol_m,
        }
        if result.closure_err_gt_m is not None:
            checks["P05_closure_gt_within_tol"] = (
                result.closure_err_gt_m <= acc.square_closure_external_tol_m
            )

        summary = {
            "project": config.project,
            "environment": self.environment,
            "scenario": self.scenario_name,
            "seed": self.seed,
            "time_scale": self.time_scale,
            "reference_point": config.reference_point_name,
            "final_state": result.final_state.value,
            "success": result.success,
            "failsafe_reason": result.failsafe_reason,
            "total_duration_s": round(result.total_duration_s, 3),
            "samples_recorded": len(self._telemetry_rows),
            "events_recorded": len(self._events),
            "metrics": {
                "max_height_err_m": round(result.max_height_err_m, 4),
                "max_crosstrack_err_m": round(result.max_crosstrack_err_m, 4),
                "closure_err_est_m": round(result.closure_err_est_m, 4),
                "closure_err_gt_m": (
                    round(result.closure_err_gt_m, 4)
                    if result.closure_err_gt_m is not None
                    else None
                ),
                "max_final_zone_vz_mps": round(result.max_final_zone_vz_mps, 4),
                "vertex_hover_durations_s": {
                    k: round(v, 3) for k, v in result.vertex_hover_durations_s.items()
                },
                "vertex_hover_resets": result.vertex_hover_resets,
            },
            "acceptance_checks_p01_p06": checks,
        }
        self.summary_path.write_text(
            json.dumps(summary, indent=2, ensure_ascii=False),
            encoding="utf-8",
        )
        self._write_svg_report(config, result)
        return self.summary_path

    def _write_svg_report(self, config: MissionConfig, result: SupervisorResult) -> None:
        """Gera gráfico SVG leve (XY topo + Altura z(t)) para visualização imediata."""
        if not self._telemetry_rows:
            return

        # Subamostragem leve para manter o SVG pequeno e rápido
        stride = max(1, len(self._telemetry_rows) // 600)
        rows = self._telemetry_rows[::stride]
        gt_rows = self._gt_rows[::stride] if self._gt_rows else []

        # Painel esquerdo: XY (0..360 px) | Painel direito: Z(t) (410..920 px)
        def map_xy(x: float, y: float) -> tuple[float, float]:
            px = 60.0 + ((x + 0.4) / 2.3) * 280.0
            py = 330.0 - ((y + 0.4) / 2.3) * 280.0
            return px, py

        t_max = max(1.0, float(rows[-1]["timestamp_s"]))

        def map_tz(t: float, z: float) -> tuple[float, float]:
            px = 430.0 + (t / t_max) * 470.0
            py = 330.0 - (z / 2.3) * 280.0
            return px, py

        est_xy_pts = " ".join(f"{map_xy(r['x_m'], r['y_m'])[0]:.1f},{map_xy(r['x_m'], r['y_m'])[1]:.1f}" for r in rows)
        gt_xy_pts = " ".join(
            f"{map_xy(r['x_gt_m'], r['y_gt_m'])[0]:.1f},{map_xy(r['x_gt_m'], r['y_gt_m'])[1]:.1f}"
            for r in gt_rows
        )
        est_z_pts = " ".join(f"{map_tz(r['timestamp_s'], r['z_m'])[0]:.1f},{map_tz(r['timestamp_s'], r['z_m'])[1]:.1f}" for r in rows)
        gt_z_pts = " ".join(
            f"{map_tz(r['timestamp_s'], r['z_gt_m'])[0]:.1f},{map_tz(r['timestamp_s'], r['z_gt_m'])[1]:.1f}"
            for r in gt_rows
        )

        # Ideal square path
        sq_pts = " ".join(
            f"{map_xy(w.x_m, w.y_m)[0]:.1f},{map_xy(w.x_m, w.y_m)[1]:.1f}"
            for w in config.waypoints
        )
        y_z_nom = map_tz(0.0, config.target_altitude_m)[1]
        y_z_hi = map_tz(0.0, config.target_altitude_m + config.acceptance.altitude_z_tol_m)[1]
        y_z_lo = map_tz(0.0, config.target_altitude_m - config.acceptance.altitude_z_tol_m)[1]

        vertex_circles = []
        for w in config.waypoints[:4]:
            cx, cy = map_xy(w.x_m, w.y_m)
            r_tol = (config.acceptance.position_xy_vertex_tol_m / 2.3) * 280.0
            vertex_circles.append(
                f'<circle cx="{cx:.1f}" cy="{cy:.1f}" r="{r_tol:.1f}" fill="#dbeafe" fill-opacity="0.35" stroke="#2563eb" stroke-dasharray="4,3"/>'
                f'<circle cx="{cx:.1f}" cy="{cy:.1f}" r="3.5" fill="#1d4ed8"/>'
                f'<text x="{cx + 6:.1f}" y="{cy - 6:.1f}" font-size="11" fill="#1e3a8a" font-family="sans-serif">{w.id}</text>'
            )

        status_color = "#15803d" if result.success else "#b91c1c"
        svg = f"""<svg xmlns="http://www.w3.org/2000/svg" width="960" height="400" viewBox="0 0 960 400">
  <rect width="960" height="400" fill="#ffffff"/>
  <text x="20" y="26" font-size="15" font-weight="bold" fill="#0f172a" font-family="sans-serif">
    PSI3442 Projeto 1 — {self.scenario_name} ({self.environment}, scale={self.time_scale}x)
  </text>
  <text x="680" y="26" font-size="13" font-weight="bold" fill="{status_color}" font-family="sans-serif">
    Estado final: {result.final_state.value} | PASS={result.success}
  </text>

  <!-- Painel XY -->
  <rect x="60" y="50" width="280" height="280" fill="#f8fafc" stroke="#cbd5e1"/>
  <text x="125" y="355" font-size="12" fill="#334155" font-family="sans-serif">Trajetória XY (m) — Quadrado 1,50 m</text>
  <polyline points="{sq_pts}" fill="none" stroke="#94a3b8" stroke-width="1.5" stroke-dasharray="5,4"/>
  {''.join(vertex_circles)}
  {'<polyline points="' + gt_xy_pts + '" fill="none" stroke="#16a34a" stroke-width="1.8" opacity="0.85"/>' if gt_xy_pts else ''}
  <polyline points="{est_xy_pts}" fill="none" stroke="#2563eb" stroke-width="1.5"/>

  <!-- Painel Altura Z(t) -->
  <rect x="430" y="50" width="470" height="280" fill="#f8fafc" stroke="#cbd5e1"/>
  <rect x="430" y="{y_z_hi:.1f}" width="470" height="{(y_z_lo - y_z_hi):.1f}" fill="#dcfce7" fill-opacity="0.5"/>
  <line x1="430" y1="{y_z_nom:.1f}" x2="900" y2="{y_z_nom:.1f}" stroke="#16a34a" stroke-dasharray="5,4"/>
  <text x="436" y="{y_z_nom - 4:.1f}" font-size="10" fill="#166534" font-family="sans-serif">Alvo 1,80 m (±0,15 m)</text>
  {'<polyline points="' + gt_z_pts + '" fill="none" stroke="#16a34a" stroke-width="1.8" opacity="0.85"/>' if gt_z_pts else ''}
  <polyline points="{est_z_pts}" fill="none" stroke="#2563eb" stroke-width="1.5"/>
  <text x="580" y="355" font-size="12" fill="#334155" font-family="sans-serif">Altura z(t) ao longo de {t_max:.1f} s</text>

  <!-- Legenda -->
  <text x="60" y="384" font-size="11" fill="#2563eb" font-family="sans-serif">■ Estimado (algoritmo)</text>
  <text x="220" y="384" font-size="11" fill="#16a34a" font-family="sans-serif">■ Verdade de referência (simulador)</text>
  <text x="460" y="384" font-size="11" fill="#475569" font-family="sans-serif">
    err_z_max={result.max_height_err_m:.3f}m | err_ct_max={result.max_crosstrack_err_m:.3f}m | |vz|_toque={result.max_final_zone_vz_mps:.3f}m/s
  </text>
</svg>
"""
        self.svg_path.write_text(svg, encoding="utf-8")
