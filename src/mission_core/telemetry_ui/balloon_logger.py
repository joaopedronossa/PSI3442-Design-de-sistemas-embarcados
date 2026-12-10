"""Logger e gerador de evidências SVG do Projeto 2 (R04, R05, R08)."""

from __future__ import annotations

import csv
import json
from pathlib import Path
from typing import TYPE_CHECKING, Any

from src.adapters.common.balloon_config import BalloonMissionConfig
from src.adapters.common.types import EventRecord, Pose3D, TelemetryFrame
from src.simulator.balloon_world import BalloonScenarioConfig, BalloonWorldGroundTruth

if TYPE_CHECKING:
    from src.mission_core.supervision.balloon_supervisor import BalloonSupervisorResult


class BalloonMissionLogger:
    """Exporta telemetry.csv, events.jsonl, summary.json, ground_truth_eval.csv e mission_report.svg."""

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
        self.svg_path = self.output_dir / "mission_report.svg"

        self._telemetry_rows: list[dict[str, Any]] = []
        self._gt_rows: list[dict[str, Any]] = []
        self._events: list[dict[str, Any]] = []

    def log_event(self, event: EventRecord) -> None:
        self._events.append(event.to_dict())

    def log_step(
        self,
        timestamp_s: float,
        state: str,
        active_target_id: str | None,
        active_target_color: str | None,
        est_distance_m: float | None,
        est_uncertainty_m: float | None,
        in_5cm_band: bool,
        hold_elapsed_s: float,
        hold_resets: int,
        neutralized_count: int,
        pose: Pose3D,
        telemetry: TelemetryFrame,
        world_gt: BalloonWorldGroundTruth | None = None,
    ) -> None:
        self._telemetry_rows.append(
            {
                "timestamp_s": round(timestamp_s, 4),
                "time_scale": self.time_scale,
                "state": state,
                "active_target_id": active_target_id or "",
                "active_target_color": active_target_color or "",
                "est_distance_m": round(est_distance_m, 4) if est_distance_m is not None else "",
                "est_uncertainty_m": round(est_uncertainty_m, 4) if est_uncertainty_m is not None else "",
                "in_5cm_band": int(in_5cm_band),
                "hold_elapsed_s": round(hold_elapsed_s, 3),
                "hold_resets": hold_resets,
                "neutralized_count": neutralized_count,
                "x_m": round(pose.x_m, 4),
                "y_m": round(pose.y_m, 4),
                "z_m": round(pose.z_m, 4),
                "yaw_deg": round(pose.yaw_deg, 2),
                "battery_pct": round(telemetry.battery_pct, 2),
                "link_ok": int(telemetry.link_ok),
                "is_flying": int(telemetry.is_flying),
            }
        )
        if world_gt is not None:
            dgt = world_gt.drone_gt
            self._gt_rows.append(
                {
                    "timestamp_s": round(world_gt.timestamp_s, 4),
                    "x_gt_m": round(dgt.x_m, 4),
                    "y_gt_m": round(dgt.y_m, 4),
                    "z_gt_m": round(dgt.z_m, 4),
                    "yaw_gt_deg": round(dgt.yaw_deg, 2),
                    "nearest_target_id": world_gt.nearest_target_id or "",
                    "nearest_target_dist_gt_m": (
                        round(world_gt.nearest_target_dist_m, 4)
                        if world_gt.nearest_target_dist_m is not None
                        else ""
                    ),
                    "independent_ref_dist_m": (
                        round(world_gt.independent_ref_dist_m, 4)
                        if world_gt.independent_ref_dist_m is not None
                        else ""
                    ),
                    "nearest_non_target_dist_gt_m": (
                        round(world_gt.nearest_non_target_dist_m, 4)
                        if world_gt.nearest_non_target_dist_m is not None
                        else ""
                    ),
                    "nearest_obstacle_dist_gt_m": (
                        round(world_gt.nearest_obstacle_dist_m, 4)
                        if world_gt.nearest_obstacle_dist_m is not None
                        else ""
                    ),
                    "collision": int(world_gt.collision),
                    "non_target_intrusion": int(world_gt.non_target_intrusion),
                }
            )

    def finalize(
        self,
        result: BalloonSupervisorResult,
        config: BalloonMissionConfig,
        scenario: BalloonScenarioConfig | None = None,
    ) -> Path:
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

        summary = {
            "project": config.project,
            "environment": self.environment,
            "scenario": self.scenario_name,
            "seed": self.seed,
            "time_scale": self.time_scale,
            "target_colors": list(config.target_colors),
            "non_target_colors": list(config.non_target_colors),
            "final_state": result.final_state.value,
            "success": result.success,
            "failsafe_reason": result.failsafe_reason,
            "total_duration_s": round(result.total_duration_s, 3),
            "samples_recorded": len(self._telemetry_rows),
            "events_recorded": len(self._events),
            "metrics": {
                "targets_neutralized_count": len(result.neutralized_targets),
                "neutralized_targets": result.neutralized_targets,
                "total_hold_resets": result.total_hold_resets,
                "collisions_count": result.collisions_count,
                "non_target_intrusions_count": result.non_target_intrusions_count,
                "geofence_violations_count": result.geofence_violations_count,
                "target_detections_count": result.target_detections_count,
                "non_target_detections_count": result.non_target_detections_count,
                "min_ref_distance_m": (
                    round(result.min_ref_distance_m, 4)
                    if result.min_ref_distance_m is not None
                    else None
                ),
                "independent_validation_uncertainty_m": config.acceptance.independent_validation_uncertainty_m,
                "mean_estimation_error_m": (
                    round(result.mean_estimation_error_m, 4)
                    if result.mean_estimation_error_m is not None
                    else None
                ),
                "max_estimation_error_m": (
                    round(result.max_estimation_error_m, 4)
                    if result.max_estimation_error_m is not None
                    else None
                ),
                "touchdown_confirmed": result.touchdown_confirmed,
            },
        }
        self.summary_path.write_text(
            json.dumps(summary, indent=2, ensure_ascii=False),
            encoding="utf-8",
        )
        self._write_svg_report(result, config, scenario)
        return self.summary_path

    def _write_svg_report(
        self,
        result: BalloonSupervisorResult,
        config: BalloonMissionConfig,
        scenario: BalloonScenarioConfig | None,
    ) -> None:
        if not self._telemetry_rows:
            return

        stride = max(1, len(self._telemetry_rows) // 700)
        rows = self._telemetry_rows[::stride]
        gt_rows = self._gt_rows[::stride] if self._gt_rows else []

        gf = config.safety.geofence
        span_x = max(1.0, gf.x_max - gf.x_min)
        span_y = max(1.0, gf.y_max - gf.y_min)

        def map_xy(x: float, y: float) -> tuple[float, float]:
            px = 45.0 + ((x - gf.x_min) / span_x) * 320.0
            py = 335.0 - ((y - gf.y_min) / span_y) * 280.0
            return px, py

        t_max = max(1.0, float(rows[-1]["timestamp_s"]))

        def map_td(t: float, d: float) -> tuple[float, float]:
            px = 430.0 + (t / t_max) * 490.0
            d_clamped = max(0.0, min(0.50, d))
            py = 335.0 - (d_clamped / 0.50) * 280.0
            return px, py

        est_xy = " ".join(
            f"{map_xy(float(r['x_m']), float(r['y_m']))[0]:.1f},{map_xy(float(r['x_m']), float(r['y_m']))[1]:.1f}"
            for r in rows
        )
        gt_xy = " ".join(
            f"{map_xy(float(r['x_gt_m']), float(r['y_gt_m']))[0]:.1f},{map_xy(float(r['x_gt_m']), float(r['y_gt_m']))[1]:.1f}"
            for r in gt_rows
        )

        # Curva de distância estimada e real ao alvo (zoom 0..0,50 m)
        est_d_pts = " ".join(
            f"{map_td(float(r['timestamp_s']), float(r['est_distance_m']))[0]:.1f},"
            f"{map_td(float(r['timestamp_s']), float(r['est_distance_m']))[1]:.1f}"
            for r in rows
            if r["est_distance_m"] != ""
        )
        gt_d_pts = " ".join(
            f"{map_td(float(r['timestamp_s']), float(r['nearest_target_dist_gt_m']))[0]:.1f},"
            f"{map_td(float(r['timestamp_s']), float(r['nearest_target_dist_gt_m']))[1]:.1f}"
            for r in gt_rows
            if r["nearest_target_dist_gt_m"] != ""
        )

        obs_svg = []
        bal_svg = []
        color_hex = {"red": "#dc2626", "yellow": "#eab308", "blue": "#2563eb", "green": "#16a34a"}
        if scenario is not None:
            for obs in scenario.obstacles:
                x0, y1 = map_xy(obs.x_min, obs.y_min)
                x1, y0 = map_xy(obs.x_max, obs.y_max)
                obs_svg.append(
                    f'<rect x="{x0:.1f}" y="{y0:.1f}" width="{max(2.0, x1 - x0):.1f}" '
                    f'height="{max(2.0, y1 - y0):.1f}" fill="#64748b" fill-opacity="0.65" stroke="#334155"/>'
                )
            for b in scenario.balloons:
                bx, by = map_xy(b.x_m, b.y_m)
                is_tgt = b.color in config.target_colors
                col = color_hex.get(b.color, "#6b7280")
                stroke = "#0f172a" if is_tgt else "#94a3b8"
                bal_svg.append(
                    f'<circle cx="{bx:.1f}" cy="{by:.1f}" r="7.5" fill="{col}" stroke="{stroke}" stroke-width="1.6"/>'
                    f'<text x="{bx + 9:.1f}" y="{by + 4:.1f}" font-size="10" fill="#0f172a" font-family="sans-serif">{b.id}</text>'
                )

        y_5cm = map_td(0.0, config.acceptance.hold_max_distance_m)[1]
        y_0cm = map_td(0.0, 0.0)[1]
        status_color = "#15803d" if result.success else "#b91c1c"

        svg = f"""<svg xmlns="http://www.w3.org/2000/svg" width="960" height="410" viewBox="0 0 960 410">
  <rect width="960" height="410" fill="#ffffff"/>
  <text x="20" y="26" font-size="15" font-weight="bold" fill="#0f172a" font-family="sans-serif">
    PSI3442 Projeto 2 — {self.scenario_name} ({self.environment}, scale={self.time_scale}x)
  </text>
  <text x="640" y="26" font-size="13" font-weight="bold" fill="{status_color}" font-family="sans-serif">
    {result.final_state.value} | Alvos={len(result.neutralized_targets)} | Colisões={result.collisions_count}
  </text>

  <!-- Painel XY da sala -->
  <rect x="45" y="55" width="320" height="280" fill="#f8fafc" stroke="#cbd5e1"/>
  {''.join(obs_svg)}
  {''.join(bal_svg)}
  {'<polyline points="' + gt_xy + '" fill="none" stroke="#16a34a" stroke-width="1.6" opacity="0.8"/>' if gt_xy else ''}
  <polyline points="{est_xy}" fill="none" stroke="#2563eb" stroke-width="1.4"/>
  <text x="115" y="360" font-size="12" fill="#334155" font-family="sans-serif">Mapa XY da Sala (m)</text>

  <!-- Painel Distância d(t) -->
  <rect x="430" y="55" width="490" height="280" fill="#f8fafc" stroke="#cbd5e1"/>
  <rect x="430" y="{y_5cm:.1f}" width="490" height="{(y_0cm - y_5cm):.1f}" fill="#bbf7d0" fill-opacity="0.75"/>
  <line x1="430" y1="{y_5cm:.1f}" x2="920" y2="{y_5cm:.1f}" stroke="#15803d" stroke-dasharray="5,4"/>
  <text x="436" y="{y_5cm - 5:.1f}" font-size="10" fill="#166534" font-family="sans-serif">Faixa válida R04: 0 &lt; d ≤ 0,05 m (60 s contínuos)</text>
  {'<polyline points="' + gt_d_pts + '" fill="none" stroke="#16a34a" stroke-width="1.6" opacity="0.85"/>' if gt_d_pts else ''}
  {'<polyline points="' + est_d_pts + '" fill="none" stroke="#2563eb" stroke-width="1.4"/>' if est_d_pts else ''}
  <text x="580" y="360" font-size="12" fill="#334155" font-family="sans-serif">Distância superfície→hélices d(t) (0..0,50 m)</text>

  <text x="45" y="392" font-size="11" fill="#2563eb" font-family="sans-serif">■ Estimado (câmera)</text>
  <text x="200" y="392" font-size="11" fill="#16a34a" font-family="sans-serif">■ Verdade de referência</text>
  <text x="380" y="392" font-size="11" fill="#475569" font-family="sans-serif">
    resets={result.total_hold_resets} | intrusões_não_alvo={result.non_target_intrusions_count} | err_est_med={f'{result.mean_estimation_error_m:.3f}m' if result.mean_estimation_error_m is not None else 'N/D'}
  </text>
</svg>
"""
        self.svg_path.write_text(svg, encoding="utf-8")
