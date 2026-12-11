"""Máquina de estados (FSM) autônoma do Projeto 2 — Identificação e Destruição Virtual de Balões.

Reutiliza diretamente do Projeto 1:
- `DroneAdapter` (simulador 3D ou DjiBridgeAdapter real)
- `IndoorStateEstimator` (pose indoor ENU sem GNSS)
- `PositionVelocityController` (decolagem, retorno/recuo e pouso suave em 2 etapas)
- Política de segurança indoor (sem GNSS RTH, failsafe por link/bateria/geofence/timeout)

Estados modelados (aderentes à `MaquinaEstadosProjeto2` do SysML Nível 1):
- INIT
- TAKEOFF
- SEARCH
- SELECT_TARGET
- APPROACH
- HOLD_5CM
- RETREAT
- RECOVERY
- SAFE_LAND
- DONE
- FAILSAFE
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from enum import Enum
from typing import Any

import numpy as np

from src.adapters.common.balloon_config import BalloonMissionConfig
from src.adapters.common.drone_adapter import DroneAdapter
from src.adapters.common.types import EventRecord, Pose3D, VelocityCommand
from src.mission_core.control.flight_controller import PositionVelocityController
from src.mission_core.estimation.distance_estimator import (
    BalloonDistanceEstimator,
    EstimatedBalloonObservation,
    TrackedBalloon,
)
from src.mission_core.estimation.state_estimator import IndoorStateEstimator, wrap_angle_deg
from src.mission_core.perception.balloon_detector import BalloonDetector, decode_jpeg_to_rgb
from src.mission_core.planning.balloon_planner import (
    BalloonMissionPlanner,
    StaticObstacleBox,
)
from src.mission_core.telemetry_ui.balloon_logger import BalloonMissionLogger
from src.mission_core.telemetry_ui.live_dashboard import LiveMissionDashboard
from src.simulator.balloon_world import BalloonScenarioConfig, BalloonWorldGroundTruth


class BalloonMissionState(str, Enum):
    INIT = "INIT"
    TAKEOFF = "TAKEOFF"
    SEARCH = "SEARCH"
    SELECT_TARGET = "SELECT_TARGET"
    APPROACH = "APPROACH"
    HOLD_5CM = "HOLD_5CM"
    RETREAT = "RETREAT"
    RECOVERY = "RECOVERY"
    SAFE_LAND = "SAFE_LAND"
    DONE = "DONE"
    FAILSAFE = "FAILSAFE"


@dataclass
class BalloonSupervisorResult:
    final_state: BalloonMissionState
    success: bool
    failsafe_reason: str | None
    total_duration_s: float
    neutralized_targets: list[dict[str, Any]] = field(default_factory=list)
    total_hold_resets: int = 0
    collisions_count: int = 0
    non_target_intrusions_count: int = 0
    geofence_violations_count: int = 0
    target_detections_count: int = 0
    non_target_detections_count: int = 0
    min_ref_distance_m: float | None = None
    mean_estimation_error_m: float | None = None
    max_estimation_error_m: float | None = None
    touchdown_confirmed: bool = False
    summary_path: str | None = None


class BalloonMissionSupervisor:
    """Supervisiona a missão autônoma dos balões (R01–R09) em malha fechada."""

    def __init__(
        self,
        config: BalloonMissionConfig,
        adapter: DroneAdapter,
        logger: BalloonMissionLogger,
        static_obstacles: tuple[StaticObstacleBox, ...] = (),
        dashboard: LiveMissionDashboard | None = None,
        scenario_for_report: BalloonScenarioConfig | None = None,
        auto_diameter_enabled: bool = False,
    ) -> None:
        self.config = config
        self.adapter = adapter
        self.logger = logger
        self.dashboard = dashboard
        self.scenario_for_report = scenario_for_report

        # Reutilização 100% do núcleo do Projeto 1
        self.estimator = IndoorStateEstimator(resting_offset_m=config.resting_offset_m)
        self.controller = PositionVelocityController(config.control)

        # Módulos específicos do Projeto 2
        self.detector = BalloonDetector(
            color_profiles=config.color_profiles,
            target_colors=config.target_colors,
        )
        self.dist_estimator = BalloonDistanceEstimator(
            config=config,
            auto_diameter_enabled=auto_diameter_enabled,
        )
        self.planner = BalloonMissionPlanner(config=config, static_obstacles=static_obstacles)

        self.state: BalloonMissionState = BalloonMissionState.INIT
        self._state_entered_s: float = 0.0
        self._last_cmd: VelocityCommand = VelocityCommand()

        self._active_track_id: str | None = None
        self._hold_elapsed_s: float = 0.0
        self._hold_started_s: float | None = None
        self._hold_min_d_m: float | None = None
        self._hold_max_d_m: float | None = None
        self._total_hold_resets: int = 0
        self._retreat_target: tuple[float, float, float] = (0.0, 0.0, config.search.search_altitude_m)
        self._lost_frames_s: float = 0.0

        self._link_lost_since_s: float | None = None
        self._auto_land_sent: bool = False
        self._abort_requested: bool = False
        self._failsafe_reason: str | None = None
        self._touchdown_confirmed: bool = False

        # Métricas de auditoria (R04, R06, Seção 7)
        self._neutralized_records: list[dict[str, Any]] = []
        self._collisions_count: int = 0
        self._non_target_intrusions_count: int = 0
        self._geofence_violations_count: int = 0
        self._target_detections_count: int = 0
        self._non_target_detections_count: int = 0
        self._min_ref_distance_m: float | None = None
        self._est_errors_m: list[float] = []
        self._in_collision_prev: bool = False
        self._in_nt_intrusion_prev: bool = False
        self._last_rgb_id: int | None = None
        self._cached_matched_obs: list[tuple[TrackedBalloon, EstimatedBalloonObservation]] = []

    def request_abort(self, reason: str = "OPERATOR_ABORT") -> None:
        self._abort_requested = True
        self._failsafe_reason = reason

    def _emit_event(
        self,
        t_s: float,
        event_type: str,
        message: str,
        details: dict[str, Any] | None = None,
    ) -> None:
        ev = EventRecord(
            timestamp_s=t_s,
            event_type=event_type,
            state=self.state.value,
            message=message,
            details=details or {},
        )
        self.logger.log_event(ev)
        if self.dashboard is not None:
            self.dashboard.push_event(f"[{t_s:6.1f}s] {event_type}: {message}")

    def _transition(self, new_state: BalloonMissionState, t_s: float, reason: str) -> None:
        old = self.state
        self.state = new_state
        self._state_entered_s = t_s
        self._lost_frames_s = 0.0
        if new_state in (BalloonMissionState.HOLD_5CM, BalloonMissionState.SAFE_LAND, BalloonMissionState.FAILSAFE):
            self.controller.reset_integrators()
        self._emit_event(
            t_s,
            "STATE_TRANSITION",
            f"{old.value} -> {new_state.value}: {reason}",
            {"from": old.value, "to": new_state.value, "reason": reason},
        )

    def _enter_failsafe(self, t_s: float, reason: str) -> None:
        if self.state in (BalloonMissionState.FAILSAFE, BalloonMissionState.DONE):
            return
        self._failsafe_reason = reason
        self._auto_land_sent = False
        self._emit_event(
            t_s,
            "FAILSAFE_TRIGGERED",
            f"Failsafe indoor acionado: {reason}",
            {"reason": reason, "use_gnss_rth": False},
        )
        self._transition(BalloonMissionState.FAILSAFE, t_s, reason)

    def _send_cmd(self, cmd: VelocityCommand) -> None:
        self._last_cmd = cmd
        self.adapter.send_velocity(cmd)

    def _get_camera_rgb(self) -> np.ndarray | None:
        """Obtém quadro RGB da câmera do adaptador (simulado ou JPEG do Android MSDK v5)."""
        if hasattr(self.adapter, "get_camera_rgb"):
            return self.adapter.get_camera_rgb()  # type: ignore[no-any-return]
        if hasattr(self.adapter, "get_latest_camera_frame"):
            pkt = self.adapter.get_latest_camera_frame()
            if pkt is not None and pkt.payload:
                return decode_jpeg_to_rgb(pkt.payload)
        return None

    def _get_world_gt(self) -> BalloonWorldGroundTruth | None:
        """Exclusivamente para auditoria pós-voo (jamais fornecido ao detector/planejador — R05)."""
        if hasattr(self.adapter, "get_world_ground_truth_for_eval"):
            return self.adapter.get_world_ground_truth_for_eval()  # type: ignore[no-any-return]
        return None

    def _reset_hold_timer(self, t_s: float, track: TrackedBalloon | None, reason: str) -> None:
        if self._hold_elapsed_s > 0.0:
            lost = self._hold_elapsed_s
            self._total_hold_resets += 1
            if track is not None:
                track.hold_resets += 1
            self._emit_event(
                t_s,
                "HOLD_TIMER_RESET",
                f"Contagem de 60 s reiniciada após {lost:.2f} s ({reason})",
                {
                    "track_id": track.track_id if track else None,
                    "color": track.color if track else None,
                    "lost_duration_s": round(lost, 3),
                    "reason": reason,
                },
            )
        self._hold_elapsed_s = 0.0
        self._hold_started_s = None
        self._hold_min_d_m = None
        self._hold_max_d_m = None

    def run(self) -> BalloonSupervisorResult:
        dt_s = 1.0 / self.config.control.loop_rate_hz
        saf = self.config.safety
        acc = self.config.acceptance
        cam_cfg = self.config.camera

        if self.dashboard is not None:
            self.dashboard.start()

        self.adapter.connect()
        if hasattr(self.adapter, "set_camera_stream"):
            self.adapter.set_camera_stream(
                enabled=True,
                target_fps=cam_cfg.target_fps,
                jpeg_quality=cam_cfg.jpeg_quality,
            )

        try:
            telem = self.adapter.get_telemetry()
            t0 = telem.timestamp_s
            pose = self.estimator.reset(telem)
            self._state_entered_s = t0

            self._emit_event(
                t0,
                "MISSION_START",
                f"Início da missão {self.config.project} ({self.adapter.environment_name})",
                {
                    "environment": self.adapter.environment_name,
                    "time_scale": self.adapter.time_scale,
                    "target_colors": list(self.config.target_colors),
                    "use_gnss_rth": saf.use_gnss_rth,
                },
            )

            if not telem.link_ok:
                self._enter_failsafe(t0, "PREFLIGHT_NO_LINK")
            elif telem.battery_pct < saf.min_battery_takeoff_pct:
                self._enter_failsafe(t0, f"PREFLIGHT_LOW_BATTERY_{telem.battery_pct:.1f}pct")
            else:
                self.adapter.takeoff()
                self._transition(
                    BalloonMissionState.TAKEOFF,
                    t0,
                    f"Preflight OK; decolando até {self.config.search.search_altitude_m:.2f} m",
                )

            while self.state != BalloonMissionState.DONE:
                telem = self.adapter.get_telemetry()
                t_now = telem.timestamp_s
                if (t_now - t0) > self.config.max_mission_duration_s:
                    self._enter_failsafe(t_now, "MAX_MISSION_TIME_EXCEEDED")

                pose = self.estimator.update(telem, self._last_cmd)
                world_gt = self._get_world_gt()

                # --- Auditoria pós-voo isolada (R05: nunca altera decisão do detector/planejador) ---
                if world_gt is not None:
                    if world_gt.collision and not self._in_collision_prev:
                        self._collisions_count += 1
                        self._emit_event(
                            t_now,
                            "COLLISION_DETECTED",
                            f"Colisão registrada: {world_gt.collision_reason}",
                            {"reason": world_gt.collision_reason},
                        )
                    self._in_collision_prev = world_gt.collision

                    if world_gt.non_target_intrusion and not self._in_nt_intrusion_prev:
                        self._non_target_intrusions_count += 1
                        self._emit_event(
                            t_now,
                            "NON_TARGET_INTRUSION",
                            f"Aproximação indevida a não-alvo {world_gt.nearest_non_target_id} "
                            f"({world_gt.nearest_non_target_dist_m:.3f} m)",
                            {
                                "balloon_id": world_gt.nearest_non_target_id,
                                "distance_m": world_gt.nearest_non_target_dist_m,
                            },
                        )
                    self._in_nt_intrusion_prev = world_gt.non_target_intrusion

                    if world_gt.independent_ref_dist_m is not None:
                        if (
                            self._min_ref_distance_m is None
                            or world_gt.independent_ref_dist_m < self._min_ref_distance_m
                        ):
                            self._min_ref_distance_m = world_gt.independent_ref_dist_m

                # --- Monitoramento de enlace e segurança global (R07) ---
                if not telem.link_ok:
                    if self._link_lost_since_s is None:
                        self._link_lost_since_s = t_now
                    elif (t_now - self._link_lost_since_s) >= saf.telemetry_timeout_s:
                        self._enter_failsafe(t_now, "TELEMETRY_LINK_TIMEOUT")
                else:
                    self._link_lost_since_s = None

                if self.state not in (
                    BalloonMissionState.INIT,
                    BalloonMissionState.DONE,
                    BalloonMissionState.FAILSAFE,
                    BalloonMissionState.SAFE_LAND,
                ):
                    if self._abort_requested:
                        self._enter_failsafe(t_now, self._failsafe_reason or "OPERATOR_ABORT")
                    elif telem.battery_pct <= saf.failsafe_battery_land_pct:
                        self._enter_failsafe(t_now, f"LOW_BATTERY_{telem.battery_pct:.1f}pct")
                    elif not saf.geofence.contains(pose.x_m, pose.y_m, pose.z_m):
                        self._geofence_violations_count += 1
                        self._enter_failsafe(
                            t_now,
                            f"GEOFENCE_BREACH_({pose.x_m:.2f},{pose.y_m:.2f},{pose.z_m:.2f})",
                        )

                # --- Percepção e estimação a partir da câmera (F1 -> F2 -> F3) ---
                rgb = self._get_camera_rgb() if telem.link_ok else None
                matched_obs: list[tuple[TrackedBalloon, EstimatedBalloonObservation]] = []
                if rgb is not None:
                    rgb_id = id(rgb)
                    if rgb_id == self._last_rgb_id:
                        matched_obs = self._cached_matched_obs
                    else:
                        self._last_rgb_id = rgb_id
                        detections = self.detector.detect(rgb)
                        for d in detections:
                            if d.is_target:
                                self._target_detections_count += 1
                            else:
                                self._non_target_detections_count += 1
                        matched_obs = self.dist_estimator.update_tracks(
                            detections=detections,
                            pose=pose,
                            yaw0_deg=self.estimator.yaw0_deg,
                            timestamp_s=t_now,
                        )
                        self._cached_matched_obs = matched_obs
                else:
                    self._last_rgb_id = None
                    self._cached_matched_obs = []

                active_track = (
                    self.dist_estimator.tracks.get(self._active_track_id)
                    if self._active_track_id
                    else None
                )
                active_obs: EstimatedBalloonObservation | None = None
                for tr, obs in matched_obs:
                    if tr.estimated_diameter_m is not None and not tr.diameter_calibrated_logged:
                        tr.diameter_calibrated_logged = True
                        self._emit_event(
                            t_now,
                            "BALLOON_DIAMETER_CALIBRATED",
                            f"Diâmetro de {tr.track_id} auto-calibrado por paralaxe: "
                            f"{tr.estimated_diameter_m:.3f} m (nominal={self.config.nominal_balloon_diameter_m:.3f} m)",
                            {
                                "track_id": tr.track_id,
                                "estimated_diameter_m": round(tr.estimated_diameter_m, 4),
                                "nominal_diameter_m": self.config.nominal_balloon_diameter_m,
                            },
                        )
                    if active_track is not None and tr.track_id == active_track.track_id:
                        active_obs = obs
                        break

                est_dist_now = active_obs.surface_distance_m if active_obs is not None else None
                est_unc_now = active_obs.uncertainty_m if active_obs is not None else 0.0

                # Registra erro de estimação (est vs GT) apenas quando próximo (< 0,30 m) para auditoria R05
                if (
                    est_dist_now is not None
                    and world_gt is not None
                    and world_gt.nearest_target_dist_m is not None
                    and world_gt.nearest_target_dist_m <= 0.30
                ):
                    self._est_errors_m.append(abs(est_dist_now - world_gt.nearest_target_dist_m))

                in_5cm_band = False
                # Evita tanto balões não alvo quanto balões-alvo já concluídos (R06)
                avoid_balloons = (
                    self.dist_estimator.get_non_targets()
                    + self.dist_estimator.get_neutralized_targets()
                )

                # --- Execução da Máquina de Estados (Projeto 2) ---
                if self.state == BalloonMissionState.TAKEOFF:
                    target_z = self.config.search.search_altitude_m
                    cmd = self.controller.compute_position_command(
                        pose=pose,
                        target_x=0.0,
                        target_y=0.0,
                        target_z=target_z,
                        yaw0_deg=self.estimator.yaw0_deg,
                        dt_s=dt_s,
                        hover_mode=False,
                    )
                    self._send_cmd(cmd)
                    if abs(pose.z_m - target_z) <= 0.12 and abs(pose.vz_mps) <= 0.12:
                        self.planner.reset_search()
                        self._transition(
                            BalloonMissionState.SEARCH,
                            t_now,
                            f"Altura de busca {target_z:.2f} m atingida; iniciando varredura",
                        )
                    elif (t_now - self._state_entered_s) > saf.takeoff_timeout_s:
                        self._enter_failsafe(t_now, "TAKEOFF_TIMEOUT")

                elif self.state == BalloonMissionState.SEARCH:
                    candidates = self.dist_estimator.get_active_targets(now_s=t_now, max_age_s=0.6)
                    if candidates:
                        self._transition(
                            BalloonMissionState.SELECT_TARGET,
                            t_now,
                            f"{len(candidates)} balão(ões)-alvo detectado(s)",
                        )
                    elif self.planner.search_exhausted:
                        self._auto_land_sent = False
                        self._transition(
                            BalloonMissionState.SAFE_LAND,
                            t_now,
                            f"Varredura concluída sem novos alvos (concluídos={len(self._neutralized_records)})",
                        )
                    else:
                        cmd, _ = self.planner.compute_search_step(
                            pose=pose,
                            yaw0_deg=self.estimator.yaw0_deg,
                            dt_s=dt_s,
                            non_targets=avoid_balloons,
                        )
                        self._send_cmd(cmd)

                elif self.state == BalloonMissionState.SELECT_TARGET:
                    chosen = self.planner.select_next_target(
                        pose,
                        self.dist_estimator.get_active_targets(now_s=t_now, max_age_s=0.6),
                    )
                    if chosen is None:
                        self._transition(
                            BalloonMissionState.SEARCH,
                            t_now,
                            "Nenhum alvo pendente após filtro de duplicidade",
                        )
                    else:
                        self._active_track_id = chosen.track_id
                        self._hold_elapsed_s = 0.0
                        self._hold_started_s = None
                        self._emit_event(
                            t_now,
                            "TARGET_SELECTED",
                            f"Alvo selecionado: {chosen.track_id} (cor={chosen.color}, d_est={chosen.last_surface_distance_m:.3f} m)",
                            {
                                "track_id": chosen.track_id,
                                "color": chosen.color,
                                "x_est_m": round(chosen.x_m, 3),
                                "y_est_m": round(chosen.y_m, 3),
                                "z_est_m": round(chosen.z_m, 3),
                            },
                        )
                        self._transition(
                            BalloonMissionState.APPROACH,
                            t_now,
                            f"Aproximando de {chosen.track_id}",
                        )

                elif self.state == BalloonMissionState.APPROACH:
                    if active_track is None:
                        self._transition(BalloonMissionState.SEARCH, t_now, "Trilho ativo indisponível")
                    elif active_obs is None:
                        self._lost_frames_s += dt_s
                        self._send_cmd(VelocityCommand(0.0, 0.0, 0.0, 0.0))
                        if self._lost_frames_s >= 0.45:
                            self._transition(
                                BalloonMissionState.RECOVERY,
                                t_now,
                                f"Perda de detecção durante aproximação a {active_track.track_id}",
                            )
                    else:
                        self._lost_frames_s = 0.0
                        cmd = self.planner.compute_visual_approach_command(
                            pose=pose,
                            yaw0_deg=self.estimator.yaw0_deg,
                            obs=active_obs,
                            non_targets=avoid_balloons,
                            hold_mode=False,
                            balloon_diameter_m=active_track.estimated_diameter_m,
                        )
                        self._send_cmd(cmd)

                        if (
                            acc.hold_min_distance_m
                            < active_obs.surface_distance_m
                            <= acc.hold_max_distance_m
                            and abs(active_obs.bearing_yaw_err_deg) <= 12.0
                        ):
                            self._hold_elapsed_s = 0.0
                            self._hold_started_s = t_now
                            self._hold_min_d_m = active_obs.surface_distance_m
                            self._hold_max_d_m = active_obs.surface_distance_m
                            self._emit_event(
                                t_now,
                                "HOLD_5CM_ENTERED",
                                f"Entrou na faixa 0 < d <= 0,05 m junto a {active_track.track_id} "
                                f"(d_est={active_obs.surface_distance_m:.3f} ± {active_obs.uncertainty_m:.3f} m)",
                                {
                                    "track_id": active_track.track_id,
                                    "color": active_track.color,
                                    "d_est_m": round(active_obs.surface_distance_m, 4),
                                    "uncertainty_m": round(active_obs.uncertainty_m, 4),
                                },
                            )
                            self._transition(
                                BalloonMissionState.HOLD_5CM,
                                t_now,
                                f"Iniciando permanência de {acc.hold_duration_s:.0f} s em {active_track.track_id}",
                            )
                        elif (t_now - self._state_entered_s) > 45.0:
                            self._transition(
                                BalloonMissionState.RECOVERY,
                                t_now,
                                f"Timeout na aproximação a {active_track.track_id}",
                            )

                elif self.state == BalloonMissionState.HOLD_5CM:
                    if active_track is None:
                        self._transition(BalloonMissionState.SEARCH, t_now, "Trilho ativo perdido")
                    elif active_obs is None:
                        self._lost_frames_s += dt_s
                        self._send_cmd(VelocityCommand(0.0, 0.0, 0.0, 0.0))
                        # Se perder confirmação do alvo (> 0,25 s), reinicia contagem e entra em RECOVERY (R04/R07)
                        if self._lost_frames_s >= 0.25:
                            self._reset_hold_timer(t_now, active_track, "DETECTION_LOST")
                            self._transition(
                                BalloonMissionState.RECOVERY,
                                t_now,
                                f"Perda de detecção em HOLD_5CM de {active_track.track_id}",
                            )
                    else:
                        self._lost_frames_s = 0.0
                        cmd = self.planner.compute_visual_approach_command(
                            pose=pose,
                            yaw0_deg=self.estimator.yaw0_deg,
                            obs=active_obs,
                            non_targets=avoid_balloons,
                            hold_mode=True,
                            balloon_diameter_m=active_track.estimated_diameter_m,
                        )
                        self._send_cmd(cmd)

                        d_now = active_obs.surface_distance_m
                        in_5cm_band = (
                            acc.hold_min_distance_m < d_now <= acc.hold_max_distance_m
                            and not self._in_collision_prev
                        )

                        if in_5cm_band:
                            if self._hold_started_s is None:
                                self._hold_started_s = t_now
                            self._hold_elapsed_s += dt_s
                            self._hold_min_d_m = (
                                d_now if self._hold_min_d_m is None else min(self._hold_min_d_m, d_now)
                            )
                            self._hold_max_d_m = (
                                d_now if self._hold_max_d_m is None else max(self._hold_max_d_m, d_now)
                            )
                        else:
                            if acc.reset_hold_timer_on_violation:
                                reason = "COLLISION" if self._in_collision_prev else f"OUT_OF_BAND_d={d_now:.3f}m"
                                self._reset_hold_timer(t_now, active_track, reason)
                            if d_now > (acc.hold_max_distance_m + 0.04):
                                self._transition(
                                    BalloonMissionState.APPROACH,
                                    t_now,
                                    f"Saiu da faixa de 5 cm (d={d_now:.3f} m); reaproximando",
                                )

                        if self._hold_elapsed_s >= acc.hold_duration_s:
                            active_track.neutralized = True
                            active_track.neutralized_at_s = t_now
                            active_track.continuous_hold_s = self._hold_elapsed_s

                            rec = {
                                "track_id": active_track.track_id,
                                "color": active_track.color,
                                "start_s": round(self._hold_started_s or t_now, 3),
                                "completed_s": round(t_now, 3),
                                "continuous_duration_s": round(self._hold_elapsed_s, 3),
                                "resets": active_track.hold_resets,
                                "min_est_distance_m": round(self._hold_min_d_m or d_now, 4),
                                "max_est_distance_m": round(self._hold_max_d_m or d_now, 4),
                                "last_uncertainty_m": round(active_obs.uncertainty_m, 4),
                                "position_est_m": [
                                    round(active_track.x_m, 3),
                                    round(active_track.y_m, 3),
                                    round(active_track.z_m, 3),
                                ],
                            }
                            self._neutralized_records.append(rec)
                            self._emit_event(
                                t_now,
                                "BALLOON_NEUTRALIZED",
                                f"Balão {active_track.track_id} ({active_track.color}) destruído virtualmente "
                                f"após {self._hold_elapsed_s:.2f} s contínuos em 0 < d <= 0,05 m",
                                rec,
                            )
                            self._active_track_id = None
                            self._hold_elapsed_s = 0.0
                            self._retreat_target = self.planner.compute_retreat_point(
                                pose, self.estimator.yaw0_deg
                            )
                            self._transition(
                                BalloonMissionState.RETREAT,
                                t_now,
                                "Afastando-se com segurança do balão concluído",
                            )

                elif self.state == BalloonMissionState.RETREAT:
                    rx, ry, rz = self._retreat_target
                    cmd = self.controller.compute_position_command(
                        pose=pose,
                        target_x=rx,
                        target_y=ry,
                        target_z=rz,
                        yaw0_deg=self.estimator.yaw0_deg,
                        dt_s=dt_s,
                        hover_mode=False,
                    )
                    self._send_cmd(cmd)
                    if math.hypot(pose.x_m - rx, pose.y_m - ry) <= 0.14 or (t_now - self._state_entered_s) > 6.0:
                        self.planner.reset_search()
                        self._transition(
                            BalloonMissionState.SEARCH,
                            t_now,
                            "Afastamento concluído; buscando próximo alvo",
                        )

                elif self.state == BalloonMissionState.RECOVERY:
                    # Segurança física: recua suavemente (~22 cm) nos primeiros 1,4 s antes de
                    # oscilar o yaw, evitando que o giro das hélices toque no balão próximo!
                    elapsed = t_now - self._state_entered_s
                    if elapsed < 1.4:
                        self._send_cmd(VelocityCommand(-0.16, 0.0, 0.0, 0.0))
                    else:
                        scan_yaw_rate = 14.0 if math.sin((elapsed - 1.4) * 1.2) >= 0.0 else -14.0
                        self._send_cmd(VelocityCommand(0.0, 0.0, 0.0, scan_yaw_rate))

                    if active_obs is not None and active_track is not None:
                        self._emit_event(
                            t_now,
                            "DETECTION_RECOVERED",
                            f"Alvo {active_track.track_id} readquirido após {elapsed:.2f} s",
                            {"track_id": active_track.track_id, "elapsed_s": round(elapsed, 3)},
                        )
                        self._transition(
                            BalloonMissionState.APPROACH,
                            t_now,
                            f"Retomando aproximação a {active_track.track_id}",
                        )
                    elif elapsed >= self.config.search.recovery_timeout_s:
                        if self._active_track_id is not None:
                            self.dist_estimator.discard_track(self._active_track_id)
                        self._active_track_id = None
                        self._transition(
                            BalloonMissionState.SEARCH,
                            t_now,
                            "Tempo de recuperação esgotado; descartando trilho perdido e retomando busca",
                        )

                elif self.state == BalloonMissionState.SAFE_LAND:
                    if not telem.is_flying and not telem.motors_on:
                        self._touchdown_confirmed = True
                        self._emit_event(
                            t_now,
                            "LANDING_CONFIRMED",
                            "Pouso suave indoor confirmado por telemetria",
                        )
                        self._transition(BalloonMissionState.DONE, t_now, "Missão Projeto 2 concluída")
                    else:
                        if pose.z_m <= self.config.control.auto_land_trigger_z_m:
                            if not self._auto_land_sent:
                                self.adapter.land()
                                self._auto_land_sent = True
                                self._emit_event(t_now, "AUTO_LAND_TRIGGERED", "Toque final acionado")
                        else:
                            cmd = self.controller.compute_soft_landing_command(
                                pose=pose,
                                target_x=pose.x_m,
                                target_y=pose.y_m,
                                yaw0_deg=self.estimator.yaw0_deg,
                                hold_xy=False,
                            )
                            self._send_cmd(cmd)
                        if (t_now - self._state_entered_s) > saf.landing_timeout_s:
                            self._enter_failsafe(t_now, "LANDING_TIMEOUT")

                elif self.state == BalloonMissionState.FAILSAFE:
                    if not telem.is_flying and not telem.motors_on:
                        self._touchdown_confirmed = True
                        self._emit_event(
                            t_now,
                            "FAILSAFE_LANDING_CONFIRMED",
                            f"Pouso seguro de FAILSAFE concluído ({self._failsafe_reason})",
                        )
                        break

                    if not telem.link_ok:
                        self._last_cmd = VelocityCommand(0.0, 0.0, 0.0, 0.0)
                    else:
                        if pose.z_m <= self.config.control.auto_land_trigger_z_m:
                            if not self._auto_land_sent:
                                self.adapter.land()
                                self._auto_land_sent = True
                        else:
                            cmd = self.controller.compute_soft_landing_command(
                                pose=pose,
                                target_x=pose.x_m,
                                target_y=pose.y_m,
                                yaw0_deg=self.estimator.yaw0_deg,
                                hold_xy=False,
                            )
                            self._send_cmd(cmd)

                    if (t_now - self._state_entered_s) > (saf.landing_timeout_s + 15.0):
                        break

                # --- Registro e observabilidade (F7 — R08) ---
                self.logger.log_step(
                    timestamp_s=t_now,
                    state=self.state.value,
                    active_target_id=active_track.track_id if active_track else None,
                    active_target_color=active_track.color if active_track else None,
                    est_distance_m=est_dist_now,
                    est_uncertainty_m=est_unc_now if est_dist_now is not None else None,
                    in_5cm_band=in_5cm_band,
                    hold_elapsed_s=self._hold_elapsed_s,
                    hold_resets=self._total_hold_resets,
                    neutralized_count=len(self._neutralized_records),
                    pose=pose,
                    telemetry=telem,
                    world_gt=world_gt,
                )
                if self.dashboard is not None:
                    self.dashboard.update(
                        timestamp_s=t_now,
                        state=self.state.value,
                        active_target=active_track.track_id if active_track else None,
                        distance_m=est_dist_now,
                        uncertainty_m=est_unc_now,
                        hold_elapsed_s=self._hold_elapsed_s,
                        hold_target_s=acc.hold_duration_s,
                        hold_resets=self._total_hold_resets,
                        neutralized_count=len(self._neutralized_records),
                        battery_pct=telem.battery_pct,
                        link_ok=telem.link_ok,
                        failsafe_reason=self._failsafe_reason,
                    )

                if self.state == BalloonMissionState.DONE:
                    break
                self.adapter.step(dt_s)

            t_end = self.adapter.now_s()
            mean_err = (
                sum(self._est_errors_m) / len(self._est_errors_m)
                if self._est_errors_m
                else None
            )
            max_err = max(self._est_errors_m) if self._est_errors_m else None

            success = (
                self.state == BalloonMissionState.DONE
                and self._failsafe_reason is None
                and self._touchdown_confirmed
                and self._collisions_count == 0
                and self._non_target_intrusions_count == 0
            )
            result = BalloonSupervisorResult(
                final_state=self.state,
                success=success,
                failsafe_reason=self._failsafe_reason,
                total_duration_s=t_end - t0,
                neutralized_targets=list(self._neutralized_records),
                total_hold_resets=self._total_hold_resets,
                collisions_count=self._collisions_count,
                non_target_intrusions_count=self._non_target_intrusions_count,
                geofence_violations_count=self._geofence_violations_count,
                target_detections_count=self._target_detections_count,
                non_target_detections_count=self._non_target_detections_count,
                min_ref_distance_m=self._min_ref_distance_m,
                mean_estimation_error_m=mean_err,
                max_estimation_error_m=max_err,
                touchdown_confirmed=self._touchdown_confirmed,
            )
            summary_path = self.logger.finalize(
                result=result,
                config=self.config,
                scenario=self.scenario_for_report,
            )
            result.summary_path = str(summary_path)
            return result
        finally:
            if hasattr(self.adapter, "set_camera_stream"):
                try:
                    self.adapter.set_camera_stream(enabled=False)
                except Exception:
                    pass
            self.adapter.disconnect()
            if self.dashboard is not None:
                self.dashboard.stop()
