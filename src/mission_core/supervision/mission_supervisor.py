"""Máquina de estados (FSM) da Questão 1 (P01-P06) reutilizável para o Projeto 2.

Estados modelados (P06):
- INIT
- TAKEOFF (decolagem vertical até 1,80 m)
- HOVER_VERTEX (permanência contínua de 60 s em A, B, C, D com reinício em violação de P05)
- MOVE_LEG (deslocamentos A->B, B->C, C->D)
- RETURN_LEG (deslocamento D->A)
- STABILIZE_RETURN (estabilização breve em A sem segunda espera de 60 s)
- LAND (pouso suave em duas etapas e confirmação por telemetria)
- DONE
- FAILSAFE (hover imediato e pouso vertical suave local, sem GNSS RTH)
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from enum import Enum

from src.adapters.common.config_loader import MissionConfig
from src.adapters.common.drone_adapter import DroneAdapter
from src.adapters.common.types import EventRecord, Pose3D, VelocityCommand, Waypoint
from src.mission_core.control.flight_controller import PositionVelocityController
from src.mission_core.estimation.state_estimator import IndoorStateEstimator
from src.mission_core.planning.square_planner import (
    TrapezoidalLegPlanner,
    cross_track_error_xy,
)
from src.mission_core.telemetry_ui.mission_logger import MissionLogger


class MissionState(str, Enum):
    INIT = "INIT"
    TAKEOFF = "TAKEOFF"
    HOVER_VERTEX = "HOVER_VERTEX"
    MOVE_LEG = "MOVE_LEG"
    RETURN_LEG = "RETURN_LEG"
    STABILIZE_RETURN = "STABILIZE_RETURN"
    LAND = "LAND"
    DONE = "DONE"
    FAILSAFE = "FAILSAFE"


@dataclass
class SupervisorResult:
    final_state: MissionState
    success: bool
    failsafe_reason: str | None
    total_duration_s: float
    vertex_hover_durations_s: dict[str, float] = field(default_factory=dict)
    vertex_hover_resets: dict[str, int] = field(default_factory=dict)
    max_height_err_m: float = 0.0
    max_crosstrack_err_m: float = 0.0
    closure_err_est_m: float = 0.0
    closure_err_gt_m: float | None = None
    max_final_zone_vz_mps: float = 0.0
    touchdown_confirmed: bool = False
    summary_path: str | None = None


class SquareMissionSupervisor:
    """Executa e supervisiona a missão do quadrado (P01-P06) em malha fechada."""

    def __init__(
        self,
        config: MissionConfig,
        adapter: DroneAdapter,
        logger: MissionLogger,
    ) -> None:
        self.config = config
        self.adapter = adapter
        self.logger = logger

        self.estimator = IndoorStateEstimator(resting_offset_m=config.resting_offset_m)
        self.controller = PositionVelocityController(config.control)

        self.state: MissionState = MissionState.INIT
        self._state_entered_s: float = 0.0
        self._wp_index: int = 0
        self._active_leg: TrapezoidalLegPlanner | None = None
        self._leg_start_wp: Waypoint | None = None
        self._last_cmd: VelocityCommand = VelocityCommand()

        self._hover_elapsed_s: float = 0.0
        self._entry_settle_s: float = 0.0
        self._stabilize_elapsed_s: float = 0.0
        self._link_lost_since_s: float | None = None
        self._auto_land_sent: bool = False
        self._abort_requested: bool = False
        self._failsafe_reason: str | None = None

        self._vertex_completed_s: dict[str, float] = {}
        self._vertex_resets: dict[str, int] = {}
        self._max_height_err_m: float = 0.0
        self._max_crosstrack_err_m: float = 0.0
        self._closure_err_est_m: float = 0.0
        self._closure_err_gt_m: float | None = None
        self._max_final_zone_vz_mps: float = 0.0
        self._touchdown_confirmed: bool = False

    def request_abort(self, reason: str = "OPERATOR_ABORT") -> None:
        self._abort_requested = True
        self._failsafe_reason = reason

    def _emit_event(
        self,
        t_s: float,
        event_type: str,
        message: str,
        details: dict | None = None,
    ) -> None:
        self.logger.log_event(
            EventRecord(
                timestamp_s=t_s,
                event_type=event_type,
                state=self.state.value,
                message=message,
                details=details or {},
            )
        )

    def _transition(self, new_state: MissionState, t_s: float, reason: str) -> None:
        old = self.state
        self.state = new_state
        self._state_entered_s = t_s
        self._hover_elapsed_s = 0.0
        self._entry_settle_s = 0.0
        self._stabilize_elapsed_s = 0.0
        if new_state in (MissionState.HOVER_VERTEX, MissionState.LAND, MissionState.FAILSAFE):
            self.controller.reset_integrators()
        self._emit_event(
            t_s,
            "STATE_TRANSITION",
            f"{old.value} -> {new_state.value}: {reason}",
            {"from": old.value, "to": new_state.value, "reason": reason},
        )

    def _enter_failsafe(self, t_s: float, reason: str) -> None:
        if self.state in (MissionState.FAILSAFE, MissionState.DONE):
            return
        self._failsafe_reason = reason
        self._auto_land_sent = False
        self._emit_event(
            t_s,
            "FAILSAFE_TRIGGERED",
            f"Failsafe acionado: {reason}",
            {"reason": reason, "use_gnss_rth": False},
        )
        self._transition(MissionState.FAILSAFE, t_s, reason)

    def _check_hover_tolerances(
        self,
        pose: Pose3D,
        target: Waypoint,
    ) -> tuple[bool, list[str], float, float]:
        acc = self.config.acceptance
        err_xy = math.hypot(pose.x_m - target.x_m, pose.y_m - target.y_m)
        err_z = pose.z_m - target.z_m
        speed_3d = pose.speed_3d_mps
        abs_vz = abs(pose.vz_mps)

        violations: list[str] = []
        if err_xy > acc.position_xy_vertex_tol_m:
            violations.append(f"err_xy={err_xy:.3f}>{acc.position_xy_vertex_tol_m:.2f}")
        if abs(err_z) > acc.altitude_z_tol_m:
            violations.append(f"|err_z|={abs(err_z):.3f}>{acc.altitude_z_tol_m:.2f}")
        if speed_3d > acc.hover_speed_3d_max_mps:
            violations.append(f"speed_3d={speed_3d:.3f}>{acc.hover_speed_3d_max_mps:.2f}")
        if abs_vz > acc.hover_speed_z_max_mps:
            violations.append(f"|vz|={abs_vz:.3f}>{acc.hover_speed_z_max_mps:.2f}")
        return (len(violations) == 0), violations, err_xy, err_z

    def run(self, max_mission_s: float = 900.0) -> SupervisorResult:
        """Executa o loop completo da missão até DONE ou término seguro de FAILSAFE."""
        dt_s = 1.0 / self.config.control.loop_rate_hz
        waypoints = self.config.waypoints
        acc = self.config.acceptance
        saf = self.config.safety

        self.adapter.connect()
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
                    "reference_point": self.config.reference_point_name,
                    "use_gnss_rth": saf.use_gnss_rth,
                },
            )

            # Verificação pré-voo (bateria e enlace)
            if not telem.link_ok:
                self._enter_failsafe(t0, "PREFLIGHT_NO_LINK")
            elif telem.battery_pct < saf.min_battery_takeoff_pct:
                self._enter_failsafe(
                    t0,
                    f"PREFLIGHT_LOW_BATTERY_{telem.battery_pct:.1f}pct",
                )
            else:
                self.adapter.takeoff()
                self._transition(MissionState.TAKEOFF, t0, "Preflight OK; decolando até 1,80 m")

            while self.state != MissionState.DONE:
                telem = self.adapter.get_telemetry()
                t_now = telem.timestamp_s
                if (t_now - t0) > max_mission_s:
                    self._enter_failsafe(t_now, "MAX_MISSION_TIME_EXCEEDED")

                pose = self.estimator.update(telem, self._last_cmd)
                gt = self.adapter.get_ground_truth_for_eval()

                # Monitoramento de enlace
                if not telem.link_ok:
                    if self._link_lost_since_s is None:
                        self._link_lost_since_s = t_now
                    elif (t_now - self._link_lost_since_s) >= saf.telemetry_timeout_s:
                        self._enter_failsafe(t_now, "TELEMETRY_LINK_TIMEOUT")
                else:
                    self._link_lost_since_s = None

                # Monitoramento global de falhas (fora de INIT/DONE/FAILSAFE)
                if self.state not in (MissionState.INIT, MissionState.DONE, MissionState.FAILSAFE):
                    if self._abort_requested:
                        self._enter_failsafe(t_now, self._failsafe_reason or "OPERATOR_ABORT")
                    elif telem.battery_pct <= saf.failsafe_battery_land_pct:
                        self._enter_failsafe(
                            t_now,
                            f"LOW_BATTERY_{telem.battery_pct:.1f}pct",
                        )
                    elif not saf.geofence.contains(pose.x_m, pose.y_m, pose.z_m):
                        self._enter_failsafe(
                            t_now,
                            f"GEOFENCE_BREACH_({pose.x_m:.2f},{pose.y_m:.2f},{pose.z_m:.2f})",
                        )

                current_wp = waypoints[min(self._wp_index, len(waypoints) - 1)]
                ref_x, ref_y, ref_z = current_wp.x_m, current_wp.y_m, current_wp.z_m
                in_hover_tol = False
                err_xy = math.hypot(pose.x_m - current_wp.x_m, pose.y_m - current_wp.y_m)
                err_z = pose.z_m - current_wp.z_m

                # --- Execução da Máquina de Estados ---
                if self.state == MissionState.TAKEOFF:
                    cmd = self.controller.compute_position_command(
                        pose=pose,
                        target_x=current_wp.x_m,
                        target_y=current_wp.y_m,
                        target_z=current_wp.z_m,
                        yaw0_deg=self.estimator.yaw0_deg,
                        dt_s=dt_s,
                        hover_mode=False,
                    )
                    self._send_cmd(cmd)

                    in_hover_tol, _, err_xy, err_z = self._check_hover_tolerances(pose, current_wp)
                    if in_hover_tol:
                        self._entry_settle_s += dt_s
                    else:
                        self._entry_settle_s = 0.0

                    if self._entry_settle_s >= acc.vertex_entry_settle_s:
                        self._vertex_resets.setdefault(current_wp.id, 0)
                        self._transition(
                            MissionState.HOVER_VERTEX,
                            t_now,
                            f"Altura 1,80 m atingida em {current_wp.id}; iniciando permanência de {current_wp.hover_s:.0f} s",
                        )
                    elif (t_now - self._state_entered_s) > saf.takeoff_timeout_s:
                        self._enter_failsafe(t_now, "TAKEOFF_TIMEOUT")

                elif self.state == MissionState.HOVER_VERTEX:
                    cmd = self.controller.compute_position_command(
                        pose=pose,
                        target_x=current_wp.x_m,
                        target_y=current_wp.y_m,
                        target_z=current_wp.z_m,
                        yaw0_deg=self.estimator.yaw0_deg,
                        dt_s=dt_s,
                        hover_mode=True,
                    )
                    self._send_cmd(cmd)

                    in_hover_tol, violations, err_xy, err_z = self._check_hover_tolerances(pose, current_wp)
                    self._max_height_err_m = max(self._max_height_err_m, abs(err_z))

                    if in_hover_tol:
                        self._hover_elapsed_s += dt_s
                    else:
                        if acc.reset_hover_timer_on_violation and self._hover_elapsed_s > 0.0:
                            lost_s = self._hover_elapsed_s
                            self._vertex_resets[current_wp.id] = (
                                self._vertex_resets.get(current_wp.id, 0) + 1
                            )
                            self._emit_event(
                                t_now,
                                "HOVER_TIMER_RESET",
                                f"Contagem em {current_wp.id} reiniciada após {lost_s:.2f} s ({', '.join(violations)})",
                                {
                                    "waypoint": current_wp.id,
                                    "lost_duration_s": round(lost_s, 3),
                                    "reset_count": self._vertex_resets[current_wp.id],
                                    "violations": violations,
                                },
                            )
                        self._hover_elapsed_s = 0.0

                    if self._hover_elapsed_s >= current_wp.hover_s:
                        self._vertex_completed_s[current_wp.id] = self._hover_elapsed_s
                        self._emit_event(
                            t_now,
                            "HOVER_COMPLETED",
                            f"Permanência contínua concluída em {current_wp.id}: {self._hover_elapsed_s:.2f} s",
                            {
                                "waypoint": current_wp.id,
                                "continuous_duration_s": round(self._hover_elapsed_s, 3),
                                "resets": self._vertex_resets.get(current_wp.id, 0),
                            },
                        )
                        # Avança para a próxima aresta
                        self._leg_start_wp = current_wp
                        self._wp_index += 1
                        next_wp = waypoints[self._wp_index]
                        self._active_leg = TrapezoidalLegPlanner(
                            start=self._leg_start_wp,
                            end=next_wp,
                            cruise_speed_mps=self.config.control.cruise_speed_xy_mps,
                            max_accel_mps2=self.config.control.max_accel_xy_mps2,
                        )
                        next_state = (
                            MissionState.RETURN_LEG
                            if self._wp_index == len(waypoints) - 1
                            else MissionState.MOVE_LEG
                        )
                        self._transition(
                            next_state,
                            t_now,
                            f"Iniciando aresta {self._leg_start_wp.id} -> {next_wp.id}",
                        )
                    elif (t_now - self._state_entered_s) > saf.vertex_total_timeout_s:
                        self._enter_failsafe(t_now, f"VERTEX_TIMEOUT_{current_wp.id}")

                elif self.state in (MissionState.MOVE_LEG, MissionState.RETURN_LEG):
                    assert self._active_leg is not None
                    assert self._leg_start_wp is not None
                    leg_elapsed = t_now - self._state_entered_s
                    ref = self._active_leg.sample(leg_elapsed)
                    ref_x, ref_y, ref_z = ref.x_m, ref.y_m, ref.z_m

                    cmd = self.controller.compute_position_command(
                        pose=pose,
                        target_x=ref.x_m,
                        target_y=ref.y_m,
                        target_z=ref.z_m,
                        yaw0_deg=self.estimator.yaw0_deg,
                        dt_s=dt_s,
                        vx_ff=ref.vx_ff_mps,
                        vy_ff=ref.vy_ff_mps,
                        hover_mode=False,
                    )
                    self._send_cmd(cmd)

                    ct_err = cross_track_error_xy(pose.x_m, pose.y_m, self._leg_start_wp, current_wp)
                    self._max_crosstrack_err_m = max(self._max_crosstrack_err_m, ct_err)
                    in_hover_tol, _, err_xy, err_z = self._check_hover_tolerances(pose, current_wp)
                    self._max_height_err_m = max(self._max_height_err_m, abs(err_z))

                    if ref.finished and in_hover_tol:
                        self._entry_settle_s += dt_s
                    else:
                        self._entry_settle_s = 0.0

                    if self._entry_settle_s >= acc.vertex_entry_settle_s:
                        if self.state == MissionState.RETURN_LEG:
                            self._closure_err_est_m = math.hypot(pose.x_m, pose.y_m)
                            if gt is not None:
                                self._closure_err_gt_m = math.hypot(gt.x_m, gt.y_m)
                            self._transition(
                                MissionState.STABILIZE_RETURN,
                                t_now,
                                "Retorno a A concluído; estabilizando para pouso (sem segunda espera de 60 s)",
                            )
                        else:
                            self._vertex_resets.setdefault(current_wp.id, 0)
                            self._transition(
                                MissionState.HOVER_VERTEX,
                                t_now,
                                f"Vértice {current_wp.id} atingido; iniciando permanência de {current_wp.hover_s:.0f} s",
                            )
                    elif leg_elapsed > saf.leg_timeout_s:
                        self._enter_failsafe(t_now, f"LEG_TIMEOUT_{current_wp.id}")

                elif self.state == MissionState.STABILIZE_RETURN:
                    cmd = self.controller.compute_position_command(
                        pose=pose,
                        target_x=current_wp.x_m,
                        target_y=current_wp.y_m,
                        target_z=current_wp.z_m,
                        yaw0_deg=self.estimator.yaw0_deg,
                        dt_s=dt_s,
                        hover_mode=True,
                    )
                    self._send_cmd(cmd)
                    in_hover_tol, _, err_xy, err_z = self._check_hover_tolerances(pose, current_wp)
                    if in_hover_tol:
                        self._stabilize_elapsed_s += dt_s
                    else:
                        self._stabilize_elapsed_s = 0.0

                    if self._stabilize_elapsed_s >= self.config.return_stabilization_s:
                        self._auto_land_sent = False
                        self._transition(
                            MissionState.LAND,
                            t_now,
                            "Estabilização em A concluída; iniciando pouso suave controlado",
                        )
                    elif (t_now - self._state_entered_s) > saf.leg_timeout_s:
                        self._enter_failsafe(t_now, "STABILIZE_RETURN_TIMEOUT")

                elif self.state == MissionState.LAND:
                    ref_x, ref_y, ref_z = 0.0, 0.0, self.config.resting_offset_m
                    if pose.z_m <= acc.soft_landing_final_zone_z_m and telem.is_flying:
                        self._max_final_zone_vz_mps = max(
                            self._max_final_zone_vz_mps,
                            abs(pose.vz_mps),
                        )

                    if not telem.is_flying and not telem.motors_on:
                        self._touchdown_confirmed = True
                        self._emit_event(
                            t_now,
                            "LANDING_CONFIRMED",
                            f"Pouso suave confirmado por telemetria (|vz|_max_final={self._max_final_zone_vz_mps:.3f} m/s)",
                            {
                                "max_final_zone_vz_mps": round(self._max_final_zone_vz_mps, 4),
                                "closure_err_est_m": round(self._closure_err_est_m, 4),
                                "closure_err_gt_m": (
                                    round(self._closure_err_gt_m, 4)
                                    if self._closure_err_gt_m is not None
                                    else None
                                ),
                            },
                        )
                        self._transition(MissionState.DONE, t_now, "Missão concluída com sucesso")
                    else:
                        if (
                            not self._auto_land_sent
                            and pose.z_m <= self.config.control.auto_land_trigger_z_m
                        ):
                            self.adapter.land()
                            self._auto_land_sent = True
                            self._emit_event(
                                t_now,
                                "AUTO_LAND_TRIGGERED",
                                f"Toque final acionado em z={pose.z_m:.3f} m",
                                {"z_m": round(pose.z_m, 3)},
                            )
                        elif not self._auto_land_sent:
                            cmd = self.controller.compute_soft_landing_command(
                                pose=pose,
                                target_x=0.0,
                                target_y=0.0,
                                yaw0_deg=self.estimator.yaw0_deg,
                                hold_xy=True,
                            )
                            self._send_cmd(cmd)

                        if (t_now - self._state_entered_s) > saf.landing_timeout_s:
                            self._enter_failsafe(t_now, "LANDING_TIMEOUT")

                elif self.state == MissionState.FAILSAFE:
                    # Comportamento seguro para sala de aula: hover breve e pouso vertical suave local
                    if not telem.is_flying and not telem.motors_on:
                        self._touchdown_confirmed = True
                        self._emit_event(
                            t_now,
                            "FAILSAFE_LANDING_CONFIRMED",
                            f"Aeronave pousada com segurança após failsafe ({self._failsafe_reason})",
                            {"reason": self._failsafe_reason},
                        )
                        break

                    if pose.z_m <= acc.soft_landing_final_zone_z_m and telem.is_flying:
                        self._max_final_zone_vz_mps = max(
                            self._max_final_zone_vz_mps,
                            abs(pose.vz_mps),
                        )

                    fs_elapsed = t_now - self._state_entered_s
                    if fs_elapsed < 1.0:
                        self._send_cmd(VelocityCommand(0.0, 0.0, 0.0, 0.0))
                    elif not self._auto_land_sent:
                        if pose.z_m <= self.config.control.auto_land_trigger_z_m:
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

                    if fs_elapsed > saf.landing_timeout_s + 10.0:
                        self._emit_event(
                            t_now,
                            "FAILSAFE_ABORT_LOOP",
                            "Timeout máximo em FAILSAFE; encerrando loop de supervisão",
                        )
                        break

                # Registro de telemetria (20 Hz) + ground truth separado quando em simulação
                self.logger.log_telemetry(
                    timestamp_s=t_now,
                    sim_time_scale=self.adapter.time_scale,
                    state=self.state.value,
                    waypoint_id=current_wp.id,
                    pose=pose,
                    ref_xyz=(ref_x, ref_y, ref_z),
                    err_xy=err_xy,
                    err_z=err_z,
                    in_hover_tol=in_hover_tol,
                    hover_elapsed_s=self._hover_elapsed_s,
                    hover_resets=self._vertex_resets.get(current_wp.id, 0),
                    telemetry=telem,
                    gt=gt,
                )

                if self.state == MissionState.DONE:
                    break

                self.adapter.step(dt_s)

            total_duration_s = self.adapter.now_s() - t0
            success = (
                self.state == MissionState.DONE
                and self._touchdown_confirmed
                and self._failsafe_reason is None
                and all(
                    self._vertex_completed_s.get(wp.id, 0.0) >= wp.hover_s
                    for wp in waypoints
                    if wp.hover_s > 0.0
                )
                and self._max_final_zone_vz_mps <= acc.soft_landing_touchdown_vz_max_mps
            )

            result = SupervisorResult(
                final_state=self.state,
                success=success,
                failsafe_reason=self._failsafe_reason,
                total_duration_s=total_duration_s,
                vertex_hover_durations_s=dict(self._vertex_completed_s),
                vertex_hover_resets=dict(self._vertex_resets),
                max_height_err_m=self._max_height_err_m,
                max_crosstrack_err_m=self._max_crosstrack_err_m,
                closure_err_est_m=self._closure_err_est_m,
                closure_err_gt_m=self._closure_err_gt_m,
                max_final_zone_vz_mps=self._max_final_zone_vz_mps,
                touchdown_confirmed=self._touchdown_confirmed,
            )
            summary_path = self.logger.finalize(result=result, config=self.config)
            result.summary_path = str(summary_path)
            return result
        finally:
            self.adapter.disconnect()

    def _send_cmd(self, cmd: VelocityCommand) -> None:
        self._last_cmd = cmd
        self.adapter.send_velocity(cmd)
