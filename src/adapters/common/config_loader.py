"""Carregamento e validação da configuração JSON da missão."""

from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from .types import Waypoint


@dataclass(frozen=True)
class AcceptanceCriteriaP05:
    position_xy_vertex_tol_m: float
    position_xy_path_crosstrack_tol_m: float
    square_closure_external_tol_m: float
    altitude_z_tol_m: float
    hover_speed_3d_max_mps: float
    hover_speed_z_max_mps: float
    soft_landing_touchdown_vz_max_mps: float
    soft_landing_final_zone_z_m: float
    reset_hover_timer_on_violation: bool
    vertex_entry_settle_s: float


@dataclass(frozen=True)
class ControlParams:
    loop_rate_hz: float
    cruise_speed_xy_mps: float
    max_speed_xy_mps: float
    max_accel_xy_mps2: float
    ascent_speed_z_mps: float
    descent_speed_stage1_mps: float
    descent_stage1_end_z_m: float
    descent_speed_stage2_mps: float
    auto_land_trigger_z_m: float
    max_yaw_rate_degps: float
    hover_deadband_xy_m: float
    hover_deadband_z_m: float
    kp_xy: float
    kd_xy: float
    kp_z: float
    ki_z: float
    kd_z: float
    kp_yaw: float


@dataclass(frozen=True)
class GeofenceLimits:
    x_min: float
    x_max: float
    y_min: float
    y_max: float
    z_min: float
    z_max: float

    def contains(self, x_m: float, y_m: float, z_m: float) -> bool:
        return (
            self.x_min <= x_m <= self.x_max
            and self.y_min <= y_m <= self.y_max
            and self.z_min <= z_m <= self.z_max
        )


@dataclass(frozen=True)
class SafetyParams:
    geofence: GeofenceLimits
    min_battery_takeoff_pct: float
    failsafe_battery_land_pct: float
    telemetry_timeout_s: float
    link_loss_land_grace_s: float
    takeoff_timeout_s: float
    leg_timeout_s: float
    vertex_total_timeout_s: float
    landing_timeout_s: float
    use_gnss_rth: bool


@dataclass(frozen=True)
class MissionConfig:
    project: str
    reference_point_name: str
    resting_offset_m: float
    target_altitude_m: float
    square_side_m: float
    direction: str
    hover_duration_s: float
    return_stabilization_s: float
    waypoints: tuple[Waypoint, ...]
    acceptance: AcceptanceCriteriaP05
    control: ControlParams
    safety: SafetyParams
    real_flight_log_dir: str
    simulation_log_dir: str
    raw: dict[str, Any]


def load_mission_config(path: str | Path) -> MissionConfig:
    """Lê e valida o arquivo mission_config.json."""
    config_path = Path(path)
    raw = json.loads(config_path.read_text(encoding="utf-8"))

    traj = raw["trajectory"]
    waypoints = tuple(
        Waypoint(
            id=w["id"],
            x_m=float(w["x_m"]),
            y_m=float(w["y_m"]),
            z_m=float(w["z_m"]),
            hover_s=float(w["hover_s"]),
        )
        for w in traj["waypoints"]
    )
    if len(waypoints) < 2:
        raise ValueError("A trajetória deve conter pelo menos dois waypoints.")

    acc = raw["acceptance_criteria_p05"]
    acceptance = AcceptanceCriteriaP05(
        position_xy_vertex_tol_m=float(acc["position_xy_vertex_tol_m"]),
        position_xy_path_crosstrack_tol_m=float(acc["position_xy_path_crosstrack_tol_m"]),
        square_closure_external_tol_m=float(acc["square_closure_external_tol_m"]),
        altitude_z_tol_m=float(acc["altitude_z_tol_m"]),
        hover_speed_3d_max_mps=float(acc["hover_speed_3d_max_mps"]),
        hover_speed_z_max_mps=float(acc["hover_speed_z_max_mps"]),
        soft_landing_touchdown_vz_max_mps=float(acc["soft_landing_touchdown_vz_max_mps"]),
        soft_landing_final_zone_z_m=float(acc["soft_landing_final_zone_z_m"]),
        reset_hover_timer_on_violation=bool(acc["reset_hover_timer_on_violation"]),
        vertex_entry_settle_s=float(acc["vertex_entry_settle_s"]),
    )

    ctrl = raw["control"]
    gains = ctrl["gains"]
    control = ControlParams(
        loop_rate_hz=float(ctrl["loop_rate_hz"]),
        cruise_speed_xy_mps=float(ctrl["cruise_speed_xy_mps"]),
        max_speed_xy_mps=float(ctrl["max_speed_xy_mps"]),
        max_accel_xy_mps2=float(ctrl["max_accel_xy_mps2"]),
        ascent_speed_z_mps=float(ctrl["ascent_speed_z_mps"]),
        descent_speed_stage1_mps=float(ctrl["descent_speed_stage1_mps"]),
        descent_stage1_end_z_m=float(ctrl["descent_stage1_end_z_m"]),
        descent_speed_stage2_mps=float(ctrl["descent_speed_stage2_mps"]),
        auto_land_trigger_z_m=float(ctrl["auto_land_trigger_z_m"]),
        max_yaw_rate_degps=float(ctrl["max_yaw_rate_degps"]),
        hover_deadband_xy_m=float(ctrl["hover_deadband_xy_m"]),
        hover_deadband_z_m=float(ctrl["hover_deadband_z_m"]),
        kp_xy=float(gains["kp_xy"]),
        kd_xy=float(gains["kd_xy"]),
        kp_z=float(gains["kp_z"]),
        ki_z=float(gains["ki_z"]),
        kd_z=float(gains["kd_z"]),
        kp_yaw=float(gains["kp_yaw"]),
    )

    saf = raw["safety_and_geofence"]
    gf = saf["geofence_m"]
    safety = SafetyParams(
        geofence=GeofenceLimits(
            x_min=float(gf["x_min"]),
            x_max=float(gf["x_max"]),
            y_min=float(gf["y_min"]),
            y_max=float(gf["y_max"]),
            z_min=float(gf["z_min"]),
            z_max=float(gf["z_max"]),
        ),
        min_battery_takeoff_pct=float(saf["min_battery_takeoff_pct"]),
        failsafe_battery_land_pct=float(saf["failsafe_battery_land_pct"]),
        telemetry_timeout_s=float(saf["telemetry_timeout_s"]),
        link_loss_land_grace_s=float(saf["link_loss_land_grace_s"]),
        takeoff_timeout_s=float(saf["takeoff_timeout_s"]),
        leg_timeout_s=float(saf["leg_timeout_s"]),
        vertex_total_timeout_s=float(saf["vertex_total_timeout_s"]),
        landing_timeout_s=float(saf["landing_timeout_s"]),
        use_gnss_rth=bool(saf["use_gnss_rth"]),
    )

    aircraft = raw["aircraft"]
    ref = aircraft["reference_point"]
    logging_cfg = raw["logging"]

    return MissionConfig(
        project=str(raw["project"]),
        reference_point_name=str(ref["name"]),
        resting_offset_m=float(ref["floor_to_reference_resting_offset_m"]),
        target_altitude_m=float(traj["target_altitude_m"]),
        square_side_m=float(traj["square_side_m"]),
        direction=str(traj["direction"]),
        hover_duration_s=float(traj["hover_duration_s"]),
        return_stabilization_s=float(traj["return_stabilization_s"]),
        waypoints=waypoints,
        acceptance=acceptance,
        control=control,
        safety=safety,
        real_flight_log_dir=str(logging_cfg["real_flight_dir"]),
        simulation_log_dir=str(logging_cfg["simulation_dir"]),
        raw=raw,
    )
