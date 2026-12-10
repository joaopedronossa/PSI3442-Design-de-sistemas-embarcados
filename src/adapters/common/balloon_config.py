"""Carregamento e validação da configuração JSON do Projeto 2 (R01)."""

from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from src.adapters.common.config_loader import ControlParams, GeofenceLimits, SafetyParams


@dataclass(frozen=True)
class PropellerEnvelope:
    """Envelope externo físico do Mini 4 Pro em referencial BODY (metros)."""

    half_length_x_m: float
    half_width_y_m: float
    below_ref_z_m: float
    above_ref_z_m: float


@dataclass(frozen=True)
class CameraModelParams:
    width_px: int
    height_px: int
    real_stream_width_px: int
    real_stream_height_px: int
    hfov_deg: float
    vfov_deg: float
    mount_offset_body_m: tuple[float, float, float]
    target_fps: int
    jpeg_quality: int


@dataclass(frozen=True)
class ColorHsvProfile:
    name: str
    h_ranges_deg: tuple[tuple[float, float], ...]
    s_min: float
    v_min: float


@dataclass(frozen=True)
class BalloonAcceptanceR04R06:
    hold_min_distance_m: float
    hold_max_distance_m: float
    target_hold_setpoint_m: float
    hold_duration_s: float
    reset_hold_timer_on_violation: bool
    obstacle_clearance_margin_m: float
    non_target_clearance_margin_m: float
    wall_clearance_margin_m: float
    pixel_seg_uncertainty_px: float
    pose_uncertainty_m: float
    independent_validation_uncertainty_m: float


@dataclass(frozen=True)
class SearchApproachParams:
    search_altitude_m: float
    search_yaw_rate_degps: float
    search_waypoints_xy: tuple[tuple[float, float], ...]
    retreat_distance_m: float
    approach_speed_far_mps: float
    approach_speed_near_mps: float
    approach_speed_fine_mps: float
    near_zone_m: float
    fine_zone_m: float
    dedup_association_radius_m: float
    recovery_timeout_s: float
    max_search_sweeps: int


@dataclass(frozen=True)
class BalloonMissionConfig:
    project: str
    reference_point_name: str
    resting_offset_m: float
    envelope: PropellerEnvelope
    camera: CameraModelParams
    target_colors: tuple[str, ...]
    non_target_colors: tuple[str, ...]
    nominal_balloon_diameter_m: float
    balloon_diameter_std_m: float
    color_profiles: dict[str, ColorHsvProfile]
    acceptance: BalloonAcceptanceR04R06
    search: SearchApproachParams
    control: ControlParams
    safety: SafetyParams
    max_mission_duration_s: float
    real_flight_log_dir: str
    simulation_log_dir: str
    raw: dict[str, Any]


def load_balloon_mission_config(path: str | Path) -> BalloonMissionConfig:
    """Lê e valida config/projeto2_baloes/mission_config.json."""
    raw = json.loads(Path(path).read_text(encoding="utf-8"))

    aircraft = raw["aircraft"]
    ref = aircraft["reference_point"]
    env = aircraft["propeller_envelope_body_m"]
    envelope = PropellerEnvelope(
        half_length_x_m=float(env["half_length_x_m"]),
        half_width_y_m=float(env["half_width_y_m"]),
        below_ref_z_m=float(env["below_ref_z_m"]),
        above_ref_z_m=float(env["above_ref_z_m"]),
    )

    cam = aircraft["camera_model"]
    off = cam["mount_offset_body_m"]
    camera = CameraModelParams(
        width_px=int(cam["width_px"]),
        height_px=int(cam["height_px"]),
        real_stream_width_px=int(cam["real_stream_width_px"]),
        real_stream_height_px=int(cam["real_stream_height_px"]),
        hfov_deg=float(cam["hfov_deg"]),
        vfov_deg=float(cam["vfov_deg"]),
        mount_offset_body_m=(float(off[0]), float(off[1]), float(off[2])),
        target_fps=int(cam["target_fps"]),
        jpeg_quality=int(cam["jpeg_quality"]),
    )

    tgt = raw["targets"]
    target_colors = tuple(str(c).lower() for c in tgt["target_colors"])
    non_target_colors = tuple(str(c).lower() for c in tgt["non_target_colors"])
    if not target_colors:
        raise ValueError("targets.target_colors deve conter pelo menos uma cor-alvo.")

    profiles: dict[str, ColorHsvProfile] = {}
    for cname, pdata in tgt["color_hsv_profiles"].items():
        ranges = tuple((float(r[0]), float(r[1])) for r in pdata["h_ranges_deg"])
        profiles[str(cname).lower()] = ColorHsvProfile(
            name=str(cname).lower(),
            h_ranges_deg=ranges,
            s_min=float(pdata["s_min"]),
            v_min=float(pdata["v_min"]),
        )

    acc_raw = raw["acceptance_criteria_r04_r06"]
    acceptance = BalloonAcceptanceR04R06(
        hold_min_distance_m=float(acc_raw["hold_min_distance_m"]),
        hold_max_distance_m=float(acc_raw["hold_max_distance_m"]),
        target_hold_setpoint_m=float(acc_raw["target_hold_setpoint_m"]),
        hold_duration_s=float(acc_raw["hold_duration_s"]),
        reset_hold_timer_on_violation=bool(acc_raw["reset_hold_timer_on_violation"]),
        obstacle_clearance_margin_m=float(acc_raw["obstacle_clearance_margin_m"]),
        non_target_clearance_margin_m=float(acc_raw["non_target_clearance_margin_m"]),
        wall_clearance_margin_m=float(acc_raw["wall_clearance_margin_m"]),
        pixel_seg_uncertainty_px=float(acc_raw["pixel_seg_uncertainty_px"]),
        pose_uncertainty_m=float(acc_raw["pose_uncertainty_m"]),
        independent_validation_uncertainty_m=float(acc_raw["independent_validation_uncertainty_m"]),
    )

    s_raw = raw["search_and_approach"]
    search = SearchApproachParams(
        search_altitude_m=float(s_raw["search_altitude_m"]),
        search_yaw_rate_degps=float(s_raw["search_yaw_rate_degps"]),
        search_waypoints_xy=tuple((float(p[0]), float(p[1])) for p in s_raw["search_waypoints_xy"]),
        retreat_distance_m=float(s_raw["retreat_distance_m"]),
        approach_speed_far_mps=float(s_raw["approach_speed_far_mps"]),
        approach_speed_near_mps=float(s_raw["approach_speed_near_mps"]),
        approach_speed_fine_mps=float(s_raw["approach_speed_fine_mps"]),
        near_zone_m=float(s_raw["near_zone_m"]),
        fine_zone_m=float(s_raw["fine_zone_m"]),
        dedup_association_radius_m=float(s_raw["dedup_association_radius_m"]),
        recovery_timeout_s=float(s_raw["recovery_timeout_s"]),
        max_search_sweeps=int(s_raw["max_search_sweeps"]),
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

    logging_cfg = raw["logging"]
    return BalloonMissionConfig(
        project=str(raw["project"]),
        reference_point_name=str(ref["name"]),
        resting_offset_m=float(ref["floor_to_reference_resting_offset_m"]),
        envelope=envelope,
        camera=camera,
        target_colors=target_colors,
        non_target_colors=non_target_colors,
        nominal_balloon_diameter_m=float(tgt["nominal_balloon_diameter_m"]),
        balloon_diameter_std_m=float(tgt["balloon_diameter_std_m"]),
        color_profiles=profiles,
        acceptance=acceptance,
        search=search,
        control=control,
        safety=safety,
        max_mission_duration_s=float(saf["max_mission_duration_s"]),
        real_flight_log_dir=str(logging_cfg["real_flight_dir"]),
        simulation_log_dir=str(logging_cfg["simulation_dir"]),
        raw=raw,
    )
