"""Controlador de posição/velocidade reutilizável para Projeto 1 e Projeto 2."""

from __future__ import annotations

import math

from src.adapters.common.config_loader import ControlParams
from src.adapters.common.types import Pose3D, VelocityCommand
from src.mission_core.estimation.state_estimator import wrap_angle_deg


def _clamp(val: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, val))


class PositionVelocityController:
    """Controla (x, y, z, yaw) em malha fechada gerando VelocityCommand em referencial BODY."""

    def __init__(self, params: ControlParams) -> None:
        self.params = params
        self._z_integral: float = 0.0

    def reset_integrators(self) -> None:
        self._z_integral = 0.0

    def _enu_to_body(
        self,
        vx_enu: float,
        vy_enu: float,
        yaw_deg: float,
        yaw0_deg: float,
    ) -> tuple[float, float]:
        rel_yaw_rad = math.radians(wrap_angle_deg(yaw_deg - yaw0_deg))
        cos_y = math.cos(rel_yaw_rad)
        sin_y = math.sin(rel_yaw_rad)
        vx_body = vx_enu * cos_y + vy_enu * sin_y
        vy_body = -vx_enu * sin_y + vy_enu * cos_y
        return vx_body, vy_body

    def compute_position_command(
        self,
        pose: Pose3D,
        target_x: float,
        target_y: float,
        target_z: float,
        yaw0_deg: float,
        dt_s: float,
        vx_ff: float = 0.0,
        vy_ff: float = 0.0,
        hover_mode: bool = False,
    ) -> VelocityCommand:
        """Calcula comando de velocidade para rastrear posição (ou manter hover)."""
        p = self.params
        ex = target_x - pose.x_m
        ey = target_y - pose.y_m
        ez = target_z - pose.z_m
        eyaw = wrap_angle_deg(yaw0_deg - pose.yaw_deg)

        # Banda morta suave durante hover para cooperar com o VPS interno do Mini 4 Pro
        if hover_mode and math.hypot(ex, ey) < p.hover_deadband_xy_m:
            vx_enu = 0.0
            vy_enu = 0.0
        else:
            vx_enu = vx_ff + p.kp_xy * ex - p.kd_xy * (pose.vx_mps - vx_ff)
            vy_enu = vy_ff + p.kp_xy * ey - p.kd_xy * (pose.vy_mps - vy_ff)

        speed_xy = math.hypot(vx_enu, vy_enu)
        if speed_xy > p.max_speed_xy_mps:
            scale = p.max_speed_xy_mps / speed_xy
            vx_enu *= scale
            vy_enu *= scale

        # Controle vertical PID com anti-windup
        if hover_mode and abs(ez) < p.hover_deadband_z_m:
            vz_cmd = 0.0
        else:
            self._z_integral = _clamp(self._z_integral + ez * dt_s, -0.5, 0.5)
            vz_cmd = p.kp_z * ez + p.ki_z * self._z_integral - p.kd_z * pose.vz_mps
            vz_cmd = _clamp(vz_cmd, -p.ascent_speed_z_mps, p.ascent_speed_z_mps)

        yaw_rate = _clamp(p.kp_yaw * eyaw, -p.max_yaw_rate_degps, p.max_yaw_rate_degps)
        if hover_mode and abs(eyaw) < 1.0:
            yaw_rate = 0.0

        vx_body, vy_body = self._enu_to_body(vx_enu, vy_enu, pose.yaw_deg, yaw0_deg)
        return VelocityCommand(
            vx_body_mps=vx_body,
            vy_body_mps=vy_body,
            vz_up_mps=vz_cmd,
            yaw_rate_degps=yaw_rate,
        )

    def compute_soft_landing_command(
        self,
        pose: Pose3D,
        target_x: float,
        target_y: float,
        yaw0_deg: float,
        hold_xy: bool = True,
    ) -> VelocityCommand:
        """Gera descida suave em duas etapas conforme P04 e P05."""
        p = self.params
        if hold_xy:
            ex = target_x - pose.x_m
            ey = target_y - pose.y_m
            vx_enu = _clamp(p.kp_xy * 0.7 * ex - p.kd_xy * pose.vx_mps, -0.25, 0.25)
            vy_enu = _clamp(p.kp_xy * 0.7 * ey - p.kd_xy * pose.vy_mps, -0.25, 0.25)
        else:
            vx_enu = 0.0
            vy_enu = 0.0

        if pose.z_m > p.descent_stage1_end_z_m:
            vz_cmd = -abs(p.descent_speed_stage1_mps)
        else:
            vz_cmd = -abs(p.descent_speed_stage2_mps)

        eyaw = wrap_angle_deg(yaw0_deg - pose.yaw_deg)
        yaw_rate = _clamp(p.kp_yaw * eyaw, -p.max_yaw_rate_degps, p.max_yaw_rate_degps)
        vx_body, vy_body = self._enu_to_body(vx_enu, vy_enu, pose.yaw_deg, yaw0_deg)
        return VelocityCommand(
            vx_body_mps=vx_body,
            vy_body_mps=vy_body,
            vz_up_mps=vz_cmd,
            yaw_rate_degps=yaw_rate,
        )
