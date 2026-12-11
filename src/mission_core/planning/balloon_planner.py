"""Planejador de busca, seleção, aproximação visual 5 cm, afastamento e desvio (F4 — P2).

Reutiliza primitivas geométricas do Projeto 1 e adiciona:
- Patrulha em sala com varredura angular 360° para localizar balões-alvo.
- Seleção de alvo com associação espacial persistente (evitando balões já neutralizados).
- Servo-controle visual direto no referencial BODY para manter 0 < d <= 0,05 m sem deriva
  de odometria, acompanhando eventuais oscilações do balão (R04).
- Campo repulsivo suave para margens de afastamento de obstáculos e balões não alvo (R06).
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from src.adapters.common.balloon_config import BalloonMissionConfig
from src.adapters.common.types import Pose3D, VelocityCommand
from src.mission_core.estimation.distance_estimator import (
    EstimatedBalloonObservation,
    TrackedBalloon,
)
from src.mission_core.estimation.state_estimator import wrap_angle_deg


def _clamp(val: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, val))


@dataclass(frozen=True)
class StaticObstacleBox:
    """Obstáculo estático documentado da sala (paredes internas, pilares, mobiliário — R06)."""

    id: str
    x_min: float
    x_max: float
    y_min: float
    y_max: float
    z_min: float
    z_max: float


class BalloonMissionPlanner:
    """Gera comandos de busca, aproximação, manutenção relativa a 5 cm e afastamento."""

    def __init__(
        self,
        config: BalloonMissionConfig,
        static_obstacles: tuple[StaticObstacleBox, ...] = (),
    ) -> None:
        self.config = config
        self.static_obstacles = static_obstacles
        self._wp_idx: int = 0
        self._sweeps_completed: int = 0
        self._yaw_swept_deg: float = 0.0
        self._moving_to_wp: bool = False
        self._wp_transit_s: float = 0.0

    def reset_search(self) -> None:
        self._wp_idx = 0
        self._sweeps_completed = 0
        self._yaw_swept_deg = 0.0
        self._moving_to_wp = False
        self._wp_transit_s = 0.0

    @property
    def search_exhausted(self) -> bool:
        return self._sweeps_completed >= self.config.search.max_search_sweeps

    def select_next_target(
        self,
        pose: Pose3D,
        candidates: list[TrackedBalloon],
    ) -> TrackedBalloon | None:
        """Seleciona o balão-alvo ainda não neutralizado mais próximo da aeronave."""
        available = [t for t in candidates if t.is_target and not t.neutralized]
        if not available:
            return None
        available.sort(
            key=lambda t: math.hypot(t.x_m - pose.x_m, t.y_m - pose.y_m)
        )
        return available[0]

    def compute_search_step(
        self,
        pose: Pose3D,
        yaw0_deg: float,
        dt_s: float,
        non_targets: list[TrackedBalloon],
    ) -> tuple[VelocityCommand, tuple[float, float, float]]:
        """Alterna entre giro 360° no ponto atual e deslocamento ao próximo ponto de patrulha."""
        wps = self.config.search.search_waypoints_xy
        if not wps:
            wps = ((0.0, 0.0),)
        wx, wy = wps[self._wp_idx % len(wps)]
        wz = self.config.search.search_altitude_m

        if not self._moving_to_wp:
            # Gira suavemente 360° no ponto atual para varrer o FOV da câmera
            yaw_rate = self.config.search.search_yaw_rate_degps
            self._yaw_swept_deg += abs(yaw_rate) * dt_s
            ex = wx - pose.x_m
            ey = wy - pose.y_m
            ez = wz - pose.z_m
            vx_enu = _clamp(0.75 * ex, -0.20, 0.20)
            vy_enu = _clamp(0.75 * ey, -0.20, 0.20)
            vz = _clamp(1.0 * ez, -0.25, 0.25)

            if self._yaw_swept_deg >= 370.0:
                self._yaw_swept_deg = 0.0
                self._wp_idx += 1
                self._wp_transit_s = 0.0
                if self._wp_idx >= len(wps):
                    self._wp_idx = 0
                    self._sweeps_completed += 1
                else:
                    self._moving_to_wp = True

            vx_enu, vy_enu = self._apply_repulsion_enu(pose, vx_enu, vy_enu, non_targets)
            vx_b, vy_b = self._enu_to_body(vx_enu, vy_enu, pose.yaw_deg, yaw0_deg)
            return VelocityCommand(vx_b, vy_b, vz, yaw_rate), (wx, wy, wz)

        # Desloca-se ao próximo ponto de patrulha mantendo nariz voltado na direção do movimento
        self._wp_transit_s += dt_s
        ex = wx - pose.x_m
        ey = wy - pose.y_m
        ez = wz - pose.z_m
        dist_xy = math.hypot(ex, ey)
        if dist_xy < 0.22 or self._wp_transit_s >= 7.0:
            self._moving_to_wp = False
            self._yaw_swept_deg = 0.0
            self._wp_transit_s = 0.0

        speed = min(self.config.control.cruise_speed_xy_mps, max(0.10, 0.85 * dist_xy))
        vx_enu = (ex / max(1e-6, dist_xy)) * speed if dist_xy > 0.05 else 0.0
        vy_enu = (ey / max(1e-6, dist_xy)) * speed if dist_xy > 0.05 else 0.0
        vz = _clamp(1.0 * ez, -0.28, 0.28)

        vx_enu, vy_enu = self._apply_repulsion_enu(pose, vx_enu, vy_enu, non_targets)
        target_yaw_rel = math.degrees(math.atan2(ey, ex)) if dist_xy > 0.12 else wrap_angle_deg(pose.yaw_deg - yaw0_deg)
        cur_yaw_rel = wrap_angle_deg(pose.yaw_deg - yaw0_deg)
        yaw_err = wrap_angle_deg(target_yaw_rel - cur_yaw_rel)
        yaw_rate = _clamp(1.1 * yaw_err, -self.config.control.max_yaw_rate_degps, self.config.control.max_yaw_rate_degps)

        vx_b, vy_b = self._enu_to_body(vx_enu, vy_enu, pose.yaw_deg, yaw0_deg)
        return VelocityCommand(vx_b, vy_b, vz, yaw_rate), (wx, wy, wz)

    def compute_visual_approach_command(
        self,
        pose: Pose3D,
        yaw0_deg: float,
        obs: EstimatedBalloonObservation,
        non_targets: list[TrackedBalloon],
        hold_mode: bool,
        balloon_diameter_m: float | None = None,
    ) -> VelocityCommand:
        """Servo-controle visual em BODY para aproximar e manter 0 < d <= 0,05 m (R04).

        Quando alinhado ao nariz (+X BODY), a ponta frontal do envelope de hélices está em
        x = +half_length_x_m. Logo, para manter folga `d_sp = 0,034 m`:
            bx_des = half_length_x_m + r_balloon + d_sp
        """
        acc = self.config.acceptance
        s_cfg = self.config.search
        env = self.config.envelope
        r_nom = 0.5 * (balloon_diameter_m or self.config.nominal_balloon_diameter_m)

        bx, by, bz = obs.center_body_flu
        bx_des = env.half_length_x_m + r_nom + acc.target_hold_setpoint_m
        # Mantém o centro do balão alinhado ao eixo óptico vertical da câmera (oz)
        # para que o equador do balão fique centralizado na imagem em 16:9.
        cam_oz = self.config.camera.mount_offset_body_m[2]

        err_x = bx - bx_des
        err_y = by
        err_z = bz - cam_oz
        err_yaw = obs.bearing_yaw_err_deg

        # Proteção anticolisão imediata: se a folga cair abaixo de 1,8 cm, recua suavemente
        if obs.surface_distance_m < 0.018:
            vx_b = -0.10
            vy_b = _clamp(0.7 * err_y, -0.06, 0.06)
            vz = _clamp(0.9 * err_z, -0.10, 0.10)
            yaw_rate = _clamp(1.2 * err_yaw, -18.0, 18.0)
            return VelocityCommand(vx_b, vy_b, vz, yaw_rate)

        # Velocidade máxima adaptativa por distância (longe -> perto -> fina)
        if hold_mode or obs.surface_distance_m <= s_cfg.fine_zone_m:
            v_lim = 0.09 if hold_mode else s_cfg.approach_speed_fine_mps
            kp_x, kp_y, kp_z = 1.45, 1.10, 1.05
        elif obs.surface_distance_m <= s_cfg.near_zone_m:
            v_lim = s_cfg.approach_speed_near_mps
            kp_x, kp_y, kp_z = 0.75, 0.85, 0.95
        else:
            v_lim = s_cfg.approach_speed_far_mps
            kp_x, kp_y, kp_z = 0.70, 0.80, 0.95

        # Primeiro alinha yaw se o balão estiver fora do centro (evita recorte lateral perto do alvo)
        yaw_align_limit = 6.0 if obs.surface_distance_m <= 0.22 else 14.0
        if abs(err_yaw) > yaw_align_limit and not hold_mode:
            vx_b = 0.0
            vy_b = _clamp(kp_y * err_y, -0.10, 0.10)
        else:
            vx_b = _clamp(kp_x * err_x, -v_lim, v_lim)
            vy_b = _clamp(kp_y * err_y, -v_lim, v_lim)

        vz = _clamp(kp_z * err_z, -0.22, 0.22)
        yaw_rate = _clamp(1.35 * err_yaw, -self.config.control.max_yaw_rate_degps, self.config.control.max_yaw_rate_degps)

        # Converte brevemente para ENU para aplicar campo repulsivo de obstáculos e não-alvos (R06)
        vx_enu, vy_enu = self._body_to_enu(vx_b, vy_b, pose.yaw_deg, yaw0_deg)
        vx_enu, vy_enu = self._apply_repulsion_enu(pose, vx_enu, vy_enu, non_targets)
        vx_b, vy_b = self._enu_to_body(vx_enu, vy_enu, pose.yaw_deg, yaw0_deg)

        # Reaplica limite na zona fina para preservar suavidade nos 5 cm
        if hold_mode:
            vx_b = _clamp(vx_b, -0.08, 0.08)
            vy_b = _clamp(vy_b, -0.08, 0.08)
            vz = _clamp(vz, -0.08, 0.08)

        return VelocityCommand(vx_b, vy_b, vz, yaw_rate)

    def compute_retreat_point(self, pose: Pose3D, yaw0_deg: float) -> tuple[float, float, float]:
        """Calcula ponto seguro atrás da aeronave após neutralizar um balão."""
        rel_yaw_rad = math.radians(wrap_angle_deg(pose.yaw_deg - yaw0_deg))
        d = self.config.search.retreat_distance_m
        gf = self.config.safety.geofence
        rx = _clamp(pose.x_m - d * math.cos(rel_yaw_rad), gf.x_min + 0.25, gf.x_max - 0.25)
        ry = _clamp(pose.y_m - d * math.sin(rel_yaw_rad), gf.y_min + 0.25, gf.y_max - 0.25)
        rz = self.config.search.search_altitude_m
        return (rx, ry, rz)

    def _apply_repulsion_enu(
        self,
        pose: Pose3D,
        vx_enu: float,
        vy_enu: float,
        non_targets: list[TrackedBalloon],
    ) -> tuple[float, float]:
        """Aplica repulsão suave de obstáculos estáticos, balões não alvo e geofence (R06)."""
        env = self.config.envelope
        r_drone = math.hypot(env.half_length_x_m, env.half_width_y_m)
        acc = self.config.acceptance

        rep_x = 0.0
        rep_y = 0.0

        # 1. Obstáculos estáticos da sala
        obs_influence = acc.obstacle_clearance_margin_m + 0.18
        for obs in self.static_obstacles:
            if pose.z_m > (obs.z_max + 0.15) or pose.z_m < (obs.z_min - 0.15):
                continue
            qx = max(obs.x_min, min(obs.x_max, pose.x_m))
            qy = max(obs.y_min, min(obs.y_max, pose.y_m))
            dx = pose.x_m - qx
            dy = pose.y_m - qy
            dist_center = math.hypot(dx, dy)
            clearance = dist_center - r_drone
            if clearance < obs_influence and dist_center > 1e-4:
                strength = 0.45 * ((obs_influence - clearance) / obs_influence)
                rep_x += (dx / dist_center) * strength
                rep_y += (dy / dist_center) * strength

        # 2. Balões de cores não alvo e balões já neutralizados (evita intrusão e colisão R06)
        # Adiciona folga de +0,12 m sobre a margem declarada para absorver deriva indoor do VPS
        nt_margin = acc.non_target_clearance_margin_m + 0.12
        nt_influence = nt_margin + 0.45
        r_b = 0.5 * self.config.nominal_balloon_diameter_m
        for nt in non_targets:
            dx = pose.x_m - nt.x_m
            dy = pose.y_m - nt.y_m
            dist_center = math.hypot(dx, dy)
            clearance = dist_center - (r_drone + r_b)
            if clearance < nt_influence and dist_center > 1e-4:
                ux = dx / dist_center
                uy = dy / dist_center
                # Repulsão progressiva + contorno tangencial pelo lado alinhado ao movimento desejado
                frac = (nt_influence - clearance) / max(0.10, nt_influence - nt_margin)
                strength = min(0.95, 0.40 * frac + (0.55 if clearance < (nt_margin + 0.14) else 0.0))
                tx, ty = -uy, ux
                if (tx * vx_enu + ty * vy_enu) < 0.0:
                    tx, ty = uy, -ux
                tang = 0.30 * min(1.0, frac)
                rep_x += ux * strength + tx * tang
                rep_y += uy * strength + ty * tang

        # 3. Margem suave do geofence
        gf = self.config.safety.geofence
        margin = 0.25
        if pose.x_m < gf.x_min + margin:
            rep_x += 0.25
        elif pose.x_m > gf.x_max - margin:
            rep_x -= 0.25
        if pose.y_m < gf.y_min + margin:
            rep_y += 0.25
        elif pose.y_m > gf.y_max - margin:
            rep_y -= 0.25

        vx_out = vx_enu + rep_x
        vy_out = vy_enu + rep_y
        spd = math.hypot(vx_out, vy_out)
        max_spd = self.config.control.max_speed_xy_mps
        if spd > max_spd and spd > 1e-6:
            scale = max_spd / spd
            vx_out *= scale
            vy_out *= scale
        return vx_out, vy_out

    def _enu_to_body(
        self,
        vx_enu: float,
        vy_enu: float,
        yaw_deg: float,
        yaw0_deg: float,
    ) -> tuple[float, float]:
        rel = math.radians(wrap_angle_deg(yaw_deg - yaw0_deg))
        c = math.cos(rel)
        s = math.sin(rel)
        return (vx_enu * c + vy_enu * s, -vx_enu * s + vy_enu * c)

    def _body_to_enu(
        self,
        vx_b: float,
        vy_b: float,
        yaw_deg: float,
        yaw0_deg: float,
    ) -> tuple[float, float]:
        rel = math.radians(wrap_angle_deg(yaw_deg - yaw0_deg))
        c = math.cos(rel)
        s = math.sin(rel)
        return (vx_b * c - vy_b * s, vx_b * s + vy_b * c)
