"""Planejador de segmentos retos com perfil trapezoidal de velocidade."""

from __future__ import annotations

import math
from dataclasses import dataclass

from src.adapters.common.types import Waypoint


@dataclass(frozen=True)
class LegReference:
    """Referência instantânea (posição + velocidade feedforward) ao longo de uma aresta."""

    x_m: float
    y_m: float
    z_m: float
    vx_ff_mps: float
    vy_ff_mps: float
    progress: float
    finished: bool


def cross_track_error_xy(x_m: float, y_m: float, start: Waypoint, end: Waypoint) -> float:
    """Calcula a distância perpendicular (m) do ponto (x, y) ao segmento start -> end."""
    dx = end.x_m - start.x_m
    dy = end.y_m - start.y_m
    seg_len_sq = dx * dx + dy * dy
    if seg_len_sq < 1e-9:
        return math.hypot(x_m - end.x_m, y_m - end.y_m)
    t = ((x_m - start.x_m) * dx + (y_m - start.y_m) * dy) / seg_len_sq
    t = max(0.0, min(1.0, t))
    proj_x = start.x_m + t * dx
    proj_y = start.y_m + t * dy
    return math.hypot(x_m - proj_x, y_m - proj_y)


class TrapezoidalLegPlanner:
    """Gera referência suave com rampa de aceleração, cruzeiro e desaceleração."""

    def __init__(
        self,
        start: Waypoint,
        end: Waypoint,
        cruise_speed_mps: float,
        max_accel_mps2: float,
    ) -> None:
        self.start = start
        self.end = end
        self.dx = end.x_m - start.x_m
        self.dy = end.y_m - start.y_m
        self.distance_m = math.hypot(self.dx, self.dy)

        if self.distance_m > 1e-6:
            self.ux = self.dx / self.distance_m
            self.uy = self.dy / self.distance_m
        else:
            self.ux = 0.0
            self.uy = 0.0

        self.v_cruise = max(0.05, cruise_speed_mps)
        self.accel = max(0.05, max_accel_mps2)

        # Verifica se o perfil é trapezoidal completo ou triangular (trecho curto)
        v_peak = min(self.v_cruise, math.sqrt(self.distance_m * self.accel))
        self.v_peak = v_peak
        self.t_accel = v_peak / self.accel
        d_accel = 0.5 * self.accel * (self.t_accel ** 2)
        d_cruise = max(0.0, self.distance_m - 2.0 * d_accel)
        self.t_cruise = d_cruise / v_peak if v_peak > 1e-6 else 0.0
        self.total_duration_s = 2.0 * self.t_accel + self.t_cruise

    def sample(self, elapsed_s: float) -> LegReference:
        """Retorna a referência desejada para o tempo decorrido na aresta."""
        if self.distance_m < 1e-6 or elapsed_s >= self.total_duration_s:
            return LegReference(
                x_m=self.end.x_m,
                y_m=self.end.y_m,
                z_m=self.end.z_m,
                vx_ff_mps=0.0,
                vy_ff_mps=0.0,
                progress=1.0,
                finished=True,
            )

        t = max(0.0, elapsed_s)
        if t < self.t_accel:
            s = 0.5 * self.accel * (t ** 2)
            v = self.accel * t
        elif t < (self.t_accel + self.t_cruise):
            t_c = t - self.t_accel
            s = 0.5 * self.accel * (self.t_accel ** 2) + self.v_peak * t_c
            v = self.v_peak
        else:
            t_rem = max(0.0, self.total_duration_s - t)
            s = self.distance_m - 0.5 * self.accel * (t_rem ** 2)
            v = self.accel * t_rem

        progress = max(0.0, min(1.0, s / self.distance_m))
        z_ref = self.start.z_m + progress * (self.end.z_m - self.start.z_m)
        return LegReference(
            x_m=self.start.x_m + self.ux * s,
            y_m=self.start.y_m + self.uy * s,
            z_m=z_ref,
            vx_ff_mps=self.ux * v,
            vy_ff_mps=self.uy * v,
            progress=progress,
            finished=False,
        )
