"""Estimador de pose 3D indoor (LOCAL_ENU_TAKEOFF) usando apenas observações de telemetria.

- Altura z: filtro complementar entre velocidade vertical, barômetro relativo e sensor
  inferior (KeyUltrasonicHeight em decímetros na faixa 0,30-12,0 m).
- Posição horizontal (x, y): integração de velocidade VPS (BODY -> LOCAL_ENU) com
  detecção de repouso (ZUPT) para reduzir deriva durante os 60 s de voo pairado.
"""

from __future__ import annotations

import math

from src.adapters.common.types import Pose3D, TelemetryFrame, VelocityCommand


def wrap_angle_deg(angle_deg: float) -> float:
    return ((angle_deg + 180.0) % 360.0) - 180.0


class IndoorStateEstimator:
    """Estima (x, y, z, vx, vy, vz, yaw) no referencial local da decolagem."""

    def __init__(self, resting_offset_m: float = 0.025) -> None:
        self.resting_offset_m = resting_offset_m
        self._initialized = False
        self._last_timestamp_s: float | None = None

        self.yaw0_deg: float = 0.0
        self._baro_bias_m: float = 0.0
        self._x_m: float = 0.0
        self._y_m: float = 0.0
        self._z_m: float = resting_offset_m

        self._vx_filt: float = 0.0
        self._vy_filt: float = 0.0
        self._vz_filt: float = 0.0
        self._yaw_deg: float = 0.0

    def reset(self, telemetry: TelemetryFrame) -> Pose3D:
        """Fixa origem (0, 0, z_repouso) e orientação inicial yaw_0 no instante de decolagem."""
        self.yaw0_deg = telemetry.yaw_deg
        self._baro_bias_m = telemetry.baro_relative_altitude_m - self.resting_offset_m
        self._x_m = 0.0
        self._y_m = 0.0
        self._z_m = self.resting_offset_m
        self._vx_filt = 0.0
        self._vy_filt = 0.0
        self._vz_filt = 0.0
        self._yaw_deg = telemetry.yaw_deg
        self._last_timestamp_s = telemetry.timestamp_s
        self._initialized = True
        return self.current_pose(telemetry.timestamp_s)

    def current_pose(self, timestamp_s: float) -> Pose3D:
        return Pose3D(
            timestamp_s=timestamp_s,
            x_m=self._x_m,
            y_m=self._y_m,
            z_m=self._z_m,
            vx_mps=self._vx_filt,
            vy_mps=self._vy_filt,
            vz_mps=self._vz_filt,
            yaw_deg=self._yaw_deg,
        )

    def update(
        self,
        telemetry: TelemetryFrame,
        last_cmd: VelocityCommand | None = None,
    ) -> Pose3D:
        """Atualiza o estado estimado a partir de um novo TelemetryFrame."""
        if not self._initialized:
            return self.reset(telemetry)

        assert self._last_timestamp_s is not None
        dt = max(0.0, telemetry.timestamp_s - self._last_timestamp_s)
        self._last_timestamp_s = telemetry.timestamp_s

        if not telemetry.link_ok:
            # Sem telemetria fresca, mantém última estimativa congelada
            return self.current_pose(telemetry.timestamp_s)

        # Filtro passa-baixa leve nas velocidades medidas para reduzir ruído de alta frequência
        alpha_v = 0.35
        rel_yaw_deg = wrap_angle_deg(telemetry.yaw_deg - self.yaw0_deg)
        rel_yaw_rad = math.radians(rel_yaw_deg)
        cos_y = math.cos(rel_yaw_rad)
        sin_y = math.sin(rel_yaw_rad)

        vx_enu_raw = telemetry.vx_body_mps * cos_y - telemetry.vy_body_mps * sin_y
        vy_enu_raw = telemetry.vx_body_mps * sin_y + telemetry.vy_body_mps * cos_y
        vz_raw = telemetry.vz_up_mps

        self._vx_filt += alpha_v * (vx_enu_raw - self._vx_filt)
        self._vy_filt += alpha_v * (vy_enu_raw - self._vy_filt)
        self._vz_filt += alpha_v * (vz_raw - self._vz_filt)
        self._yaw_deg = telemetry.yaw_deg

        if not telemetry.is_flying:
            self._vx_filt = 0.0
            self._vy_filt = 0.0
            self._vz_filt = 0.0
            self._z_m = self.resting_offset_m
            return self.current_pose(telemetry.timestamp_s)

        # Integração horizontal com ZUPT leve quando comando horizontal é nulo e velocidade está no piso de ruído
        cmd_zero_xy = (
            last_cmd is not None
            and abs(last_cmd.vx_body_mps) < 0.01
            and abs(last_cmd.vy_body_mps) < 0.01
        )
        speed_xy = math.hypot(self._vx_filt, self._vy_filt)
        if not (cmd_zero_xy and speed_xy < 0.025):
            self._x_m += self._vx_filt * dt
            self._y_m += self._vy_filt * dt

        # Estimação de altura z: predição por vz + fusão com barômetro calibrado + correção lenta pelo ultrassônico (1 dm)
        z_pred = max(self.resting_offset_m, self._z_m + self._vz_filt * dt)
        z_baro = max(self.resting_offset_m, telemetry.baro_relative_altitude_m - self._baro_bias_m)

        if telemetry.ultrasonic_height_m is not None:
            # Atualiza viés lento do barômetro por média móvel exponencial (sem acúmulo/runaway)
            baro_minus_ultra = (
                telemetry.baro_relative_altitude_m - self._baro_bias_m
            ) - telemetry.ultrasonic_height_m
            self._baro_bias_m += 0.02 * baro_minus_ultra
            z_baro = max(
                self.resting_offset_m,
                telemetry.baro_relative_altitude_m - self._baro_bias_m,
            )
            # Fusão suave: combina predição cinemática, barômetro sem deriva e ultrassônico quantizado
            self._z_m = 0.55 * z_pred + 0.35 * z_baro + 0.10 * telemetry.ultrasonic_height_m
        else:
            # Abaixo de 0,30 m (zona final de pouso), confia em predição + barômetro já calibrado
            self._z_m = 0.60 * z_pred + 0.40 * z_baro

        return self.current_pose(telemetry.timestamp_s)
