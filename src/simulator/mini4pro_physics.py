"""Modelo físico 3D e sensores ruidosos do DJI Mini 4 Pro em ambiente indoor.

Separa explicitamente a verdade de referência (SimGroundTruth) das observações
disponibilizadas ao algoritmo de missão (TelemetryFrame), conforme R05 e Seção 5.
"""

from __future__ import annotations

import json
import math
import random
from collections import deque
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from src.adapters.common.types import SimGroundTruth, TelemetryFrame, VelocityCommand


@dataclass(frozen=True)
class GustInjection:
    start_s: float
    end_s: float
    dvx_mps: float = 0.0
    dvy_mps: float = 0.0
    dvz_mps: float = 0.0


@dataclass(frozen=True)
class LinkLossInjection:
    start_s: float
    duration_s: float


@dataclass(frozen=True)
class BatteryDropInjection:
    at_s: float
    target_pct: float


@dataclass(frozen=True)
class ScenarioConfig:
    name: str
    description: str
    seed: int = 42
    sim_time_scale: float = 50.0
    initial_battery_pct: float = 92.0
    resting_offset_m: float = 0.025
    command_latency_s: float = 0.08
    tau_xy_s: float = 0.22
    tau_z_s: float = 0.18
    tau_yaw_s: float = 0.12
    vel_noise_std_mps: float = 0.015
    vps_moving_bias_x_mps: float = 0.004
    vps_moving_bias_y_mps: float = -0.003
    ultrasonic_noise_std_m: float = 0.015
    ultrasonic_quantization_m: float = 0.10
    baro_noise_std_m: float = 0.012
    baro_drift_rate_mps: float = 0.0005
    yaw_noise_std_deg: float = 0.20
    gusts: tuple[GustInjection, ...] = field(default_factory=tuple)
    link_losses: tuple[LinkLossInjection, ...] = field(default_factory=tuple)
    battery_drops: tuple[BatteryDropInjection, ...] = field(default_factory=tuple)


def load_scenario_config(path: str | Path) -> ScenarioConfig:
    raw: dict[str, Any] = json.loads(Path(path).read_text(encoding="utf-8"))
    faults = raw.get("faults", {})
    gusts = tuple(
        GustInjection(
            start_s=float(g["start_s"]),
            end_s=float(g["end_s"]),
            dvx_mps=float(g.get("dvx_mps", 0.0)),
            dvy_mps=float(g.get("dvy_mps", 0.0)),
            dvz_mps=float(g.get("dvz_mps", 0.0)),
        )
        for g in faults.get("gusts", [])
    )
    link_losses = tuple(
        LinkLossInjection(
            start_s=float(item["start_s"]),
            duration_s=float(item["duration_s"]),
        )
        for item in faults.get("link_losses", [])
    )
    battery_drops = tuple(
        BatteryDropInjection(
            at_s=float(item["at_s"]),
            target_pct=float(item["target_pct"]),
        )
        for item in faults.get("battery_drops", [])
    )
    noise = raw.get("sensor_model", {})
    dyn = raw.get("dynamics", {})
    return ScenarioConfig(
        name=str(raw["name"]),
        description=str(raw.get("description", "")),
        seed=int(raw.get("seed", 42)),
        sim_time_scale=float(raw.get("sim_time_scale", 50.0)),
        initial_battery_pct=float(raw.get("initial_battery_pct", 92.0)),
        resting_offset_m=float(raw.get("resting_offset_m", 0.025)),
        command_latency_s=float(dyn.get("command_latency_s", 0.08)),
        tau_xy_s=float(dyn.get("tau_xy_s", 0.22)),
        tau_z_s=float(dyn.get("tau_z_s", 0.18)),
        tau_yaw_s=float(dyn.get("tau_yaw_s", 0.12)),
        vel_noise_std_mps=float(noise.get("vel_noise_std_mps", 0.015)),
        vps_moving_bias_x_mps=float(noise.get("vps_moving_bias_x_mps", 0.004)),
        vps_moving_bias_y_mps=float(noise.get("vps_moving_bias_y_mps", -0.003)),
        ultrasonic_noise_std_m=float(noise.get("ultrasonic_noise_std_m", 0.015)),
        ultrasonic_quantization_m=float(noise.get("ultrasonic_quantization_m", 0.10)),
        baro_noise_std_m=float(noise.get("baro_noise_std_m", 0.012)),
        baro_drift_rate_mps=float(noise.get("baro_drift_rate_mps", 0.0005)),
        yaw_noise_std_deg=float(noise.get("yaw_noise_std_deg", 0.20)),
        gusts=gusts,
        link_losses=link_losses,
        battery_drops=battery_drops,
    )


def _clamp(val: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, val))


def _wrap_deg(angle_deg: float) -> float:
    return ((angle_deg + 180.0) % 360.0) - 180.0


class Mini4ProSimulator:
    """Simula a dinâmica 3D e os sensores indoor do DJI Mini 4 Pro."""

    def __init__(self, scenario: ScenarioConfig) -> None:
        self.scenario = scenario
        self._rng = random.Random(scenario.seed)

        self.time_s: float = 0.0
        self.x_m: float = 0.0
        self.y_m: float = 0.0
        self.z_m: float = scenario.resting_offset_m
        self.vx_mps: float = 0.0
        self.vy_mps: float = 0.0
        self.vz_mps: float = 0.0
        self.yaw_deg: float = 0.0
        self.yaw_rate_degps: float = 0.0

        self.is_flying: bool = False
        self.motors_on: bool = False
        self.auto_landing: bool = False
        self.battery_pct: float = scenario.initial_battery_pct
        self._baro_drift_m: float = 0.0
        self._applied_battery_drops: set[int] = set()

        self._cmd_queue: deque[tuple[float, VelocityCommand]] = deque()
        self._active_cmd: VelocityCommand = VelocityCommand()
        self._last_cmd_received_s: float = 0.0
        self._link_lost_since_s: float | None = None
        self.last_touchdown_vz_mps: float | None = None

    def takeoff(self) -> None:
        if not self.is_flying:
            self.motors_on = True
            self.is_flying = True
            self.auto_landing = False
            self.last_touchdown_vz_mps = None

    def land(self) -> None:
        if self.is_flying:
            self.auto_landing = True
            self._cmd_queue.clear()
            self._active_cmd = VelocityCommand(0.0, 0.0, -0.12, 0.0)

    def send_velocity(self, cmd: VelocityCommand) -> None:
        if not self.is_flying or self.auto_landing:
            return
        if not self._is_link_ok():
            return
        self._last_cmd_received_s = self.time_s
        deliver_at = self.time_s + self.scenario.command_latency_s
        self._cmd_queue.append((deliver_at, cmd))

    def stop_hover(self) -> None:
        self.send_velocity(VelocityCommand(0.0, 0.0, 0.0, 0.0))

    def _is_link_ok(self) -> bool:
        for loss in self.scenario.link_losses:
            if loss.start_s <= self.time_s < (loss.start_s + loss.duration_s):
                return False
        return True

    def _current_gust(self) -> tuple[float, float, float]:
        gx = gy = gz = 0.0
        for gust in self.scenario.gusts:
            if gust.start_s <= self.time_s <= gust.end_s:
                gx += gust.dvx_mps
                gy += gust.dvy_mps
                gz += gust.dvz_mps
        return gx, gy, gz

    def step(self, dt_s: float) -> None:
        if dt_s <= 0.0:
            return

        # Sub-stepping interno para estabilidade numérica
        substeps = max(1, int(math.ceil(dt_s / 0.01)))
        h = dt_s / substeps

        for _ in range(substeps):
            self.time_s += h

            # Injeção de queda súbita de bateria (para teste de failsafe)
            for idx, drop in enumerate(self.scenario.battery_drops):
                if idx not in self._applied_battery_drops and self.time_s >= drop.at_s:
                    self.battery_pct = min(self.battery_pct, drop.target_pct)
                    self._applied_battery_drops.add(idx)

            # Descarrega fila de comandos com latência simulada
            while self._cmd_queue and self._cmd_queue[0][0] <= self.time_s:
                _, self._active_cmd = self._cmd_queue.popleft()

            # Watchdog embarcado no adaptador Android: sem link/comando -> freia para hover
            # Se a perda de enlace persistir (> 2,0 s), aciona pouso vertical suave local (sem GNSS RTH)
            link_ok_now = self._is_link_ok()
            if not link_ok_now:
                if self._link_lost_since_s is None:
                    self._link_lost_since_s = self.time_s
            else:
                self._link_lost_since_s = None

            if self.is_flying and not self.auto_landing:
                if (not link_ok_now) or ((self.time_s - self._last_cmd_received_s) > 0.35):
                    self._active_cmd = VelocityCommand(0.0, 0.0, 0.0, 0.0)
                if self._link_lost_since_s is not None and (self.time_s - self._link_lost_since_s) >= 2.0:
                    self.auto_landing = True
                    self._cmd_queue.clear()
                    self._active_cmd = VelocityCommand(0.0, 0.0, -0.12, 0.0)

            if not self.is_flying:
                self.vx_mps = 0.0
                self.vy_mps = 0.0
                self.vz_mps = 0.0
                self.yaw_rate_degps = 0.0
                self.z_m = self.scenario.resting_offset_m
                continue

            # Descarga de bateria realista (~4%/min em voo interno)
            self.battery_pct = max(0.0, self.battery_pct - 0.067 * h)

            # Converte comando BODY -> LOCAL_ENU
            yaw_rad = math.radians(self.yaw_deg)
            cos_y = math.cos(yaw_rad)
            sin_y = math.sin(yaw_rad)
            cmd = self._active_cmd
            if self.auto_landing:
                cmd = VelocityCommand(0.0, 0.0, -0.12, 0.0)

            vx_target = _clamp(cmd.vx_body_mps * cos_y - cmd.vy_body_mps * sin_y, -5.0, 5.0)
            vy_target = _clamp(cmd.vx_body_mps * sin_y + cmd.vy_body_mps * cos_y, -5.0, 5.0)
            vz_target = _clamp(cmd.vz_up_mps, -5.0, 5.0)
            yaw_rate_target = _clamp(cmd.yaw_rate_degps, -90.0, 90.0)

            gx, gy, gz = self._current_gust()
            # Micro-turbulência interna de sala fechada
            turb_x = self._rng.gauss(0.0, 0.004)
            turb_y = self._rng.gauss(0.0, 0.004)
            turb_z = self._rng.gauss(0.0, 0.003)

            self.vx_mps += ((vx_target + gx + turb_x) - self.vx_mps) * (h / self.scenario.tau_xy_s)
            self.vy_mps += ((vy_target + gy + turb_y) - self.vy_mps) * (h / self.scenario.tau_xy_s)
            self.vz_mps += ((vz_target + gz + turb_z) - self.vz_mps) * (h / self.scenario.tau_z_s)
            self.yaw_rate_degps += (yaw_rate_target - self.yaw_rate_degps) * (h / self.scenario.tau_yaw_s)

            self.x_m += self.vx_mps * h
            self.y_m += self.vy_mps * h
            self.z_m += self.vz_mps * h
            self.yaw_deg = _wrap_deg(self.yaw_deg + self.yaw_rate_degps * h)

            # Deriva lenta do barômetro
            self._baro_drift_m += self._rng.gauss(
                self.scenario.baro_drift_rate_mps * h,
                0.0005 * math.sqrt(h),
            )

            # Contato com o piso (plano de repouso do ponto de referência)
            if self.z_m <= self.scenario.resting_offset_m:
                if self.vz_mps < 0.0:
                    self.last_touchdown_vz_mps = self.vz_mps
                self.z_m = self.scenario.resting_offset_m
                self.vx_mps = 0.0
                self.vy_mps = 0.0
                self.vz_mps = 0.0
                self.yaw_rate_degps = 0.0
                if self.auto_landing or vz_target < -0.02:
                    self.is_flying = False
                    self.motors_on = False
                    self.auto_landing = False

    def get_ground_truth(self) -> SimGroundTruth:
        return SimGroundTruth(
            timestamp_s=self.time_s,
            x_m=self.x_m,
            y_m=self.y_m,
            z_m=self.z_m,
            vx_mps=self.vx_mps,
            vy_mps=self.vy_mps,
            vz_mps=self.vz_mps,
            yaw_deg=self.yaw_deg,
            is_flying=self.is_flying,
            motors_on=self.motors_on,
        )

    def get_telemetry(self) -> TelemetryFrame:
        link_ok = self._is_link_ok()

        # Sensor inferior (KeyUltrasonicHeight): faixa válida 0,30-12,0 m, quantização em 1 dm
        ultrasonic_m: float | None = None
        if 0.30 <= self.z_m <= 12.0:
            raw_u = self.z_m + self._rng.gauss(0.0, self.scenario.ultrasonic_noise_std_m)
            q = self.scenario.ultrasonic_quantization_m
            ultrasonic_m = max(0.0, round(raw_u / q) * q)

        baro_m = max(
            0.0,
            self.z_m + self._baro_drift_m + self._rng.gauss(0.0, self.scenario.baro_noise_std_m),
        )

        # Velocidade em referencial BODY com ruído e pequeno viés de fluxo óptico em movimento
        yaw_rad = math.radians(self.yaw_deg)
        cos_y = math.cos(yaw_rad)
        sin_y = math.sin(yaw_rad)
        vx_body_true = self.vx_mps * cos_y + self.vy_mps * sin_y
        vy_body_true = -self.vx_mps * sin_y + self.vy_mps * cos_y

        moving_scale = 1.0 if (abs(vx_body_true) > 0.05 or abs(vy_body_true) > 0.05) else 0.0
        vx_body_obs = (
            vx_body_true
            + moving_scale * self.scenario.vps_moving_bias_x_mps
            + self._rng.gauss(0.0, self.scenario.vel_noise_std_mps)
        )
        vy_body_obs = (
            vy_body_true
            + moving_scale * self.scenario.vps_moving_bias_y_mps
            + self._rng.gauss(0.0, self.scenario.vel_noise_std_mps)
        )
        vz_obs = self.vz_mps + self._rng.gauss(0.0, self.scenario.vel_noise_std_mps * 0.7)
        yaw_obs = _wrap_deg(self.yaw_deg + self._rng.gauss(0.0, self.scenario.yaw_noise_std_deg))

        if not self.is_flying:
            vx_body_obs = 0.0
            vy_body_obs = 0.0
            vz_obs = 0.0

        return TelemetryFrame(
            timestamp_s=self.time_s,
            link_ok=link_ok,
            is_flying=self.is_flying,
            motors_on=self.motors_on,
            vps_ok=True,
            ultrasonic_height_m=ultrasonic_m,
            baro_relative_altitude_m=baro_m,
            vx_body_mps=vx_body_obs,
            vy_body_mps=vy_body_obs,
            vz_up_mps=vz_obs,
            yaw_deg=yaw_obs,
            battery_pct=self.battery_pct,
            flight_mode="VISION" if self.is_flying else "GROUND",
        )
