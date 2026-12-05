"""Implementação de DroneAdapter para o simulador 3D do DJI Mini 4 Pro."""

from __future__ import annotations

import time

from src.adapters.common.drone_adapter import DroneAdapter
from src.adapters.common.types import SimGroundTruth, TelemetryFrame, VelocityCommand
from src.simulator.mini4pro_physics import Mini4ProSimulator, ScenarioConfig


class SimAdapter(DroneAdapter):
    """Conecta o núcleo de missão ao Mini4ProSimulator respeitando o contrato DroneAdapter."""

    def __init__(self, scenario: ScenarioConfig, realtime_sleep: bool = False) -> None:
        self.scenario = scenario
        self.realtime_sleep = realtime_sleep
        self.sim = Mini4ProSimulator(scenario)
        self._connected = False

    @property
    def environment_name(self) -> str:
        return "simulation"

    @property
    def time_scale(self) -> float:
        return self.scenario.sim_time_scale if not self.realtime_sleep else 1.0

    def now_s(self) -> float:
        return self.sim.time_s

    def connect(self) -> None:
        self._connected = True

    def disconnect(self) -> None:
        self._connected = False

    def takeoff(self) -> None:
        if not self._connected:
            raise RuntimeError("SimAdapter não conectado.")
        self.sim.takeoff()

    def land(self) -> None:
        if not self._connected:
            raise RuntimeError("SimAdapter não conectado.")
        self.sim.land()

    def send_velocity(self, cmd: VelocityCommand) -> None:
        if not self._connected:
            raise RuntimeError("SimAdapter não conectado.")
        self.sim.send_velocity(cmd)

    def stop_hover(self) -> None:
        if not self._connected:
            raise RuntimeError("SimAdapter não conectado.")
        self.sim.stop_hover()

    def get_telemetry(self) -> TelemetryFrame:
        return self.sim.get_telemetry()

    def step(self, dt_s: float) -> None:
        self.sim.step(dt_s)
        if self.realtime_sleep and self.time_scale > 0:
            time.sleep(dt_s / self.time_scale)

    def get_ground_truth_for_eval(self) -> SimGroundTruth | None:
        return self.sim.get_ground_truth()
