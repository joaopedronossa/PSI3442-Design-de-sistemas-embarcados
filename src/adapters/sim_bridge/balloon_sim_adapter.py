"""Adaptador de simulação 3D com câmera para o Projeto 2 (compatível com DroneAdapter)."""

from __future__ import annotations

import time

import numpy as np

from src.adapters.common.balloon_config import BalloonMissionConfig
from src.adapters.common.drone_adapter import DroneAdapter
from src.adapters.common.types import SimGroundTruth, TelemetryFrame, VelocityCommand
from src.simulator.balloon_world import (
    BalloonClassroomSimulator,
    BalloonScenarioConfig,
    BalloonWorldGroundTruth,
)


class BalloonSimAdapter(DroneAdapter):
    """Expõe telemetria + quadros RGB da câmera simulada sem vazar verdade de referência."""

    def __init__(
        self,
        mission_config: BalloonMissionConfig,
        scenario: BalloonScenarioConfig,
        realtime_sleep: bool = False,
    ) -> None:
        self.mission_config = mission_config
        self.scenario = scenario
        self.realtime_sleep = realtime_sleep
        self.world = BalloonClassroomSimulator(
            scenario=scenario,
            camera=mission_config.camera,
            envelope=mission_config.envelope,
            target_colors=mission_config.target_colors,
            non_target_clearance_m=mission_config.acceptance.non_target_clearance_margin_m,
            independent_unc_m=mission_config.acceptance.independent_validation_uncertainty_m,
        )
        self._connected = False
        self._camera_enabled = True
        self._last_frame_rgb: np.ndarray | None = None
        self._last_frame_s: float = -1.0

    @property
    def environment_name(self) -> str:
        return "simulation"

    @property
    def time_scale(self) -> float:
        return self.scenario.sim_time_scale if not self.realtime_sleep else 1.0

    def now_s(self) -> float:
        return self.world.physics.time_s

    def connect(self) -> None:
        self._connected = True

    def disconnect(self) -> None:
        self._connected = False

    def takeoff(self) -> None:
        if not self._connected:
            raise RuntimeError("BalloonSimAdapter não conectado.")
        self.world.physics.takeoff()

    def land(self) -> None:
        if not self._connected:
            raise RuntimeError("BalloonSimAdapter não conectado.")
        self.world.physics.land()

    def send_velocity(self, cmd: VelocityCommand) -> None:
        if not self._connected:
            raise RuntimeError("BalloonSimAdapter não conectado.")
        self.world.physics.send_velocity(cmd)

    def stop_hover(self) -> None:
        if not self._connected:
            raise RuntimeError("BalloonSimAdapter não conectado.")
        self.world.physics.stop_hover()

    def get_telemetry(self) -> TelemetryFrame:
        return self.world.physics.get_telemetry()

    def set_camera_stream(
        self,
        enabled: bool,
        target_fps: int = 15,
        jpeg_quality: int = 70,
    ) -> None:
        self._camera_enabled = enabled

    def get_camera_rgb(self) -> np.ndarray | None:
        """Retorna imagem RGB (H, W, 3) uint8 da câmera simulada (mesma interface do real)."""
        if not self._camera_enabled:
            return None
        now = self.now_s()
        if self._last_frame_rgb is None or (now - self._last_frame_s) >= (1.0 / max(1, self.mission_config.camera.target_fps)):
            self._last_frame_rgb = self.world.render_camera_rgb()
            self._last_frame_s = now
        return self._last_frame_rgb

    def step(self, dt_s: float) -> None:
        self.world.physics.step(dt_s)
        if self.realtime_sleep and self.time_scale > 0:
            time.sleep(dt_s / self.time_scale)

    def get_ground_truth_for_eval(self) -> SimGroundTruth | None:
        return self.world.physics.get_ground_truth()

    def get_world_ground_truth_for_eval(self) -> BalloonWorldGroundTruth:
        """Exclusivo para auditoria pós-voo (R05 — jamais acessado pelo algoritmo)."""
        return self.world.evaluate_ground_truth()
