"""Estruturas de dados compartilhadas entre adaptadores e núcleo de missão."""

from __future__ import annotations

from dataclasses import asdict, dataclass, field
from typing import Any


@dataclass(frozen=True)
class Waypoint:
    """Vértice de trajetória no referencial local ENU (metros)."""

    id: str
    x_m: float
    y_m: float
    z_m: float
    hover_s: float = 0.0


@dataclass(frozen=True)
class Pose3D:
    """Estado cinemático estimado no referencial LOCAL_ENU_TAKEOFF."""

    timestamp_s: float
    x_m: float
    y_m: float
    z_m: float
    vx_mps: float
    vy_mps: float
    vz_mps: float
    yaw_deg: float

    @property
    def speed_3d_mps(self) -> float:
        return (self.vx_mps ** 2 + self.vy_mps ** 2 + self.vz_mps ** 2) ** 0.5

    @property
    def speed_xy_mps(self) -> float:
        return (self.vx_mps ** 2 + self.vy_mps ** 2) ** 0.5


@dataclass(frozen=True)
class VelocityCommand:
    """Comando de velocidade enviado no referencial BODY (Virtual Stick)."""

    vx_body_mps: float = 0.0
    vy_body_mps: float = 0.0
    vz_up_mps: float = 0.0
    yaw_rate_degps: float = 0.0

    def to_dict(self) -> dict[str, float]:
        return asdict(self)


@dataclass(frozen=True)
class TelemetryFrame:
    """Observação de telemetria disponibilizada pelo adaptador (sem verdade de referência)."""

    timestamp_s: float
    link_ok: bool
    is_flying: bool
    motors_on: bool
    vps_ok: bool
    ultrasonic_height_m: float | None
    baro_relative_altitude_m: float
    vx_body_mps: float
    vy_body_mps: float
    vz_up_mps: float
    yaw_deg: float
    battery_pct: float
    flight_mode: str = "VISION"


@dataclass(frozen=True)
class SimGroundTruth:
    """Verdade de referência exclusiva do simulador (usada apenas em avaliação pós-voo)."""

    timestamp_s: float
    x_m: float
    y_m: float
    z_m: float
    vx_mps: float
    vy_mps: float
    vz_mps: float
    yaw_deg: float
    is_flying: bool
    motors_on: bool


@dataclass(frozen=True)
class EventRecord:
    """Evento discreto de supervisão registrado durante a missão."""

    timestamp_s: float
    event_type: str
    state: str
    message: str
    details: dict[str, Any] = field(default_factory=dict)

    def to_dict(self) -> dict[str, Any]:
        return {
            "timestamp_s": round(self.timestamp_s, 4),
            "event_type": self.event_type,
            "state": self.state,
            "message": self.message,
            "details": self.details,
        }
