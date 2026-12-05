"""Contratos compartilhados de telemetria, comando e interface de drone."""

from .config_loader import MissionConfig, load_mission_config
from .drone_adapter import DroneAdapter
from .types import (
    EventRecord,
    Pose3D,
    SimGroundTruth,
    TelemetryFrame,
    VelocityCommand,
    Waypoint,
)

__all__ = [
    "DroneAdapter",
    "EventRecord",
    "MissionConfig",
    "Pose3D",
    "SimGroundTruth",
    "TelemetryFrame",
    "VelocityCommand",
    "Waypoint",
    "load_mission_config",
]
