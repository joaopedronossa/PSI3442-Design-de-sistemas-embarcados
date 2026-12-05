"""Contrato de mensagens JSON sobre WebSocket (Python <-> Android MSDK v5).

Referências arquiteturais:
- SysML Nível 1: InterfacePythonAndroid (WebSocket/UDP JSON 20 Hz + heartbeat <= 0,40 s)
- SysML Nível n: Mod_DjiBridgePython <-> Mod_DjiAndroidAdapterKotlin

Convenção de eixos no protocolo (referencial BODY FLU — mão direita):
- +vx_body_mps : para frente (nariz da aeronave)
- +vy_body_mps : para a esquerda (90° anti-horário do nariz)
- +vz_up_mps   : para cima (perpendicular ao piso)
- +yaw_rate_degps : rotação anti-horária (CCW) olhando de cima

A conversão entre BODY FLU (protocolo Python) e VirtualStickFlightControlParam / NED
(DJI MSDK v5) ocorre exclusivamente no adaptador Android e pode ser aferida em bancada
via parâmetro explícito `AxisMapping`.
"""

from __future__ import annotations

import base64
import json
from dataclasses import asdict, dataclass
from typing import Any

from src.adapters.common.types import TelemetryFrame, VelocityCommand

PROTOCOL_VERSION = "1.0"
DEFAULT_BRIDGE_PORT = 8765


@dataclass(frozen=True)
class AxisMapping:
    """Mapeamento configurável BODY FLU -> DJI VirtualStickFlightControlParam.

    Padrão fundamentado na documentação do DJI MSDK v5 com
    FlightCoordinateSystem.BODY + RollPitchControlMode.VELOCITY:
    - pitch = forward_sign * vx_body_mps (padrão +1.0 ou -1.0 conforme teste de bancada)
    - roll  = lateral_sign * vy_body_mps (como +roll DJI = direita e +vy FLU = esquerda, padrão -1.0)
    - verticalThrottle = vertical_sign * vz_up_mps (padrão +1.0)
    - yaw = yaw_sign * yaw_rate_degps (como +yaw DJI = horário/CW e +yaw_rate FLU = CCW, padrão -1.0)
    - swap_pitch_roll: permite inverter pitch/roll caso o firmware do modelo mapeie trocado
      em modo VELOCITY (risco mitigado pelo script bench_axis_check.py).
    """

    forward_sign: float = 1.0
    lateral_sign: float = -1.0
    vertical_sign: float = 1.0
    yaw_sign: float = -1.0
    swap_pitch_roll: bool = False

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass(frozen=True)
class CameraFramePacket:
    """Quadro de câmera recebido do ICameraStreamManager (uso no Projeto 2)."""

    timestamp_s: float
    width: int
    height: int
    image_format: str
    payload: bytes


def encode_message(payload: dict[str, Any]) -> str:
    return json.dumps(payload, separators=(",", ":"), ensure_ascii=False)


def decode_message(raw_text: str) -> dict[str, Any]:
    data = json.loads(raw_text)
    if not isinstance(data, dict):
        raise ValueError("Mensagem JSON do protocolo DJI deve ser um objeto.")
    return data


def build_hello_message(
    seq: int,
    timestamp_s: float,
    axis_mapping: AxisMapping,
    auth_token: str = "",
) -> dict[str, Any]:
    return {
        "type": "hello",
        "protocol_version": PROTOCOL_VERSION,
        "client": "psi3442_python_mission",
        "seq": seq,
        "timestamp_s": round(timestamp_s, 4),
        "auth_token": auth_token,
        "axis_mapping": axis_mapping.to_dict(),
    }


def build_heartbeat_message(seq: int, timestamp_s: float) -> dict[str, Any]:
    return {
        "type": "heartbeat",
        "seq": seq,
        "timestamp_s": round(timestamp_s, 4),
    }


def build_command_message(
    cmd_type: str,
    seq: int,
    timestamp_s: float,
    extra: dict[str, Any] | None = None,
) -> dict[str, Any]:
    msg: dict[str, Any] = {
        "type": cmd_type,
        "seq": seq,
        "timestamp_s": round(timestamp_s, 4),
    }
    if extra:
        msg.update(extra)
    return msg


def build_velocity_message(
    seq: int,
    timestamp_s: float,
    cmd: VelocityCommand,
) -> dict[str, Any]:
    return {
        "type": "velocity",
        "seq": seq,
        "timestamp_s": round(timestamp_s, 4),
        "vx_body_mps": round(float(cmd.vx_body_mps), 4),
        "vy_body_mps": round(float(cmd.vy_body_mps), 4),
        "vz_up_mps": round(float(cmd.vz_up_mps), 4),
        "yaw_rate_degps": round(float(cmd.yaw_rate_degps), 4),
    }


def parse_telemetry_message(
    msg: dict[str, Any],
    local_timestamp_s: float,
) -> TelemetryFrame:
    """Converte um pacote JSON 'telemetry' do Android em TelemetryFrame."""
    ultra_raw = msg.get("ultrasonic_height_m")
    ultrasonic_m: float | None = None if ultra_raw is None else float(ultra_raw)

    # Link só é considerado OK se o Android reportar link_ok e produto conectado
    product_ok = bool(msg.get("product_connected", True))
    link_ok = bool(msg.get("link_ok", True)) and product_ok

    return TelemetryFrame(
        timestamp_s=local_timestamp_s,
        link_ok=link_ok,
        is_flying=bool(msg.get("is_flying", False)),
        motors_on=bool(msg.get("motors_on", False)),
        vps_ok=bool(msg.get("vps_ok", True)),
        ultrasonic_height_m=ultrasonic_m,
        baro_relative_altitude_m=float(msg.get("baro_relative_altitude_m", 0.0)),
        vx_body_mps=float(msg.get("vx_body_mps", 0.0)),
        vy_body_mps=float(msg.get("vy_body_mps", 0.0)),
        vz_up_mps=float(msg.get("vz_up_mps", 0.0)),
        yaw_deg=float(msg.get("yaw_deg", 0.0)),
        battery_pct=float(msg.get("battery_pct", 0.0)),
        flight_mode=str(msg.get("flight_mode", "UNKNOWN")),
    )


def parse_camera_frame_message(
    msg: dict[str, Any],
    local_timestamp_s: float,
) -> CameraFramePacket:
    """Converte um pacote JSON 'camera_frame' (JPEG base64) em CameraFramePacket."""
    data_b64 = str(msg.get("data_b64", ""))
    payload = base64.b64decode(data_b64) if data_b64 else b""
    return CameraFramePacket(
        timestamp_s=local_timestamp_s,
        width=int(msg.get("width", 0)),
        height=int(msg.get("height", 0)),
        image_format=str(msg.get("format", "JPEG")),
        payload=payload,
    )
