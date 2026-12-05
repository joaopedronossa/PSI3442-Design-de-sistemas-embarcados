"""Implementação de DroneAdapter para voo real via App Android (DJI MSDK v5 + RC-N2/RC-N3).

Fluxo completo em voo real (Seção 6):
  Aplicação Python (DjiBridgeAdapter)
    <-- Wi-Fi local (WebSocket JSON 20 Hz + heartbeat <= 0,40 s) -->
  App Android Kotlin arm64-v8a (dji_android_adapter / DJI MSDK v5)
    <-- Cabo USB-C (USB Accessory) -->
  Controle Remoto DJI RC-N2 / RC-N3 (sem tela)
    <-- Enlace DJI O4 -->
  Aeronave DJI Mini 4 Pro
"""

from __future__ import annotations

import math
import threading
import time
from dataclasses import dataclass, field
from typing import Any

from src.adapters.common.drone_adapter import DroneAdapter
from src.adapters.common.types import TelemetryFrame, VelocityCommand
from src.adapters.dji_bridge.protocol import (
    AxisMapping,
    CameraFramePacket,
    DEFAULT_BRIDGE_PORT,
    build_command_message,
    build_heartbeat_message,
    build_hello_message,
    build_velocity_message,
    decode_message,
    encode_message,
    parse_camera_frame_message,
    parse_telemetry_message,
)
from src.adapters.dji_bridge.ws_client import SimpleWebSocketClient, WebSocketError


def _clamp(val: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, val))


@dataclass(frozen=True)
class DjiBridgeConfig:
    """Parâmetros de conexão e segurança do adaptador Python <-> Android."""

    host: str = "192.168.1.100"
    port: int = DEFAULT_BRIDGE_PORT
    path: str = "/"
    auth_token: str = ""
    connect_timeout_s: float = 5.0
    first_telemetry_timeout_s: float = 3.0
    telemetry_stale_timeout_s: float = 0.40
    heartbeat_interval_s: float = 0.10
    max_vel_xy_mps: float = 0.60
    max_vel_z_mps: float = 0.50
    max_yaw_rate_degps: float = 30.0
    axis_mapping: AxisMapping = field(default_factory=AxisMapping)
    environment_label: str = "real_flight"


class DjiBridgeAdapter(DroneAdapter):
    """Cliente WebSocket Python que implementa o contrato DroneAdapter."""

    def __init__(self, config: DjiBridgeConfig | None = None) -> None:
        self.config = config or DjiBridgeConfig()
        self._client = SimpleWebSocketClient(
            host=self.config.host,
            port=self.config.port,
            path=self.config.path,
            timeout_s=self.config.connect_timeout_s,
        )

        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._first_telem_event = threading.Event()
        self._recv_thread: threading.Thread | None = None

        self._connected = False
        self._t0_monotonic: float = 0.0
        self._seq: int = 0
        self._last_tx_monotonic: float = 0.0
        self._last_rx_telem_monotonic: float = 0.0
        self._next_step_deadline: float | None = None

        self._latest_telemetry: TelemetryFrame | None = None
        self._latest_server_status: dict[str, Any] = {}
        self._latest_camera_frame: CameraFramePacket | None = None
        self._last_error: str | None = None
        self._rx_telemetry_count: int = 0
        self._tx_command_count: int = 0

    @property
    def environment_name(self) -> str:
        return self.config.environment_label

    @property
    def time_scale(self) -> float:
        return 1.0

    @property
    def last_error(self) -> str | None:
        with self._lock:
            return self._last_error

    @property
    def server_status(self) -> dict[str, Any]:
        with self._lock:
            return dict(self._latest_server_status)

    @property
    def stats(self) -> dict[str, int]:
        with self._lock:
            return {
                "rx_telemetry_count": self._rx_telemetry_count,
                "tx_command_count": self._tx_command_count,
            }

    def now_s(self) -> float:
        if self._t0_monotonic <= 0.0:
            return 0.0
        return max(0.0, time.monotonic() - self._t0_monotonic)

    def _next_seq(self) -> int:
        with self._lock:
            self._seq += 1
            return self._seq

    def _send_json(self, payload: dict[str, Any]) -> None:
        raw = encode_message(payload)
        self._client.send_text(raw)
        now_m = time.monotonic()
        with self._lock:
            self._last_tx_monotonic = now_m
            self._tx_command_count += 1

    def connect(self) -> None:
        if self._connected:
            return

        self._stop_event.clear()
        self._first_telem_event.clear()
        self._client.connect()

        self._t0_monotonic = time.monotonic()
        self._last_tx_monotonic = self._t0_monotonic
        self._last_rx_telem_monotonic = 0.0
        self._next_step_deadline = None
        self._connected = True

        self._recv_thread = threading.Thread(
            target=self._recv_loop,
            name="DjiBridgeRecv",
            daemon=True,
        )
        self._recv_thread.start()

        # Envia handshake aplicacional com configuração de eixos e token opcional
        hello = build_hello_message(
            seq=self._next_seq(),
            timestamp_s=self.now_s(),
            axis_mapping=self.config.axis_mapping,
            auth_token=self.config.auth_token,
        )
        self._send_json(hello)

        # Aguarda primeiro quadro de telemetria para validar enlace ponta a ponta
        if not self._first_telem_event.wait(timeout=self.config.first_telemetry_timeout_s):
            self.disconnect()
            raise TimeoutError(
                f"Nenhuma telemetria recebida do app Android em "
                f"{self.config.host}:{self.config.port} após "
                f"{self.config.first_telemetry_timeout_s:.1f} s."
            )

    def disconnect(self) -> None:
        was_connected = self._connected
        if was_connected:
            try:
                # Garante hover imediato antes de encerrar a conexão
                self._send_json(build_command_message("stop_hover", self._next_seq(), self.now_s()))
            except OSError:
                pass

        self._stop_event.set()
        self._connected = False
        self._client.close()
        if self._recv_thread is not None and self._recv_thread.is_alive():
            self._recv_thread.join(timeout=1.5)
        self._recv_thread = None

    def _ensure_connected(self) -> None:
        if not self._connected:
            raise RuntimeError("DjiBridgeAdapter não conectado.")

    def takeoff(self) -> None:
        self._ensure_connected()
        self._send_json(build_command_message("takeoff", self._next_seq(), self.now_s()))

    def land(self) -> None:
        self._ensure_connected()
        self._send_json(build_command_message("land", self._next_seq(), self.now_s()))

    def emergency_stop(self, reason: str = "OPERATOR_ABORT") -> None:
        """Envia parada imediata (zera Virtual Stick e inicia pouso local seguro no Android)."""
        if not self._connected:
            return
        try:
            self._send_json(
                build_command_message(
                    "emergency_stop",
                    self._next_seq(),
                    self.now_s(),
                    extra={"reason": reason},
                )
            )
        except OSError:
            pass

    def set_camera_stream(
        self,
        enabled: bool,
        target_fps: int = 15,
        jpeg_quality: int = 70,
    ) -> None:
        """Ativa/desativa envio de quadros JPEG da câmera do Mini 4 Pro (Projeto 2)."""
        self._ensure_connected()
        self._send_json(
            build_command_message(
                "set_camera_stream",
                self._next_seq(),
                self.now_s(),
                extra={
                    "enabled": bool(enabled),
                    "target_fps": int(target_fps),
                    "jpeg_quality": int(jpeg_quality),
                },
            )
        )

    def send_velocity(self, cmd: VelocityCommand) -> None:
        self._ensure_connected()

        # Saturação de segurança adicional no lado Python (defesa em profundidade)
        vx = cmd.vx_body_mps
        vy = cmd.vy_body_mps
        speed_xy = math.hypot(vx, vy)
        if speed_xy > self.config.max_vel_xy_mps and speed_xy > 1e-9:
            scale = self.config.max_vel_xy_mps / speed_xy
            vx *= scale
            vy *= scale

        safe_cmd = VelocityCommand(
            vx_body_mps=vx,
            vy_body_mps=vy,
            vz_up_mps=_clamp(cmd.vz_up_mps, -self.config.max_vel_z_mps, self.config.max_vel_z_mps),
            yaw_rate_degps=_clamp(
                cmd.yaw_rate_degps,
                -self.config.max_yaw_rate_degps,
                self.config.max_yaw_rate_degps,
            ),
        )
        try:
            self._send_json(build_velocity_message(self._next_seq(), self.now_s(), safe_cmd))
        except OSError as exc:
            with self._lock:
                self._last_error = f"Falha ao enviar velocidade: {exc}"

    def stop_hover(self) -> None:
        self._ensure_connected()
        try:
            self._send_json(build_command_message("stop_hover", self._next_seq(), self.now_s()))
        except OSError as exc:
            with self._lock:
                self._last_error = f"Falha ao enviar stop_hover: {exc}"

    def get_telemetry(self) -> TelemetryFrame:
        now_m = time.monotonic()
        t_rel = self.now_s()

        with self._lock:
            latest = self._latest_telemetry
            last_rx_m = self._last_rx_telem_monotonic

        if latest is None:
            return TelemetryFrame(
                timestamp_s=t_rel,
                link_ok=False,
                is_flying=False,
                motors_on=False,
                vps_ok=False,
                ultrasonic_height_m=None,
                baro_relative_altitude_m=0.0,
                vx_body_mps=0.0,
                vy_body_mps=0.0,
                vz_up_mps=0.0,
                yaw_deg=0.0,
                battery_pct=0.0,
                flight_mode="NO_LINK",
            )

        age_s = (now_m - last_rx_m) if last_rx_m > 0.0 else float("inf")
        fresh_link = (
            self._connected
            and self._client.is_connected
            and latest.link_ok
            and (age_s <= self.config.telemetry_stale_timeout_s)
        )

        return TelemetryFrame(
            timestamp_s=t_rel,
            link_ok=fresh_link,
            is_flying=latest.is_flying,
            motors_on=latest.motors_on,
            vps_ok=latest.vps_ok,
            ultrasonic_height_m=latest.ultrasonic_height_m,
            baro_relative_altitude_m=latest.baro_relative_altitude_m,
            vx_body_mps=latest.vx_body_mps,
            vy_body_mps=latest.vy_body_mps,
            vz_up_mps=latest.vz_up_mps,
            yaw_deg=latest.yaw_deg,
            battery_pct=latest.battery_pct,
            flight_mode=latest.flight_mode if fresh_link else "LINK_LOST",
        )

    def get_latest_camera_frame(self) -> CameraFramePacket | None:
        with self._lock:
            return self._latest_camera_frame

    def step(self, dt_s: float) -> None:
        """Mantém cadência determinística de 20 Hz e garante envio de heartbeat."""
        if dt_s <= 0.0:
            return

        now_m = time.monotonic()
        if self._connected and (now_m - self._last_tx_monotonic) >= self.config.heartbeat_interval_s:
            try:
                self._send_json(build_heartbeat_message(self._next_seq(), self.now_s()))
            except OSError as exc:
                with self._lock:
                    self._last_error = f"Falha no heartbeat: {exc}"

        if self._next_step_deadline is None:
            self._next_step_deadline = now_m + dt_s
        else:
            self._next_step_deadline += dt_s
            # Evita atraso acumulado se um ciclo demorar muito
            if self._next_step_deadline < now_m:
                self._next_step_deadline = now_m + dt_s

        sleep_s = self._next_step_deadline - time.monotonic()
        if sleep_s > 0.0:
            time.sleep(sleep_s)

    def _recv_loop(self) -> None:
        while not self._stop_event.is_set():
            try:
                raw_text = self._client.recv_text(timeout_s=0.15)
            except (EOFError, WebSocketError, OSError) as exc:
                with self._lock:
                    self._last_error = f"Enlace WebSocket encerrado: {exc}"
                break

            if raw_text is None:
                continue

            try:
                msg = decode_message(raw_text)
            except (ValueError, TypeError) as exc:
                with self._lock:
                    self._last_error = f"JSON inválido do Android: {exc}"
                continue

            msg_type = str(msg.get("type", ""))
            now_m = time.monotonic()
            t_rel = self.now_s()

            if msg_type == "telemetry":
                frame = parse_telemetry_message(msg, local_timestamp_s=t_rel)
                with self._lock:
                    self._latest_telemetry = frame
                    self._last_rx_telem_monotonic = now_m
                    self._rx_telemetry_count += 1
                    self._latest_server_status = {
                        "sdk_registered": bool(msg.get("sdk_registered", False)),
                        "product_connected": bool(msg.get("product_connected", False)),
                        "rc_connected": bool(msg.get("rc_connected", False)),
                        "virtual_stick_enabled": bool(msg.get("virtual_stick_enabled", False)),
                        "watchdog_state": str(msg.get("watchdog_state", "UNKNOWN")),
                    }
                self._first_telem_event.set()
            elif msg_type == "camera_frame":
                pkt = parse_camera_frame_message(msg, local_timestamp_s=t_rel)
                with self._lock:
                    self._latest_camera_frame = pkt
            elif msg_type == "error":
                with self._lock:
                    self._last_error = f"{msg.get('code', 'ERR')}: {msg.get('message', '')}"
