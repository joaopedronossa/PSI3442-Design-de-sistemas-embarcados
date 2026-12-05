"""Servidor WebSocket mock que emula o app Android MSDK v5 para testes sem aeronave.

Permite validar o protocolo completo `DjiBridgeAdapter <-> WebSocket JSON <-> Android`
(incluindo watchdog local de 0,35 s / 2,0 s, telemetria a 20 Hz e missão do quadrado)
em qualquer computador antes do ensaio em bancada com o celular + RC-N2 + Mini 4 Pro.

Uso avulso em terminal:
  python -m src.adapters.dji_bridge.mock_android_server --port 8765
"""

from __future__ import annotations

import argparse
import threading
import time
from typing import Any, Callable

from src.adapters.common.types import VelocityCommand
from src.adapters.dji_bridge.protocol import (
    DEFAULT_BRIDGE_PORT,
    decode_message,
    encode_message,
)
from src.adapters.dji_bridge.ws_client import SimpleWebSocketServer
from src.simulator.mini4pro_physics import Mini4ProSimulator, ScenarioConfig


class MockAndroidBridgeServer:
    """Emula o comportamento do `dji_android_adapter` + RC-N2 + Mini 4 Pro via WebSocket."""

    def __init__(
        self,
        host: str = "127.0.0.1",
        port: int = 0,
        scenario: ScenarioConfig | None = None,
        telemetry_rate_hz: float = 20.0,
        sim_step_multiplier: float = 1.0,
        watchdog_hover_s: float = 0.35,
        watchdog_land_s: float = 2.0,
    ) -> None:
        self.scenario = scenario or ScenarioConfig(
            name="mock_android_bridge",
            description="Mock local do app Android MSDK v5",
            seed=42,
            sim_time_scale=1.0,
        )
        self.sim = Mini4ProSimulator(self.scenario)
        self.telemetry_rate_hz = telemetry_rate_hz
        self.sim_step_multiplier = max(1.0, sim_step_multiplier)
        self.watchdog_hover_s = watchdog_hover_s
        self.watchdog_land_s = watchdog_land_s

        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._sim_thread: threading.Thread | None = None
        self._server = SimpleWebSocketServer(
            host=host,
            port=port,
            on_text=self._on_client_text,
            on_connect=self._on_client_connect,
            on_disconnect=self._on_client_disconnect,
        )

        self.port: int = port
        self._client_connected = False
        self._virtual_stick_enabled = False
        self._watchdog_state = "IDLE"
        self._last_client_rx_monotonic: float = 0.0
        self._suppress_telemetry = False
        self.received_commands: list[dict[str, Any]] = []
        self.axis_mapping: dict[str, Any] = {}

    def start(self) -> int:
        self.port = self._server.start()
        self._stop_event.clear()
        self._sim_thread = threading.Thread(
            target=self._loop,
            name="MockAndroidBridgeLoop",
            daemon=True,
        )
        self._sim_thread.start()
        return self.port

    def stop(self) -> None:
        self._stop_event.set()
        self._server.stop()
        if self._sim_thread is not None and self._sim_thread.is_alive():
            self._sim_thread.join(timeout=2.0)
        self._sim_thread = None

    def set_suppress_telemetry(self, suppress: bool) -> None:
        """Simula queda do canal Wi-Fi Android -> Python para testes de timeout."""
        with self._lock:
            self._suppress_telemetry = suppress

    @property
    def watchdog_state(self) -> str:
        with self._lock:
            return self._watchdog_state

    def _on_client_connect(self, _send: Callable[[str], bool]) -> None:
        with self._lock:
            self._client_connected = True
            self._last_client_rx_monotonic = time.monotonic()
            self._watchdog_state = "ACTIVE"

    def _on_client_disconnect(self) -> None:
        with self._lock:
            self._client_connected = False

    def _on_client_text(self, text: str, send: Callable[[str], bool]) -> None:
        try:
            msg = decode_message(text)
        except ValueError:
            return

        cmd_type = str(msg.get("type", ""))
        seq = int(msg.get("seq", 0))
        now_m = time.monotonic()

        with self._lock:
            self._last_client_rx_monotonic = now_m
            self._watchdog_state = "ACTIVE"
            self.received_commands.append(msg)

            ok = True
            ack_msg = "ok"
            if cmd_type == "hello":
                self.axis_mapping = dict(msg.get("axis_mapping", {}))
                ack_msg = "hello_ack"
            elif cmd_type == "heartbeat":
                ack_msg = "pong"
            elif cmd_type == "takeoff":
                self.sim.takeoff()
                self._virtual_stick_enabled = True
                ack_msg = "takeoff_started"
            elif cmd_type == "land":
                self.sim.land()
                ack_msg = "landing_started"
            elif cmd_type == "stop_hover":
                self.sim.stop_hover()
                ack_msg = "hover_zeroed"
            elif cmd_type == "emergency_stop":
                self.sim.stop_hover()
                self.sim.land()
                self._watchdog_state = "EMERGENCY_LANDING"
                ack_msg = "emergency_landing"
            elif cmd_type == "velocity":
                cmd = VelocityCommand(
                    vx_body_mps=float(msg.get("vx_body_mps", 0.0)),
                    vy_body_mps=float(msg.get("vy_body_mps", 0.0)),
                    vz_up_mps=float(msg.get("vz_up_mps", 0.0)),
                    yaw_rate_degps=float(msg.get("yaw_rate_degps", 0.0)),
                )
                self.sim.send_velocity(cmd)
                ack_msg = "vel_applied"
            elif cmd_type == "set_camera_stream":
                ack_msg = "camera_stream_updated"
            else:
                ok = False
                ack_msg = f"unknown_cmd:{cmd_type}"

            server_t = self.sim.time_s

        if cmd_type not in ("velocity", "heartbeat"):
            ack = {
                "type": "ack",
                "seq": seq,
                "cmd_type": cmd_type,
                "ok": ok,
                "message": ack_msg,
                "server_time_s": round(server_t, 4),
            }
            send(encode_message(ack))

    def _loop(self) -> None:
        period_s = 1.0 / self.telemetry_rate_hz
        while not self._stop_event.is_set():
            t_start = time.monotonic()
            with self._lock:
                # Watchdog independente no lado Android: se ficar sem pacote do Python,
                # zera o Virtual Stick em 0,35 s e pousa localmente após 2,0 s.
                if self.sim.is_flying and not self.sim.auto_landing and self._last_client_rx_monotonic > 0.0:
                    silence_s = t_start - self._last_client_rx_monotonic
                    if silence_s >= self.watchdog_land_s:
                        self._watchdog_state = "WATCHDOG_LANDING"
                        self.sim.land()
                    elif silence_s >= self.watchdog_hover_s:
                        self._watchdog_state = "WATCHDOG_HOVER"
                        self.sim.stop_hover()

                self.sim.step(period_s * self.sim_step_multiplier)
                telem = self.sim.get_telemetry()
                payload = {
                    "type": "telemetry",
                    "timestamp_s": round(telem.timestamp_s, 4),
                    "link_ok": telem.link_ok,
                    "sdk_registered": True,
                    "product_connected": True,
                    "rc_connected": True,
                    "virtual_stick_enabled": self._virtual_stick_enabled,
                    "watchdog_state": self._watchdog_state,
                    "is_flying": telem.is_flying,
                    "motors_on": telem.motors_on,
                    "vps_ok": telem.vps_ok,
                    "ultrasonic_height_m": telem.ultrasonic_height_m,
                    "baro_relative_altitude_m": round(telem.baro_relative_altitude_m, 4),
                    "vx_body_mps": round(telem.vx_body_mps, 4),
                    "vy_body_mps": round(telem.vy_body_mps, 4),
                    "vz_up_mps": round(telem.vz_up_mps, 4),
                    "yaw_deg": round(telem.yaw_deg, 3),
                    "battery_pct": round(telem.battery_pct, 2),
                    "flight_mode": telem.flight_mode,
                }
                suppress = self._suppress_telemetry
                connected = self._client_connected

            if connected and not suppress:
                self._server.send_text_to_client(encode_message(payload))

            elapsed = time.monotonic() - t_start
            remain = period_s - elapsed
            if remain > 0.0:
                self._stop_event.wait(remain)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Inicia o servidor WebSocket mock emulando o app Android MSDK v5."
    )
    parser.add_argument("--host", default="127.0.0.1", help="Endereço de escuta")
    parser.add_argument("--port", type=int, default=DEFAULT_BRIDGE_PORT, help="Porta WebSocket")
    args = parser.parse_args(argv)

    server = MockAndroidBridgeServer(host=args.host, port=args.port)
    bound_port = server.start()
    print(f"[MockAndroidBridgeServer] Escutando em ws://{args.host}:{bound_port} (Ctrl+C para encerrar)")
    try:
        while True:
            time.sleep(0.5)
    except KeyboardInterrupt:
        print("\nEncerrando MockAndroidBridgeServer...")
    finally:
        server.stop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
