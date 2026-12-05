"""Testes unitários e de integração WebSocket da ponte Python <-> Android (DJI MSDK v5)."""

from __future__ import annotations

import base64
import json
import tempfile
import time
import unittest
from dataclasses import replace
from pathlib import Path

from src.adapters.common.config_loader import load_mission_config
from src.adapters.common.types import VelocityCommand, Waypoint
from src.adapters.dji_bridge.dji_adapter import DjiBridgeAdapter, DjiBridgeConfig
from src.adapters.dji_bridge.mock_android_server import MockAndroidBridgeServer
from src.adapters.dji_bridge.protocol import (
    AxisMapping,
    build_hello_message,
    decode_message,
    encode_message,
    parse_camera_frame_message,
    parse_telemetry_message,
)
from src.mission_core.supervision.mission_supervisor import (
    MissionState,
    SquareMissionSupervisor,
)
from src.mission_core.telemetry_ui.mission_logger import MissionLogger

REPO_ROOT = Path(__file__).resolve().parents[2]
CONFIG_PATH = REPO_ROOT / "config" / "projeto1_quadrado" / "mission_config.json"


class TestDjiBridgeProtocolAndIntegration(unittest.TestCase):
    def test_protocol_encode_decode_and_camera_frame(self) -> None:
        mapping = AxisMapping(forward_sign=-1.0, lateral_sign=1.0, swap_pitch_roll=True)
        hello = build_hello_message(seq=1, timestamp_s=0.12345, axis_mapping=mapping, auth_token="abc")
        decoded = decode_message(encode_message(hello))
        self.assertEqual(decoded["type"], "hello")
        self.assertTrue(decoded["axis_mapping"]["swap_pitch_roll"])
        self.assertEqual(decoded["axis_mapping"]["forward_sign"], -1.0)

        telem = parse_telemetry_message(
            {
                "type": "telemetry",
                "link_ok": True,
                "product_connected": True,
                "is_flying": True,
                "motors_on": True,
                "vps_ok": True,
                "ultrasonic_height_m": 1.8,
                "baro_relative_altitude_m": 1.82,
                "vx_body_mps": 0.12,
                "vy_body_mps": -0.05,
                "vz_up_mps": 0.01,
                "yaw_deg": 15.0,
                "battery_pct": 87.5,
                "flight_mode": "VISION",
            },
            local_timestamp_s=2.5,
        )
        self.assertTrue(telem.link_ok)
        self.assertAlmostEqual(telem.ultrasonic_height_m or 0.0, 1.8)
        self.assertAlmostEqual(telem.battery_pct, 87.5)

        raw_jpeg = b"\xff\xd8\xff\xe0MOCK_JPEG\xff\xd9"
        cam = parse_camera_frame_message(
            {
                "type": "camera_frame",
                "width": 640,
                "height": 360,
                "format": "JPEG_BASE64",
                "data_b64": base64.b64encode(raw_jpeg).decode("ascii"),
            },
            local_timestamp_s=3.0,
        )
        self.assertEqual(cam.width, 640)
        self.assertEqual(cam.payload, raw_jpeg)

    def test_websocket_bridge_takeoff_velocity_clamping_and_land(self) -> None:
        server = MockAndroidBridgeServer(host="127.0.0.1", port=0, telemetry_rate_hz=40.0)
        port = server.start()
        adapter = DjiBridgeAdapter(
            DjiBridgeConfig(
                host="127.0.0.1",
                port=port,
                max_vel_xy_mps=0.50,
                max_vel_z_mps=0.40,
                max_yaw_rate_degps=25.0,
                axis_mapping=AxisMapping(swap_pitch_roll=True),
                environment_label="mock_bridge_test",
            )
        )
        try:
            adapter.connect()
            t0 = adapter.get_telemetry()
            self.assertTrue(t0.link_ok)
            self.assertFalse(t0.is_flying)
            self.assertTrue(adapter.server_status.get("rc_connected"))
            self.assertTrue(server.axis_mapping.get("swap_pitch_roll"))

            adapter.takeoff()
            # Envia comando acima do limite para verificar saturação defensiva
            adapter.send_velocity(
                VelocityCommand(
                    vx_body_mps=3.0,
                    vy_body_mps=0.0,
                    vz_up_mps=2.0,
                    yaw_rate_degps=90.0,
                )
            )
            time.sleep(0.20)
            vel_cmds = [c for c in server.received_commands if c.get("type") == "velocity"]
            self.assertGreaterEqual(len(vel_cmds), 1)
            self.assertAlmostEqual(vel_cmds[-1]["vx_body_mps"], 0.50, places=3)
            self.assertAlmostEqual(vel_cmds[-1]["vz_up_mps"], 0.40, places=3)
            self.assertAlmostEqual(vel_cmds[-1]["yaw_rate_degps"], 25.0, places=3)

            t1 = adapter.get_telemetry()
            self.assertTrue(t1.is_flying)
            self.assertTrue(t1.motors_on)

            adapter.stop_hover()
            adapter.land()
            time.sleep(0.10)
            cmd_types = [c.get("type") for c in server.received_commands]
            self.assertIn("takeoff", cmd_types)
            self.assertIn("stop_hover", cmd_types)
            self.assertIn("land", cmd_types)
        finally:
            adapter.disconnect()
            server.stop()

    def test_telemetry_timeout_and_android_watchdog(self) -> None:
        server = MockAndroidBridgeServer(
            host="127.0.0.1",
            port=0,
            telemetry_rate_hz=40.0,
            watchdog_hover_s=0.15,
            watchdog_land_s=0.35,
        )
        port = server.start()
        adapter = DjiBridgeAdapter(
            DjiBridgeConfig(
                host="127.0.0.1",
                port=port,
                telemetry_stale_timeout_s=0.20,
                heartbeat_interval_s=10.0,  # desabilita heartbeat automático para testar watchdog
            )
        )
        try:
            adapter.connect()
            adapter.takeoff()
            time.sleep(0.10)
            self.assertTrue(adapter.get_telemetry().link_ok)

            # Simula queda do Wi-Fi Android -> Python: DjiBridgeAdapter deve marcar link_ok=False
            server.set_suppress_telemetry(True)
            time.sleep(0.28)
            stale = adapter.get_telemetry()
            self.assertFalse(stale.link_ok)
            self.assertEqual(stale.flight_mode, "LINK_LOST")

            # Sem pacotes do Python por >= 0,35 s: watchdog do Android deve acionar pouso local
            time.sleep(0.25)
            self.assertEqual(server.watchdog_state, "WATCHDOG_LANDING")
            self.assertTrue(server.sim.auto_landing or not server.sim.is_flying)
        finally:
            adapter.disconnect()
            server.stop()

    def test_supervisor_failsafe_over_real_websocket_bridge(self) -> None:
        """Valida SquareMissionSupervisor + MissionLogger rodando sobre DjiBridgeAdapter real."""
        server = MockAndroidBridgeServer(
            host="127.0.0.1",
            port=0,
            telemetry_rate_hz=40.0,
            sim_step_multiplier=4.0,
            watchdog_hover_s=0.35,
            watchdog_land_s=1.0,
        )
        port = server.start()
        cfg = load_mission_config(CONFIG_PATH)
        # Reduz hover para 0,2 s apenas para testar fluxo completo TAKEOFF -> HOVER -> LAND via WebSocket
        fast_waypoints = (
            Waypoint("A", 0.0, 0.0, 0.80, hover_s=0.2),
            Waypoint("A_RETURN", 0.0, 0.0, 0.80, hover_s=0.0),
        )
        fast_cfg = replace(
            cfg,
            target_altitude_m=0.80,
            hover_duration_s=0.2,
            return_stabilization_s=0.1,
            waypoints=fast_waypoints,
        )

        adapter = DjiBridgeAdapter(
            DjiBridgeConfig(
                host="127.0.0.1",
                port=port,
                telemetry_stale_timeout_s=0.40,
                heartbeat_interval_s=0.10,
                environment_label="real_flight",
            )
        )
        try:
            with tempfile.TemporaryDirectory() as tmp:
                logger = MissionLogger(
                    output_dir=Path(tmp) / "ws_e2e",
                    environment=adapter.environment_name,
                    scenario_name="ws_e2e",
                    time_scale=adapter.time_scale,
                    seed=None,
                )
                supervisor = SquareMissionSupervisor(config=fast_cfg, adapter=adapter, logger=logger)
                res = supervisor.run(max_mission_s=12.0)

                self.assertEqual(res.final_state, MissionState.DONE)
                self.assertTrue(res.touchdown_confirmed)
                self.assertGreater(adapter.stats["rx_telemetry_count"], 10)
                self.assertGreater(adapter.stats["tx_command_count"], 10)

                summary = json.loads(Path(res.summary_path or "").read_text(encoding="utf-8"))
                self.assertEqual(summary["environment"], "real_flight")
                self.assertEqual(summary["time_scale"], 1.0)
        finally:
            server.stop()


if __name__ == "__main__":
    unittest.main()
