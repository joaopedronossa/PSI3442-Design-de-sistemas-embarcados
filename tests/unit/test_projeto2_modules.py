"""Testes unitários dos módulos do Projeto 2 (R01, R02, R04, R05, R08)."""

from __future__ import annotations

import io
import json
import math
import unittest
import urllib.request
from pathlib import Path

import numpy as np
from PIL import Image

from src.adapters.common.balloon_config import load_balloon_mission_config
from src.adapters.common.types import Pose3D
from src.mission_core.estimation.distance_estimator import (
    BalloonDistanceEstimator,
    envelope_to_balloon_surface_distance_m,
)
from src.mission_core.perception.balloon_detector import BalloonDetector
from src.mission_core.telemetry_ui.live_dashboard import LiveMissionDashboard
from src.simulator.balloon_world import (
    BalloonClassroomSimulator,
    load_balloon_scenario_config,
)

REPO_ROOT = Path(__file__).resolve().parents[2]
P2_CONFIG_PATH = REPO_ROOT / "config" / "projeto2_baloes" / "mission_config.json"
SCENARIOS_DIR = REPO_ROOT / "config" / "cenarios_simulacao"


class TestProjeto2Units(unittest.TestCase):
    def test_balloon_config_loading_r01(self) -> None:
        cfg = load_balloon_mission_config(P2_CONFIG_PATH)
        self.assertEqual(cfg.project, "projeto2_baloes")
        self.assertIn("red", cfg.target_colors)
        self.assertIn("yellow", cfg.target_colors)
        self.assertIn("blue", cfg.non_target_colors)
        self.assertAlmostEqual(cfg.acceptance.hold_max_distance_m, 0.05)
        self.assertAlmostEqual(cfg.acceptance.hold_duration_s, 60.0)
        self.assertFalse(cfg.safety.use_gnss_rth)

    def test_envelope_geometry_r04_collision_and_5cm_band(self) -> None:
        cfg = load_balloon_mission_config(P2_CONFIG_PATH)
        env = cfg.envelope
        r_b = 0.12

        # Balão exatamente a 3 cm da ponta frontal das hélices (+X BODY)
        d_3cm = envelope_to_balloon_surface_distance_m(
            drone_x=0.0,
            drone_y=0.0,
            drone_z=1.40,
            drone_yaw_deg=0.0,
            balloon_x=env.half_length_x_m + r_b + 0.03,
            balloon_y=0.0,
            balloon_z=1.40,
            balloon_radius_m=r_b,
            envelope=env,
        )
        self.assertAlmostEqual(d_3cm, 0.03, places=6)

        # Balão tocando/penetrando o envelope das hélices -> d <= 0 (colisão)
        d_col = envelope_to_balloon_surface_distance_m(
            drone_x=0.0,
            drone_y=0.0,
            drone_z=1.40,
            drone_yaw_deg=0.0,
            balloon_x=env.half_length_x_m + r_b - 0.01,
            balloon_y=0.0,
            balloon_z=1.40,
            balloon_radius_m=r_b,
            envelope=env,
        )
        self.assertLess(d_col, 0.0)

    def test_detector_hsv_jpeg_and_distance_estimation_r02_r05(self) -> None:
        cfg = load_balloon_mission_config(P2_CONFIG_PATH)
        scenario = load_balloon_scenario_config(SCENARIOS_DIR / "projeto2_02_multiplos_e_nao_alvos.json")
        world = BalloonClassroomSimulator(
            scenario=scenario,
            camera=cfg.camera,
            envelope=cfg.envelope,
            target_colors=cfg.target_colors,
        )
        # Posiciona drone em (0, 0, 1.40) olhando para +X
        world.physics.takeoff()
        world.physics.z_m = 1.40
        rgb = world.render_camera_rgb()

        # Testa também o caminho JPEG usado em voo real com o Android MSDK v5
        buf = io.BytesIO()
        Image.fromarray(rgb).save(buf, format="JPEG", quality=85)
        detector = BalloonDetector(cfg.color_profiles, cfg.target_colors)
        dets_rgb = detector.detect(rgb)
        dets_jpg = detector.detect_from_jpeg(buf.getvalue())

        self.assertGreaterEqual(len(dets_rgb), 2)
        self.assertGreaterEqual(len(dets_jpg), 2)
        colors_seen = {d.color for d in dets_rgb}
        self.assertIn("red", colors_seen)
        self.assertIn("blue", colors_seen)

        # Verifica classificação alvo vs. não alvo
        for d in dets_rgb:
            self.assertEqual(d.is_target, d.color in cfg.target_colors)

        # Verifica acurácia do estimador de distância + propagação de incerteza
        estimator = BalloonDistanceEstimator(cfg)
        pose = Pose3D(0.0, 0.0, 0.0, 1.40, 0.0, 0.0, 0.0, 0.0)
        red_det = next(d for d in dets_rgb if d.color == "red")
        obs = estimator.estimate_observation(red_det, pose, yaw0_deg=0.0)
        self.assertIsNotNone(obs)
        assert obs is not None
        gt = world.evaluate_ground_truth()
        self.assertIsNotNone(gt.nearest_target_dist_m)
        assert gt.nearest_target_dist_m is not None
        self.assertLess(abs(obs.surface_distance_m - gt.nearest_target_dist_m), 0.12)
        self.assertGreater(obs.uncertainty_m, 0.01)

    def test_deduplication_prevents_double_counting_r04(self) -> None:
        cfg = load_balloon_mission_config(P2_CONFIG_PATH)
        scenario = load_balloon_scenario_config(SCENARIOS_DIR / "projeto2_01_um_balao.json")
        world = BalloonClassroomSimulator(
            scenario=scenario,
            camera=cfg.camera,
            envelope=cfg.envelope,
            target_colors=cfg.target_colors,
        )
        world.physics.takeoff()
        world.physics.z_m = 1.45
        rgb = world.render_camera_rgb()

        detector = BalloonDetector(cfg.color_profiles, cfg.target_colors)
        estimator = BalloonDistanceEstimator(cfg)
        pose = Pose3D(1.0, 0.0, 0.0, 1.45, 0.0, 0.0, 0.0, 0.0)

        dets = detector.detect(rgb)
        matched1 = estimator.update_tracks(dets, pose, yaw0_deg=0.0, timestamp_s=1.0)
        self.assertEqual(len(matched1), 1)
        track = matched1[0][0]
        track.neutralized = True

        # Reobservação do mesmo balão após neutralização não deve gerar novo alvo ativo
        matched2 = estimator.update_tracks(dets, pose, yaw0_deg=0.0, timestamp_s=2.0)
        self.assertEqual(matched2[0][0].track_id, track.track_id)
        self.assertEqual(len(estimator.get_active_targets(now_s=2.0)), 0)
        self.assertEqual(len(estimator.get_neutralized_targets()), 1)

    def test_live_dashboard_http_r08(self) -> None:
        dash = LiveMissionDashboard(enable_console=False, web_port=0)
        port = dash.start()
        self.assertIsNotNone(port)
        try:
            dash.push_event("[10.0s] HOLD_5CM_ENTERED")
            dash.update(
                timestamp_s=12.5,
                state="HOLD_5CM",
                active_target="T1_RED",
                distance_m=0.032,
                uncertainty_m=0.014,
                hold_elapsed_s=15.0,
                hold_target_s=60.0,
                hold_resets=0,
                neutralized_count=1,
                battery_pct=88.0,
                link_ok=True,
            )
            with urllib.request.urlopen(f"http://127.0.0.1:{port}/api/status", timeout=2.0) as resp:
                data = json.loads(resp.read().decode("utf-8"))
            self.assertEqual(data["state"], "HOLD_5CM")
            self.assertEqual(data["active_target"], "T1_RED")
            self.assertAlmostEqual(data["distance_m"], 0.032)
            self.assertEqual(data["neutralized_count"], 1)
        finally:
            dash.stop()


if __name__ == "__main__":
    unittest.main()
