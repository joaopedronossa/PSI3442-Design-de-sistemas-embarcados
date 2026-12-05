"""Testes unitários dos módulos de configuração, estimação, planejamento e controle."""

from __future__ import annotations

import math
import unittest
from pathlib import Path

from src.adapters.common.config_loader import load_mission_config
from src.adapters.common.types import Pose3D, TelemetryFrame, VelocityCommand, Waypoint
from src.mission_core.control.flight_controller import PositionVelocityController
from src.mission_core.estimation.state_estimator import IndoorStateEstimator
from src.mission_core.planning.square_planner import (
    TrapezoidalLegPlanner,
    cross_track_error_xy,
)

REPO_ROOT = Path(__file__).resolve().parents[2]
CONFIG_PATH = REPO_ROOT / "config" / "projeto1_quadrado" / "mission_config.json"


class TestMissionCoreUnits(unittest.TestCase):
    def test_mission_config_matches_p01_to_p06(self) -> None:
        cfg = load_mission_config(CONFIG_PATH)
        self.assertAlmostEqual(cfg.target_altitude_m, 1.80)
        self.assertAlmostEqual(cfg.square_side_m, 1.50)
        self.assertAlmostEqual(cfg.hover_duration_s, 60.0)
        self.assertFalse(cfg.safety.use_gnss_rth)
        self.assertEqual([w.id for w in cfg.waypoints], ["A", "B", "C", "D", "A_RETURN"])
        self.assertEqual(cfg.waypoints[-1].hover_s, 0.0)
        self.assertTrue(cfg.acceptance.reset_hover_timer_on_violation)

    def test_trapezoidal_planner_reaches_exact_endpoint(self) -> None:
        a = Waypoint("A", 0.0, 0.0, 1.80, 60.0)
        b = Waypoint("B", 1.50, 0.0, 1.80, 60.0)
        planner = TrapezoidalLegPlanner(a, b, cruise_speed_mps=0.35, max_accel_mps2=0.25)
        self.assertGreater(planner.total_duration_s, 3.0)

        mid = planner.sample(planner.total_duration_s / 2.0)
        self.assertAlmostEqual(mid.x_m, 0.75, places=2)
        self.assertAlmostEqual(mid.y_m, 0.0, places=4)
        self.assertAlmostEqual(mid.z_m, 1.80, places=4)
        self.assertFalse(mid.finished)

        end = planner.sample(planner.total_duration_s + 0.1)
        self.assertTrue(end.finished)
        self.assertAlmostEqual(end.x_m, 1.50, places=5)
        self.assertAlmostEqual(end.vx_ff_mps, 0.0, places=5)

    def test_cross_track_error_xy(self) -> None:
        a = Waypoint("A", 0.0, 0.0, 1.80)
        b = Waypoint("B", 1.50, 0.0, 1.80)
        self.assertAlmostEqual(cross_track_error_xy(0.75, 0.12, a, b), 0.12, places=6)
        self.assertAlmostEqual(cross_track_error_xy(0.75, 0.0, a, b), 0.0, places=6)

    def test_estimator_zupt_and_altitude_fusion(self) -> None:
        est = IndoorStateEstimator(resting_offset_m=0.025)
        t0 = TelemetryFrame(
            timestamp_s=0.0,
            link_ok=True,
            is_flying=False,
            motors_on=False,
            vps_ok=True,
            ultrasonic_height_m=None,
            baro_relative_altitude_m=0.025,
            vx_body_mps=0.0,
            vy_body_mps=0.0,
            vz_up_mps=0.0,
            yaw_deg=10.0,
            battery_pct=90.0,
        )
        est.reset(t0)

        # Hover parado com ruído pequeno não deve derivar horizontalmente (ZUPT)
        # e o viés do barômetro deve convergir (sem runaway) mesmo com deriva constante
        zero_cmd = VelocityCommand(0.0, 0.0, 0.0, 0.0)
        for i in range(1, 400):
            frame = TelemetryFrame(
                timestamp_s=i * 0.05,
                link_ok=True,
                is_flying=True,
                motors_on=True,
                vps_ok=True,
                ultrasonic_height_m=1.80,
                baro_relative_altitude_m=1.80 + 0.25,
                vx_body_mps=0.01,
                vy_body_mps=-0.01,
                vz_up_mps=0.0,
                yaw_deg=10.0,
                battery_pct=89.0,
            )
            pose = est.update(frame, last_cmd=zero_cmd)

        self.assertAlmostEqual(pose.x_m, 0.0, places=4)
        self.assertAlmostEqual(pose.y_m, 0.0, places=4)
        self.assertAlmostEqual(pose.z_m, 1.80, delta=0.03)

    def test_controller_enu_to_body_rotation_and_soft_landing(self) -> None:
        cfg = load_mission_config(CONFIG_PATH)
        ctrl = PositionVelocityController(cfg.control)

        # Drone girado +90 graus (olhando para +Y local): erro em +X local deve comandar -Y no corpo
        pose = Pose3D(
            timestamp_s=1.0,
            x_m=0.0,
            y_m=0.0,
            z_m=1.80,
            vx_mps=0.0,
            vy_mps=0.0,
            vz_mps=0.0,
            yaw_deg=90.0,
        )
        cmd = ctrl.compute_position_command(
            pose=pose,
            target_x=1.0,
            target_y=0.0,
            target_z=1.80,
            yaw0_deg=0.0,
            dt_s=0.05,
        )
        self.assertAlmostEqual(cmd.vx_body_mps, 0.0, delta=1e-3)
        self.assertLess(cmd.vy_body_mps, -0.1)
        self.assertLessEqual(math.hypot(cmd.vx_body_mps, cmd.vy_body_mps), cfg.control.max_speed_xy_mps + 1e-6)

        # Pouso suave em duas etapas
        high_pose = Pose3D(1.0, 0.0, 0.0, 1.20, 0.0, 0.0, 0.0, 0.0)
        low_pose = Pose3D(2.0, 0.0, 0.0, 0.30, 0.0, 0.0, 0.0, 0.0)
        cmd_high = ctrl.compute_soft_landing_command(high_pose, 0.0, 0.0, 0.0)
        cmd_low = ctrl.compute_soft_landing_command(low_pose, 0.0, 0.0, 0.0)
        self.assertAlmostEqual(cmd_high.vz_up_mps, -cfg.control.descent_speed_stage1_mps)
        self.assertAlmostEqual(cmd_low.vz_up_mps, -cfg.control.descent_speed_stage2_mps)
        self.assertLessEqual(abs(cmd_low.vz_up_mps), cfg.acceptance.soft_landing_touchdown_vz_max_mps)


if __name__ == "__main__":
    unittest.main()
