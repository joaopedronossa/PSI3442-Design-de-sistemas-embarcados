"""Testes de verificação ponta a ponta em simulação do Projeto 1 (P01-P06)."""

from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from src.mission_core.supervision.mission_supervisor import MissionState
from src.projects.projeto1_familiarizacao.run_square_mission import (
    DEFAULT_MISSION_CONFIG,
    SCENARIOS_DIR,
    run_simulation_scenario,
)


class TestProjeto1Simulation(unittest.TestCase):
    def test_nominal_square_mission_passes_p01_to_p06(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            res = run_simulation_scenario(
                DEFAULT_MISSION_CONFIG,
                SCENARIOS_DIR / "projeto1_nominal.json",
                output_base_dir=Path(tmp),
            )
            self.assertEqual(res.final_state, MissionState.DONE)
            self.assertTrue(res.success)
            self.assertIsNone(res.failsafe_reason)
            self.assertTrue(res.touchdown_confirmed)

            # P03: >= 60 s contínuos em A, B, C e D (sem segunda espera em A_RETURN)
            for vid in ("A", "B", "C", "D"):
                self.assertGreaterEqual(res.vertex_hover_durations_s[vid], 60.0)
            self.assertNotIn("A_RETURN", res.vertex_hover_durations_s)

            # P05: tolerâncias atendidas
            self.assertLessEqual(res.max_height_err_m, 0.15)
            self.assertLessEqual(res.max_crosstrack_err_m, 0.25)
            self.assertLessEqual(res.closure_err_est_m, 0.30)
            self.assertIsNotNone(res.closure_err_gt_m)
            assert res.closure_err_gt_m is not None
            self.assertLessEqual(res.closure_err_gt_m, 0.30)
            self.assertLessEqual(res.max_final_zone_vz_mps, 0.20)

            # Artefatos de evidência gravados
            summary_path = Path(res.summary_path or "")
            self.assertTrue(summary_path.exists())
            summary = json.loads(summary_path.read_text(encoding="utf-8"))
            self.assertEqual(summary["environment"], "simulation")
            self.assertTrue(all(summary["acceptance_checks_p01_p06"].values()))
            self.assertTrue((summary_path.parent / "telemetry.csv").exists())
            self.assertTrue((summary_path.parent / "events.jsonl").exists())
            self.assertTrue((summary_path.parent / "ground_truth_eval.csv").exists())
            self.assertTrue((summary_path.parent / "trajectory_report.svg").exists())

    def test_hover_disturbance_resets_60s_timer_and_recovers(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            res = run_simulation_scenario(
                DEFAULT_MISSION_CONFIG,
                SCENARIOS_DIR / "projeto1_perturbacao_hover.json",
                output_base_dir=Path(tmp),
            )
            self.assertEqual(res.final_state, MissionState.DONE)
            self.assertTrue(res.success)
            # Perturbação em t=95 s ocorre no vértice B e deve causar pelo menos 1 reinício de contagem
            self.assertGreaterEqual(res.vertex_hover_resets.get("B", 0), 1)
            self.assertGreaterEqual(res.vertex_hover_durations_s["B"], 60.0)

            events_path = Path(res.summary_path or "").parent / "events.jsonl"
            events = [json.loads(line) for line in events_path.read_text(encoding="utf-8").splitlines()]
            reset_events = [e for e in events if e["event_type"] == "HOVER_TIMER_RESET"]
            self.assertGreaterEqual(len(reset_events), 1)

    def test_link_loss_triggers_safe_indoor_failsafe(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            res = run_simulation_scenario(
                DEFAULT_MISSION_CONFIG,
                SCENARIOS_DIR / "projeto1_falha_link.json",
                output_base_dir=Path(tmp),
            )
            self.assertEqual(res.final_state, MissionState.FAILSAFE)
            self.assertFalse(res.success)
            self.assertEqual(res.failsafe_reason, "TELEMETRY_LINK_TIMEOUT")
            self.assertTrue(res.touchdown_confirmed)
            self.assertLessEqual(res.max_final_zone_vz_mps, 0.20)

    def test_low_battery_triggers_safe_indoor_failsafe(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            res = run_simulation_scenario(
                DEFAULT_MISSION_CONFIG,
                SCENARIOS_DIR / "projeto1_falha_bateria.json",
                output_base_dir=Path(tmp),
            )
            self.assertEqual(res.final_state, MissionState.FAILSAFE)
            self.assertFalse(res.success)
            self.assertIsNotNone(res.failsafe_reason)
            assert res.failsafe_reason is not None
            self.assertTrue(res.failsafe_reason.startswith("LOW_BATTERY_"))
            self.assertTrue(res.touchdown_confirmed)
            self.assertLessEqual(res.max_final_zone_vz_mps, 0.20)

    def test_reproducibility_with_same_seed(self) -> None:
        with tempfile.TemporaryDirectory() as tmp1, tempfile.TemporaryDirectory() as tmp2:
            r1 = run_simulation_scenario(
                DEFAULT_MISSION_CONFIG,
                SCENARIOS_DIR / "projeto1_nominal.json",
                output_base_dir=Path(tmp1),
            )
            r2 = run_simulation_scenario(
                DEFAULT_MISSION_CONFIG,
                SCENARIOS_DIR / "projeto1_nominal.json",
                output_base_dir=Path(tmp2),
            )
            self.assertAlmostEqual(r1.total_duration_s, r2.total_duration_s, places=6)
            self.assertAlmostEqual(r1.max_height_err_m, r2.max_height_err_m, places=6)
            self.assertAlmostEqual(r1.closure_err_est_m, r2.closure_err_est_m, places=6)
            self.assertEqual(r1.closure_err_gt_m, r2.closure_err_gt_m)


if __name__ == "__main__":
    unittest.main()
