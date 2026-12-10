"""Testes de verificação ponta a ponta dos 7 cenários obrigatórios do Projeto 2 (Seção 7)."""

from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from src.mission_core.supervision.balloon_supervisor import BalloonMissionState
from src.projects.projeto2_baloes.run_balloon_mission import (
    DEFAULT_P2_CONFIG,
    SCENARIOS_DIR,
    run_balloon_simulation,
)


class TestProjeto2Scenarios(unittest.TestCase):
    def test_scenario_01_single_balloon_and_reproducibility(self) -> None:
        with tempfile.TemporaryDirectory() as tmp1, tempfile.TemporaryDirectory() as tmp2:
            r1 = run_balloon_simulation(
                DEFAULT_P2_CONFIG,
                SCENARIOS_DIR / "projeto2_01_um_balao.json",
                output_base_dir=Path(tmp1),
            )
            r2 = run_balloon_simulation(
                DEFAULT_P2_CONFIG,
                SCENARIOS_DIR / "projeto2_01_um_balao.json",
                output_base_dir=Path(tmp2),
            )
            self.assertEqual(r1.final_state, BalloonMissionState.DONE)
            self.assertTrue(r1.success)
            self.assertEqual(len(r1.neutralized_targets), 1)
            self.assertGreaterEqual(r1.neutralized_targets[0]["continuous_duration_s"], 60.0)
            self.assertEqual(r1.collisions_count, 0)
            self.assertEqual(r1.non_target_intrusions_count, 0)
            self.assertTrue(r1.touchdown_confirmed)

            # R09: Reprodutibilidade determinística com mesma seed
            self.assertAlmostEqual(r1.total_duration_s, r2.total_duration_s, places=5)
            self.assertEqual(len(r1.neutralized_targets), len(r2.neutralized_targets))

            # Evidências gravadas (R08)
            sp = Path(r1.summary_path or "")
            self.assertTrue(sp.exists())
            self.assertTrue((sp.parent / "telemetry.csv").exists())
            self.assertTrue((sp.parent / "events.jsonl").exists())
            self.assertTrue((sp.parent / "ground_truth_eval.csv").exists())
            self.assertTrue((sp.parent / "mission_report.svg").exists())

    def test_scenario_02_multiple_targets_and_non_targets(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            res = run_balloon_simulation(
                DEFAULT_P2_CONFIG,
                SCENARIOS_DIR / "projeto2_02_multiplos_e_nao_alvos.json",
                output_base_dir=Path(tmp),
            )
            self.assertEqual(res.final_state, BalloonMissionState.DONE)
            self.assertTrue(res.success)
            self.assertEqual(len(res.neutralized_targets), 2)
            colors = {t["color"] for t in res.neutralized_targets}
            self.assertEqual(colors, {"red", "yellow"})
            self.assertEqual(res.collisions_count, 0)
            self.assertEqual(res.non_target_intrusions_count, 0)

    def test_scenario_03_no_targets(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            res = run_balloon_simulation(
                DEFAULT_P2_CONFIG,
                SCENARIOS_DIR / "projeto2_03_ausencia_alvos.json",
                output_base_dir=Path(tmp),
            )
            self.assertEqual(res.final_state, BalloonMissionState.DONE)
            self.assertTrue(res.success)
            self.assertEqual(len(res.neutralized_targets), 0)
            self.assertEqual(res.collisions_count, 0)
            self.assertEqual(res.non_target_intrusions_count, 0)

    def test_scenario_04_low_lighting_and_occlusion(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            res = run_balloon_simulation(
                DEFAULT_P2_CONFIG,
                SCENARIOS_DIR / "projeto2_04_iluminacao_oclusao.json",
                output_base_dir=Path(tmp),
            )
            self.assertEqual(res.final_state, BalloonMissionState.DONE)
            self.assertTrue(res.success)
            self.assertEqual(len(res.neutralized_targets), 1)
            self.assertEqual(res.collisions_count, 0)

    def test_scenario_05_target_near_obstacle_r06(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            res = run_balloon_simulation(
                DEFAULT_P2_CONFIG,
                SCENARIOS_DIR / "projeto2_05_alvo_proximo_obstaculo.json",
                output_base_dir=Path(tmp),
            )
            self.assertEqual(res.final_state, BalloonMissionState.DONE)
            self.assertTrue(res.success)
            self.assertEqual(len(res.neutralized_targets), 1)
            self.assertEqual(res.collisions_count, 0)

    def test_scenario_06_detection_loss_resets_60s_and_recovers(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            res = run_balloon_simulation(
                DEFAULT_P2_CONFIG,
                SCENARIOS_DIR / "projeto2_06_perda_deteccao.json",
                output_base_dir=Path(tmp),
            )
            self.assertEqual(res.final_state, BalloonMissionState.DONE)
            self.assertTrue(res.success)
            self.assertEqual(len(res.neutralized_targets), 1)
            self.assertGreaterEqual(res.total_hold_resets, 1)
            self.assertEqual(res.collisions_count, 0)

            events_path = Path(res.summary_path or "").parent / "events.jsonl"
            events = [json.loads(line) for line in events_path.read_text(encoding="utf-8").splitlines()]
            types = {e["event_type"] for e in events}
            self.assertIn("HOLD_TIMER_RESET", types)
            self.assertIn("DETECTION_RECOVERED", types)
            self.assertIn("BALLOON_NEUTRALIZED", types)

    def test_scenario_07_link_loss_triggers_indoor_failsafe_r07(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            res = run_balloon_simulation(
                DEFAULT_P2_CONFIG,
                SCENARIOS_DIR / "projeto2_07_falha_link_ou_timeout.json",
                output_base_dir=Path(tmp),
            )
            self.assertEqual(res.final_state, BalloonMissionState.FAILSAFE)
            self.assertFalse(res.success)
            self.assertEqual(res.failsafe_reason, "TELEMETRY_LINK_TIMEOUT")
            self.assertTrue(res.touchdown_confirmed)
            self.assertEqual(res.collisions_count, 0)


if __name__ == "__main__":
    unittest.main()
