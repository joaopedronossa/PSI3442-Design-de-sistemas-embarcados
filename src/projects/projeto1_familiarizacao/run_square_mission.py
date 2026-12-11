"""Executável CLI do Projeto 1 (Quadrado 1,50 m a 1,80 m — P01 a P06).

Exemplos de uso (na raiz do repositório):
  python -m src.projects.projeto1_familiarizacao.run_square_mission
  python -m src.projects.projeto1_familiarizacao.run_square_mission --all-scenarios
  python -m src.projects.projeto1_familiarizacao.run_square_mission --scenario config/cenarios_simulacao/projeto1_perturbacao_hover.json
  python -m src.projects.projeto1_familiarizacao.run_square_mission --mode dji --host 192.168.1.100 --port 8765
"""

from __future__ import annotations

import argparse
import signal
import sys
from datetime import datetime
from pathlib import Path

from src.adapters.common.config_loader import load_mission_config
from src.adapters.dji_bridge.calibration_store import (
    DEFAULT_HW_CAL_PATH,
    load_hardware_calibration,
)
from src.adapters.dji_bridge.dji_adapter import DjiBridgeAdapter, DjiBridgeConfig
from src.adapters.dji_bridge.protocol import AxisMapping, DEFAULT_BRIDGE_PORT
from src.adapters.sim_bridge.sim_adapter import SimAdapter
from src.mission_core.supervision.mission_supervisor import (
    SquareMissionSupervisor,
    SupervisorResult,
)
from src.mission_core.telemetry_ui.mission_logger import MissionLogger
from src.simulator.mini4pro_physics import load_scenario_config

REPO_ROOT = Path(__file__).resolve().parents[3]
DEFAULT_MISSION_CONFIG = REPO_ROOT / "config" / "projeto1_quadrado" / "mission_config.json"
DEFAULT_SCENARIO = REPO_ROOT / "config" / "cenarios_simulacao" / "projeto1_nominal.json"
SCENARIOS_DIR = REPO_ROOT / "config" / "cenarios_simulacao"


def run_simulation_scenario(
    mission_config_path: Path,
    scenario_path: Path,
    output_base_dir: Path | None = None,
    realtime: bool = False,
) -> SupervisorResult:
    config = load_mission_config(mission_config_path)
    scenario = load_scenario_config(scenario_path)
    adapter = SimAdapter(scenario=scenario, realtime_sleep=realtime)

    log_base = output_base_dir or (REPO_ROOT / config.simulation_log_dir)
    out_dir = log_base / scenario.name

    logger = MissionLogger(
        output_dir=out_dir,
        environment=adapter.environment_name,
        scenario_name=scenario.name,
        time_scale=adapter.time_scale,
        seed=scenario.seed,
    )
    supervisor = SquareMissionSupervisor(config=config, adapter=adapter, logger=logger)
    return supervisor.run()


def run_dji_flight(
    mission_config_path: Path,
    bridge_config: DjiBridgeConfig,
    run_name: str | None = None,
    output_base_dir: Path | None = None,
) -> SupervisorResult:
    """Executa o Projeto 1 em voo real (ou bancada) via DjiBridgeAdapter (Android MSDK v5 + RC-N2)."""
    config = load_mission_config(mission_config_path)
    adapter = DjiBridgeAdapter(config=bridge_config)

    stamp = run_name or datetime.now().strftime("real_flight_%Y%m%d_%H%M%S")
    log_base = output_base_dir or (REPO_ROOT / config.real_flight_log_dir)
    out_dir = log_base / stamp

    logger = MissionLogger(
        output_dir=out_dir,
        environment=adapter.environment_name,
        scenario_name=stamp,
        time_scale=adapter.time_scale,
        seed=None,
    )
    supervisor = SquareMissionSupervisor(config=config, adapter=adapter, logger=logger)

    prev_handler = signal.getsignal(signal.SIGINT)

    def _on_sigint(_signum: int, _frame: object) -> None:
        print("\n[SIGINT] Abort solicitado pelo operador — acionando FAILSAFE indoor...", file=sys.stderr)
        supervisor.request_abort("OPERATOR_KEYBOARD_INTERRUPT")

    try:
        signal.signal(signal.SIGINT, _on_sigint)
        return supervisor.run()
    finally:
        signal.signal(signal.SIGINT, prev_handler)


def _print_result(scenario_name: str, result: SupervisorResult) -> None:
    print(f"\n=== Resultado [{scenario_name}] ===")
    print(f"  Estado final          : {result.final_state.value}")
    print(f"  Aprovado (P01-P06)    : {result.success}")
    if result.failsafe_reason:
        print(f"  Motivo FAILSAFE       : {result.failsafe_reason}")
    print(f"  Duração simulada      : {result.total_duration_s:.2f} s")
    print(f"  Erro máx. altura      : {result.max_height_err_m:.4f} m")
    print(f"  Erro máx. cross-track : {result.max_crosstrack_err_m:.4f} m")
    print(f"  Erro fechamento (est) : {result.closure_err_est_m:.4f} m")
    if result.closure_err_gt_m is not None:
        print(f"  Erro fechamento (GT)  : {result.closure_err_gt_m:.4f} m")
    print(f"  |vz| máx. zona final  : {result.max_final_zone_vz_mps:.4f} m/s")
    print(f"  Pouso confirmado      : {result.touchdown_confirmed}")
    print(f"  Tempos 60 s vértices  : { {k: round(v, 2) for k, v in result.vertex_hover_durations_s.items()} }")
    print(f"  Reinícios por vértice : {result.vertex_hover_resets}")
    print(f"  Resumo salvo em       : {result.summary_path}")


def main(argv: list[str] | None = None) -> int:
    saved_hw = load_hardware_calibration(DEFAULT_HW_CAL_PATH)

    parser = argparse.ArgumentParser(
        description="Executa o Projeto 1 (quadrado de familiarização) em simulação ou drone real."
    )
    parser.add_argument(
        "--config",
        type=Path,
        default=DEFAULT_MISSION_CONFIG,
        help="Caminho do arquivo mission_config.json",
    )
    parser.add_argument(
        "--mode",
        choices=["sim", "dji"],
        default="sim",
        help="Backend de execução (sim = simulador 3D; dji = adaptador Android MSDK v5)",
    )
    parser.add_argument(
        "--scenario",
        type=Path,
        default=DEFAULT_SCENARIO,
        help="Arquivo JSON do cenário de simulação (usado quando --mode sim)",
    )
    parser.add_argument(
        "--all-scenarios",
        action="store_true",
        help="Executa todos os cenários projeto1_*.json em config/cenarios_simulacao/",
    )
    parser.add_argument(
        "--realtime",
        action="store_true",
        help="Executa a simulação em escala de tempo real 1x",
    )
    parser.add_argument(
        "--host",
        default=saved_hw.host if saved_hw else "192.168.1.100",
        help="IP do celular Android com dji_android_adapter (carrega automaticamente do hardware_calibration.json)",
    )
    parser.add_argument(
        "--port",
        type=int,
        default=saved_hw.port if saved_hw else DEFAULT_BRIDGE_PORT,
        help="Porta WebSocket do app Android (padrão 8765)",
    )
    parser.add_argument(
        "--token",
        default="",
        help="Token opcional de autenticação da ponte WebSocket",
    )
    parser.add_argument(
        "--run-name",
        default=None,
        help="Nome do subdiretório de logs em logs/real_flight/projeto1/",
    )
    parser.add_argument(
        "--swap-pitch-roll",
        action="store_true",
        default=saved_hw.axis_mapping.swap_pitch_roll if saved_hw else False,
        help="Inverte pitch/roll no mapeamento VirtualStick (carregado automaticamente se salvo)",
    )
    parser.add_argument(
        "--forward-sign",
        type=float,
        default=saved_hw.axis_mapping.forward_sign if saved_hw else 1.0,
        choices=[-1.0, 1.0],
        help="Sinal do eixo +X (frente) no mapeamento VirtualStick",
    )
    parser.add_argument(
        "--lateral-sign",
        type=float,
        default=saved_hw.axis_mapping.lateral_sign if saved_hw else -1.0,
        choices=[-1.0, 1.0],
        help="Sinal do eixo +Y (esquerda) no mapeamento VirtualStick",
    )
    parser.add_argument(
        "--yaw-sign",
        type=float,
        default=saved_hw.axis_mapping.yaw_sign if saved_hw else -1.0,
        choices=[-1.0, 1.0],
        help="Sinal do eixo +Yaw (CCW) no mapeamento VirtualStick",
    )
    args = parser.parse_args(argv)

    if args.mode == "dji":
        bridge_cfg = DjiBridgeConfig(
            host=args.host,
            port=args.port,
            auth_token=args.token,
            axis_mapping=AxisMapping(
                forward_sign=args.forward_sign,
                lateral_sign=args.lateral_sign,
                vertical_sign=1.0,
                yaw_sign=args.yaw_sign,
                swap_pitch_roll=args.swap_pitch_roll,
            ),
        )
        res = run_dji_flight(
            mission_config_path=args.config,
            bridge_config=bridge_cfg,
            run_name=args.run_name,
        )
        _print_result(args.run_name or "dji_real_flight", res)
        return 0 if (res.success or res.failsafe_reason is not None) else 1

    if args.all_scenarios:
        scenarios = sorted(SCENARIOS_DIR.glob("projeto1_*.json"))
        if not scenarios:
            print("Nenhum cenário projeto1_*.json encontrado.", file=sys.stderr)
            return 1
        for sc in scenarios:
            res = run_simulation_scenario(args.config, sc, realtime=args.realtime)
            _print_result(sc.stem, res)
        return 0

    res = run_simulation_scenario(args.config, args.scenario, realtime=args.realtime)
    _print_result(args.scenario.stem, res)
    return 0 if (res.success or res.failsafe_reason is not None) else 1


if __name__ == "__main__":
    raise SystemExit(main())
