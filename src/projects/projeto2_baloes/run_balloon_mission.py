"""Executável CLI do Projeto 2 (Identificação e Destruição Virtual de Balões — R01 a R09).

Exemplos de uso (na raiz do repositório):
  python -m src.projects.projeto2_baloes.run_balloon_mission
  python -m src.projects.projeto2_baloes.run_balloon_mission --all-scenarios
  python -m src.projects.projeto2_baloes.run_balloon_mission --scenario config/cenarios_simulacao/projeto2_02_multiplos_e_nao_alvos.json --live-console
  python -m src.projects.projeto2_baloes.run_balloon_mission --mode dji --host 192.168.1.100 --dashboard-port 8080
"""

from __future__ import annotations

import argparse
import signal
import sys
from datetime import datetime
from pathlib import Path

from src.adapters.common.balloon_config import load_balloon_mission_config
from src.adapters.dji_bridge.calibration_store import (
    DEFAULT_CLASSROOM_CAL_PATH,
    DEFAULT_HW_CAL_PATH,
    apply_classroom_overrides,
    load_hardware_calibration,
)
from src.adapters.dji_bridge.dji_adapter import DjiBridgeAdapter, DjiBridgeConfig
from src.adapters.dji_bridge.protocol import AxisMapping, DEFAULT_BRIDGE_PORT
from src.adapters.sim_bridge.balloon_sim_adapter import BalloonSimAdapter
from src.mission_core.planning.balloon_planner import StaticObstacleBox
from src.mission_core.supervision.balloon_supervisor import (
    BalloonMissionSupervisor,
    BalloonSupervisorResult,
)
from src.mission_core.telemetry_ui.balloon_logger import BalloonMissionLogger
from src.mission_core.telemetry_ui.live_dashboard import LiveMissionDashboard
from src.simulator.balloon_world import load_balloon_scenario_config

REPO_ROOT = Path(__file__).resolve().parents[3]
DEFAULT_P2_CONFIG = REPO_ROOT / "config" / "projeto2_baloes" / "mission_config.json"
DEFAULT_P2_SCENARIO = REPO_ROOT / "config" / "cenarios_simulacao" / "projeto2_01_um_balao.json"
SCENARIOS_DIR = REPO_ROOT / "config" / "cenarios_simulacao"


def run_balloon_simulation(
    mission_config_path: Path,
    scenario_path: Path,
    output_base_dir: Path | None = None,
    realtime: bool = False,
    live_console: bool = False,
    dashboard_port: int | None = None,
    auto_diameter: bool = False,
    target_colors_override: tuple[str, ...] | None = None,
    balloon_diameter_override_m: float | None = None,
) -> BalloonSupervisorResult:
    config = load_balloon_mission_config(mission_config_path)
    if target_colors_override or balloon_diameter_override_m is not None:
        config = apply_classroom_overrides(
            config,
            calibration_path=Path("__nonexistent_in_sim__"),
            target_colors_override=target_colors_override,
            balloon_diameter_override_m=balloon_diameter_override_m,
        )
    scenario = load_balloon_scenario_config(scenario_path)
    adapter = BalloonSimAdapter(
        mission_config=config,
        scenario=scenario,
        realtime_sleep=realtime,
    )

    static_obs = tuple(
        StaticObstacleBox(
            id=o.id,
            x_min=o.x_min,
            x_max=o.x_max,
            y_min=o.y_min,
            y_max=o.y_max,
            z_min=o.z_min,
            z_max=o.z_max,
        )
        for o in scenario.obstacles
    )

    log_base = output_base_dir or (REPO_ROOT / config.simulation_log_dir)
    out_dir = log_base / scenario.name

    logger = BalloonMissionLogger(
        output_dir=out_dir,
        environment=adapter.environment_name,
        scenario_name=scenario.name,
        time_scale=adapter.time_scale,
        seed=scenario.seed,
    )
    dashboard = (
        LiveMissionDashboard(enable_console=live_console, web_port=dashboard_port)
        if (live_console or dashboard_port is not None)
        else None
    )
    supervisor = BalloonMissionSupervisor(
        config=config,
        adapter=adapter,
        logger=logger,
        static_obstacles=static_obs,
        dashboard=dashboard,
        scenario_for_report=scenario,
        auto_diameter_enabled=auto_diameter,
    )
    return supervisor.run()


def run_balloon_dji_flight(
    mission_config_path: Path,
    bridge_config: DjiBridgeConfig,
    run_name: str | None = None,
    output_base_dir: Path | None = None,
    live_console: bool = True,
    dashboard_port: int | None = 8080,
    auto_diameter: bool = True,
    target_colors_override: tuple[str, ...] | None = None,
    balloon_diameter_override_m: float | None = None,
) -> BalloonSupervisorResult:
    base_config = load_balloon_mission_config(mission_config_path)
    config = apply_classroom_overrides(
        base_config,
        calibration_path=DEFAULT_CLASSROOM_CAL_PATH,
        target_colors_override=target_colors_override,
        balloon_diameter_override_m=balloon_diameter_override_m,
    )
    adapter = DjiBridgeAdapter(config=bridge_config)

    stamp = run_name or datetime.now().strftime("real_flight_p2_%Y%m%d_%H%M%S")
    log_base = output_base_dir or (REPO_ROOT / config.real_flight_log_dir)
    out_dir = log_base / stamp

    logger = BalloonMissionLogger(
        output_dir=out_dir,
        environment=adapter.environment_name,
        scenario_name=stamp,
        time_scale=adapter.time_scale,
        seed=None,
    )
    dashboard = LiveMissionDashboard(enable_console=live_console, web_port=dashboard_port)
    supervisor = BalloonMissionSupervisor(
        config=config,
        adapter=adapter,
        logger=logger,
        static_obstacles=(),
        dashboard=dashboard,
        auto_diameter_enabled=auto_diameter,
    )

    prev_handler = signal.getsignal(signal.SIGINT)

    def _on_sigint(_signum: int, _frame: object) -> None:
        print("\n[SIGINT] Abort solicitado pelo operador — acionando FAILSAFE indoor...", file=sys.stderr)
        supervisor.request_abort("OPERATOR_KEYBOARD_INTERRUPT")

    try:
        signal.signal(signal.SIGINT, _on_sigint)
        return supervisor.run()
    finally:
        signal.signal(signal.SIGINT, prev_handler)


def _print_result(name: str, res: BalloonSupervisorResult) -> None:
    print(f"\n=== Projeto 2 [{name}] ===")
    print(f"  Estado final              : {res.final_state.value}")
    print(f"  Sucesso                   : {res.success}")
    if res.failsafe_reason:
        print(f"  Motivo FAILSAFE           : {res.failsafe_reason}")
    print(f"  Duração                   : {res.total_duration_s:.2f} s")
    print(f"  Alvos concluídos (60s/5cm): {len(res.neutralized_targets)}")
    for t in res.neutralized_targets:
        print(
            f"    - {t['track_id']} ({t['color']}): {t['continuous_duration_s']:.2f} s "
            f"(d_est={t['min_est_distance_m']:.3f}..{t['max_est_distance_m']:.3f} m, resets={t['resets']})"
        )
    print(f"  Reinícios 60 s totais     : {res.total_hold_resets}")
    print(f"  Colisões / Não-alvo       : {res.collisions_count} / {res.non_target_intrusions_count}")
    if res.min_ref_distance_m is not None:
        print(f"  Distância mín. ref. (R04) : {res.min_ref_distance_m:.4f} m")
    if res.mean_estimation_error_m is not None:
        print(
            f"  Erro estimação (méd/máx)  : {res.mean_estimation_error_m:.4f} / "
            f"{res.max_estimation_error_m or 0.0:.4f} m"
        )
    print(f"  Pouso confirmado          : {res.touchdown_confirmed}")
    print(f"  Resumo salvo em           : {res.summary_path}")


def main(argv: list[str] | None = None) -> int:
    saved_hw = load_hardware_calibration(DEFAULT_HW_CAL_PATH)

    parser = argparse.ArgumentParser(
        description="Executa o Projeto 2 (identificação e destruição virtual de balões — R01 a R09)."
    )
    parser.add_argument("--config", type=Path, default=DEFAULT_P2_CONFIG)
    parser.add_argument("--mode", choices=["sim", "dji"], default="sim")
    parser.add_argument("--scenario", type=Path, default=DEFAULT_P2_SCENARIO)
    parser.add_argument("--all-scenarios", action="store_true")
    parser.add_argument("--realtime", action="store_true")
    parser.add_argument("--live-console", action="store_true")
    parser.add_argument("--dashboard-port", type=int, default=None)
    parser.add_argument(
        "--target-colors",
        nargs="+",
        default=None,
        help="Sobrescreve cores-alvo na hora (ex.: --target-colors red ou --target-colors blue yellow)",
    )
    parser.add_argument(
        "--balloon-diameter",
        type=float,
        default=None,
        help="Sobrescreve diâmetro nominal do balão em metros (ex.: 0.22); desativa auto-diâmetro salvo se desejado",
    )
    parser.add_argument(
        "--auto-diameter",
        action="store_true",
        default=None,
        help="Ativa estimação automática de diâmetro por paralaxe ativa (ligado por padrão em --mode dji)",
    )
    parser.add_argument(
        "--no-auto-diameter",
        action="store_true",
        help="Desativa estimação automática de diâmetro (usa apenas valor nominal/configurado)",
    )
    parser.add_argument("--host", default=saved_hw.host if saved_hw else "192.168.1.100")
    parser.add_argument("--port", type=int, default=saved_hw.port if saved_hw else DEFAULT_BRIDGE_PORT)
    parser.add_argument("--token", default="")
    parser.add_argument("--run-name", default=None)
    parser.add_argument(
        "--swap-pitch-roll",
        action="store_true",
        default=saved_hw.axis_mapping.swap_pitch_roll if saved_hw else False,
    )
    parser.add_argument(
        "--forward-sign",
        type=float,
        default=saved_hw.axis_mapping.forward_sign if saved_hw else 1.0,
        choices=[-1.0, 1.0],
    )
    parser.add_argument(
        "--lateral-sign",
        type=float,
        default=saved_hw.axis_mapping.lateral_sign if saved_hw else -1.0,
        choices=[-1.0, 1.0],
    )
    parser.add_argument(
        "--yaw-sign",
        type=float,
        default=saved_hw.axis_mapping.yaw_sign if saved_hw else -1.0,
        choices=[-1.0, 1.0],
    )
    args = parser.parse_args(argv)

    target_colors_ov = tuple(args.target_colors) if args.target_colors else None

    if args.mode == "dji":
        # Em voo real, auto-diâmetro fica ATIVO por padrão (a menos que --no-auto-diameter seja passado)
        use_auto_diam = False if args.no_auto_diameter else (
            True if args.auto_diameter is None else bool(args.auto_diameter)
        )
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
        res = run_balloon_dji_flight(
            mission_config_path=args.config,
            bridge_config=bridge_cfg,
            run_name=args.run_name,
            live_console=True,
            dashboard_port=args.dashboard_port if args.dashboard_port is not None else 8080,
            auto_diameter=use_auto_diam,
            target_colors_override=target_colors_ov,
            balloon_diameter_override_m=args.balloon_diameter,
        )
        _print_result(args.run_name or "dji_real_flight_p2", res)
        return 0 if (res.success or res.failsafe_reason is not None) else 1

    use_auto_diam_sim = bool(args.auto_diameter) and not args.no_auto_diameter

    if args.all_scenarios:
        scenarios = sorted(SCENARIOS_DIR.glob("projeto2_*.json"))
        if not scenarios:
            print("Nenhum cenário projeto2_*.json encontrado.", file=sys.stderr)
            return 1
        for sc in scenarios:
            res = run_balloon_simulation(
                mission_config_path=args.config,
                scenario_path=sc,
                realtime=args.realtime,
                live_console=args.live_console,
                dashboard_port=args.dashboard_port,
                auto_diameter=use_auto_diam_sim,
                target_colors_override=target_colors_ov,
                balloon_diameter_override_m=args.balloon_diameter,
            )
            _print_result(sc.stem, res)
        return 0

    res = run_balloon_simulation(
        mission_config_path=args.config,
        scenario_path=args.scenario,
        realtime=args.realtime,
        live_console=args.live_console,
        dashboard_port=args.dashboard_port,
        auto_diameter=use_auto_diam_sim,
        target_colors_override=target_colors_ov,
        balloon_diameter_override_m=args.balloon_diameter,
    )
    _print_result(args.scenario.stem, res)
    return 0 if (res.success or res.failsafe_reason is not None) else 1


if __name__ == "__main__":
    raise SystemExit(main())
